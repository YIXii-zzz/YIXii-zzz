using Rcs.Core.Diagnostics;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Simulation;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Simulation（仿真引擎）
// ═══════════════════════════════════════════════════════════════════
// 决定「何时推进」：统一管理仿真时钟与所有机器人的推进节奏。
//   · SimulationEngine.cs（本文件）—— 单条仿真线程 + 固定 10ms 步长累积器，
//     按编号升序逐台调用 IRobot.Advance；运行控制（启动/停止/暂停/恢复）
//     归引擎所有，不在机器人契约里（设计方案 V3 §3.9 / §8.2）。
// 后续多机器人扩展的落点：交通裁决、重规划预算、识别推进都插入本引擎的
// 单帧流程（收集 → 裁决 → 提交），机器人本体不再各自持线程。
// 依赖方向：Simulation → Robots（只经 IRobot.Advance 推进），不被下层依赖。
// ═══════════════════════════════════════════════════════════════════

/// <summary>
/// 统一仿真引擎：<b>一条线程推进一组机器人</b>，不为每台机器人建线程。
/// <para>
/// <b>线程模型：</b>用 Stopwatch 累计真实流逝时间，按固定 10 ms 步长推进，
/// 即使线程调度抖动，位移也不随「睡多久」漂移。每帧按<b>编号升序</b>逐台
/// 调用 <see cref="IRobot.Advance"/>——顺序显式固定，保证结果可复现（V3 §7.4）。
/// </para>
/// <para>
/// <b>运行控制语义（从 Robot 迁入，行为逐条保持）：</b>
/// </para>
/// <list type="bullet">
///   <item><see cref="Start"/>：启动线程；线程存活（暂停中）时等价恢复，不新建线程。</item>
///   <item><see cref="Pause"/>：冻结积分但保留全部现场（速度/位置/路径/旋转），
///         返回前等待线程确认冻结——之后调用方可安全手动单步，不存在并发推进。</item>
///   <item><see cref="Resume"/>：从冻结速度继续，不补算暂停时长。</item>
///   <item><see cref="Stop"/>：结束运行，速度归零（线程退出前结算），位置保留。</item>
/// </list>
/// <para>
/// <b>为什么暂停要握手：</b>只写 volatile 标志不足以保证「Pause 返回后线程绝不再积分」，
/// 线程可能正在补算一批积压步。引擎在循环顶部与批内每步之前复查暂停请求并写确认位，
/// Pause 等确认位才返回。否则一次单步会叠上线程的若干步（实测 Δx=3×v·dt）。
/// </para>
/// </summary>
public sealed class SimulationEngine : IDisposable
{
    private readonly List<IRobot> _robots = new();
    private readonly object _gate = new();
    private readonly object _stepLock = new();

    private Thread? _thread;
    private int _stopRequested;
    private int _pauseRequested;
    private int _pauseAcknowledged;

    /// <summary>仿真固定步长：10 ms。与 UI 重绘频率解耦。</summary>
    public double StepSeconds { get; }

    /// <param name="stepSeconds">固定步长（秒），默认取 <see cref="Robot.SimulationStepSeconds"/>。</param>
    public SimulationEngine(double stepSeconds = Robot.SimulationStepSeconds)
    {
        if (stepSeconds <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(stepSeconds), "步长必须为正。");
        }

        StepSeconds = stepSeconds;
    }

    /// <summary>注册一台机器人。同一实例重复注册无效果；编号必须唯一。</summary>
    public void Register(IRobot robot)
    {
        ArgumentNullException.ThrowIfNull(robot);

        lock (_stepLock)
        lock (_gate)
        {
            if (_robots.Any(r => r.Id == robot.Id))
            {
                throw new ArgumentException($"编号 {robot.Id} 已注册。", nameof(robot));
            }

            _robots.Add(robot);
            // 帧内顺序固定按编号升序（V3 §7.4 确定性规范），注册顺序不影响推进顺序。
            _robots.Sort((a, b) => a.Id.CompareTo(b.Id));
        }
    }

    /// <summary>注销一台机器人（不改变其自身状态）。</summary>
    public bool Unregister(int id)
    {
        lock (_stepLock)
        lock (_gate)
        {
            return _robots.RemoveAll(r => r.Id == id) > 0;
        }
    }

    /// <summary>启动单台机器人：解除停机锁定，不影响其他机器人。</summary>
    public bool StartRobot(int id)
    {
        IRobot? target;
        lock (_stepLock)
        {
            lock (_gate)
            {
                target = _robots.FirstOrDefault(r => r.Id == id);
            }

            if (target is null)
            {
                return false;
            }

            target.SetStopped(false);
            return true;
        }
    }

    /// <summary>停止单台机器人：立即清零其速度/按键并停在原地，保留真实空间占用，不影响其他机器人。</summary>
    public bool StopRobot(int id)
    {
        IRobot? target;
        lock (_stepLock)
        {
            lock (_gate)
            {
                target = _robots.FirstOrDefault(r => r.Id == id);
            }

            if (target is null)
            {
                return false;
            }

            target.SetStopped(true);
            return true;
        }
    }

    /// <summary>手动单步推进一帧（UI 暂停态单步复用统一引擎推进路径）。</summary>
    public void StepSingle() => StepOnce();

    /// <summary>引擎是否正在推进积分（线程存活且未暂停）。供 UI 刷新按钮可用态。</summary>
    public bool IsRunning => _thread is not null && Volatile.Read(ref _pauseRequested) == 0;

    /// <summary>
    /// 多机交通协调器（可选）。挂载后每个仿真步开头先调用 <see cref="TrafficCoordinator.Step"/>
    /// （收集 → 裁决 → 提交），再逐台 Advance——所有车在同一时间轴上被统一协调。
    /// null 表示单车模式，既有行为一字不变。
    /// </summary>
    public TrafficCoordinator? Traffic { get; set; }

    /// <summary>
    /// <b>影子授权器（可选，阶段 B 观测设施）。</b>
    /// <para>
    /// 挂载后每个仿真步在机器人 Advance <b>之后</b>调用 <see cref="ShadowAuthority.Step"/>：
    /// 它读真实状态、签发真实契约、做真实冲突判定，但<b>从不向机器人下达任何指令</b>
    /// ——因此对调度行为零影响，null 时行为与未接入一字不差。
    /// </para>
    /// <para>
    /// 用途：在设计文档 §18.1 的约束下，用真实多机场景测出契约模型的真实拒绝率与
    /// 预测误差，为阶段 C「契约接管授权」提供准入门槛数据。
    /// </para>
    /// </summary>
    public ShadowAuthority? Shadow { get; set; }

    /// <summary>
    /// <b>运行状态记录器（黑匣子日志模块）。</b>
    /// <para>
    /// 负责在内存环形缓冲区中高保真录制最近各机器人的位姿、速度、导航阶段、
    /// 协调原因等，供故障排查与场景复现导出。
    /// </para>
    /// </summary>
    public RuntimeLogRecorder Recorder { get; } = new();

    /// <summary>启动仿真线程；线程已存活（暂停中）时等价于恢复。</summary>
    public void Start()
    {
        lock (_gate)
        {
            if (_thread is not null)
            {
                Volatile.Write(ref _pauseRequested, 0);
                return;
            }

            Volatile.Write(ref _stopRequested, 0);
            Volatile.Write(ref _pauseRequested, 0);
            Volatile.Write(ref _pauseAcknowledged, 0);
            _thread = new Thread(RunLoop)
            {
                IsBackground = true,
                Name = "simulation-engine",
            };
            _thread.Start();
        }
    }

    /// <summary>
    /// 暂停积分但保留全部现场。返回前等待线程确认冻结，
    /// 保证调用方随后手动 <see cref="IRobot.Advance"/>（单步）时不存在并发推进。
    /// </summary>
    public void Pause()
    {
        lock (_gate)
        {
            Volatile.Write(ref _pauseRequested, 1);

            // 线程可能正在补算积压步：等它确认冻结（循环顶部或批内复查点）。
            // 带超时兜底：线程若被挂起/退出，不能让 UI 线程无限自旋。
            var deadline = Environment.TickCount64 + 1000;
            var spin = new SpinWait();
            while (_thread is not null
                && Volatile.Read(ref _pauseAcknowledged) == 0
                && Environment.TickCount64 < deadline)
            {
                spin.SpinOnce();
            }
        }
    }

    /// <summary>恢复积分。时间累积器在暂停期间不推进，恢复后不会补算暂停时长。</summary>
    public void Resume()
    {
        lock (_gate)
        {
            Volatile.Write(ref _pauseRequested, 0);
        }
    }

    /// <summary>
    /// 结束运行：停线程并把每台机器人的速度归零（保持原 Robot.Stop 的语义——
    /// 停止是「结束本次运行」，不是冻结现场），位置、路径、目标保留。
    /// </summary>
    public void Stop()
    {
        IRobot[] snapshot;
        lock (_gate)
        {
            Volatile.Write(ref _stopRequested, 1);
            _thread?.Join(TimeSpan.FromSeconds(1));
            _thread = null;
            Volatile.Write(ref _pauseAcknowledged, 0);
            snapshot = _robots.ToArray();
        }

        // 线程已退出，逐台结算速度归零（SettleStopped 只清速度并发布快照）。
        foreach (var robot in snapshot)
        {
            robot.SettleStopped();
        }
    }

    public void Dispose() => Stop();

    /// <summary>
    /// 固定步长循环：累计真实流逝时间，按步长整数倍推进。
    /// 每帧按编号升序逐台 Advance——顺序显式固定，多机结果可复现。
    /// </summary>
    private void RunLoop()
    {
        var clock = System.Diagnostics.Stopwatch.StartNew();
        var last = 0d;
        var accumulator = 0d;

        while (Volatile.Read(ref _stopRequested) == 0)
        {
            var now = clock.Elapsed.TotalSeconds;

            // 先应答暂停请求再决定是否积分：Pause() 等到这个确认位才返回。
            var paused = Volatile.Read(ref _pauseRequested) != 0;
            Volatile.Write(ref _pauseAcknowledged, paused ? 1 : 0);

            // 暂停期间只更新时间基准、不累积位移：恢复后从冻结的现场继续，
            // 不会把暂停的几分钟一次性补算成瞬移。
            if (!paused)
            {
                accumulator += now - last;

                // 上限防止断点/挂起后一次性补算太久。
                if (accumulator > 0.5d)
                {
                    accumulator = 0.5d;
                }

                while (accumulator >= StepSeconds)
                {
                    // 每步之前复查暂停请求：Pause 可能在一批积压步的中途到达，
                    // 若只在循环顶部查一次，剩余步仍会执行——单步就会叠上线程的
                    // 若干步。丢弃未执行的积压时间，与「暂停不补算」语义一致。
                    if (Volatile.Read(ref _pauseRequested) != 0)
                    {
                        accumulator = 0;
                        Volatile.Write(ref _pauseAcknowledged, 1);
                        break;
                    }

                    StepOnce();
                    accumulator -= StepSeconds;
                }
            }

            last = now;
            Thread.Sleep(1);
        }
    }

    /// <summary>推进一帧：先交通裁决（若挂载），再按编号升序逐台 Advance（顺序固定，确定性规范）。</summary>
    private void StepOnce()
    {
        lock (_stepLock)
        {
            IRobot[] snapshot;
            lock (_gate)
            {
                snapshot = _robots.ToArray();
            }

            // 交通协调必须在任何 Advance 之前：本步限速/预约对全部车同时生效。
            Traffic?.Step(StepSeconds);

            foreach (var robot in snapshot)
            {
                if (!robot.IsStopped)
                {
                    robot.Advance(StepSeconds);
                }
            }

            // 影子授权在任何 Advance 之后：它观察的是本步结束时的真实状态，
            // 且只读不写，因此位置放在末尾既不影响本步运动，也不影响下一步裁决。
            Shadow?.Step(snapshot, StepSeconds);

            // 黑匣子日志模块：无感知滑动窗口记录本帧完整物理状态与交通决策
            Recorder.RecordStep(snapshot, Traffic, StepSeconds);
        }
    }
}
