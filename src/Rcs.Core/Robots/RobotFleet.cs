using Rcs.Core.Grid;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Core.Robots;

/// <summary>
/// 车队运行实时统计（全部派生自 <see cref="SimulationEngine"/>、<see cref="IRobot"/>
/// 与 <see cref="TrafficCoordinator"/> 真源，不额外维护重复计数）。
/// </summary>
public readonly record struct FleetStatistics(
    int TotalCount,
    int RunningCount,
    int StoppedCount,
    int WaitingCount,
    int CompletedTasks);

/// <summary>
/// 多机器人编队容器：<b>状态集合 + 生命周期协调 + 统一引擎</b>（设计方案 V3 §3.2/附录A：
/// 机器人集合的语义从「线程集合」改为「状态集合」）。
///
/// <para><b>设计要点：</b></para>
/// <list type="bullet">
///   <item>对外暴露 <see cref="IRobot"/> 契约——调度器、UI、任务分发只面向接口编程；</item>
///   <item>编号由容器统一递增分配（删除后不复用旧号），编队内唯一，渲染高亮与日志定位都靠它；</item>
///   <item><b>推进由 <see cref="SimulationEngine"/> 统一负责</b>：单条线程按编号升序
///         逐台推进，不为每台建线程。<see cref="StartAll"/>/<see cref="StopAll"/>
///         以及单台 <see cref="StartRobot"/>/<see cref="StopRobot"/> 均转发至引擎；</item>
///   <item><see cref="AddRobot"/> 只创建并完成注册（可选挂入交通协调），任务与本体分离；
///         <see cref="RemoveRobot"/> 负责停机、清理交通预约/关联状态并从引擎和列表中注销。</item>
/// </list>
/// </summary>
public sealed class RobotFleet : IDisposable
{
    private readonly List<IRobot> _robots = new();
    private readonly GridDefinition _grid;
    private readonly bool _ownsEngine;
    private readonly object _gate = new();
    private int _nextId = 1;
    private int _retiredCompletedTasks;

    /// <summary>统一仿真引擎：本编队全部机器人由它一条线程推进。</summary>
    public SimulationEngine Engine { get; }

    /// <summary>当前挂载的多机交通协调器（单车或未开启协调时可为 null）。</summary>
    public TrafficCoordinator? Traffic { get; private set; }

    public RobotFleet(GridDefinition grid)
        : this(grid, engine: null)
    {
    }

    public RobotFleet(GridDefinition grid, SimulationEngine? engine)
    {
        ArgumentNullException.ThrowIfNull(grid);
        _grid = grid;
        _ownsEngine = engine is null;
        Engine = engine ?? new SimulationEngine();
    }

    /// <summary>编队内全部机器人快照（按加入顺序）。</summary>
    public IReadOnlyList<IRobot> Robots
    {
        get
        {
            lock (_gate)
            {
                return _robots.ToArray();
            }
        }
    }

    /// <summary>
    /// 挂载或卸载交通协调器：把当前全部机器人同步注册进新协调器，
    /// 并同步更新 <see cref="SimulationEngine.Traffic"/>。
    /// </summary>
    public void AttachTraffic(TrafficCoordinator? traffic)
    {
        lock (_gate)
        {
            Traffic = traffic;
            Engine.Traffic = traffic;

            if (traffic is not null)
            {
                foreach (var robot in _robots)
                {
                    if (!traffic.Agents.Any(a => a.Robot.Id == robot.Id))
                    {
                        var agent = traffic.Register(robot);
                        agent.RoamEnabled = traffic.RoamEnabled;
                    }
                }
            }
        }
    }

    /// <summary>
    /// 新增一台机器人：创建本体、分配唯一递增编号，完成系统注册（引擎 + 协调器），
    /// <b>不预设任务</b>。
    /// </summary>
    public IRobot AddRobot(GridPoint start, GridDirection heading = GridDirection.East)
        => AddRobot(start, heading, configure: null);

    /// <summary>
    /// 新增一台机器人并允许在注册前配置地图/速度/寻路器等初始参数。
    /// </summary>
    public IRobot AddRobot(
        GridPoint start,
        GridDirection heading,
        Action<Robot>? configure)
    {
        lock (_gate)
        {
            var robot = new Robot(_nextId++, _grid, start, heading);
            configure?.Invoke(robot);

            _robots.Add(robot);
            Engine.Register(robot);

            if (Traffic is { } traffic)
            {
                var agent = traffic.Register(robot);
                agent.RoamEnabled = traffic.RoamEnabled;
            }

            return robot;
        }
    }

    /// <summary>
    /// 删除指定机器人：停止运动、清理交通预约与关联状态、从引擎与列表移除并释放资源，
    /// 避免残留引用；其历史完成任务数会归档保留在总统计中。
    /// </summary>
    public bool RemoveRobot(int id)
    {
        IRobot? target;
        lock (_gate)
        {
            var index = _robots.FindIndex(r => r.Id == id);
            if (index < 0)
            {
                return false;
            }

            target = _robots[index];
            _retiredCompletedTasks += target.CompletedTaskCount;
            _robots.RemoveAt(index);

            Engine.StopRobot(id);
            target.ResetRoute();
            Traffic?.Unregister(id);
            Engine.Unregister(id);
        }

        target.Dispose();
        return true;
    }

    /// <summary>启动单台机器人（复用 <see cref="SimulationEngine.StartRobot"/>）。</summary>
    public bool StartRobot(int id) => Engine.StartRobot(id);

    /// <summary>停止单台机器人（复用 <see cref="SimulationEngine.StopRobot"/>）。</summary>
    public bool StopRobot(int id) => Engine.StopRobot(id);

    /// <summary>
    /// 便捷入口：新增一台机器人并让它沿无障碍直连折线巡航。
    /// <b>仅供测试与诊断</b>——折线不绕障碍，生产任务请改用
    /// <see cref="AddRobot"/> + <see cref="IRobot.NavigateTo"/>。
    /// </summary>
    public IRobot Add(GridPoint start, GridPoint destination)
    {
        var robot = AddRobot(start);
        robot.SetRoute(GridRoutePlanner.Plan(start, destination));
        return robot;
    }

    /// <summary>按编号查找机器人。</summary>
    public IRobot? Find(int id)
    {
        lock (_gate)
        {
            return _robots.FirstOrDefault(r => r.Id == id);
        }
    }

    /// <summary>汇总实时车队统计（运行/停止/等待/任务完成数）。</summary>
    public FleetStatistics GetStatistics()
    {
        lock (_gate)
        {
            var total = _robots.Count;
            var engineRunning = Engine.IsRunning;
            var stopped = engineRunning ? _robots.Count(r => r.IsStopped) : total;
            var running = engineRunning ? total - stopped : 0;
            var waiting = Traffic?.WaitingCount ?? 0;
            var completed = _retiredCompletedTasks + _robots.Sum(r => r.CompletedTaskCount);
            return new FleetStatistics(total, running, stopped, waiting, completed);
        }
    }

    /// <summary>启动统一引擎（暂停中则恢复）。</summary>
    public void StartAll() => Engine.Start();

    /// <summary>停止统一引擎：全部机器人速度归零、位置保留。</summary>
    public void StopAll() => Engine.Stop();

    public void Dispose()
    {
        IRobot[] remaining;
        lock (_gate)
        {
            Engine.Traffic = null;
            Traffic = null;
            remaining = _robots.ToArray();
            _robots.Clear();
        }

        if (_ownsEngine)
        {
            Engine.Dispose();
        }
        else
        {
            foreach (var robot in remaining)
            {
                Engine.Unregister(robot.Id);
            }
        }

        foreach (var robot in remaining)
        {
            robot.Dispose();
        }
    }
}

