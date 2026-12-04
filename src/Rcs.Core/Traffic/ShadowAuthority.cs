using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

/// <summary>
/// <b>影子授权器</b>：让契约子系统在真实仿真里跑起来，但<b>不改变任何调度行为</b>。
/// <para>
/// <b>为什么需要它（阶段 B 的核心工具）：</b>设计文档 §18.1 指出，用旧系统实时观察
/// 「契约模型是否安全」是不可靠的——旧系统每步限速/停车/重规划，观察到的轨迹被污染，
/// 契约模型的承诺从未被真正执行过，冲突数据既不能证明安全也不能证明不安全。
/// </para>
/// <para>
/// 但完全离线重放又太晚：它无法暴露「契约模型与真实机器人运动实现之间的偏差」。
/// 影子授权填补这个空隙——它<b>读取真实状态、签发真实契约、做真实冲突判定，
/// 但从不向机器人下达任何指令</b>。于是能得到两个关键量：
/// </para>
/// <list type="number">
///   <item><b>拒绝率</b>：契约模型在真实多机场景下有多保守/多激进（验收要求 5%~30%）；</item>
///   <item><b>预测误差</b>：契约承诺的时间窗与车实际到达时间差多少（决定裕量是否够）。</item>
/// </list>
/// <para>
/// <b>零行为影响的保证方式：</b>本类不持有 <see cref="IRobot"/> 的写权限——
/// <see cref="IRobot"/> 的限速/停车接口只被 <see cref="TrafficCoordinator"/> 调用；
/// 本类只调用 <see cref="IRobot.Snapshot"/>、<see cref="IRobot.CurrentCell"/>、
/// <see cref="IRobot.DistanceAlongMeters"/>、<see cref="IRobot.PredictTimedPoses"/>
/// 等只读成员。因此即使本类有逻辑缺陷，也不会让机器人撞车或停错位置。
/// </para>
/// <para>
/// <b>回退方式：</b>把 <see cref="SimulationEngine.Shadow"/> 置 null，行为与未接入时
/// 一字不差——这也是设计文档阶段 B 要求的「关闭开关」回退路径。
/// </para>
/// </summary>
public sealed class ShadowAuthority
{
    private readonly GridDefinition _grid;
    private readonly ContractTimingOptions _options;
    private readonly MotionContractBuilder _builder;
    private readonly ContractRegistry _registry;
    private readonly PhysicalOccupancy _occupancy;
    private readonly TrafficAuthority _authority;

    /// <summary>每台车已签发到哪一段弧长——避免重复申请同一区间。</summary>
    private readonly Dictionary<int, double> _grantedThroughMeters = new();

    private double _nowSeconds;

    public ShadowAuthority(GridDefinition grid, GridObstacleMap? map = null, ContractTimingOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(grid);

        _grid = grid;
        _options = options ?? ContractTimingOptions.Default;
        _builder = new MotionContractBuilder(grid, _options);
        _registry = new ContractRegistry(grid, _options);
        _occupancy = new PhysicalOccupancy(grid);
        _authority = new TrafficAuthority(grid, map, _registry, _occupancy, _options);
    }

    /// <summary>已运行步数（用于计算 <see cref="NowSeconds"/>）。</summary>
    public int Steps { get; private set; }

    /// <summary>当前影子时刻（秒），由步数 × 步长累加得出。</summary>
    public double NowSeconds => _nowSeconds;

    /// <summary>契约注册表（诊断出口）。</summary>
    public ContractRegistry Registry => _registry;

    /// <summary>物理占用表（诊断出口）。</summary>
    public PhysicalOccupancy Occupancy => _occupancy;

    /// <summary>
    /// <b>预测误差统计</b>：契约承诺的到达时刻与车实际到达时刻之差（秒）。
    /// <para>
    /// 只在契约终结时记录。正值表示车比契约承诺的<b>更晚</b>到达（裕量被吃掉了），
    /// 负值表示更早。<see cref="PredictionErrorStats.MaxAbsSeconds"/> 是裕量取值的
    /// 直接依据——若它持续逼近 <see cref="ContractTimingOptions.LateMarginSeconds"/>，
    /// 说明裕量不足，需要调大。
    /// </para>
    /// </summary>
    public PredictionErrorStats PredictionError { get; } = new();

    /// <summary>影子授权的可读摘要（供探针与 UI 输出）。</summary>
    public string Summary()
    {
        var total = _registry.IssuedCount + _registry.RejectedCount;
        var rejectRate = total == 0 ? 0d : (double)_registry.RejectedCount / total;
        return $"shadow steps={Steps} now={_nowSeconds:F2}s "
            + $"issued={_registry.IssuedCount} rejected={_registry.RejectedCount} "
            + $"rejectRate={rejectRate:P1} active={_registry.Active.Count} "
            + $"predErr(max|avg)={PredictionError.MaxAbsSeconds:F3}|{PredictionError.AverageAbsSeconds:F3}s";
    }

    /// <summary>
    /// 推进一个影子步：<b>只读观测 + 签发 + 终结</b>，绝不向机器人下达指令。
    /// <para>
    /// 必须在机器人的 <c>Advance</c> <b>之后</b>调用，这样物理占用与弧长反映的是
    /// 本步结束时的真实状态——与「契约承诺 → 实际兑现」的因果方向一致。
    /// </para>
    /// </summary>
    /// <param name="robots">本步参与的机器人（须与引擎推进的集合一致）。</param>
    /// <param name="stepSeconds">步长（秒）。</param>
    public void Step(IReadOnlyList<IRobot> robots, double stepSeconds)
    {
        ArgumentNullException.ThrowIfNull(robots);

        // 引擎没有「仿真时刻」字段，影子自己累加。用步数 × 步长而非累加 stepSeconds，
        // 避免浮点累积漂移——与 TrafficMetrics.SimSeconds 的做法一致。
        Steps++;
        _nowSeconds = Steps * stepSeconds;

        // ① 物理占用与契约终结：先按本步末的真实状态更新与结算。
        foreach (var robot in robots)
        {
            _occupancy.Update(robot);
            RecordCompletedErrors(robot);
            _registry.SettleCompleted(robot);
        }

        _registry.MarkOverdue(_nowSeconds);

        // ② 逐台尝试续签下一份契约。
        foreach (var robot in robots)
        {
            TryExtend(robot, robots);
        }
    }

    /// <summary>
    /// 在契约即将结算时记录「承诺到达时刻 vs 实际到达时刻」的误差。
    /// <para>
    /// <b>必须在 <see cref="ContractRegistry.SettleCompleted"/> 之前调用</b>——结算会把
    /// 契约从注册表移除，之后就再也找不到它承诺的时刻了。
    /// </para>
    /// <para>
    /// <b>误差的定义：</b>契约内部把终点格的 <c>LeaveAt</c> 记为「预计离开该格」的时刻
    /// （相对签发时刻）。车实际走到 <c>EndMeters</c> 的真实耗时就是
    /// <see cref="NowSeconds"/> 减去签发时刻。两者之差即预测误差。
    /// </para>
    /// </summary>
    private void RecordCompletedErrors(IRobot robot)
    {
        var along = robot.DistanceAlongMeters;

        foreach (var active in _registry.OfRobot(robot.Id))
        {
            if (along < active.Contract.EndMeters - 1e-6d)
            {
                continue;
            }

            // 契约承诺：从签发时刻起，经过最后一份 footprint 的 LeaveAt 秒后到达终点。
            var lastFootprint = active.Contract.Footprints[^1];
            var promisedSeconds = lastFootprint.LeaveAt;
            var actualSeconds = _nowSeconds - active.StartSeconds;

            PredictionError.Record(actualSeconds - promisedSeconds);
        }
    }

    /// <summary>
    /// 为一台车尝试签发下一份契约。
    /// <para>
    /// <b>幂等保证：</b>若该车已有契约覆盖前方弧长，或已签发到足够远处，则跳过——
    /// 避免每步都重复申请并刷高拒绝计数（若不去重，拒绝率会虚高到接近 100%，
    /// 验收要求的 5%~30% 就失去意义）。
    /// </para>
    /// </summary>
    private void TryExtend(IRobot robot, IReadOnlyList<IRobot> robots)
    {
        var along = robot.DistanceAlongMeters;

        // 【去重语义：有未完成契约覆盖当前弧长就不申请】
        //
        // 早先用「已授权弧长领先当前弧长 > MinGrantAheadMeters」做去重，实测每步都申请。
        // 原因是契约切分规则 1 要求「拐角必然断开」，而现实路径几乎每 1~2 格就拐弯，
        // 契约长度常只有 0.55~1.1 m，永远小于 1.2 m 的阈值。
        // 正确语义与设计文档的「契约链」一致：还有未完成契约覆盖当前位置，通行权就连续。
        foreach (var active in _registry.OfRobot(robot.Id))
        {
            if (active.Contract.EndMeters > along + 1e-6d)
            {
                return;
            }
        }

        // 申请下一份契约。多份连签（MaxChainedSegments 式）留给阶段 C——
        // 阶段 B 的目标是测出真实拒绝率，不是最大化吞吐。
        var next = TryBuildFirst(robot);
        if (next is null || next.EndMeters <= along + 1e-6d)
        {
            return;
        }

        var goals = BuildCommittedGoals(robots, robot.Id);
        _authority.TryIssue(robot, next, _nowSeconds, goals);
    }

    /// <summary>
    /// 取下一份候选契约；无可用路径时返回 null。
    /// <para>
    /// 预测在「正在原地旋转」「已到终点」等状态下会返回空，这是正常情况而非缺陷。
    /// </para>
    /// </summary>
    private MotionContract? TryBuildFirst(IRobot robot)
    {
        try
        {
            return _builder.BuildFirst(robot);
        }
        catch (Exception ex) when (ex is not OutOfMemoryException)
        {
            return null;
        }
    }

    /// <summary>
    /// 收集其他车的已承诺终点，供「不阻断已承诺通路」判据使用。
    /// <para>
    /// 阶段 B 用「当前所在格 → 前方格」的简单外推：影子不能读 <c>Robot</c> 的私有
    /// 目标格，只能用 <see cref="IRobot.CurrentCell"/> 与朝向做保守估计。
    /// 这会让该判据偏保守（更容易判为阻断），是<b>安全方向</b>的偏差。
    /// </para>
    /// </summary>
    private Dictionary<int, GridPoint>? BuildCommittedGoals(IReadOnlyList<IRobot> robots, int excludeRobotId)
    {
        Dictionary<int, GridPoint>? goals = null;
        foreach (var other in robots)
        {
            if (other.Id == excludeRobotId)
            {
                continue;
            }

            var snapshot = other.Snapshot;
            var route = snapshot.RouteWorld;
            if (route is null || route.Length == 0)
            {
                continue;
            }

            // 取路径最后一点投影到格——它就是这台车已承诺的终点。
            var last = route[^1];
            var goal = new GridPoint(
                (int)Math.Floor(last.X / _grid.CellMeters),
                (int)Math.Floor(last.Y / _grid.CellMeters));

            goals ??= new Dictionary<int, GridPoint>();
            goals[other.Id] = goal;
        }

        return goals;
    }

    /// <summary>清空全部影子状态（仿真重置）。</summary>
    public void Reset()
    {
        Steps = 0;
        _nowSeconds = 0d;
        _grantedThroughMeters.Clear();
        _registry.Clear();
        _occupancy.Clear();
        PredictionError.Reset();
    }
}

/// <summary>
/// <b>契约预测误差统计</b>：契约说「X 秒到达」，车实际「Y 秒到达」，差多少。
/// <para>
/// 这是 <see cref="ContractTimingOptions.LateMarginSeconds"/> 取值的唯一实测依据。
/// 若 <see cref="MaxAbsSeconds"/> 持续超过裕量，契约就承诺了做不到的时间，
/// 冲突判定会放行本该拒绝的申请——那是碰撞的来源。
/// </para>
/// </summary>
public sealed class PredictionErrorStats
{
    private double _sumAbs;
    private int _count;

    /// <summary>样本数。</summary>
    public int Count => _count;

    /// <summary>最大绝对误差（秒）。</summary>
    public double MaxAbsSeconds { get; private set; }

    /// <summary>平均绝对误差（秒）。</summary>
    public double AverageAbsSeconds => _count == 0 ? 0d : _sumAbs / _count;

    /// <summary>记录一个误差样本（秒；正=比承诺晚，负=比承诺早）。</summary>
    public void Record(double errorSeconds)
    {
        var abs = Math.Abs(errorSeconds);
        _sumAbs += abs;
        _count++;
        if (abs > MaxAbsSeconds)
        {
            MaxAbsSeconds = abs;
        }
    }

    /// <summary>清零。</summary>
    public void Reset()
    {
        _sumAbs = 0d;
        _count = 0;
        MaxAbsSeconds = 0d;
    }
}
