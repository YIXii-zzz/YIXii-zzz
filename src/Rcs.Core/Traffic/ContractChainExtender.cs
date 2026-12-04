using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

/// <summary>
/// <b>契约链续签器（阶段 C 核心）</b>：让通行权在契约边界处<b>连续不断</b>。
/// <para>
/// <b>要解决的问题（阶段 B 实测）：</b>拒绝段只有 63 个，但平均段长 157 步、最长 937 步
/// ——一次「契约链断开」会让车在后续每一步都重试、都失败，等停占比高达 40%。
/// 断开的本质是：当前契约用完的那一刻，下一份还没拿到，车只能停在边界上。
/// </para>
/// <para>
/// <b>续签的做法：</b>不等当前契约用完，而是持续把通行权铺到「当前弧长 + 前瞻距离」。
/// 只要链尾还没达到前瞻，就基于<b>链尾之后的弧长区间</b>构建下一份契约并在条件满足时签发。
/// 这样下一份契约在车到达边界<b>之前</b>就已到手，边界处无需停留（设计原则二）。
/// </para>
/// <para>
/// <b>安全性不变：</b>续签只是「更早地把下一份拿去审批」，审批仍走
/// <see cref="TrafficAuthority.TryIssue"/> 的同一套四道判据。
/// 提前申请反而更保守（更早占用资源），不会放松任何安全条件。
/// </para>
/// <para>
/// <b>回退方式：</b>把 <see cref="SimulationEngine.Traffic"/> 之外的接线去掉，
/// 或令 <see cref="ContractTimingOptions.GrantHorizonMeters"/> 退化为单契约语义，
/// 行为回到阶段 B。
/// </para>
/// </summary>
public sealed class ContractChainExtender
{
    private readonly GridDefinition _grid;
    private readonly ContractTimingOptions _options;
    private readonly MotionContractBuilder _builder;
    private readonly ContractRegistry _registry;
    private readonly PhysicalOccupancy _occupancy;
    private readonly TrafficAuthority _authority;

    /// <summary>每台车的续签统计（诊断用）。</summary>
    private readonly Dictionary<int, RobotChainStats> _stats = new();

    public ContractChainExtender(
        GridDefinition grid,
        GridObstacleMap? map,
        ContractTimingOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(grid);

        _grid = grid;
        _options = options ?? ContractTimingOptions.Default;
        _builder = new MotionContractBuilder(grid, _options);
        _registry = new ContractRegistry(grid, _options);
        _occupancy = new PhysicalOccupancy(grid);
        _authority = new TrafficAuthority(grid, map, _registry, _occupancy, _options);
    }

    /// <summary>契约注册表（诊断与断言出口）。</summary>
    public ContractRegistry Registry => _registry;

    /// <summary>物理占用表（诊断出口）。</summary>
    public PhysicalOccupancy Occupancy => _occupancy;

    /// <summary>已运行步数。</summary>
    public int Steps { get; private set; }

    /// <summary>当前仿真时刻（秒），由步数 × 步长得出。</summary>
    public double NowSeconds => Steps * _stepSeconds;

    private double _stepSeconds = Robot.SimulationStepSeconds;

    /// <summary>
    /// <b>是否启用「契约 → 段门控」的执行接管。</b>
    /// <para>
    /// 默认 <c>true</c>：续签器一旦驱动某台车，该车的自动巡航就必须受契约授权约束。
    /// 设为 <c>false</c> 可退回「只续签、不接管执行」的纯观测模式（阶段 B 行为），
    /// 用于对照实验与快速回退。
    /// </para>
    /// <para>
    /// <b>接管的前提条件：</b>契约链必须真的覆盖了当前弧长。若某时刻没有任何契约
    /// 覆盖当前位置，<see cref="ApplyGrants"/> 会把授权降到 -1，车会停在段起点等待。
    /// 这正是「未授权不得运动」的体现，而不是缺陷。
    /// </para>
    /// </summary>
    public bool GrantEnabled
    {
        get => _grantEnabled;
        set => _grantEnabled = value;
    }

    private bool _grantEnabled = true;

    /// <summary>
    /// 续签过程的诊断回调（仅供探针使用）：每次续签决策前报告
    /// (机器人, 当前弧长, 链尾, 对齐目标, 区间起点, 区间长度)。
    /// </summary>
    public Action<int, double, double, double, double, double>? Diagnostics { get; set; }

    /// <summary>
    /// <b>本步的链健康度统计</b>：直接反映「车因断链而被迫等待」的时长。
    /// <para>
    /// 这是替代「拒绝率」的正确效率指标——拒绝率衡量重试次数，
    /// 断链等待才衡量真实吞吐损失（阶段 B 对照实验结论）。
    /// </para>
    /// </summary>
    public ChainStats Stats { get; } = new();

    /// <summary>
    /// 推进一个续签步：更新物理占用 → 结算已完成 → 续签 → 统计链状态。
    /// <para>
    /// <b>调用时机：</b>必须在机器人 <c>Advance</c> <b>之后</b>，这样物理占用与弧长
    /// 反映本步结束时的真实状态，续签决策基于最新事实。
    /// </para>
    /// </summary>
    public void Step(IReadOnlyList<IRobot> robots, double stepSeconds)
    {
        ArgumentNullException.ThrowIfNull(robots);

        _stepSeconds = stepSeconds;
        Steps++;

        foreach (var robot in robots)
        {
            _occupancy.Update(robot);
            _registry.SettleCompleted(robot);
        }

        _registry.MarkOverdue(NowSeconds);

        // 【统计必须在续签之前】否则测的是「续签之后的最终状态」，而续签几乎总会
        // 立刻补齐契约 → 断链率恒为 0，指标失去意义（实测曾误以为基线也不断链）。
        // 真正决定「车这一步能不能走」的是「进入本步时链是否覆盖当前位置」，
        // 也就是续签之前的瞬时状态。这才是真实等待压力。
        foreach (var robot in robots)
        {
            RecordChainHealth(robot);
        }

        foreach (var robot in robots)
        {
            Extend(robot, robots);
        }

        // 【契约 → 运动执行的唯一接缝】
        // 续签完成后立刻把「已授权的连续弧长上界」翻译成段授权上界。
        // 放在续签之后：本步刚拿到的契约立即生效，不在边界多等一步。
        foreach (var robot in robots)
        {
            ApplyGrants(robot);
            ApplyPhysicalSafetyGuards(robot, robots);
        }
    }

    /// <summary>
    /// 为机器人注入执行层独立物理几何防撞判据。
    /// <para>
    /// 无论是否持有契约、无论契约时间窗如何计算，任何一步位移或旋转落点
    /// 若压上他车真实车体或旋转扫掠区，执行层立即阻断位移/冻结旋转。
    /// </para>
    /// </summary>
    private static void ApplyPhysicalSafetyGuards(IRobot robot, IReadOnlyList<IRobot> allRobots)
    {
        var mySpec = robot.PhysicalSpec;

        // 1. 旋转扫掠安全检查
        var rotationAllowed = true;
        var myCenter = new System.Drawing.PointF((float)robot.Snapshot.XMeters, (float)robot.Snapshot.YMeters);

        foreach (var other in allRobots)
        {
            if (other.Id == robot.Id)
            {
                continue;
            }

            var otherCenter = new System.Drawing.PointF(
                (float)other.Snapshot.XMeters, (float)other.Snapshot.YMeters);

            if (!FootprintGeometry.IsSweepClear(
                myCenter, mySpec,
                otherCenter, other.PhysicalSpec, other.Snapshot.HeadingRadians,
                other.IsRotatingNow))
            {
                rotationAllowed = false;
                break;
            }
        }

        robot.SetTrafficRotationAllowed(rotationAllowed);

        // 2. 位移落点几何净空检查
        robot.SetTrafficBodyClearanceWithHeading((x, y, heading) =>
        {
            var center = new System.Drawing.PointF((float)x, (float)y);
            foreach (var other in allRobots)
            {
                if (other.Id == robot.Id)
                {
                    continue;
                }

                // 优先读其他机器人最新的瞬时物理位姿（若暴露），无锁且包含帧内最新 Advance 推进
                var otherCenter = other is Robot rOther
                    ? new System.Drawing.PointF((float)rOther.Snapshot.XMeters, (float)rOther.Snapshot.YMeters)
                    : new System.Drawing.PointF((float)other.Snapshot.XMeters, (float)other.Snapshot.YMeters);

                var otherHeading = other.Snapshot.HeadingRadians;

                if (other.IsRotatingNow)
                {
                    if (!FootprintGeometry.IsPoseOutsideSweep(
                        center, mySpec, heading, otherCenter, other.PhysicalSpec))
                    {
                        return false;
                    }
                }
                else if (!FootprintGeometry.IsClear(
                    center, mySpec, heading,
                    otherCenter, other.PhysicalSpec, otherHeading))
                {
                    return false;
                }
            }

            return true;
        });
    }

    /// <summary>
    /// 把契约授权上界落到机器人的段门控上。
    /// <para>
    /// <b>为什么必须每步重算而不是只增不减：</b>契约可能被结算、撤销或过期，
    /// 授权必须能<b>收缩</b>。只增不减的授权在契约终结后仍会放行，等于绕过安全边界。
    /// </para>
    /// <para>
    /// <b>为什么用段而不是弧长直接干预运动：</b>运动段的语义是「要么整段走完、
    /// 要么一步不走」，中途停车会挡死走廊且不是合法停车点。契约边界落在段中间时
    /// 该段按未授权处理（保守方向），车会停在段起点这个干净停车点上。
    /// </para>
    /// </summary>
    private void ApplyGrants(IRobot robot)
    {
        var along = robot.DistanceAlongMeters;                                  // 读取小车从出发点开始累计走过的绝对里程米数
        var segments = robot.Segments;                                          // 读取小车任务被切出来的所有运动段列表

        if (!_grantEnabled || segments.Count == 0)                             // 如果未启用段门控机制，或者小车没有段任务
        {
            return;                                                             // 直接返回不做干预
        }

        var through = _registry.GrantedThroughSegment(robot.Id, along, segments); // 查账本：算出小车目前连续拿到安全授权的最大段号
        robot.GrantSegmentThrough(through);                                      // 正式通知小车：“直到第 through 段为止，已全权保障，准许通行！”
    }

    /// <summary>
    /// 为一台车把契约链铺到前瞻距离。
    /// <para>
    /// <b>幂等：</b>链已足够长时不产生任何申请，因此每步调用不会刷高拒绝计数。
    /// </para>
    /// </summary>
    private void Extend(IRobot robot, IReadOnlyList<IRobot> robots)
        => ExtendCore(
            robot,
            robot.Id,
            robot.DistanceAlongMeters,
            (start, length) => _builder.BuildSpan(robot, start, length),
            BuildCommittedGoals(robots, robot.Id),
            robot.Segments);

    /// <summary>
    /// 把前瞻距离向上对齐到<b>完整运动段的末端</b>。
    /// <para>
    /// <b>为什么必须对齐（实测）：</b>段门控的单位是运动段，且判定要求「段终点 ≤ 授权上界」
    /// ——这是安全性要求，不能放宽（放宽后实测车越过契约上界 1.79 m）。
    /// 而契约的自然切分（拐角 / 时长上限）几乎不会正好落在段末，于是链尾插在段中间，
    /// 该段无法授权，车停在段起点。实测停车步占比 70%~82%。
    /// </para>
    /// <para>
    /// <b>为什么要「再往前推一段」：</b>只对齐到「前瞻所在段的终点」还不够。
    /// 例如前瞻 2.2 m 恰好等于 seg0 的长度，对齐值是 2.20 m，此时 seg1 起点 2.20 m
    /// 刚好被授权、但 seg1 终点 4.40 m 越界 → seg1 仍不可通行，车停在 2.20 m。
    /// 因此必须再推一段，让「前瞻之后的那个完整段」也被覆盖，链尾才能真正越过多余的边界。
    /// </para>
    /// </summary>
    private double AlignToSegmentEnd(
        double along, double targetMeters, IReadOnlyList<MotionSegment>? segments)
    {
        if (segments is null || segments.Count == 0)
        {
            return targetMeters;
        }

        // 找第一个「终点已越过前瞻目标」的段，记下它的下标。
        var firstCovering = -1;
        for (var i = 0; i < segments.Count; i++)
        {
            if (segments[i].EndMeters <= along + 1e-6d)
            {
                continue;
            }

            if (segments[i].EndMeters >= targetMeters - 1e-6d)
            {
                firstCovering = i;
                break;
            }
        }

        if (firstCovering < 0)
        {
            // 前瞻超出整条路径 → 对齐到路径终点。
            var last = segments[^1].EndMeters;
            return last > along ? last : targetMeters;
        }

        // 再往前推一段（若存在），保证链尾落在段边界而不是「刚好贴住段的起点」。
        var alignedIndex = Math.Min(firstCovering + 1, segments.Count - 1);
        var aligned = segments[alignedIndex].EndMeters;

        return aligned > targetMeters ? aligned : targetMeters;
    }

    /// <summary>
    /// <b>续签核心（与机器人类型解耦）：</b>按给定的候选契约来源把链铺到前瞻距离。
    /// <para>
    /// <b>为什么要解耦：</b>离线重放用录制的轨迹帧参与判定，它没有真实运动能力、
    /// 无法重新预测轨迹（<c>PredictTimedPoses</c> 返回空）。把「契约从哪来」抽成回调，
    /// 重放侧就能喂入录制时算好的契约，从而复用<b>同一套</b>续签逻辑做对照——
    /// 若重放侧自己实现一份等价逻辑，验证就失去意义。
    /// </para>
    /// </summary>
    /// <param name="poseSource">判定所需的只读位姿源（参与物理占用与安全判据）。</param>
    /// <param name="robotId">机器人编号。</param>
    /// <param name="along">当前累计弧长（米）。</param>
    /// <param name="spanProvider">按 (起点弧长, 覆盖长度) 提供候选契约序列。</param>
    /// <param name="committedGoals">他车已承诺终点，可为 null。</param>
    internal void ExtendCore(
        IRobotPoseSource poseSource,
        int robotId,
        double along,
        Func<double, double, IReadOnlyList<MotionContract>> spanProvider,
        IReadOnlyDictionary<int, GridPoint>? committedGoals,
        IReadOnlyList<MotionSegment>? segments = null)
    {
        var stats = GetStats(robotId);

        var chainEnd = ChainEndOf(robotId);
        var held = _registry.OfRobot(robotId).Count;

        // 目标弧长：弧长 + 前瞻，再<b>向上对齐到完整段末</b>（见 AlignToSegmentEnd）。
        var target = AlignToSegmentEnd(
            along, along + _options.GrantHorizonMeters, segments);

        if (chainEnd >= target - 1e-6d)
        {
            return;
        }

        if (held >= _options.MaxChainedContracts)
        {
            return;
        }

        var spanStart = Math.Max(chainEnd, along);
        var spanLength = Math.Max(target - spanStart, _options.MaxContractSeconds * 0.5d);

        if (Diagnostics is { } diag)
        {
            diag(robotId, along, chainEnd, target, spanStart, spanLength);
        }

        IReadOnlyList<MotionContract> span;
        try
        {
            span = spanProvider(spanStart, spanLength);
        }
        catch (Exception ex) when (ex is not OutOfMemoryException)
        {
            return;
        }

        if (span.Count == 0)
        {
            return;
        }

        foreach (var contract in span)
        {
            if (contract.EndMeters <= chainEnd + 1e-6d)
            {
                continue;
            }

            if (_registry.OfRobot(robotId).Count >= _options.MaxChainedContracts)
            {
                return;
            }

            var decision = _authority.TryIssue(
                poseSource, robotId, contract, NowSeconds, committedGoals);

            if (decision.Granted)
            {
                stats.Granted++;
                chainEnd = Math.Max(chainEnd, contract.EndMeters);
                continue;
            }

            stats.Rejected++;
            stats.LastRejectReason = decision.Reason;
            _rejectReasons[decision.Reason] = _rejectReasons.GetValueOrDefault(decision.Reason) + 1;
            return;
        }
    }

    /// <summary>该车已授权到的最远弧长；无契约时返回 <see cref="double.NegativeInfinity"/>。</summary>
    private double ChainEndOf(int robotId)
    {
        var end = double.NegativeInfinity;
        foreach (var active in _registry.OfRobot(robotId))
        {
            if (active.Contract.EndMeters > end)
            {
                end = active.Contract.EndMeters;
            }
        }

        return end;
    }

    /// <summary>
    /// 记录本步的链健康度：链是否覆盖当前位置、覆盖多长、是否已断开。
    /// <para>
    /// <b>「断链」的定义：</b>车的当前位置之后没有任何有效契约。
    /// 此时若要让车继续走，就必须先拿到新契约——这正是阶段 B 里等待的来源。
    /// </para>
    /// </summary>
    private void RecordChainHealth(IRobot robot)
        => RecordChainHealth(robot.Id, robot.DistanceAlongMeters);

    /// <summary>按编号与弧长记录链健康度（重放与在线共用）。</summary>
    private void RecordChainHealth(int robotId, double along)
    {
        var chainEnd = ChainEndOf(robotId);
        var stats = GetStats(robotId);

        var covered = !double.IsNegativeInfinity(chainEnd) && chainEnd > along + 1e-6d;
        var cover = covered ? chainEnd - along : 0d;

        stats.Observe(covered, cover);
        Stats.Record(covered, cover);
    }

    private RobotChainStats GetStats(int robotId)
    {
        if (!_stats.TryGetValue(robotId, out var stats))
        {
            stats = new RobotChainStats();
            _stats[robotId] = stats;
        }

        return stats;
    }

    /// <summary>逐车统计快照（诊断）。</summary>
    public IReadOnlyDictionary<int, RobotChainStats> PerRobot => _stats;

    /// <summary>最近一步结算掉的契约数量（诊断）。</summary>
    public int LastSettledCount { get; private set; }

    /// <summary>全期拒绝原因分布（诊断：定位续签为何被拒）。</summary>
    public IReadOnlyDictionary<RejectReason, int> RejectReasons => _rejectReasons;

    private readonly Dictionary<RejectReason, int> _rejectReasons = new();

    /// <summary>
    /// <b>用录制数据驱动一个续签步</b>（离线重放专用）。
    /// <para>
    /// <b>为什么需要这个入口：</b>重放帧没有预测能力（<c>PredictTimedPoses</c> 返回空），
    /// 无法重新构建契约。本方法让调用方直接把「录制时该车在该步算出的契约序列」喂进来，
    /// 从而复用<b>同一套</b>续签与判定逻辑。若重放侧自建一份等价逻辑，
    /// 就等于用另一份代码验证当前代码，验证失去意义。
    /// </para>
    /// </summary>
    /// <param name="frames">本步各车位姿帧（按编号升序）。</param>
    /// <param name="step">步序号（用于从录制的逐步契约里取值）。</param>
    /// <param name="recorded">每台车逐步的契约序列：recorded[下标][步]。</param>
    /// <param name="stepSeconds">步长。</param>
    public void StepWithRecorded(
        IReadOnlyList<IRobotPoseSource> frames,
        int step,
        IReadOnlyList<IReadOnlyList<IReadOnlyList<MotionContract>>> recorded,
        double stepSeconds)
    {
        ArgumentNullException.ThrowIfNull(frames);
        ArgumentNullException.ThrowIfNull(recorded);

        _stepSeconds = stepSeconds;
        Steps++;
        LastSettledCount = 0;

        for (var i = 0; i < frames.Count; i++)
        {
            _occupancy.Update(frames[i]);
            LastSettledCount += _registry.SettleCompleted(frames[i]);
        }

        _registry.MarkOverdue(NowSeconds);

        // 统计必须在续签之前（同 Step 的理由）。
        for (var i = 0; i < frames.Count; i++)
        {
            RecordChainHealth(frames[i].Id, frames[i].DistanceAlongMeters);
        }

        for (var i = 0; i < frames.Count; i++)
        {
            var frame = frames[i];
            var index = i;
            var perStep = recorded[index];

            // 用录制的契约按弧长区间筛选，替代在线构建。
            ExtendCore(
                frame,
                frame.Id,
                frame.DistanceAlongMeters,
                (start, length) => SelectSpan(perStep, step, start, length),
                null);
        }
    }

    /// <summary>从录制契约里筛出与 [start, start+length) 相交的部分，并重新编号。</summary>
    private static IReadOnlyList<MotionContract> SelectSpan(
        IReadOnlyList<IReadOnlyList<MotionContract>> perStep,
        int step,
        double start,
        double length)
    {
        if (step < 0 || step >= perStep.Count)
        {
            return Array.Empty<MotionContract>();
        }

        var spanEnd = start + length;
        var picked = new List<MotionContract>();

        foreach (var contract in perStep[step])
        {
            if (contract.EndMeters <= start + 1e-6d)
            {
                continue;
            }

            if (contract.StartMeters >= spanEnd - 1e-6d)
            {
                continue;
            }

            picked.Add(contract with { Index = picked.Count });
        }

        return picked;
    }

    /// <summary>
    /// 收集其他车的已承诺终点，供「不阻断已承诺通路」判据使用。
    /// <para>
    /// 从剩余路线的最后一点反投影到格。这是这台车已对外承诺的终点。
    /// </para>
    /// </summary>
    private Dictionary<int, GridPoint>? BuildCommittedGoals(
        IReadOnlyList<IRobot> robots, int excludeRobotId)
    {
        Dictionary<int, GridPoint>? goals = null;
        foreach (var other in robots)
        {
            if (other.Id == excludeRobotId)
            {
                continue;
            }

            var route = other.Snapshot.RouteWorld;
            if (route is null || route.Length == 0)
            {
                continue;
            }

            var last = route[^1];
            var goal = new GridPoint(
                (int)Math.Floor(last.X / _grid.CellMeters),
                (int)Math.Floor(last.Y / _grid.CellMeters));

            goals ??= new Dictionary<int, GridPoint>();
            goals[other.Id] = goal;
        }

        return goals;
    }

    /// <summary>清空全部状态（仿真重置）。</summary>
    public void Reset()
    {
        Steps = 0;
        LastSettledCount = 0;
        _stats.Clear();
        _rejectReasons.Clear();
        Stats.Reset();
        _registry.Clear();
        _occupancy.Clear();
    }
}

/// <summary>单台车的契约链统计。</summary>
public sealed class RobotChainStats
{
    /// <summary>签发成功次数。</summary>
    public int Granted { get; set; }

    /// <summary>申请被拒次数。</summary>
    public int Rejected { get; set; }

    /// <summary>最近一次拒绝原因（诊断用）。</summary>
    public RejectReason LastRejectReason { get; set; }

    /// <summary>观测步数。</summary>
    public int StepsObserved { get; set; }

    /// <summary>链覆盖当前弧长的步数。</summary>
    public int CoveredSteps { get; set; }

    /// <summary>链已断（当前位置之后无契约）的步数。</summary>
    public int BrokenSteps { get; set; }

    /// <summary>覆盖长度累计（米），与 <see cref="CoveredSteps"/> 一起求平均。</summary>
    public double SumCoverMeters { get; set; }

    /// <summary>最大覆盖长度（米）。</summary>
    public double MaxCoverMeters { get; set; }

    /// <summary>断链步数占观测步数的比例。<b>这是真实等待压力。</b></summary>
    public double BrokenRatio
        => StepsObserved == 0 ? 0d : (double)BrokenSteps / StepsObserved;

    /// <summary>平均链覆盖长度（米）。</summary>
    public double AverageCoverMeters
        => CoveredSteps == 0 ? 0d : SumCoverMeters / CoveredSteps;

    /// <summary>累计一个观测样本。</summary>
    public void Observe(bool covered, double coverMeters)
    {
        StepsObserved++;
        if (!covered)
        {
            BrokenSteps++;
            return;
        }

        CoveredSteps++;
        SumCoverMeters += coverMeters;
        if (coverMeters > MaxCoverMeters)
        {
            MaxCoverMeters = coverMeters;
        }
    }
}

/// <summary>
/// <b>契约链整体统计</b>：跨车累加，用于验收「断链等待是否下降」。
/// <para>
/// 设计文档阶段 C 的验收要求「续签失败能安全停在 WaitPoint」「资源释放准确」。
/// 本类给出可量化的对照指标，取代阶段 B 的拒绝率。
/// </para>
/// </summary>
public sealed class ChainStats
{
    private int _observed;
    private int _broken;
    private int _covered;
    private double _sumCover;

    /// <summary>观测步数（车 × 步）。</summary>
    public int StepsObserved => _observed;

    /// <summary>链覆盖的步数。</summary>
    public int CoveredSteps => _covered;

    /// <summary>断链步数。</summary>
    public int BrokenSteps => _broken;

    /// <summary>
    /// <b>断链率</b>：车「当前位置之后没有契约」的步占比。
    /// <para>
    /// 这是阶段 C 的主验收指标：它直接对应「车要停多久才等到通行权」。
    /// </para>
    /// </summary>
    public double BrokenRatio => _observed == 0 ? 0d : (double)_broken / _observed;

    /// <summary>平均链覆盖长度（米）。</summary>
    public double AverageCoverMeters => _covered == 0 ? 0d : _sumCover / _covered;

    /// <summary>累计一个观测样本。</summary>
    public void Record(bool covered, double coverMeters)
    {
        _observed++;
        if (covered)
        {
            _covered++;
            _sumCover += coverMeters;
        }
        else
        {
            _broken++;
        }
    }

    /// <summary>清零。</summary>
    public void Reset()
    {
        _observed = 0;
        _broken = 0;
        _covered = 0;
        _sumCover = 0d;
    }
}
