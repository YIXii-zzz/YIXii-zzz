using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

/// <summary>
/// 一台车在某一时刻的通行优先级输入快照。由协调器组装，计算器本身不读机器人状态。
/// <para>
/// 把「输入」与「计算」分开，是为了让优先级规则可被单测直接喂数据验证，
/// 不必搭一整套仿真去逼近某个分值。旧实现用 <c>a.Id &gt; b.Id</c> 一句判死，
/// 谁也无法证明它公平、也无法证明改动让它变好——这正是要替换掉的东西。
/// </para>
/// </summary>
/// <param name="RobotId">机器人编号（只用于平局破例，不参与分值得出）。</param>
/// <param name="WaitSteps">本轮连续等待步数（短周期，反映「眼下被卡住多久」）。</param>
/// <param name="TenureSteps">等待资历（跨「堵—松动—再堵」保留，反映长期饥饿）。</param>
/// <param name="CurrentSpeed">当前速度（m/s）。已停稳的车起步代价高，行进中的车不该被打断。</param>
/// <param name="CompletedTasks">已完成任务数（公平性补偿：干得多的可稍后）。</param>
/// <param name="IsInConflictRegion">是否已把车体探进冲突区（已经在里面，倒车成本更高）。</param>
/// <param name="CongestionAhead">前方路径的平均拥堵权重（0 起，越高说明越该换条路而非抢路权）。</param>
/// <param name="RemainingRouteMeters">剩余路径长度（米）。短程优先，避免长途车反复打断短途车。</param>
public readonly record struct PriorityInput(
    int RobotId,
    int WaitSteps,
    int TenureSteps,
    double CurrentSpeed,
    int CompletedTasks,
    bool IsInConflictRegion,
    double CongestionAhead,
    double RemainingRouteMeters);

/// <summary>
/// 动态通行优先级计算器。
/// <para>
/// <b>要解决的三个具体毛病</b>（都来自固定编号裁决）：
/// </para>
/// <list type="number">
///   <item><b>饥饿</b>：编号大的车永远让，一旦两车持续相遇，它一辈子过不去。
///         实测基线里 R04/R06 最长等待 776/728 步，而编号小的 R02 只有 39 步。</item>
///   <item><b>正走着的车被叫停</b>：编号裁决不看运动状态，已经加速到巡航、马上要穿过
///         冲突区的车可能被判让行，白烧一次「刹车—停车—重新加速」。</item>
///   <item><b>已在冲突区里的车被要求倒车</b>：让行后退对已经探进路口的车是负收益——
///         倒出来比等对方几秒更贵，而且后退本身会扫过更大的面积。</item>
/// </list>
/// <para>
/// <b>设计取向：连续分值 + 分项可解释。</b>不用查表也不用规则树，因为那些东西
/// 一旦冲突就要靠「哪条规则先写」来决定，行为不可预测。这里每一项都是可加的正常数量纲，
/// 且量级经过标定（见各权重注释），能直接读出「为什么它优先」。
/// </para>
/// <para>
/// <b>不含随机、不含墙上时间。</b>优先级只依赖确定性输入，同一步的车队状态永远算出同一组
/// 分值——否则可复现性（3 次运行结果完全一致）会当场破功。
/// </para>
/// </summary>
public static class PriorityCalculator
{
    // ── 权重标定 ────────────────────────────────────────────────────────
    //
    // 全部折算到「步」这个共同尺度上：分值高 ≈ 「再让它等这么多步的代价」。
    // 这样各项可以直接相加，也能在日志里读懂。

    /// <summary>资历每步的分值：资历是长期饥饿的直接度量，给最高权重。</summary>
    private const double TenureWeight = 1.0d;

    /// <summary>本轮等待每步的分值。低于资历：连等 100 步不如反复被堵累积的资历重要。</summary>
    private const double WaitWeight = 0.35d;

    /// <summary>
    /// 已在冲突区内的加分，单位「步」。取 120：约等于一次让行冷却，
    /// 足以压过「对方多等了一小会儿」，但不该压过深度饥饿（&gt;450）。
    /// </summary>
    private const double InRegionBonus = 120d;

    /// <summary>
    /// 行进中加分，单位「步」。取 60：相当于让对方多等 60 步，
    /// 换回一次「刹车—停—再加速」的损耗（90° 转弯全流程约 1.5 s ≈ 150 步的一半）。
    /// </summary>
    private const double MovingBonus = 60d;

    /// <summary>每完成一个任务的扣分（公平性）：干得多的先让一让，防止强者愈强。</summary>
    private const double CompletedTaskPenalty = 12d;

    /// <summary>拥堵前方每单位权重的扣分：前方已经很堵，抢路权不如换路，故降低优先级。</summary>
    private const double CongestionPenalty = 10d;

    /// <summary>短程优先的折算：剩余路程每米扣分很小，只作为同等情况下的破局项。</summary>
    private const double RemainingRoutePenalty = 0.5d;

    /// <summary>
    /// 计算优先级分值。<b>分值越高越优先通行。</b>
    /// </summary>
    public static double Score(in PriorityInput input)
    {
        var score = 0d;

        // ① 长期饥饿：最重要。资历是最不该被忽略的量——它专门记录「被堵了很久但中间
        //    偶尔松动过」的车，这类车用短周期 WaitSteps 根本看不出来。
        score += input.TenureSteps * TenureWeight;

        // ② 本轮连续等待：反映眼下是否真的被卡住。
        score += input.WaitSteps * WaitWeight;

        // ③ 已在冲突区：让它先走完，比让它倒出来便宜得多。
        if (input.IsInConflictRegion)
        {
            score += InRegionBonus;
        }

        // ④ 行进中：不要为了编号去打断一台正在巡航的车。
        //    用速度而非 IsMoving 判据：被限速压到 0 却「还在移动状态」的车不该得到这个加分，
        //    它已经停了，让它继续停没有额外代价。
        if (input.CurrentSpeed > 0.1d)
        {
            score += MovingBonus;
        }

        // ⑤ 公平性：已完成的多的车稍后再走，把机会让给落后的车。
        score -= input.CompletedTasks * CompletedTaskPenalty;

        // ⑥ 前方拥堵：堵得厉害说明抢到路权也走不快，不如降级去换路。
        score -= input.CongestionAhead * CongestionPenalty;

        // ⑦ 短程优先：只做破局，不做主导。
        score -= input.RemainingRouteMeters * RemainingRoutePenalty;

        return score;
    }

    /// <summary>
    /// 在两台车之间裁决谁让行。返回需要让行的那一台。
    /// <para>
    /// <b>平局破例用编号而不是随机：</b>可复现性要求同一步的裁决确定，
    /// 而「编号大者让」与旧的固定规则在平局时行为一致，改动面最小。
    /// 注意这只在<b>分值完全相等</b>时生效，不再是主要判据。
    /// </para>
    /// </summary>
    public static TrafficAgent DecideYielder(
        TrafficAgent a, in PriorityInput inputA, TrafficAgent b, in PriorityInput inputB)
    {
        var scoreA = Score(inputA);
        var scoreB = Score(inputB);

        if (scoreA > scoreB)
        {
            return b;
        }

        if (scoreB > scoreA)
        {
            return a;
        }

        return a.Robot.Id > b.Robot.Id ? a : b;
    }

    /// <summary>
    /// 为某台车组装优先级输入。拥堵前方取「剩余路径上前瞻若干格的平均权重」。
    /// </summary>
    public static PriorityInput BuildInput(
        TrafficAgent agent,
        int conflictRegionCellCount,
        Func<GridPoint, double> congestionOf,
        double cellMeters)
    {
        var robot = agent.Robot;
        return new PriorityInput(
            robot.Id,
            agent.WaitSteps,
            agent.WaitTenureSteps,
            robot.CurrentSpeed,
            robot.CompletedTaskCount,
            conflictRegionCellCount > 0,
            AverageCongestionAhead(robot, congestionOf, cellMeters),
            robot.RemainingRouteMeters);
    }

    /// <summary>
    /// 前瞻路径上的平均拥堵权重：按采样点取格，累加后取平均。
    /// 无路径时返回 0——没路的车（手动/退让中）不参与拥堵判断。
    /// </summary>
    private static double AverageCongestionAhead(
        IRobot robot, Func<GridPoint, double> congestionOf, double cellMeters)
    {
        if (cellMeters <= 0d)
        {
            return 0d;
        }

        var poses = robot.SampleFuturePoses(cellMeters, cellMeters * LookaheadCells);
        if (poses.Count == 0)
        {
            return 0d;
        }

        var sum = 0d;
        var seen = new HashSet<GridPoint>();
        foreach (var pose in poses)
        {
            var cell = GridCellGeometry.CellAt(pose.X, pose.Y, cellMeters);
            if (!seen.Add(cell))
            {
                continue;
            }

            sum += congestionOf(cell);
        }

        return seen.Count == 0 ? 0d : sum / seen.Count;
    }

    /// <summary>拥堵判断只看眼前这几格：远处拥堵不影响「谁先过这个路口」。</summary>
    private const int LookaheadCells = 3;
}
