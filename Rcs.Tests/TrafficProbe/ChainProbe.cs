using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>阶段 C 续签对照探针</b>：量化契约链续签对断链等待的改善，并与旧调度机制对照。
/// <para>
/// <b>为什么用「断链率」而不是「拒绝率」：</b>阶段 B 对照实验已证明拒绝率衡量的是
/// 「重试次数」——63 次断链产生 1 万次拒绝记录——它与吞吐无单调关系。
/// 断链率衡量「车此刻有没有通行权」，直接对应真实等待，是阶段 C 的主验收指标。
/// </para>
/// <para>
/// <b>三组对照：</b>
/// </para>
/// <list type="number">
///   <item><b>单契约基线</b>：一次只持一份，用完再申请（等价阶段 B 最简实现）；</item>
///   <item><b>契约链续签</b>：提前申请，链尾铺到前瞻距离（阶段 C 新机制）；</item>
///   <item><b>旧 Traffic 机制</b>：原有 <see cref="TrafficCoordinator"/> 逐帧干预。</item>
/// </list>
/// <para>
/// <b>公平性保证：</b>前两组用<b>同一份录制轨迹</b>，只有续签策略不同；
/// 且都复用生产侧的 <see cref="ContractChainExtender"/> 与
/// <see cref="TrafficAuthority"/>，不复制判定逻辑。
/// </para>
/// </summary>
internal static class ChainProbe
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;
    private const double ScenarioSeconds = 40.0;

    private static readonly int[] Seeds = { 20261127, 7, 424242, 11, 90210 };
    private static readonly int[] Counts = { 2, 4, 6, 8 };

    public static int Run()
    {
        Console.WriteLine("=== 阶段 C 契约链续签对照探针 ===");
        Console.WriteLine($"地图 {Grid.Columns}×{Grid.Rows} · {ScenarioSeconds:F0} 仿真秒 · "
            + $"种子 [{string.Join(",", Seeds)}] · 车数 [{string.Join(",", Counts)}]");
        Console.WriteLine("主指标：断链率 = 车无通行权的步占比（真实等待压力）。");
        Console.WriteLine();

        Console.WriteLine("--- 一、单契约基线 vs 契约链续签（同轨迹，仅续签策略不同）---");
        Console.WriteLine($"{"车数",-6}{"配置",-10}{"断链率",9}{"平均覆盖m",11}{"签发",7}"
            + $"{"拒绝",7}{"完成",7}{"实际运动m",12}");

        foreach (var count in Counts)
        {
            var single = Combine(count, SingleContractOptions());
            var chained = Combine(count, ChainOptions());

            WriteRow(count, "单契约", single);
            WriteRow(count, "续签", chained);

            var improve = single.BrokenRatio - chained.BrokenRatio;
            var relative = single.BrokenRatio <= 0d
                ? 0d
                : improve / single.BrokenRatio;

            Console.WriteLine(
                $"      → 断链率下降 {improve:P2}（相对 {relative:P0}），"
                + $"平均覆盖 {single.AverageCover:F2} → {chained.AverageCover:F2} m");
            Console.WriteLine();
        }

        Console.WriteLine("--- 二、旧 Traffic 机制对照（真实运行，逐帧干预）---");
        Console.WriteLine($"{"车数",-6}{"配置",-10}{"实际运动m",12}{"全队停车占比",15}{"完成任务",10}");

        foreach (var count in Counts)
        {
            var moved = 0d;
            var blockedRatio = 0d;
            var done = 0;

            foreach (var seed in Seeds)
            {
                var (m, b, d) = RunLegacy(count, seed);
                moved += m;
                blockedRatio += b;
                done += d;
            }

            Console.WriteLine(
                $"{count,-6}{"旧Traffic",-10}{moved,12:F1}"
                + $"{blockedRatio / Seeds.Length,15:P1}{done,10}");
        }

        Console.WriteLine();
        Console.WriteLine("--- 三、续签被拒原因分布（定位为何断链改善有限）---");
        foreach (var count in Counts)
        {
            var reasons = new Dictionary<RejectReason, int>();
            foreach (var seed in Seeds)
            {
                foreach (var (k, v) in ReasonsOf(count, seed, ChainOptions()))
                {
                    reasons[k] = reasons.GetValueOrDefault(k) + v;
                }
            }

            var total = reasons.Values.Sum();
            var detail = total == 0
                ? "无拒绝"
                : string.Join("、", reasons.OrderByDescending(kv => kv.Value)
                    .Select(kv => $"{kv.Key} {kv.Value} ({kv.Value / (double)total:P0})"));

            Console.WriteLine($"  {count} 车 {detail}");
        }

        Console.WriteLine();
        Console.WriteLine("--- 四、续签接入运动执行：真实运行对照（多车同时跑）---");
        Console.WriteLine("三组差异只在「是否把契约授权交给运动执行消费」：");
        Console.WriteLine("  A 旧Traffic      = 原有 TrafficCoordinator 逐帧限速（保留不动）");
        Console.WriteLine("  B 续签仅判定     = 契约链照常续签，但不接管运动（车按无干预跑）");
        Console.WriteLine("  C 续签+执行接管  = 契约授权 → 段门控，运动执行受授权边界约束");
        Console.WriteLine("指标口径：实际运动=逐步位移累加（不受重派单重置弧长影响）；");
        Console.WriteLine("          等待占比=速度归零且未到达的步占比；最近距离=全队两车中心距最小值。");
        Console.WriteLine();
        Console.WriteLine(
            $"{"车数",-6}{"配置",-16}{"实际运动m",11}{"等待占比",10}"
            + $"{"断链率",9}{"越界次数",10}{"最近距离m",11}{"完成单",7}");

        foreach (var count in Counts)
        {
            var legacy = RunLegacyAggregate(count);
            var liveB = RunLive(count, takeover: false);
            var liveC = RunLive(count, takeover: true);

            WriteLiveRow(count, "A 旧Traffic", legacy);
            WriteLiveRow(count, "B 续签仅判定", liveB);
            WriteLiveRow(count, "C 续签+执行接管", liveC);

            Console.WriteLine(
                $"      → 执行接管前后：运动 {liveB.MovedMeters:F1} → {liveC.MovedMeters:F1} m，"
                + $"等待 {liveB.WaitRatio:P1} → {liveC.WaitRatio:P1}，"
                + $"断链 {liveB.BrokenRatio:P2} → {liveC.BrokenRatio:P2}，"
                + $"越界 {liveC.Violations} 次");
            Console.WriteLine();
        }

        Console.WriteLine("CHAIN PROBE DONE");
        return 0;
    }

    private static void WriteLiveRow(int count, string label, LiveRun run)
        => Console.WriteLine(
            $"{count,-6}{label,-16}{run.MovedMeters,11:F1}{run.WaitRatio,10:P1}"
            + $"{run.BrokenRatio,9:P2}{run.Violations,10}"
            + $"{run.MinSeparationMeters,11:F3}{run.Completed,7}");

    /// <summary>
    /// 多车真实运行一次，返回运动距离 / 等待 / 断链 / 安全性。
    /// <para>
    /// <b>为什么必须真实运行而不是离线重放：</b>离线重放只判定「该不该授权」，
    /// 车照录制轨迹走，看不出「授权到底约束了运动没有」。本组把
    /// <see cref="ContractChainExtender.ApplyGrants"/> 真正接到
    /// <see cref="Robot.SegmentGateEnabled"/> 上，车会因未授权而停下，
    /// 于是才能测出「等待时间」与「是否越界」这两项真实代价。
    /// </para>
    /// <para>
    /// <b>理想距离：</b>每台车按直线全速走完整条路径的弧长之和，代表无任何等待的上限。
    /// 达成率 = 实际运动 / 理想，直接反映调度效率损失。
    /// </para>
    /// </summary>
    private static LiveRun RunLive(int robotCount, bool takeover)
    {
        var moved = 0d;
        var waitSteps = 0;
        var totalSteps = 0;
        var broken = 0;
        var observed = 0;
        var violations = 0;
        var completed = 0;
        var minSeparation = double.PositiveInfinity;

        foreach (var seed in Seeds)
        {
            var map = GridObstacleMap.From(Grid);
            var spawns = BuildSpawns(robotCount);
            var random = new Random(seed);
            var options = ChainOptions();
            var chain = new ContractChainExtender(Grid, map, options);

            var robots = new List<Robot>(robotCount);
            for (var i = 0; i < robotCount; i++)
            {
                var robot = new Robot(i + 1, Grid, spawns[i], GridDirection.East);
                robot.SetObstacleMap(map);
                robot.Pathfinder = new AStarPathfinder();
                robot.NavigateTo(new GridPoint(
                    random.Next(2, Grid.Columns - 2), random.Next(2, Grid.Rows - 2)));
                robots.Add(robot);
            }

            // 建链必须在开门控之前：首份契约要基于「可自由预测的轨迹」签发。
            chain.Step(robots, Dt);

            foreach (var robot in robots)
            {
                robot.SegmentGateEnabled = takeover;
            }

            // B 组保留续签判定但不交给运动消费，用于隔离「授权」与「执行」两种效应。
            chain.GrantEnabled = takeover;

            var prev = new (double X, double Y)[robotCount];
            for (var i = 0; i < robotCount; i++)
            {
                prev[i] = (robots[i].Snapshot.XMeters, robots[i].Snapshot.YMeters);
            }

            var steps = (int)Math.Round(ScenarioSeconds / Dt);
            for (var step = 0; step < steps; step++)
            {
                for (var i = 0; i < robots.Count; i++)
                {
                    robots[i].Advance(Dt);
                }

                chain.Step(robots, Dt);
                totalSteps += robots.Count;

                for (var i = 0; i < robots.Count; i++)
                {
                    var robot = robots[i];

                    // 【口径】用逐步位移累加，不用 DistanceAlongMeters：
                    // 后者在每次重派单时归零，累加它会严重低估真实运动。
                    var now = robot.Snapshot;
                    var dx = now.XMeters - prev[i].X;
                    var dy = now.YMeters - prev[i].Y;
                    moved += Math.Sqrt((dx * dx) + (dy * dy));
                    prev[i] = (now.XMeters, now.YMeters);

                    var limit = chain.Registry.GrantedThroughMeters(
                        robot.Id, robot.DistanceAlongMeters);
                    if (!double.IsNegativeInfinity(limit)
                        && robot.DistanceAlongMeters > limit + 1e-6d)
                    {
                        violations++;
                    }

                    if (robot.Snapshot.SpeedMetersPerSecond <= 1e-6d && !robot.Arrived)
                    {
                        waitSteps++;
                    }

                    if (robot.Arrived)
                    {
                        completed++;
                        robot.NavigateTo(new GridPoint(
                            random.Next(2, Grid.Columns - 2),
                            random.Next(2, Grid.Rows - 2)));
                    }
                }

                // 几何安全：任意两车中心距，供与旧机制对照（旧机制实测 0.55 m ≈ 一格）。
                for (var i = 0; i < robots.Count; i++)
                {
                    for (var j = i + 1; j < robots.Count; j++)
                    {
                        var a = robots[i].Snapshot;
                        var b = robots[j].Snapshot;
                        var ddx = a.XMeters - b.XMeters;
                        var ddy = a.YMeters - b.YMeters;
                        var d = Math.Sqrt((ddx * ddx) + (ddy * ddy));
                        if (d < minSeparation)
                        {
                            minSeparation = d;
                        }
                    }
                }
            }

            // 断链统计取续签器自身观测，避免自行折算漏算步数。
            broken += chain.Stats.BrokenSteps;
            observed += chain.Stats.StepsObserved;

            foreach (var robot in robots)
            {
                robot.Dispose();
            }
        }

        if (double.IsPositiveInfinity(minSeparation))
        {
            minSeparation = 0d;
        }

        return new LiveRun(
            MovedMeters: moved,
            WaitRatio: totalSteps == 0 ? 0d : (double)waitSteps / totalSteps,
            BrokenRatio: observed == 0 ? 0d : (double)broken / observed,
            Violations: violations,
            MinSeparationMeters: minSeparation,
            Completed: completed);
    }

    /// <summary>旧机制按种子聚合（与 <see cref="RunLive"/> 同一套种子与时长）。</summary>
    private static LiveRun RunLegacyAggregate(int robotCount)
    {
        var moved = 0d;
        var blocked = 0d;
        var completed = 0;
        var minSeparation = double.PositiveInfinity;

        foreach (var seed in Seeds)
        {
            var (m, b, d, minSep) = RunLegacyDetailed(robotCount, seed);
            moved += m;
            blocked += b;
            completed += d;
            if (minSep < minSeparation)
            {
                minSeparation = minSep;
            }
        }

        if (double.IsPositiveInfinity(minSeparation))
        {
            minSeparation = 0d;
        }

        // 旧机制不产生契约，断链率不适用，记为 0（不是「更好」，只是无此概念）。
        return new LiveRun(
            MovedMeters: moved,
            WaitRatio: blocked / Seeds.Length,
            BrokenRatio: 0d,
            Violations: 0,
            MinSeparationMeters: minSeparation,
            Completed: completed);
    }

    private readonly record struct LiveRun(
        double MovedMeters,
        double WaitRatio,
        double BrokenRatio,
        int Violations,
        double MinSeparationMeters,
        int Completed);

    /// <summary>取某配置某车数下的拒绝原因分布（仅取一个种子的代表值）。</summary>
    private static IReadOnlyDictionary<RejectReason, int> ReasonsOf(
        int robotCount, int seed, ContractTimingOptions options)
    {
        var map = GridObstacleMap.From(Grid);
        var spawns = BuildSpawns(robotCount);
        var steps = (int)Math.Round(ScenarioSeconds / Dt);

        var tracks = new List<Frame[]>(robotCount);
        var contracts = new List<IReadOnlyList<IReadOnlyList<MotionContract>>>(robotCount);
        for (var i = 0; i < robotCount; i++)
        {
            var (frames, perStep) = RecordSingle(
                map, i + 1, spawns[i], seed + (i * 7919), steps, options);
            tracks.Add(frames);
            contracts.Add(perStep);
        }

        var chain = new ContractChainExtender(Grid, map, options);
        for (var step = 0; step < steps; step++)
        {
            var frames = new IRobotPoseSource[robotCount];
            for (var i = 0; i < robotCount; i++)
            {
                frames[i] = tracks[i][step];
            }

            chain.StepWithRecorded(frames, step, contracts, Dt);
        }

        return chain.RejectReasons;
    }

    private static void WriteRow(int count, string label, Aggregate agg)
        => Console.WriteLine(
            $"{count,-6}{label,-10}{agg.BrokenRatio,9:P2}{agg.AverageCover,11:F2}"
            + $"{agg.Given,7}{agg.Rejected,7}{agg.Completed,7}{agg.Moved,12:F1}");

    private static ContractTimingOptions ChainOptions() => new()
    {
        MaxContractSeconds = 0.5d,
        GrantHorizonMeters = 2.2d,
        // 【8 而非 4 的依据】gate-diag 实测：同样的路径与契约切分，
        // 上限 4 时授权链在第 4 份后无法继续签发，车停在段起点（停车率 70.3%）；
        // 提到 8 后链能铺到路径终点（停车率降到 0%，全程连续到达）。
        // 这不是调参蒙对——契约数不足会让「已授权」永远差最后半格，见
        // ContractRegistry.GrantedThroughSegment 的格覆盖判定说明。
        MaxChainedContracts = 8,
    };

    private static ContractTimingOptions SingleContractOptions() => new()
    {
        MaxContractSeconds = 0.5d,
        GrantHorizonMeters = 0.2d,
        MaxChainedContracts = 1,
    };

    private static Aggregate Combine(int robotCount, ContractTimingOptions options)
    {
        var observed = 0;
        var broken = 0;
        var sumCover = 0d;
        var given = 0;
        var rejected = 0;
        var completed = 0;
        var moved = 0d;

        foreach (var seed in Seeds)
        {
            var run = RunOnce(robotCount, seed, options);
            observed += run.Observed;
            broken += run.Broken;
            sumCover += run.SumCover;
            given += run.Given;
            rejected += run.Rejected;
            completed += run.Completed;
            moved += run.MovedMeters;
        }

        return new Aggregate(
            Observed: observed,
            Broken: broken,
            AverageCover: observed == 0 ? 0d : sumCover / observed,
            Given: given,
            Rejected: rejected,
            Completed: completed,
            Moved: moved);
    }

    /// <summary>
    /// 一次测量：逐台单独录制无干预轨迹，再离线按时间轴对齐续签判定。
    /// <para>两组用<b>同一份轨迹</b>，只有续签策略不同，保证对比公平。</para>
    /// </summary>
    private static ChainRun RunOnce(int robotCount, int seed, ContractTimingOptions options)
    {
        var map = GridObstacleMap.From(Grid);
        var spawns = BuildSpawns(robotCount);
        var steps = (int)Math.Round(ScenarioSeconds / Dt);

        // 录制：每台车单独跑，无协调干预。同时把当时的契约序列录下来，
        // 供离线续签复用（重放帧没有预测能力，不能重新算）。
        var tracks = new List<Frame[]>(robotCount);
        var contracts = new List<IReadOnlyList<IReadOnlyList<MotionContract>>>(robotCount);
        for (var i = 0; i < robotCount; i++)
        {
            var (frames, perStep) = RecordSingle(
                map, i + 1, spawns[i], seed + (i * 7919), steps, options);
            tracks.Add(frames);
            contracts.Add(perStep);
        }

        var chain = new ContractChainExtender(Grid, map, options);

        var sumCover = 0d;
        var completed = 0;

        for (var step = 0; step < steps; step++)
        {
            // 物理占用与结算由续签器内部按帧位姿完成。
            var frames = new IRobotPoseSource[robotCount];
            for (var i = 0; i < robotCount; i++)
            {
                frames[i] = tracks[i][step];
            }

            chain.StepWithRecorded(frames, step, contracts, Dt);
            sumCover += chain.Stats.AverageCoverMeters * robotCount;
            completed += chain.LastSettledCount;
        }

        var moved = 0d;
        for (var i = 0; i < robotCount; i++)
        {
            for (var s = 1; s < steps; s++)
            {
                var a = tracks[i][s - 1].Snapshot;
                var b = tracks[i][s].Snapshot;
                var dx = b.XMeters - a.XMeters;
                var dy = b.YMeters - a.YMeters;
                moved += Math.Sqrt((dx * dx) + (dy * dy));
            }
        }

        return new ChainRun(
            Observed: chain.Stats.StepsObserved,
            Broken: chain.Stats.BrokenSteps,
            SumCover: sumCover,
            Given: chain.Registry.IssuedCount,
            Rejected: chain.Registry.RejectedCount,
            Completed: completed,
            MovedMeters: moved);
    }

    private static (Frame[] Frames, IReadOnlyList<IReadOnlyList<MotionContract>> PerStep) RecordSingle(
        GridObstacleMap map, int id, GridPoint spawn, int seed, int steps,
        ContractTimingOptions options)
    {
        var random = new Random(seed);
        var robot = new Robot(id, Grid, spawn, GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();

        var builder = new MotionContractBuilder(Grid, options);
        var frames = new Frame[steps];
        var perStep = new List<IReadOnlyList<MotionContract>>(steps);

        for (var step = 0; step < steps; step++)
        {
            if (robot.RemainingRouteMeters <= 1e-6d)
            {
                robot.NavigateTo(new GridPoint(
                    random.Next(2, Grid.Columns - 2),
                    random.Next(2, Grid.Rows - 2)));
            }

            frames[step] = new Frame(
                id, robot.Snapshot, robot.PhysicalSpec, robot.DistanceAlongMeters);

            perStep.Add(builder.Build(robot));

            robot.Advance(Dt);
        }

        robot.Dispose();
        return (frames, perStep);
    }

    /// <summary>旧机制：真实运行 TrafficCoordinator 逐帧干预。</summary>
    private static (double Moved, double BlockedRatio, int Completed) RunLegacy(
        int robotCount, int seed)
    {
        var (m, b, d, _) = RunLegacyDetailed(robotCount, seed);
        return (m, b, d);
    }

    /// <summary>旧机制详细运行：额外回报全队最近中心距，供安全性对照。</summary>
    private static (double Moved, double BlockedRatio, int Completed, double MinSeparation)
        RunLegacyDetailed(int robotCount, int seed)
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: seed) { RoamEnabled = true };
        var spawns = BuildSpawns(robotCount);
        var robots = new List<Robot>(robotCount);

        for (var i = 0; i < robotCount; i++)
        {
            var robot = new Robot(i + 1, Grid, spawns[i], GridDirection.East);
            robot.SetObstacleMap(map);
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        var steps = (int)Math.Round(ScenarioSeconds / Dt);
        var minSeparation = double.PositiveInfinity;

        // 【口径必须与 RunLive 一致】按逐步位移累加，不用 DistanceAlongMeters：
        // 它在每次重派单时归零，累加旧机制会更吃亏（重派更频繁），对比就不公平了。
        var prev = new (double X, double Y)[robotCount];
        for (var i = 0; i < robotCount; i++)
        {
            prev[i] = (robots[i].Snapshot.XMeters, robots[i].Snapshot.YMeters);
        }

        var moved = 0d;

        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            for (var i = 0; i < robots.Count; i++)
            {
                var now = robots[i].Snapshot;
                var dx = now.XMeters - prev[i].X;
                var dy = now.YMeters - prev[i].Y;
                moved += Math.Sqrt((dx * dx) + (dy * dy));
                prev[i] = (now.XMeters, now.YMeters);
            }

            for (var i = 0; i < robots.Count; i++)
            {
                for (var j = i + 1; j < robots.Count; j++)
                {
                    var a = robots[i].Snapshot;
                    var b = robots[j].Snapshot;
                    var ddx = a.XMeters - b.XMeters;
                    var ddy = a.YMeters - b.YMeters;
                    var d = Math.Sqrt((ddx * ddx) + (ddy * ddy));
                    if (d < minSeparation)
                    {
                        minSeparation = d;
                    }
                }
            }
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }

        if (double.IsPositiveInfinity(minSeparation))
        {
            minSeparation = 0d;
        }

        return (
            moved,
            traffic.Metrics.FleetBlockedRatio,
            traffic.Metrics.CompletedTasksTotal,
            minSeparation);
    }

    private static GridPoint[] BuildSpawns(int count)
    {
        var pool = new List<GridPoint>();
        for (var row = 3; row < Grid.Rows - 3; row += 5)
        {
            for (var col = 3; col < Grid.Columns - 3; col += 5)
            {
                pool.Add(new GridPoint(col, row));
            }
        }

        if (pool.Count < count)
        {
            throw new InvalidOperationException($"出生点池不足：{pool.Count} < {count}");
        }

        return pool.Take(count).ToArray();
    }

    /// <summary>
    /// 回放帧：只实现 <see cref="IRobotPoseSource"/>。
    /// <para>
    /// <b>为什么不需要完整 <see cref="IRobot"/>：</b>判定与续签只读位姿、物理规格与弧长，
    /// 契约来源由录制数据提供。实现整个 <see cref="IRobot"/>（40+ 成员）会让回放侧
    /// 充满无意义的桩代码，反而更容易掩盖真实依赖。
    /// </para>
    /// </summary>
    private sealed class Frame : IRobotPoseSource
    {
        public Frame(
            int id, RobotSnapshot snapshot, RobotPhysicalSpec spec, double distanceAlong)
        {
            Id = id;
            Snapshot = snapshot;
            PhysicalSpec = spec;
            DistanceAlongMeters = distanceAlong;
        }

        public int Id { get; }

        public RobotSnapshot Snapshot { get; }

        public RobotPhysicalSpec PhysicalSpec { get; }

        public double DistanceAlongMeters { get; }
    }

    private readonly record struct ChainRun(
        int Observed,
        int Broken,
        double SumCover,
        int Given,
        int Rejected,
        int Completed,
        double MovedMeters);

    private readonly record struct Aggregate(
        int Observed,
        int Broken,
        double AverageCover,
        int Given,
        int Rejected,
        int Completed,
        double Moved)
    {
        public double BrokenRatio => Observed == 0 ? 0d : (double)Broken / Observed;
    }
}
