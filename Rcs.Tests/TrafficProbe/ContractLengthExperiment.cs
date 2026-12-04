using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>契约长度对照实验</b>：只改 <see cref="ContractTimingOptions.MaxContractSeconds"/>，
/// 其余参数、判定逻辑、场景、种子全部保持不变，量化契约长度对授权效率的影响。
/// <para>
/// <b>为什么单独成一个探针而不改验收探针：</b>验收探针（<see cref="ReplayProbe"/>）
/// 的门槛是固定默认参数下的绝对判定。对照实验是「同一场景两种配置」的相对比较，
/// 若混在一起，实验参数一旦误入默认值就会污染验收结论。
/// </para>
/// <para>
/// <b>为什么要多指标而不能只看拒绝率：</b>缩短契约会让单次申请覆盖更少格，
/// 冲突概率下降 → 拒绝率下降；但契约变短也会让续签次数上升、契约链更容易在边界断开。
/// 只看拒绝率会把「用大量额外申请换来的低拒绝率」误判为改善。因此必须同时看：
/// 签发数、契约完成数、实际运动距离、拒绝等待时间。
/// </para>
/// </summary>
internal static class ContractLengthExperiment
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;
    private const double ScenarioSeconds = 40.0;

    /// <summary>多种子：单一种子可能只是侥幸。</summary>
    private static readonly int[] Seeds = { 20261127, 7, 424242, 11, 90210 };

    private static readonly int[] Counts = { 2, 4, 6, 8 };

    /// <summary>基线：当前正式默认值。</summary>
    private const double BaselineSeconds = 3.0d;

    /// <summary>实验组：题目要求的目标值。</summary>
    private const double ExperimentSeconds = 1.5d;

    public static int Run()
    {
        Console.WriteLine("=== 契约长度对照实验：MaxContractSeconds 3.0s vs 1.5s ===");
        Console.WriteLine($"地图 {Grid.Columns}×{Grid.Rows} · {ScenarioSeconds:F0} 仿真秒 · "
            + $"种子 [{string.Join(",", Seeds)}] · 车数 [{string.Join(",", Counts)}]");
        Console.WriteLine("仅改 MaxContractSeconds，其余参数与判定逻辑不动。");
        Console.WriteLine();

        var baseline = MeasureAll(BaselineSeconds);
        var experiment = MeasureAll(ExperimentSeconds);

        PrintComparison(baseline, experiment);

        // 稳定性：同配置同种子重复运行必须完全一致，否则数据不可用于对比。
        var repeat = RunOnce(8, Seeds[0], ExperimentSeconds);
        var first = experiment.Single(r => r.Robots == 8 && r.Seed == Seeds[0]);
        var stable = repeat.Issued == first.Issued
            && repeat.Rejected == first.Rejected
            && repeat.Missed == first.Missed;
        Console.WriteLine();
        Console.WriteLine(stable
            ? $"[PASS] 1.5s 配置可复现（8 车 seed={Seeds[0]} 重复一致）"
            : $"[FAIL] 1.5s 配置不可复现（签发 {repeat.Issued}/{first.Issued}、"
                + $"拒绝 {repeat.Rejected}/{first.Rejected}）");

        Console.WriteLine();
        Console.WriteLine("CONTRACT LENGTH EXPERIMENT DONE");
        return stable ? 0 : 1;
    }

    private static List<RunResult> MeasureAll(double maxContractSeconds)
    {
        var results = new List<RunResult>();
        foreach (var count in Counts)
        {
            foreach (var seed in Seeds)
            {
                results.Add(RunOnce(count, seed, maxContractSeconds));
            }
        }

        return results;
    }

    private static void PrintComparison(List<RunResult> baseline, List<RunResult> experiment)
    {
        Console.WriteLine("--- 分组汇总（跨全部种子累加）---");
        Console.WriteLine(
            $"{"车数",-6}{"配置",-8}{"签发",8}{"拒绝",8}{"拒绝率",9}"
            + $"{"漏拒",7}{"契约完成",10}{"实际运动m",12}{"等停步数",10}{"等停s",9}{"契约格/份",11}");

        foreach (var count in Counts)
        {
            foreach (var (label, set) in new[] { ("3.0s", baseline), ("1.5s", experiment) })
            {
                var rows = set.Where(r => r.Robots == count).ToList();
                var issued = rows.Sum(r => r.Issued);
                var rejected = rows.Sum(r => r.Rejected);
                var missed = rows.Sum(r => r.Missed);
                var completed = rows.Sum(r => r.Completed);
                var moved = rows.Sum(r => r.MovedMeters);
                var waitSteps = rows.Sum(r => r.WaitSteps);
                var cells = rows.Sum(r => r.FootprintCells);
                var rate = issued + rejected == 0 ? 0d : (double)rejected / (issued + rejected);
                var perContract = issued == 0 ? 0d : (double)cells / issued;

                Console.WriteLine(
                    $"{count,-6}{label,-8}{issued,8}{rejected,8}{rate,9:P1}"
                    + $"{missed,7}{completed,10}{moved,12:F1}{waitSteps,10}"
                    + $"{waitSteps * Dt,9:F1}{perContract,11:F1}");
            }
        }

        Console.WriteLine();
        Console.WriteLine("--- 拒绝原因分布 ---");
        foreach (var (label, set) in new[] { ("3.0s", baseline), ("1.5s", experiment) })
        {
            var reasons = new Dictionary<RejectReason, int>();
            foreach (var r in set)
            {
                foreach (var (reason, n) in r.Reasons)
                {
                    reasons[reason] = reasons.GetValueOrDefault(reason) + n;
                }
            }

            var total = reasons.Values.Sum();
            var detail = string.Join("、", reasons
                .OrderByDescending(kv => kv.Value)
                .Select(kv => $"{kv.Key} {kv.Value} ({(total == 0 ? 0d : (double)kv.Value / total):P0})"));

            Console.WriteLine($"  {label,-6} {detail}");
        }

        Console.WriteLine();
        Console.WriteLine("--- 诊断：契约时长分布（判断时间上限是否真正起作用）---");
        foreach (var (label, limit) in new[] { ("3.0s", BaselineSeconds), ("1.5s", ExperimentSeconds) })
        {
            var seconds = new List<double>();
            foreach (var r in label == "3.0s" ? baseline : experiment)
            {
                seconds.AddRange(r.ContractSeconds);
            }

            if (seconds.Count == 0)
            {
                Console.WriteLine($"  {label,-6} 无样本");
                continue;
            }

            seconds.Sort();
            var atLimit = seconds.Count(s => s >= limit * 0.95d);
            Console.WriteLine(
                $"  {label,-6} 样本 {seconds.Count,5} "
                + $"均值 {seconds.Average(),5:F2}s "
                + $"中位 {seconds[seconds.Count / 2],5:F2}s "
                + $"P90 {seconds[(int)(seconds.Count * 0.9)],5:F2}s "
                + $"最大 {seconds[^1],5:F2}s "
                + $"达上限(≥{limit * 0.95d:F2}s) {atLimit,5} 份 ({(double)atLimit / seconds.Count:P0})");
        }

        Console.WriteLine();
        Console.WriteLine("--- 诊断：物理占用拒绝时被拦格距申请人当前位置的格数 ---");
        foreach (var (label, set) in new[] { ("3.0s", baseline), ("1.5s", experiment) })
        {
            var dist = new List<int>();
            foreach (var r in set)
            {
                dist.AddRange(r.BlockDistances);
            }

            if (dist.Count == 0)
            {
                Console.WriteLine($"  {label,-6} 无样本");
                continue;
            }

            var near = dist.Count(d => d <= 1);
            Console.WriteLine(
                $"  {label,-6} 样本 {dist.Count,6} "
                + $"均值 {dist.Average(),5:F2} 格 "
                + $"≤1格 {near,6} 份 ({(double)near / dist.Count:P0}) "
                + $"占全部拒绝的 {(double)dist.Count / (label == "3.0s" ? baseline : experiment).Sum(r => r.Rejected):P0}");
        }

        Console.WriteLine();
        Console.WriteLine("--- 诊断：无协调轨迹本身的物理重叠（决定性指标）---");
        Console.WriteLine("若此值很大，说明「被拦」是两台车真的叠在一起，");
        Console.WriteLine("而它们叠在一起是因为录制阶段各跑各的、互相穿行——与契约长度无关。");
        foreach (var (label, set) in new[] { ("3.0s", baseline), ("1.5s", experiment) })
        {
            foreach (var count in Counts)
            {
                var rows = set.Where(r => r.Robots == count).ToList();
                var overlap = rows.Sum(r => r.TraceOverlapSteps);
                var rejectedCount = rows.Sum(r => r.Rejected);
                var issuedCount = rows.Sum(r => r.Issued);
                var totalSteps = rows.Count * (int)Math.Round(ScenarioSeconds / Dt);

                Console.WriteLine(
                    $"  {label,-6} {count} 车 轨迹重叠 {overlap,6} 步 "
                    + $"(占仿真时长的 {(double)overlap / totalSteps:P1}) "
                    + $"签发 {issuedCount,5} 拒绝 {rejectedCount,5} "
                    + $"重叠/契约申请 = {overlap / (double)Math.Max(1, issuedCount + rejectedCount):F2}");
            }
        }

        Console.WriteLine();
        Console.WriteLine("--- 诊断：物理占用拒绝时两车中心距离（格）---");
        Console.WriteLine("车体实际尺寸 0.336×0.262 m、格 0.55 m；两车中心同格时必然 <0.78 格。");
        Console.WriteLine("若距离集中在 0.5~1.0 格，说明拒绝源于「跨格包围盒相交」而非真碰撞。");
        foreach (var (label, set) in new[] { ("3.0s", baseline), ("1.5s", experiment) })
        {
            var euclid = new List<double>();
            foreach (var r in set)
            {
                euclid.AddRange(r.BlockDistancesEuclid);
            }

            if (euclid.Count == 0)
            {
                Console.WriteLine($"  {label,-6} 无样本");
                continue;
            }

            euclid.Sort();
            var under1 = euclid.Count(d => d < 1.0d);
            var underHalf = euclid.Count(d => d < 0.5d);
            Console.WriteLine(
                $"  {label,-6} 样本 {euclid.Count,6} "
                + $"均值 {euclid.Average(),5:F2} 格 "
                + $"中位 {euclid[euclid.Count / 2],5:F2} "
                + $"<1.0 格 {under1,6} 份 ({(double)under1 / euclid.Count:P0}) "
                + $"<0.5 格 {underHalf,6} 份 ({(double)underHalf / euclid.Count:P0})");
        }

        Console.WriteLine();
        Console.WriteLine("--- 诊断：连续拒绝段长度（拒绝率指标是否被重复计数放大）---");
        Console.WriteLine("同一台车连续多步被拒时每次都记一次拒绝，但车实际只是「这一步没走成」。");
        foreach (var (label, set) in new[] { ("3.0s", baseline), ("1.5s", experiment) })
        {
            var streaks = new List<int>();
            foreach (var r in set)
            {
                streaks.AddRange(r.ConsecutiveRejects);
            }

            if (streaks.Count == 0)
            {
                Console.WriteLine($"  {label,-6} 无样本");
                continue;
            }

            streaks.Sort();
            var totalRejects = set.Sum(r => r.Rejected);
            var sumStreak = streaks.Sum();
            Console.WriteLine(
                $"  {label,-6} 拒绝段 {streaks.Count,5} 个 "
                + $"平均段长 {streaks.Average(),6:F1} 步 "
                + $"中位 {streaks[streaks.Count / 2],4} "
                + $"最长 {streaks[^1],4} "
                + $"（段内步数合计 {sumStreak} / 拒绝总数 {totalRejects}）");
        }
    }

    /// <summary>
    /// 一次测量：逐台单独录制无干预轨迹，再离线按时间轴对齐判定。
    /// <para>
    /// 两组的<b>轨迹完全相同</b>（录制阶段不依赖 MaxContractSeconds 之外的东西，
    /// 且录制用的求解器参数一致），只有契约切分与判定参数不同——这保证对比公平。
    /// </para>
    /// </summary>
    private static RunResult RunOnce(int robotCount, int seed, double maxContractSeconds)
    {
        var options = new ContractTimingOptions { MaxContractSeconds = maxContractSeconds };

        var map = GridObstacleMap.From(Grid);
        var spawns = BuildSpawns(robotCount);
        var steps = (int)Math.Round(ScenarioSeconds / Dt);

        var tracks = new List<Frame[]>(robotCount);
        for (var i = 0; i < robotCount; i++)
        {
            tracks.Add(RecordSingle(map, i + 1, spawns[i], seed + (i * 7919), steps, options));
        }

        var registry = new ContractRegistry(Grid, options);
        var occupancy = new PhysicalOccupancy(Grid);
        var authority = new TrafficAuthority(Grid, map, registry, occupancy, options);

        var issued = 0;
        var rejected = 0;
        var missed = 0;
        var completed = 0;
        var cells = 0;
        var waitSteps = 0;
        var reasons = new Dictionary<RejectReason, int>();

        // 【诊断】契约时长分布：判断「时间上限」到底有没有起作用。
        // 若绝大多数契约的 EstimatedSeconds 远小于上限，说明契约是被「拐角」切开的，
        // 调 MaxContractSeconds 自然不会有效果。
        var contractSeconds = new List<double>();

        // 【诊断】物理占用拒绝时，被拦的格距申请人当前位置多少格。
        // 若几乎都是 0~1 格（自己脚下的格），那是自由航行重放的固有拥堵，
        // 不是契约长度问题。
        var blockDistances = new List<int>();

        // 【诊断】无协调轨迹本身的物理重叠步数：两车中心落在同一格的总步数。
        // 这是决定性指标——若重叠数很大，说明「被拦」是因为两台车真的叠在一起，
        // 而它们之所以叠在一起，是因为录制阶段每台车各跑各的、互相穿行。
        // 这种拒绝与契约模型无关，是重放设计的产物。
        var traceOverlapSteps = 0;

        // 【诊断】物理占用拒绝时，申请人中心与被拦车中心的欧氏距离（格为单位）。
        // 若集中在 0.5~1.0 格（车体尺寸量级），则证明拒绝来自「跨格包围盒相交」，
        // 而非真碰撞；也就是说限制在 PhysicalOccupancy 的保守程度。
        var blockDistancesEuclid = new List<double>();

        // 【诊断】连续拒绝段长度：同一台车在连续仿真步上被拒绝多少次。
        // 这是解释「拒绝率 90% 但等停仅 4%」的关键——若一次「契约链断开」
        // 会连续产生很多次拒绝记录，那么拒绝率被大量重复计数放大，
        // 它衡量的不是「多少时间没走成」，而是「重试了多少次」。
        var consecutiveRejects = new List<int>();
        var streak = new int[robotCount + 1];


        for (var step = 0; step < steps; step++)
        {
            for (var i = 0; i < robotCount; i++)
            {
                occupancy.Update(tracks[i][step]);
            }

            // 在判定之前先量「轨迹是否已经重叠」——重叠是既成事实，与契约无关。
            for (var a = 0; a < robotCount; a++)
            {
                var ca = tracks[a][step].Snapshot.CellOf(Grid.CellMeters);
                for (var b = a + 1; b < robotCount; b++)
                {
                    if (tracks[b][step].Snapshot.CellOf(Grid.CellMeters) == ca)
                    {
                        traceOverlapSteps++;
                    }
                }
            }

            for (var i = 0; i < robotCount; i++)
            {
                completed += registry.SettleCompleted(tracks[i][step]);
            }

            for (var i = 0; i < robotCount; i++)
            {
                var frame = tracks[i][step];
                if (frame.Contract is null)
                {
                    continue;
                }

                if (HasCoveringContract(registry, frame.Id, frame.DistanceAlongMeters))
                {
                    continue;
                }

                contractSeconds.Add(frame.Contract.EstimatedSeconds);

                var decision = authority.TryIssue(frame, frame.Contract, step * Dt);

                if (decision.Granted)
                {
                    issued++;
                    cells += frame.Contract.Cells.Count;

                    if (frame.Id < streak.Length && streak[frame.Id] > 0)
                    {
                        consecutiveRejects.Add(streak[frame.Id]);
                        streak[frame.Id] = 0;
                    }
                }
                else
                {
                    rejected++;
                    reasons[decision.Reason] = reasons.GetValueOrDefault(decision.Reason) + 1;

                    if (frame.Id < streak.Length)
                    {
                        streak[frame.Id]++;
                    }

                    if (decision.Reason == RejectReason.PhysicallyOccupied
                        && decision.ConflictCell is { } blocked)
                    {
                        var here = frame.Snapshot.CellOf(Grid.CellMeters);
                        var d = Math.Abs(blocked.Column - here.Column)
                            + Math.Abs(blocked.Row - here.Row);
                        blockDistances.Add(d);

                        // 申请人中心与被拦车中心的真实距离（格为单位）。
                        if (decision.BlockingRobotId > 0)
                        {
                            for (var o = 0; o < robotCount; o++)
                            {
                                if (tracks[o][step].Id != decision.BlockingRobotId)
                                {
                                    continue;
                                }

                                var other = tracks[o][step].Snapshot;
                                var dx = (other.XMeters - frame.Snapshot.XMeters) / Grid.CellMeters;
                                var dy = (other.YMeters - frame.Snapshot.YMeters) / Grid.CellMeters;
                                blockDistancesEuclid.Add(Math.Sqrt((dx * dx) + (dy * dy)));
                                break;
                            }
                        }
                    }

                    // 等停步数：这台车此刻<b>想走但没有通行权</b>。
                    // 契约模型接管运动后，这就是它会被迫停在原地的时长。
                    waitSteps++;
                }
            }

            missed += CountSignedViolations(registry, tracks, robotCount, step);
        }

        // 实际运动距离：按真实轨迹逐帧位移累加（不读 DistanceAlongMeters，
        // 因为它在每次 NavigateTo 时清零，无法反映全程）。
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

        return new RunResult(
            robotCount, seed, issued, rejected, missed, completed, moved, waitSteps, cells, reasons,
            contractSeconds, blockDistances, traceOverlapSteps, blockDistancesEuclid,
            consecutiveRejects);
    }

    private static Frame[] RecordSingle(
        GridObstacleMap map, int id, GridPoint spawn, int seed, int steps,
        ContractTimingOptions options)
    {
        var random = new Random(seed);
        var robot = new Robot(id, Grid, spawn, GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();

        var builder = new MotionContractBuilder(Grid, options);
        var frames = new Frame[steps];

        for (var step = 0; step < steps; step++)
        {
            if (robot.RemainingRouteMeters <= 1e-6d)
            {
                robot.NavigateTo(new GridPoint(
                    random.Next(2, Grid.Columns - 2),
                    random.Next(2, Grid.Rows - 2)));
            }

            frames[step] = new Frame(
                id,
                robot.Snapshot,
                robot.PhysicalSpec,
                robot.DistanceAlongMeters,
                builder.BuildFirst(robot));

            robot.Advance(Dt);
        }

        robot.Dispose();
        return frames;
    }

    private static bool HasCoveringContract(ContractRegistry registry, int robotId, double along)
    {
        foreach (var active in registry.OfRobot(robotId))
        {
            if (active.Contract.EndMeters > along + 1e-6d)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>双方都持有覆盖该格的已签契约、且真实同时同格 → 安全违规。</summary>
    private static int CountSignedViolations(
        ContractRegistry registry, List<Frame[]> tracks, int robotCount, int step)
    {
        var violations = 0;
        for (var a = 0; a < robotCount; a++)
        {
            var cellA = tracks[a][step].Snapshot.CellOf(Grid.CellMeters);
            for (var b = a + 1; b < robotCount; b++)
            {
                if (tracks[b][step].Snapshot.CellOf(Grid.CellMeters) != cellA)
                {
                    continue;
                }

                if (HoldsContractFor(registry, tracks[a][step].Id, cellA)
                    && HoldsContractFor(registry, tracks[b][step].Id, cellA))
                {
                    violations++;
                }
            }
        }

        return violations;
    }

    private static bool HoldsContractFor(ContractRegistry registry, int robotId, GridPoint cell)
    {
        foreach (var active in registry.OfRobot(robotId))
        {
            if (active.Contract.Cells.Contains(cell))
            {
                return true;
            }
        }

        return false;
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

    private sealed class Frame : IRobotPoseSource
    {
        public Frame(
            int id, RobotSnapshot snapshot, RobotPhysicalSpec spec,
            double distanceAlong, MotionContract? contract)
        {
            Id = id;
            Snapshot = snapshot;
            PhysicalSpec = spec;
            DistanceAlongMeters = distanceAlong;
            Contract = contract;
        }

        public int Id { get; }

        public RobotSnapshot Snapshot { get; }

        public RobotPhysicalSpec PhysicalSpec { get; }

        public double DistanceAlongMeters { get; }

        public MotionContract? Contract { get; }
    }

    private readonly record struct RunResult(
        int Robots,
        int Seed,
        int Issued,
        int Rejected,
        int Missed,
        int Completed,
        double MovedMeters,
        int WaitSteps,
        int FootprintCells,
        Dictionary<RejectReason, int> Reasons,
        List<double> ContractSeconds,
        List<int> BlockDistances,
        int TraceOverlapSteps,
        List<double> BlockDistancesEuclid,
        List<int> ConsecutiveRejects);
}
