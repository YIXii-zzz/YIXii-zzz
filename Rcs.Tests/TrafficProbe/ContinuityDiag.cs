using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>连续性诊断</b>：量化两个体感问题的真实来源。
/// <para>
/// <b>问题甲（走走停停）：</b>一条同向直路被切成多个 <c>EndsInTurn=false</c> 的段，
/// 段末本不该停车。但若制动目标每步被重算成「本段末」，速度会先降到接近 0
/// 再重新爬升——因为 <see cref="RobotKinematics.Step"/> 的减速与加速不对称
/// （减速由剩余距离一次性决定，加速受 a·dt 限制）。
/// 本诊断直接统计「同向直行段边界处的速度下降到什么程度」。
/// </para>
/// <para>
/// <b>问题乙（过度保守）：</b>车前方十格全空却停车重规划。嫌疑是
/// <see cref="TrafficCoordinator"/> 的 3 s 预测 + <c>Held</c> 承诺导致段授权被截断，
/// 而 <c>WaitSteps &gt;= 150</c> 就触发 <c>ReplanAround</c>。
/// 本诊断统计停车时的<b>实际原因字符串</b>与「本车前方物理空格数」。
/// </para>
/// </summary>
internal static class ContinuityDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    public static int Run()
    {
        Console.WriteLine("=== 连续性诊断：同向多段停车 & 过度保守重规划 ===");
        Console.WriteLine();

        SectionStraightOnly();
        Console.WriteLine();
        SectionTrafficLive();
        Console.WriteLine();
        SectionSawtooth();

        Console.WriteLine();
        Console.WriteLine("CONTINUITY DIAG DONE");
        return 0;
    }

    /// <summary>
    /// 丙：<b>速度锯齿（轻微走停）的来源区分</b>。
    /// <para>
    /// <b>要区分的两类假设：</b>
    /// </para>
    /// <list type="number">
    ///   <item><b>授权前瞻不足：</b>制动目标受 <c>GrantedThroughSegment</c> 限制，
    ///         车在授权边界前必须刹停；下一步授权铺开后才重新加速——表现为
    ///         速度谷底出现在「接近授权上界」处，且谷底时授权上界 = 当前段。</item>
    ///   <item><b>几何限速：</b>他车预测位姿触发 <c>SpeedLimitForConflict</c>，
    ///         与授权边界无关，谷底时授权上界仍远在前方。</item>
    /// </list>
    /// <para>
    /// 判据：统计每次「速度由降转升」的局部极小点，并记录该点的
    /// <c>GrantedThroughSegment - CurrentSegment.Index</c>（授权余量段数）。
    /// 余量 ≤ 0 说明制动目标就卡在授权边界 → 属假设 1。
    /// </para>
    /// </summary>
    private static void SectionSawtooth()
    {
        Console.WriteLine("--- 丙、速度锯齿来源区分（8 车真实运行）---");

        const int RobotCount = 8;
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261127) { RoamEnabled = true };
        var spawns = BuildSpawns(RobotCount);
        var robots = new List<Robot>(RobotCount);

        for (var i = 0; i < RobotCount; i++)
        {
            var robot = new Robot(i + 1, Grid, spawns[i], GridDirection.East);
            robot.SetObstacleMap(map);
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        var prevSpeed = new double[RobotCount];
        var prevDelta = new double[RobotCount];
        var valleys = 0;
        var valleyAtGrantEdge = 0;
        var valleyGeomLimited = 0;
        var valleySpeeds = new List<double>();
        var steps = (int)Math.Round(20.0 / Dt);

        var samples = new List<(double Speed, int SegIndex, int Granted, string Reason)>();

        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            for (var i = 0; i < robots.Count; i++)
            {
                var robot = robots[i];
                var speed = robot.Snapshot.SpeedMetersPerSecond;
                var delta = speed - prevSpeed[i];

                // 局部极小：上一步在降（delta<0），这一步在升（delta>0），且谷底 > 0。
                // 谷底为 0 的属于完整停车，已由乙节统计，这里只看「没停但明显掉速」。
                if (prevDelta[i] < -1e-9d && delta > 1e-9d
                    && prevSpeed[i] > 0.05d && prevSpeed[i] < 1.2d)
                {
                    valleys++;
                    valleySpeeds.Add(prevSpeed[i]);

                    var segIndex = robot.CurrentSegment?.Index ?? -1;
                    var margin = robot.GrantedThroughSegment - segIndex;

                    if (margin <= 0)
                    {
                        valleyAtGrantEdge++;
                    }
                    else
                    {
                        valleyGeomLimited++;
                    }

                    if (samples.Count < 12)
                    {
                        samples.Add((
                            prevSpeed[i], segIndex, robot.GrantedThroughSegment,
                            traffic.Agents.ElementAt(i).LastReason ?? "(空)"));
                    }
                }

                prevDelta[i] = delta;
                prevSpeed[i] = speed;
            }
        }

        Console.WriteLine($"  速度锯齿（降转升的局部极小，谷底 0.05~1.2 m/s）次数：{valleys}");
        if (valleys > 0)
        {
            valleySpeeds.Sort();
            Console.WriteLine(
                $"    谷底速度 中位 {valleySpeeds[valleySpeeds.Count / 2]:F3} m/s"
                + $" · 最小 {valleySpeeds[0]:F3} · 最大 {valleySpeeds[^1]:F3}");
            Console.WriteLine(
                $"    授权余量 ≤0（制动目标卡在授权边界）{valleyAtGrantEdge} 次"
                + $"（{valleyAtGrantEdge / (double)valleys:P1}）");
            Console.WriteLine(
                $"    授权余量 >0（几何/预约限速所致）{valleyGeomLimited} 次"
                + $"（{valleyGeomLimited / (double)valleys:P1}）");
            Console.WriteLine();
            Console.WriteLine("  样本：");
            foreach (var s in samples)
            {
                Console.WriteLine(
                    $"    谷底 {s.Speed:F3} m/s · 段 {s.SegIndex} · 授权到 {s.Granted}"
                    + $"（余量 {s.Granted - s.SegIndex}）· 原因={s.Reason}");
            }
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    /// <summary>
    /// 甲：<b>无他车干扰</b>下的同向直路连续性。
    /// <para>
    /// 隔离他车因素后，若仍有速度下陷，则「走走停停」与交通无关，
    /// 纯粹来自段门控 + 制动目标的重算时机。
    /// </para>
    /// </summary>
    private static void SectionStraightOnly()
    {
        Console.WriteLine("--- 甲、单车同向直路（无他车，排除交通因素）---");

        var map = GridObstacleMap.From(Grid);
        var chain = new ContractChainExtender(Grid, map);

        using var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        robot.NavigateTo(new GridPoint(27, 15));

        chain.Step(new IRobot[] { robot }, Dt);
        robot.SegmentGateEnabled = true;

        Console.WriteLine($"  段切分（SegmentLengthMeters={robot.SegmentLengthMeters:F2} m，格距 {Grid.CellMeters} m）：");
        for (var i = 0; i < robot.Segments.Count; i++)
        {
            var s = robot.Segments[i];
            Console.WriteLine(
                $"    seg{i} [{s.StartMeters,6:F3}, {s.EndMeters,6:F3}) "
                + $"长{s.LengthMeters,5:F3} 转向={s.EndsInTurn} 格数={s.Cells.Count}");
        }

        Console.WriteLine();
        Console.WriteLine("  逐步速度（只在速度低于 1.0 m/s 时打印，便于看下陷）：");

        var minSpeedAfterStart = double.PositiveInfinity;
        var dips = 0;
        var lastSpeed = 0d;
        var dipAt = new List<double>();
        var prevSegmentIndex = robot.CurrentSegment?.Index ?? -1;

        for (var step = 0; step < 1400; step++)
        {
            robot.Advance(Dt);
            chain.Step(new IRobot[] { robot }, Dt);

            var speed = robot.Snapshot.SpeedMetersPerSecond;
            var seg = robot.CurrentSegment;
            var segIndex = seg?.Index ?? -1;

            // 越过段边界后即进入下一段：若速度在此刻明显低于巡航速度，说明段末有下陷。
            if (segIndex != prevSegmentIndex && segIndex > 0 && !robot.Arrived)
            {
                if (speed < 1.4d && lastSpeed < 1.4d)
                {
                    dips++;
                    dipAt.Add(speed);
                }
            }

            // 排除起步加速阶段（前 100 步），只看巡航中的速度下陷。
            if (step > 100 && !robot.Arrived && speed < 1.45d)
            {
                if (speed < minSpeedAfterStart)
                {
                    minSpeedAfterStart = speed;
                }

                if (step % 1 == 0 && speed < 1.0d && dipAt.Count < 20)
                {
                    Console.WriteLine(
                        $"    step {step,4} 速度 {speed,5:F2} 弧长 {robot.DistanceAlongMeters,6:F3} "
                        + $"段 {segIndex} 阶段={robot.Phase}");
                    dipAt.Add(-1d);
                }
            }

            lastSpeed = speed;
            prevSegmentIndex = segIndex;

            if (robot.Arrived)
            {
                Console.WriteLine($"    到达：step {step}，总弧长 {robot.DistanceAlongMeters:F3} m");
                break;
            }
        }

        var realDips = dipAt.Count(d => d >= 0);
        Console.WriteLine();
        Console.WriteLine($"  巡航期最低速度：{minSpeedAfterStart:F3} m/s（巡航 1.5 m/s）");
        Console.WriteLine($"  段边界处速度 < 1.4 m/s 的次数：{realDips}");
        if (realDips > 0)
        {
            Console.WriteLine(
                "  → 结论：无他车干扰下段边界仍有速度下陷，说明走走停停来自段门控本身，"
                + "与交通无关。");
        }
        else
        {
            Console.WriteLine("  → 结论：无他车干扰下段边界速度保持巡航，走走停停来自交通侧。");
        }
    }

    /// <summary>
    /// 乙：<b>真实交通</b>下的停车原因与前空距离。
    /// <para>
    /// 关键指标是「停车时本车前方有多少格是物理空的」——若停住时前方近十格空，
    /// 就证明停车不是几何必需，而是预约/承诺层面的过度保守。
    /// </para>
    /// </summary>
    private static void SectionTrafficLive()
    {
        Console.WriteLine("--- 乙、多车真实交通：停车原因与前空格数 ---");

        const int RobotCount = 8;
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261127) { RoamEnabled = true };
        var spawns = BuildSpawns(RobotCount);
        var robots = new List<Robot>(RobotCount);

        for (var i = 0; i < RobotCount; i++)
        {
            var robot = new Robot(i + 1, Grid, spawns[i], GridDirection.East);
            robot.SetObstacleMap(map);
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        var reasonCounts = new Dictionary<string, int>();
        var frontFreeSamples = new List<int>();
        var stalledSteps = 0;
        var steps = (int)Math.Round(20.0 / Dt);

        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            foreach (var agent in traffic.Agents)
            {
                var robot = agent.Robot;
                if (robot.Snapshot.SpeedMetersPerSecond > 1e-6d || robot.Arrived)
                {
                    continue;
                }

                stalledSteps++;
                var reason = agent.LastReason ?? "(空)";

                // 原因字符串含机器人编号（如「时段被 R03 预约」），归并掉编号便于统计。
                var key = System.Text.RegularExpressions.Regex.Replace(
                    reason, @"R\d+", "R##");
                reasonCounts[key] = reasonCounts.GetValueOrDefault(key) + 1;

                // 前方物理空格数：从当前格朝当前航向逐格检查他车真实占用。
                frontFreeSamples.Add(CountFrontFreeCells(robot, robots));
            }
        }

        Console.WriteLine($"  停住步总数：{stalledSteps}（{RobotCount} 车 × {steps} 步）");
        Console.WriteLine();
        Console.WriteLine("  停车原因分布（Top 10）：");
        foreach (var (reason, count) in reasonCounts
            .OrderByDescending(kv => kv.Value)
            .Take(10))
        {
            var share = stalledSteps == 0 ? 0d : (double)count / stalledSteps;
            Console.WriteLine($"    {share,7:P1}  {count,6}  {reason}");
        }

        if (frontFreeSamples.Count > 0)
        {
            frontFreeSamples.Sort();
            var median = frontFreeSamples[frontFreeSamples.Count / 2];
            var p90 = frontFreeSamples[(int)(frontFreeSamples.Count * 0.9)];
            var mean = frontFreeSamples.Average();
            var over5 = frontFreeSamples.Count(v => v >= 5);
            var over8 = frontFreeSamples.Count(v => v >= 8);
            var none = frontFreeSamples.Count(v => v == 0);

            Console.WriteLine();
            Console.WriteLine("  停车时「前方连续物理空格数」分布：");
            Console.WriteLine(
                $"    平均 {mean:F2} 格 · 中位 {median} 格 · P90 {p90} 格 · 最大 {frontFreeSamples[^1]} 格");
            Console.WriteLine(
                $"    完全无前空（紧贴他车）{none} 次 "
                + $"（{none / (double)frontFreeSamples.Count:P1}）");
            Console.WriteLine(
                $"    前方 ≥5 格空仍停车 {over5} 次（{over5 / (double)frontFreeSamples.Count:P1}）"
                + $" · ≥8 格空仍停车 {over8} 次（{over8 / (double)frontFreeSamples.Count:P1}）");
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    /// <summary>
    /// 统计本车沿当前航向、路径所在方向上连续的「无他车物理占用」格数。
    /// <para>
    /// 只看<b>他车真实占用</b>，不看预约/承诺——这正是为了区分
    /// 「几何必需停车」与「预约过度保守」。
    /// </para>
    /// </summary>
    private static int CountFrontFreeCells(IRobot robot, IReadOnlyList<Robot> all)
    {
        var heading = robot.Snapshot.HeadingRadians;
        var dx = (int)Math.Round(Math.Cos(heading));
        var dy = (int)Math.Round(Math.Sin(heading));

        if (dx == 0 && dy == 0)
        {
            return 0;
        }

        var occupied = new HashSet<GridPoint>();
        foreach (var other in all)
        {
            if (other.Id == robot.Id || other.Snapshot.SpeedMetersPerSecond > 1e-6d)
            {
                continue;
            }

            occupied.Add(other.CurrentCell);
        }

        var cell = robot.CurrentCell;
        var free = 0;
        for (var i = 0; i < 14; i++)
        {
            var next = new GridPoint(cell.Column + dx, cell.Row + dy);
            if (next.Column < 0 || next.Column >= Grid.Columns
                || next.Row < 0 || next.Row >= Grid.Rows)
            {
                break;
            }

            if (occupied.Contains(next))
            {
                break;
            }

            free++;
            cell = next;
        }

        return free;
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

        return pool.Take(count).ToArray();
    }
}
