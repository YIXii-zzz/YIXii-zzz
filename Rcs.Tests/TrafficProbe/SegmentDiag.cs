// 临时诊断：观察段授权在「跟车」与「饥饿」两个失败场景里的实际行为。
// 用法：dotnet run --project Rcs.Tests/TrafficProbe -c Debug -- diagnose-seg

using System.Text;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

internal static class SegmentDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        Console.WriteLine("=== A. 跟车场景（前车静止当障碍）===");
        FollowCase();

        Console.WriteLine();
        Console.WriteLine("=== B. 饥饿场景（窄通道相向）===");
        StarveCase();

        Console.WriteLine();
        Console.WriteLine("=== C. 重规划受预算约束（与失败测试逐参数一致）===");
        ReplanBudgetCase();
    }

    // 与 TrafficCoordinationTests.重规划受预算约束 逐参数一致：
    // seed=7、双车 RoamEnabled=true、traffic.RoamEnabled=true、9000 步。
    private static void ReplanBudgetCase()
    {
        var map = GridObstacleMap.From(Grid);
        for (var row = 0; row < Grid.Rows; row++)
        {
            if (row != 15)
            {
                map.SetBlocked(new GridPoint(15, row));
            }
        }

        var traffic = new TrafficCoordinator(Grid, map, seed: 7);
        var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(25, 15), GridDirection.West, map);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(5, 15));

        var agentOf = (int id) => traffic.Agents.First(a => a.Robot.Id == id);
        var steps = (int)(90d / Dt);

        // ── 双持检测（只读，不改任何调度行为）────────────────────────────
        // 不变量：同一格在同一时刻最多只有一个 Held 持有者。
        // 每次检查都发生在 Step 之后（即本步全部裁决已落盘）。
        var firstDualHold = null as DualHold;
        var dualHoldCount = 0;

        // 「冻死」判据：两车都停住、且互不相让，连续够多步没有任何一方产生位移。
        var frozenStreak = 0;
        var firstFreezeStep = -1;
        var freezeSnapshot = null as string;
        var prevCell1 = r1.CurrentCell;
        var prevCell2 = r2.CurrentCell;

        // 补充量化：验证「退化段导致互等判据失明」与「WaitSteps 锯齿到不了饥饿阈值」两条假设。
        var degenerateSteps = 0;   // 段内没有「可前进的下一格」的步数（HeldBlocksMotionOf 会直接返回 false）
        var maxWait1 = 0;
        var maxWait2 = 0;
        var sawDeadlockThreshold1 = false;
        var sawStarveThreshold1 = false;

        // 仲裁触发计数：LastArbitration 每次变化即一次裁决，用来验证「互等判据失明导致
        // 仲裁几乎不触发」这条假设。同样只读。
        var arbitrationEvents = 0;
        var lastArbitrationText = traffic.LastArbitration;
        var retreatEvents = 0;
        var wasRetreating1 = false;
        var wasRetreating2 = false;

        // 退化残段：段 0 长度远小于一格且段末要求转向。
        // 这是「位置不在格心 + 路径首点=当前位置」共用的产物，用来验证
        // 「残段把车锁死在 along≈0、连 1.4 cm 都走不了」这条假设。
        var stubFirstStep = -1;
        var stubOffset = 0d;
        var stubMaxCompleted1 = 0;
        var stubSteps = 0;
        var stubReasonCounts = new Dictionary<string, int>();
        var stubAlongAdvanced = false;
        var stubAlongStart = -1d;

        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            // ── 双持扫描 ──
            var byCell = new Dictionary<GridPoint, List<Reservation>>();
            foreach (var entry in traffic.SpaceTime.Snapshot())
            {
                if (!entry.IsHeld)
                {
                    continue;
                }

                if (!byCell.TryGetValue(entry.Cell, out var owners))
                {
                    owners = new List<Reservation>(2);
                    byCell[entry.Cell] = owners;
                }

                owners.Add(entry);
            }

            foreach (var (cell, owners) in byCell)
            {
                var distinct = owners.Select(o => o.RobotId).Distinct().ToList();
                if (distinct.Count < 2)
                {
                    continue;
                }

                dualHoldCount++;
                if (firstDualHold is null)
                {
                    firstDualHold = new DualHold(
                        i,
                        cell,
                        owners.ToList(),
                        DescribeSegmentOf(r1, cell),
                        DescribeSegmentOf(r2, cell),
                        agentOf(r1.Id).WaitTenureSteps,
                        agentOf(r2.Id).WaitTenureSteps,
                        traffic.LastArbitration);
                }

                break;
            }

            // ── 冻死扫描 ──
            var c1 = r1.CurrentCell;
            var c2 = r2.CurrentCell;
            var bothStalled = c1 == prevCell1 && c2 == prevCell2
                && r1.CurrentSpeed <= 1e-6 && r2.CurrentSpeed <= 1e-6;
            frozenStreak = bothStalled ? frozenStreak + 1 : 0;
            if (frozenStreak >= 300 && firstFreezeStep < 0)
            {
                firstFreezeStep = i - frozenStreak + 1;
                freezeSnapshot = CaptureFreeze(i, r1, r2, agentOf(r1.Id), agentOf(r2.Id), traffic);
            }

            prevCell1 = c1;
            prevCell2 = c2;

            // 退化段检测：段内找不到「当前格之后的下一格」→ HeldBlocksMotionOf 必然返回 false。
            if (HasNoForwardCell(r1))
            {
                degenerateSteps++;
            }

            var v1 = agentOf(r1.Id).WaitSteps;
            var v2 = agentOf(r2.Id).WaitSteps;
            maxWait1 = Math.Max(maxWait1, v1);
            maxWait2 = Math.Max(maxWait2, v2);
            sawDeadlockThreshold1 |= v1 >= 150;
            sawStarveThreshold1 |= v1 >= 600;

            // 仲裁触发：LastArbitration 文本变化即一次裁决。
            if (traffic.LastArbitration != lastArbitrationText)
            {
                arbitrationEvents++;
                lastArbitrationText = traffic.LastArbitration;
            }

            // 后退触发：IsRetreating 上升沿。分级让行的第二级才后退。
            var retreating1 = r1.IsRetreating;
            var retreating2 = r2.IsRetreating;
            if (retreating1 && !wasRetreating1)
            {
                retreatEvents++;
            }

            if (retreating2 && !wasRetreating2)
            {
                retreatEvents++;
            }

            wasRetreating1 = retreating1;
            wasRetreating2 = retreating2;

            // 退化残段量化：段 0 极短（< 0.05 m）且标记需转向。
            var seg0 = r1.Segments.Count > 0 ? r1.Segments[0] : (MotionSegment?)null;
            if (seg0 is { } s0 && s0.LengthMeters < 0.05d && s0.EndsInTurn)
            {
                stubSteps++;
                if (stubFirstStep < 0)
                {
                    stubFirstStep = i;
                    stubOffset = r1.DistanceAlongMeters;
                }

                stubMaxCompleted1 = Math.Max(stubMaxCompleted1, r1.CompletedSegmentCount);

                // 残段期间 along 是否曾经推进过（用来证明「锁死在段起点」）。
                if (stubAlongStart < 0)
                {
                    stubAlongStart = r1.DistanceAlongMeters;
                }
                else if (r1.DistanceAlongMeters > stubAlongStart + 1e-6)
                {
                    stubAlongAdvanced = true;
                }

                var why = agentOf(r1.Id).LastReason ?? "(null)";
                var key = why.Split(' ')[0];
                stubReasonCounts[key] = stubReasonCounts.TryGetValue(key, out var n) ? n + 1 : 1;
            }

            if (i % 500 == 0 || i == steps - 1)
            {
                var a1 = agentOf(r1.Id);
                var a2 = agentOf(r2.Id);
                Console.WriteLine(
                    $"step={i,5} "
                    + $"R01 pos=({r1.CurrentCell.Column},{r1.CurrentCell.Row}) seg={(r1.CurrentSegment?.Index.ToString() ?? "-")} "
                    + $"g={r1.IsSegmentGranted} held=[{string.Join(",", traffic.SpaceTime.HeldSegmentsOf(r1.Id))}] "
                    + $"wait={a1.WaitSteps,4} ten={a1.WaitTenureSteps,4} rp={a1.ConsecutiveReplans} v={r1.Snapshot.SpeedMetersPerSecond:F3} "
                    + $"rem={r1.RemainingRouteMeters:F1} why={a1.LastReason ?? "-"} "
                    + $"| R02 pos=({r2.CurrentCell.Column},{r2.CurrentCell.Row}) seg={(r2.CurrentSegment?.Index.ToString() ?? "-")} "
                    + $"g={r2.IsSegmentGranted} held=[{string.Join(",", traffic.SpaceTime.HeldSegmentsOf(r2.Id))}] "
                    + $"wait={a2.WaitSteps,4} ten={a2.WaitTenureSteps,4} rp={a2.ConsecutiveReplans} v={r2.Snapshot.SpeedMetersPerSecond:F3} "
                    + $"rem={r2.RemainingRouteMeters:F1} why={a2.LastReason ?? "-"}");
            }
        }

        var f1 = agentOf(r1.Id);
        var f2 = agentOf(r2.Id);
        Console.WriteLine(
            $"END R01 rem={r1.RemainingRouteMeters:F2} v={r1.Snapshot.SpeedMetersPerSecond:F3} "
            + $"maxWait={f1.WaitSteps} rp={f1.ConsecutiveReplans} "
            + $"| R02 rem={r2.RemainingRouteMeters:F2} v={r2.Snapshot.SpeedMetersPerSecond:F3} "
            + $"maxWait={f2.WaitSteps} rp={f2.ConsecutiveReplans}");
        DumpRoute("R01", r1);
        DumpRoute("R02", r2);

        ReportDualHold(firstDualHold, dualHoldCount, firstFreezeStep);
        Console.WriteLine(
            $"[QUANT] degenerateSteps={degenerateSteps}/{steps} "
            + $"maxWait R01={maxWait1} R02={maxWait2} "
            + $"R01 sawDeadlock150={sawDeadlockThreshold1} sawStarve600={sawStarveThreshold1} "
            + $"arbitrationEvents={arbitrationEvents} retreatEvents={retreatEvents}");
        Console.WriteLine(
            $"[STUB] R01 seg0DegenerateSteps={stubSteps} "
            + $"firstStep={stubFirstStep} alongThen={stubOffset:F4} "
            + $"maxCompletedDuring={stubMaxCompleted1} alongAdvanced={stubAlongAdvanced}");
        foreach (var (key, count) in stubReasonCounts.OrderByDescending(kv => kv.Value))
        {
            Console.WriteLine($"[STUB-REASON] {key} x{count}");
        }
        if (freezeSnapshot is not null)
        {
            Console.WriteLine(freezeSnapshot);
            var snapPath = Path.Combine(
                Path.GetDirectoryName(typeof(SegmentDiag).Assembly.Location)!, "seg-freeze.txt");
            File.WriteAllText(snapPath, freezeSnapshot, new UTF8Encoding(false));
            Console.WriteLine($"freeze snapshot -> {snapPath}");
        }

        r1.Dispose();
        r2.Dispose();
    }

    /// <summary>冻死瞬间的只读状态快照，用于判断到底卡在哪个判据上。</summary>
    private static string CaptureFreeze(
        int step, Robot r1, Robot r2, TrafficAgent a1, TrafficAgent a2, TrafficCoordinator traffic)
    {
        var sb = new StringBuilder();
        sb.AppendLine("# 冻死瞬间状态快照");
        sb.AppendLine($"step={step}");
        AppendOne(sb, "R01", r1, a1, traffic);
        AppendOne(sb, "R02", r2, a2, traffic);
        return sb.ToString();
    }

    private static void AppendOne(StringBuilder sb, string tag, Robot robot, TrafficAgent agent, TrafficCoordinator traffic)
    {
        var snap = robot.Snapshot;
        var seg = robot.CurrentSegment;
        sb.AppendLine($"[{tag}]");
        sb.AppendLine($"  cell=({robot.CurrentCell.Column},{robot.CurrentCell.Row}) headingRad={snap.HeadingRadians:F4}");
        sb.AppendLine($"  pos=({snap.XMeters:F3},{snap.YMeters:F3}) v={snap.SpeedMetersPerSecond:F4}");
        sb.AppendLine($"  phase: rotating={robot.IsRotatingNow} retreating={robot.IsRetreating} stopped={robot.IsStopped}");
        sb.AppendLine($"  gate={robot.SegmentGateEnabled} granted={robot.IsSegmentGranted} thru={robot.GrantedThroughSegment}");
        sb.AppendLine($"  activeSeg={seg?.Index.ToString() ?? "-"} turn={seg?.EndsInTurn.ToString() ?? "-"} "
            + $"along={robot.DistanceAlongMeters:F4} range=[{seg?.StartMeters:F4},{seg?.EndMeters:F4})");
        sb.AppendLine($"  completed={robot.CompletedSegmentCount} remaining={robot.RemainingRouteMeters:F3}");
        sb.AppendLine($"  reason={agent.LastReason ?? "-"} wait={agent.WaitSteps} tenure={agent.WaitTenureSteps} "
            + $"yieldCooldown={agent.YieldCooldownSteps} escalations={agent.YieldEscalations}");
        sb.AppendLine($"  heldSegments=[{string.Join(",", traffic.SpaceTime.HeldSegmentsOf(robot.Id))}]");

        // 下一格（段内当前格之后第一格）当前被谁预约/持有——这是「我为什么过不去」的直接答案。
        var cells = seg?.Cells;
        if (cells is { Count: > 0 })
        {
            var current = robot.CurrentCell;
            var next = cells[^1];
            for (var i = 0; i < cells.Count - 1; i++)
            {
                if (cells[i] == current)
                {
                    next = cells[i + 1];
                    break;
                }
            }

            sb.AppendLine($"  nextCell=({next.Column},{next.Row})");
            foreach (var entry in traffic.SpaceTime.Of(next))
            {
                sb.AppendLine($"    reservation R{entry.RobotId:00} held={entry.IsHeld} seg={entry.HeldSegment} "
                    + $"window=[{entry.StartSeconds:F2},{entry.EndSeconds:F2}) priority={entry.Priority}");
            }
        }
    }

    /// <summary>
    /// 段内是否存在「当前格之后的第一格」。没有意味着该段退化成单格（长度≈0），
    /// <c>HeldBlocksMotionOf</c> 会因 <c>nextCell == current</c> 直接返回 false。
    /// </summary>
    private static bool HasNoForwardCell(Robot robot)
    {
        var cells = robot.CurrentSegment?.Cells;
        if (cells is not { Count: > 0 })
        {
            return false;
        }

        var current = robot.CurrentCell;
        for (var i = 0; i < cells.Count - 1; i++)
        {
            if (cells[i] == current)
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>一次「同格双持」观测。</summary>
    private sealed record DualHold(
        int Step,
        GridPoint Cell,
        IReadOnlyList<Reservation> Owners,
        string SegmentOfR1,
        string SegmentOfR2,
        int TenureR1,
        int TenureR2,
        string? LastArbitration);

    /// <summary>该格落在哪个机器人哪一段里（只读查询，找不到返回 <c>-</c>）。</summary>
    private static string DescribeSegmentOf(Robot robot, GridPoint cell)
    {
        foreach (var seg in robot.Segments)
        {
            if (seg.Cells.Contains(cell))
            {
                return $"seg{seg.Index}(turn={seg.EndsInTurn})";
            }
        }

        return "-";
    }

    /// <summary>
    /// 输出双持诊断结论到 UTF-8 文件（终端中文会乱码，且这份结论要留档比对）。
    /// </summary>
    private static void ReportDualHold(DualHold? first, int occurrences, int firstFreezeStep)
    {
        var sb = new StringBuilder();
        sb.AppendLine("# 双持最小判定实验结果（Scenario C：重规划受预算约束参数）");
        sb.AppendLine();

        if (first is null)
        {
            sb.AppendLine("[结论] 全程未观测到同格双持。假设「饥饿兜底抢占造成双持」被否证。");
        }
        else
        {
            sb.AppendLine($"[结论] 观测到同格双持，首次发生在 step={first.Step}，格=({first.Cell.Column},{first.Cell.Row})");
            sb.AppendLine($"        双持持有者条数={first.Owners.Count}");
            foreach (var owner in first.Owners)
            {
                sb.AppendLine(
                    $"        · R{owner.RobotId:00} 段={owner.HeldSegment} "
                    + $"priority(tenure)={owner.Priority} 时间窗=[{owner.StartSeconds:F2},{owner.EndSeconds:F2})");
            }

            sb.AppendLine($"        该格的所属段：R01={first.SegmentOfR1} R02={first.SegmentOfR2}");
            sb.AppendLine($"        首次双持时的等待资历：R01={first.TenureR1} R02={first.TenureR2}（抢占阈值 {TrafficAgent.TenureGrantSteps}）");
            sb.AppendLine($"        首次双持时最近一次仲裁：{first.LastArbitration ?? "-"}");
            sb.AppendLine($"        全程双持观测次数（步数计）：{occurrences}");
        }

        sb.AppendLine();
        if (firstFreezeStep < 0)
        {
            sb.AppendLine("[冻死] 全程未出现「双方连续 300 步零位移」。");
        }
        else
        {
            sb.AppendLine($"[冻死] 首次互相冻死 step={firstFreezeStep}");
        }

        sb.AppendLine();
        if (first is not null && firstFreezeStep >= 0)
        {
            var delta = firstFreezeStep - first.Step;
            sb.AppendLine(
                delta > 0
                    ? $"[因果] 双持早于冻死 {delta} 步 → 双持可视为冻死的直接前置条件。"
                    : "[因果] 双持不早于冻死 → 双持不是根因，需另找机制。");
        }

        var path = Path.Combine(
            Path.GetDirectoryName(typeof(SegmentDiag).Assembly.Location)!, "seg-dualhold.txt");
        File.WriteAllText(path, sb.ToString(), new UTF8Encoding(false));
        Console.WriteLine($"dual-hold report -> {path}");
    }

    private static void DumpRoute(string tag, Robot robot)
    {
        var snap = robot.Snapshot;
        Console.WriteLine(
            $"{tag} cell=({robot.CurrentCell.Column},{robot.CurrentCell.Row}) heading={robot.Heading} "
            + $"headingRad={snap.HeadingRadians:F4} along={robot.DistanceAlongMeters:F3} "
            + $"activeSeg={robot.CurrentSegment?.Index.ToString() ?? "-"} "
            + $"grantedThru={robot.GrantedThroughSegment} completed={robot.CompletedSegmentCount} "
            + $"dest={robot.NavigationDestination?.ToString() ?? "-"}");
        foreach (var seg in robot.Segments)
        {
            var cells = string.Join(" ", seg.Cells.Select(c => $"({c.Column},{c.Row})"));
            Console.WriteLine(
                $"  {tag} seg={seg.Index} v{seg.FirstVertex}..{seg.LastVertex} "
                + $"[{seg.StartMeters:F2},{seg.EndMeters:F2}) turn={seg.EndsInTurn} cells={cells}");
        }
    }

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    private static void FollowCase()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 1) { RoamEnabled = false };

        var leader = NewRobot(1, new GridPoint(20, 15), GridDirection.East, map);
        var follower = NewRobot(2, new GridPoint(5, 15), GridDirection.East, map);
        traffic.Register(leader).RoamEnabled = false;
        traffic.Register(follower).RoamEnabled = false;

        follower.NavigateTo(new GridPoint(28, 15));
        leader.ResetRoute();

        var agentOf = (int id) => traffic.Agents.First(a => a.Robot.Id == id);

        for (var i = 0; i < 800; i++)
        {
            var before = follower.Snapshot.SpeedMetersPerSecond;
            traffic.Step(Dt);
            follower.Advance(Dt);
            var after = follower.Snapshot.SpeedMetersPerSecond;

            if ((i >= 450 && i <= 470) || Math.Abs(after - before) > 0.06 || i % 100 == 0)
            {
                var fa = agentOf(follower.Id);
                var seg = follower.CurrentSegment;
                Console.WriteLine(
                    $"step={i,4} v={before:F4}->{after:F4} "
                    + $"seg={(seg?.Index.ToString() ?? "-")} sStart={seg?.StartMeters:F4} sEnd={seg?.EndMeters:F4} "
                    + $"along={follower.DistanceAlongMeters:F4} turns={seg?.EndsInTurn} "
                    + $"granted={follower.IsSegmentGranted} thru={follower.GrantedThroughSegment} "
                    + $"gate={follower.SegmentGateEnabled} completed={follower.CompletedSegmentCount} "
                    + $"held={string.Join(",", traffic.SpaceTime.HeldSegmentsOf(follower.Id))} "
                    + $"reason={fa.LastReason ?? "-"}");
            }
        }

        leader.Dispose();
        follower.Dispose();
    }

    private static void StarveCase()
    {
        var map = GridObstacleMap.From(Grid);
        for (var row = 0; row < Grid.Rows; row++)
        {
            if (row != 15)
            {
                map.SetBlocked(new GridPoint(15, row));
            }
        }

        var traffic = new TrafficCoordinator(Grid, map, seed: 5) { RoamEnabled = false };
        var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(25, 15), GridDirection.West, map);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;

        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(5, 15));

        var agentOf = (int id) => traffic.Agents.First(a => a.Robot.Id == id);

        for (var i = 0; i < 1200; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            if (i % 100 == 0)
            {
                var a1 = agentOf(r1.Id);
                var a2 = agentOf(r2.Id);
                Console.WriteLine(
                    $"step={i,4} "
                    + $"R01 seg={(r1.CurrentSegment?.Index.ToString() ?? "-")} g={r1.IsSegmentGranted} "
                    + $"held=[{string.Join(",", traffic.SpaceTime.HeldSegmentsOf(r1.Id))}] "
                    + $"wait={a1.WaitSteps,4} ten={a1.WaitTenureSteps,4} v={r1.Snapshot.SpeedMetersPerSecond:F3} "
                    + $"| R02 seg={(r2.CurrentSegment?.Index.ToString() ?? "-")} g={r2.IsSegmentGranted} "
                    + $"held=[{string.Join(",", traffic.SpaceTime.HeldSegmentsOf(r2.Id))}] "
                    + $"wait={a2.WaitSteps,4} ten={a2.WaitTenureSteps,4} v={r2.Snapshot.SpeedMetersPerSecond:F3} "
                    + $"| heldTotal={traffic.SpaceTime.HeldCount}");
            }
        }

        Console.WriteLine($"R01 maxWait={agentOf(r1.Id).WaitSteps} R02 maxWait={agentOf(r2.Id).WaitSteps}");
        r1.Dispose();
        r2.Dispose();
    }
}
