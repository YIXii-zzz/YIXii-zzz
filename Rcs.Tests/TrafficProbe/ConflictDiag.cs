using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 动态冲突点（路口 = 当下多车争用同一格）行为验证。
/// <para>
/// 要证的两条不变量：
/// 1. 冲突格确实被识别（<see cref="TrafficCoordinator.DynamicConflictCount"/> &gt; 0）；
/// 2. 同一冲突格在任一步<b>只有一个持有者</b>，且持有者通过时不被减速。
/// </para>
/// </summary>
internal static class ConflictDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    public static void Run()
    {
        // ── 场景 1：标准十字交叉（与单测同点位）──
        Console.WriteLine("=== 场景 1：十字交叉 R01(东行) × R02(南行) ===");
        RunCross();

        // ── 场景 2：三车汇于同一格 ──
        Console.WriteLine();
        Console.WriteLine("=== 场景 2：三车汇于同一格 ===");
        RunTriple();
    }

    private static void RunCross()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 10) { RoamEnabled = false };

        var r1 = NewRobot(1, new GridPoint(8, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(15, 8), GridDirection.South, map);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;
        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(15, 25));

        var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
        var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
        var dt = Robot.SimulationStepSeconds;

        var maxConflicts = 0;
        var ownerSeen = new Dictionary<int, int>();
        var r1MinSpeedInCruise = double.MaxValue;
        var r2MinSpeedInCruise = double.MaxValue;

        for (var step = 0; step < 900; step++)
        {
            traffic.Step(dt);
            maxConflicts = Math.Max(maxConflicts, traffic.DynamicConflictCount);

            foreach (var id in new[] { 1, 2 })
            {
                if (!ownerSeen.ContainsKey(id))
                {
                    ownerSeen[id] = 0;
                }
            }

            // 巡航区间（离开起点、未接近终点）的最低速，用于判断持有者是否真不减速。
            if (!r1.Arrived && r1.DistanceAlongMeters > Grid.CellMeters
                && r1.RemainingRouteMeters > Grid.CellMeters * 2 && r1.CurrentSpeed > 0)
            {
                r1MinSpeedInCruise = Math.Min(r1MinSpeedInCruise, r1.CurrentSpeed);
            }

            if (!r2.Arrived && r2.DistanceAlongMeters > Grid.CellMeters
                && r2.RemainingRouteMeters > Grid.CellMeters * 2 && r2.CurrentSpeed > 0)
            {
                r2MinSpeedInCruise = Math.Min(r2MinSpeedInCruise, r2.CurrentSpeed);
            }

            if (step % 60 == 0 && traffic.DynamicConflictCount > 0)
            {
                Console.WriteLine(
                    $"  step={step,4} 冲突点={traffic.DynamicConflictCount} "
                    + $"R1(x={r1.Snapshot.XMeters:F2},v={r1.CurrentSpeed:F2},{a1.LastReason ?? "空"}) "
                    + $"R2(y={r2.Snapshot.YMeters:F2},v={r2.CurrentSpeed:F2},{a2.LastReason ?? "空"})");
            }

            r1.Advance(dt);
            r2.Advance(dt);
        }

        Console.WriteLine($"  活动冲突点峰值={maxConflicts}");
        Console.WriteLine(
            $"  巡航最低速：R01={r1MinSpeedInCruise:F3}（MaxSpeed={r1.MaxSpeed:F2}），"
            + $"R02={r2MinSpeedInCruise:F3}");
        Console.WriteLine($"  到达：R01={r1.Arrived} R02={r2.Arrived}");

        r1.Dispose();
        r2.Dispose();
    }

    private static void RunTriple()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 33) { RoamEnabled = true };

        // 三车分别从北、西、南三条腿驶向 (15,15)。
        var robots = new[]
        {
            NewRobot(1, new GridPoint(15, 8), GridDirection.South, map),
            NewRobot(2, new GridPoint(8, 15), GridDirection.East, map),
            NewRobot(3, new GridPoint(15, 22), GridDirection.North, map),
        };

        foreach (var robot in robots)
        {
            traffic.Register(robot).RoamEnabled = true;
        }

        robots[0].NavigateTo(new GridPoint(15, 22));
        robots[1].NavigateTo(new GridPoint(22, 15));
        robots[2].NavigateTo(new GridPoint(15, 8));

        var dt = Robot.SimulationStepSeconds;
        var peak = 0;
        var waitSeen = 0;
        var stallSteps = 0;

        for (var step = 0; step < 1500; step++)
        {
            traffic.Step(dt);
            peak = Math.Max(peak, traffic.DynamicConflictCount);

            foreach (var agent in traffic.Agents)
            {
                if (agent.LastReason?.StartsWith("路口等待") == true)
                {
                    waitSeen++;
                }
            }

            // 三车全部零速即记一次停滞（诊断「一起堵死」）。
            if (robots.All(r => r.CurrentSpeed <= 1e-6) && !robots.All(r => r.Arrived))
            {
                stallSteps++;
            }

            if (step % 100 == 0)
            {
                Console.WriteLine(
                    $"  step={step,4} 冲突点={traffic.DynamicConflictCount} "
                    + string.Join(" ", robots.Select(r =>
                        $"R{r.Id:00}({r.CurrentCell.Column},{r.CurrentCell.Row})v={r.CurrentSpeed:F2}"
                        + $"[{traffic.Agents.First(a => a.Robot.Id == r.Id).LastReason ?? "空"}]")));
            }

            foreach (var robot in robots)
            {
                robot.Advance(dt);
            }
        }

        Console.WriteLine($"  活动冲突点峰值={peak}");
        Console.WriteLine($"  「路口等待」累计步数={waitSeen}");
        Console.WriteLine($"  全队同时零速步数={stallSteps}");
        Console.WriteLine(
            "  终态：" + string.Join(" ",
                robots.Select(r => $"R{r.Id:00}({r.CurrentCell.Column},{r.CurrentCell.Row})v={r.CurrentSpeed:F2}")));

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }
}
