using System.Drawing;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 诊断「两车同时进入同一格后卡死」。
/// <para>
/// 用户观察：十字交汇时两车车体都有一部分探进同一网格，然后僵持。
/// 期望：一车完全停在格外等待，另一车直接通过。
/// </para>
/// <para>
/// 本探针逐步记录：两车各自中心所在格、是否压入同一格、车体间距、决策速度/原因。
/// 用于判断「同时进入」到底是几何必然还是协商失效。
/// </para>
/// </summary>
internal static class SameCellDiag
{
    private static readonly double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        RunCrossing();
        Console.WriteLine();
        RunHeadOn();
    }

    /// <summary>正十字交汇：R01 东行、R02 南行，目标穿过同一格。</summary>
    private static void RunCrossing()
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = new GridObstacleMap(36, 24);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(grid, map, seed: 11) { RoamEnabled = false };
        engine.Traffic = traffic;

        // 交汇格 (15,12)。R01 从西侧东行，R02 从北侧南行。
        var r1 = NewRobot(1, new GridPoint(10, 12), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(15, 7), GridDirection.South, map);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;

        r1.NavigateTo(new GridPoint(20, 12));
        r2.NavigateTo(new GridPoint(15, 17));

        Console.WriteLine("【正十字交汇】R01 东行 (10,12)→(20,12)，R02 南行 (15,7)→(15,17)");
        Console.WriteLine("  交汇格 = (15,12)");
        Console.WriteLine($"  格宽={grid.CellMeters}m 车长={r1.PhysicalSpec.BodyLengthMeters:F4}m "
            + $"半格={grid.CellMeters / 2:F4}m");

        var steps = (int)(30d / Dt);
        var bothInSameCell = 0;
        var minCenterDist = double.PositiveInfinity;
        var minGap = double.PositiveInfinity;
        var reported = 0;

        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            var c1 = r1.CurrentCell;
            var c2 = r2.CurrentCell;
            var d = Math.Sqrt(
                Math.Pow(r1.Snapshot.XMeters - r2.Snapshot.XMeters, 2)
                + Math.Pow(r1.Snapshot.YMeters - r2.Snapshot.YMeters, 2));
            minCenterDist = Math.Min(minCenterDist, d);

            var gap = FootprintGeometry.Distance(
                    new PointF((float)r1.Snapshot.XMeters, (float)r1.Snapshot.YMeters),
                    r1.PhysicalSpec.HalfLengthMeters, r1.PhysicalSpec.HalfWidthMeters,
                    r1.Snapshot.HeadingRadians,
                    new PointF((float)r2.Snapshot.XMeters, (float)r2.Snapshot.YMeters),
                    r2.PhysicalSpec.HalfLengthMeters, r2.PhysicalSpec.HalfWidthMeters,
                    r2.Snapshot.HeadingRadians)
                - r1.PhysicalSpec.SafetyMarginMeters - r2.PhysicalSpec.SafetyMarginMeters;
            minGap = Math.Min(minGap, gap);

            if (c1 == c2)
            {
                bothInSameCell++;
                if (reported < 6)
                {
                    var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
                    var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
                    Console.WriteLine(
                        $"  同格! step={i} cell=({c1.Column},{c1.Row}) "
                        + $"R01({r1.Snapshot.XMeters:F3},{r1.Snapshot.YMeters:F3}) v={r1.CurrentSpeed:F2} [{a1.LastReason}] "
                        + $"R02({r2.Snapshot.XMeters:F3},{r2.Snapshot.YMeters:F3}) v={r2.CurrentSpeed:F2} [{a2.LastReason}] "
                        + $"中心距={d:F3} 车距={gap:F3}");
                    reported++;
                }
            }
        }

        Console.WriteLine($"  两车中心同格的步数 = {bothInSameCell}");
        Console.WriteLine($"  最小中心距 = {minCenterDist:F3} m（安全要求 > {r1.PhysicalSpec.SafetyMarginMeters * 2:F2} m）");
        Console.WriteLine($"  最小车体净距 = {minGap:F3} m（< 0 表示车体已相交）");
        Console.WriteLine($"  到达：R01={r1.Arrived} R02={r2.Arrived}");
    }

    /// <summary>相向直行：两车在同一行正面相遇。</summary>
    private static void RunHeadOn()
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = new GridObstacleMap(36, 24);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(grid, map, seed: 7) { RoamEnabled = false };
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(8, 12), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(18, 12), GridDirection.West, map);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;

        r1.NavigateTo(new GridPoint(22, 12));
        r2.NavigateTo(new GridPoint(4, 12));

        Console.WriteLine("【相向直行】R01 东行 (8,12)→(22,12)，R02 西行 (18,12)→(4,12)");

        var steps = (int)(40d / Dt);
        var minCenterDist = double.PositiveInfinity;
        var minGap = double.PositiveInfinity;
        var bothInSameCell = 0;
        var reported = 0;

        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            if (r1.CurrentCell == r2.CurrentCell)
            {
                bothInSameCell++;
            }

            var d = Math.Sqrt(
                Math.Pow(r1.Snapshot.XMeters - r2.Snapshot.XMeters, 2)
                + Math.Pow(r1.Snapshot.YMeters - r2.Snapshot.YMeters, 2));
            minCenterDist = Math.Min(minCenterDist, d);

            var gap = FootprintGeometry.Distance(
                    new PointF((float)r1.Snapshot.XMeters, (float)r1.Snapshot.YMeters),
                    r1.PhysicalSpec.HalfLengthMeters, r1.PhysicalSpec.HalfWidthMeters,
                    r1.Snapshot.HeadingRadians,
                    new PointF((float)r2.Snapshot.XMeters, (float)r2.Snapshot.YMeters),
                    r2.PhysicalSpec.HalfLengthMeters, r2.PhysicalSpec.HalfWidthMeters,
                    r2.Snapshot.HeadingRadians)
                - r1.PhysicalSpec.SafetyMarginMeters - r2.PhysicalSpec.SafetyMarginMeters;
            minGap = Math.Min(minGap, gap);

            // 两车贴近时打印现场，看僵持时发生了什么。
            if (gap < grid.CellMeters * 1.5d && reported < 14 && i % 50 == 0)
            {
                var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
                var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
                Console.WriteLine(
                    $"  step={i,5} "
                    + $"R01({r1.CurrentCell.Column},{r1.CurrentCell.Row}) "
                    + $"({r1.Snapshot.XMeters:F3},{r1.Snapshot.YMeters:F3}) v={r1.CurrentSpeed:F2} [{a1.LastReason}] | "
                    + $"R02({r2.CurrentCell.Column},{r2.CurrentCell.Row}) "
                    + $"({r2.Snapshot.XMeters:F3},{r2.Snapshot.YMeters:F3}) v={r2.CurrentSpeed:F2} [{a2.LastReason}] "
                    + $"净距={gap:F3} "
                    + $"| R01: seg={r1.CurrentSegment?.Index.ToString() ?? "-"}/grant={r1.GrantedThroughSegment} "
                    + $"gate={r1.SegmentGateEnabled} granted={r1.IsSegmentGranted} "
                    + $"wait={a1.WaitSteps} yld={a1.YieldCooldownSteps} cap={r1.Arrived}");
                reported++;
            }
        }

        Console.WriteLine($"  两车中心同格的步数 = {bothInSameCell}");
        Console.WriteLine($"  最小中心距 = {minCenterDist:F3} m");
        Console.WriteLine($"  最小车体净距 = {minGap:F3} m（< 0 表示车体已相交）");
        Console.WriteLine($"  到达：R01={r1.Arrived} R02={r2.Arrived}");
    }

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, GridDefinition.Default, start, heading)
        {
            Pathfinder = new AStarPathfinder(),
        };
        robot.SetObstacleMap(map);
        return robot;
    }
}
