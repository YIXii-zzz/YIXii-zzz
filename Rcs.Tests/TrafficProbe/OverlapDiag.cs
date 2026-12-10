using System.Drawing;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 诊断「两车车体重叠（互相碾压）」。
/// <para>
/// <b>用户报告：</b>拥挤时出现两车车体互相重叠，这在底层防撞逻辑里本不该发生。
/// </para>
/// <para>
/// 本探针按 <c>MainForm</b> 的真实配置装配（只用 <see cref="TrafficCoordinator"/>，
/// 不注入 <c>ContractChainExtender</c> 的执行层几何兜底），
/// 在多车漫游中逐步核验任意两车车体是否真的相交。
/// </para>
/// </summary>
internal static class OverlapDiag
{
    private static readonly double Dt = Robot.SimulationStepSeconds;

    public static void Run(int seconds = 120, int robotCount = 16, int seed = 7)
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = BuildShelfWarehouseMap();
        var spec = RobotPhysicalSpec.ForGrid(grid);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(grid, map, seed: seed)
        {
            RoamEnabled = true,
            OneWayFlowEnabled = false,
            MetricsEnabled = true,
        };
        engine.Traffic = traffic;

        var robots = new List<Robot>();
        var starts = new[]
        {
            new GridPoint(0, 3), new GridPoint(0, 9), new GridPoint(0, 15), new GridPoint(0, 21),
        };

        for (var i = 0; i < robotCount; i++)
        {
            var start = i < starts.Length ? starts[i] : FindFreeCell(map, grid, robots, spec, i);
            if (start is null)
            {
                continue;
            }

            var robot = new Robot(i + 1, grid, start.Value, GridDirection.East)
            {
                Pathfinder = new AStarPathfinder(),
            };
            robot.SetObstacleMap(map);
            engine.Register(robot);
            traffic.Register(robot).RoamEnabled = true;
            robots.Add(robot);
        }

        Console.WriteLine($"=== 车体重叠诊断：{robots.Count} 车 · {seconds}s · seed={seed} ===");
        Console.WriteLine($"生产配置：TrafficCoordinator（未注入 ContractChainExtender 几何兜底）");
        Console.WriteLine($"车长={spec.BodyLengthMeters:F4}m 车宽={spec.BodyWidthMeters:F4}m "
            + $"边距={spec.SafetyMarginMeters:F3}m");

        var steps = (int)(seconds / Dt);
        var overlapSteps = 0;
        var overlapPairs = new Dictionary<string, int>();
        var worstDistance = double.PositiveInfinity;
        var worstPair = string.Empty;
        var reported = 0;

        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);

            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            var anyOverlap = false;
            for (var a = 0; a < robots.Count; a++)
            {
                for (var b = a + 1; b < robots.Count; b++)
                {
                    var ra = robots[a];
                    var rb = robots[b];

                    var rawDistance = FootprintGeometry.Distance(
                        new PointF((float)ra.Snapshot.XMeters, (float)ra.Snapshot.YMeters),
                        ra.PhysicalSpec.HalfLengthMeters, ra.PhysicalSpec.HalfWidthMeters,
                        ra.Snapshot.HeadingRadians,
                        new PointF((float)rb.Snapshot.XMeters, (float)rb.Snapshot.YMeters),
                        rb.PhysicalSpec.HalfLengthMeters, rb.PhysicalSpec.HalfWidthMeters,
                        rb.Snapshot.HeadingRadians);

                    if (rawDistance < worstDistance)
                    {
                        worstDistance = rawDistance;
                        worstPair = $"R{ra.Id:00}×R{rb.Id:00}";
                    }

                    // 车体真正相交 = 裸距离为 0（不含边距）。边距被突破但车体未相交不算碾压。
                    if (rawDistance <= 0d)
                    {
                        anyOverlap = true;
                        var key = $"R{ra.Id:00}×R{rb.Id:00}";
                        overlapPairs[key] = overlapPairs.TryGetValue(key, out var v) ? v + 1 : 1;

                        if (reported < 12)
                        {
                            Console.WriteLine(
                                $"  【车体相交】step={i} {key} "
                                + $"R{ra.Id:00}({ra.Snapshot.XMeters:F3},{ra.Snapshot.YMeters:F3}) "
                                + $"v={ra.CurrentSpeed:F2} arr={ra.Arrived} stop={ra.IsStopped} "
                                + $"nav={(ra.NavigationDestination is null ? "无" : "有")} | "
                                + $"R{rb.Id:00}({rb.Snapshot.XMeters:F3},{rb.Snapshot.YMeters:F3}) "
                                + $"v={rb.CurrentSpeed:F2} arr={rb.Arrived} stop={rb.IsStopped} "
                                + $"nav={(rb.NavigationDestination is null ? "无" : "有")}");
                            reported++;
                        }
                    }
                }
            }

            if (anyOverlap)
            {
                overlapSteps++;
            }
        }

        Console.WriteLine();
        Console.WriteLine($"车体相交步数 = {overlapSteps}（{overlapSteps * 100.0 / steps:F2}% 总步数）");
        Console.WriteLine($"最小车体裸距 = {worstDistance:F4} m（{worstPair}，< 0 即相交，= 0 表示贴死/重叠）");
        Console.WriteLine($"涉及的车对：{string.Join(", ", overlapPairs.Select(kv => $"{kv.Key}={kv.Value}"))}");
        Console.WriteLine($"汇总：{traffic.Metrics.Summary()}");

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    private static GridPoint? FindFreeCell(
        GridObstacleMap map,
        GridDefinition grid,
        List<Robot> robots,
        RobotPhysicalSpec spec,
        int salt)
    {
        var policy = new Rcs.Core.Navigation.ClearancePolicy(map, grid, spec);
        for (var attempt = 0; attempt < 400; attempt++)
        {
            var col = 1 + ((attempt * 7 + salt * 13) % (grid.Columns - 2));
            var row = 1 + ((attempt * 11 + salt * 5) % (grid.Rows - 2));
            var pt = new GridPoint(col, row);
            if (map.IsBlocked(pt) || !policy.CanRotateInPlace(pt))
            {
                continue;
            }

            if (robots.Any(r => r.CurrentCell == pt))
            {
                continue;
            }

            return pt;
        }

        return null;
    }

    private static GridObstacleMap BuildShelfWarehouseMap()
    {
        var map = new GridObstacleMap(36, 24);

        int[][] colBlocks =
        {
            new[] { 10, 14 },
            new[] { 17, 21 },
            new[] { 24, 28 },
            new[] { 31, 34 },
        };
        int[][] shelfPairs =
        {
            new[] { 2, 3 },
            new[] { 7, 8 },
            new[] { 12, 13 },
            new[] { 17, 18 },
            new[] { 21, 22 },
        };

        foreach (var cb in colBlocks)
        {
            foreach (var sp in shelfPairs)
            {
                map.FillRect(cb[0], sp[0], cb[1], sp[1]);
            }
        }

        return map;
    }
}
