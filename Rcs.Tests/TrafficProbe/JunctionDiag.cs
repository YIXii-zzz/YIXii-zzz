using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Persistence;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 路口预约机制与「accel 异常」诊断。
/// <para>
/// 回答三个问题：
/// 1. 空旷地图上到底检测出几个路口资源？（若为 0，路口预约整条链路没有输入端）
/// 2. 「预测占用」类停让发生时，两车实际相距多远？是否属于合理范围？
/// 3. R01 那种 accel（零速+未旋转+未压住）到底在干什么？
/// </para>
/// </summary>
internal static class JunctionDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    public static void Run()
    {
        Console.WriteLine("=== 1. 路口资源检测（空旷 vs 真实货架地图） ===");
        ReportDetected(GridObstacleMap.From(Grid), "30×30 空旷");

        // 用项目里真实的仓储地图文件，才能代表生产环境。
        var mapsDir = FindMapsDirectory();
        if (mapsDir is not null)
        {
            foreach (var name in new[] { "shelf-warehouse.json", "cross-junction.json" })
            {
                var path = Path.Combine(mapsDir, name);
                if (!File.Exists(path))
                {
                    continue;
                }

                var doc = MapFile.Load(path);
                var map = doc.ToObstacleMap();
                ReportDetected(map, name);
            }
        }

        Console.WriteLine();
        Console.WriteLine("=== 2. 预测占用停让时的实际车距分布 ===");
        ReportPredictionDistances();
    }

    private static void ReportDetected(GridObstacleMap map, string label)
    {
        var resources = TrafficResourceDetector.DetectResources(map);
        var intersections = resources.Count(r => r.Type == TrafficResourceType.Intersection);
        var corridors = resources.Count(r => r.Type == TrafficResourceType.NarrowCorridor);
        var turns = resources.Count(r => r.Type == TrafficResourceType.TurnZone);
        var coverage = resources.Sum(r => r.Cells.Count);

        Console.WriteLine(
            $"  {label,-14} 总资源={resources.Count,4}  路口={intersections,3}  "
            + $"窄通道={corridors,3}  拐角={turns,3}  覆盖格={coverage,4}/{map.Columns * map.Rows}");
    }

    /// <summary>
    /// 让两车正交交叉，记录「预测占用」触发时冲突点离本车多远。
    /// </summary>
    private static void ReportPredictionDistances()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 21) { RoamEnabled = false };

        var r1 = new Robot(1, Grid, new GridPoint(8, 15), GridDirection.East);
        var r2 = new Robot(2, Grid, new GridPoint(15, 8), GridDirection.South);
        r1.SetObstacleMap(map);
        r2.SetObstacleMap(map);
        r1.Pathfinder = new AStarPathfinder();
        r2.Pathfinder = new AStarPathfinder();
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;

        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(15, 25));

        var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
        var a2 = traffic.Agents.First(a => a.Robot.Id == 2);

        var dt = Robot.SimulationStepSeconds;
        var buckets = new Dictionary<string, int>();
        var speedsAtConflict = new Dictionary<int, List<double>>();

        for (var step = 0; step < 1200; step++)
        {
            traffic.Step(dt);

            foreach (var (agent, robot) in new[] { (a1, (IRobot)r1), (a2, (IRobot)r2) })
            {
                var reason = agent.LastReason;
                if (reason is null)
                {
                    continue;
                }

                // 只统计「预测占用 / 时间窗冲突」，归到「目测车距」分桶（格）。
                var kind = reason.StartsWith("预测占用") ? "预测占用"
                    : reason.StartsWith("时间窗冲突") ? "时间窗冲突"
                    : "其他";
                if (kind == "其他")
                {
                    continue;
                }

                var gap = TwoCarGap(r1, r2) / Grid.CellMeters;
                var bucket = gap < 1 ? "<1格"
                    : gap < 2 ? "1~2格"
                    : gap < 3 ? "2~3格"
                    : gap < 5 ? "3~5格"
                    : gap < 8 ? "5~8格"
                    : ">=8格";

                var key = $"{kind}|{bucket}";
                buckets[key] = buckets.GetValueOrDefault(key) + 1;

                if (!speedsAtConflict.TryGetValue(robot.Id, out var list))
                {
                    speedsAtConflict[robot.Id] = list = new List<double>();
                }

                list.Add(robot.CurrentSpeed);
            }

            r1.Advance(dt);
            r2.Advance(dt);
        }

        Console.WriteLine("  类型|车距分桶 → 步数（车距按两车车体最短距离计）");
        foreach (var (key, count) in buckets.OrderByDescending(kv => kv.Value))
        {
            Console.WriteLine($"    {key,-22} {count,6}");
        }

        Console.WriteLine();
        Console.WriteLine("  冲突发生时本车速度（均值 / 最小）：");
        foreach (var (id, speeds) in speedsAtConflict.OrderBy(kv => kv.Key))
        {
            Console.WriteLine(
                $"    R{id:00} 样本={speeds.Count,5} 均值={speeds.Average():F3} 最小={speeds.Min():F3}");
        }
    }

    private static double TwoCarGap(IRobot a, IRobot b)
    {
        var sa = a.Snapshot;
        var sb = b.Snapshot;
        return FootprintGeometry.Distance(
            new System.Drawing.PointF((float)sa.XMeters, (float)sa.YMeters),
            a.PhysicalSpec.HalfLengthMeters, a.PhysicalSpec.HalfWidthMeters, sa.HeadingRadians,
            new System.Drawing.PointF((float)sb.XMeters, (float)sb.YMeters),
            b.PhysicalSpec.HalfLengthMeters, b.PhysicalSpec.HalfWidthMeters, sb.HeadingRadians);
    }

    /// <summary>向上逐级查找仓库里的 maps 目录（探针从 bin 下运行）。</summary>
    private static string? FindMapsDirectory()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        for (var i = 0; i < 8 && dir is not null; i++)
        {
            var candidate = Path.Combine(dir.FullName, "maps");
            if (Directory.Exists(candidate) &&
                File.Exists(Path.Combine(candidate, "shelf-warehouse.json")))
            {
                return candidate;
            }

            dir = dir.Parent;
        }

        return null;
    }
}
