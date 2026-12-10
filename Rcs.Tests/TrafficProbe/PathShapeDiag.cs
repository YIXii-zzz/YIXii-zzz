using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 路径形态诊断：从工作台出口到货架作业格，打印真实路径折线，
/// 对比「单向流开 / 关」两种情形，判断「先上→右→下」的真正成因。
/// </summary>
internal static class PathShapeDiag
{
    public static void Run()
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = BuildShelfWarehouseMap();

        var ws1 = WarehouseLayout.Workstations[0];
        Console.WriteLine($"WS1: Center={ws1.CenterCell}  Exit={ws1.ExitCell}");

        // 取几个确定贴货架的作业格：货架列块 [10,14]，行块 [2,3]，作业格在货架上方/下方
        var targets = new (string Name, GridPoint Cell)[]
        {
            ("货架上方 (10,1)", new GridPoint(10, 1)),
            ("货架下方 (10,4)", new GridPoint(10, 4)),
            ("中部货架上方 (10,6)", new GridPoint(10, 6)),
            ("下方货架 (10,11)", new GridPoint(10, 11)),
        };

        foreach (var oneWay in new[] { false, true })
        {
            Console.WriteLine();
            Console.WriteLine($"========== 单向流 GlobalOneWayEnabled = {oneWay} ==========");
            TrafficFlowRules.GlobalOneWayEnabled = oneWay;

            foreach (var (name, cell) in targets)
            {
                var geo = new AStarPathfinder().Search(map, ws1.ExitCell, cell);

                var spec = RobotPhysicalSpec.ForGrid(grid);
                var model = new TravelCostModel(grid, spec, 1.5, 1.5);
                var oriented = new OrientedDijkstraPathfinder();
                var timed = oriented.Search(map, new RobotState(ws1.ExitCell, GridDirection.North), cell, model);

                Console.WriteLine($"\n--- {name} → 目标 ({cell.Column},{cell.Row}) ---");
                if (geo.Found)
                {
                    Console.WriteLine($"  几何A*（{geo.Path.Length} 格）: {Describe(geo.Path)}");
                }
                else
                {
                    Console.WriteLine("  几何A*: 未找到路径");
                }

                if (timed.Found)
                {
                    var path = OrientedPathfindingResult.ExtractPath(timed.States);
                    Console.WriteLine($"  时间Dijkstra（{path.Length} 格，转弯 {OrientedPathfindingResult.CountTurns(timed.States)} 次）: {Describe(path)}");
                }
                else
                {
                    Console.WriteLine("  时间Dijkstra: 未找到路径");
                }
            }
        }

        TrafficFlowRules.GlobalOneWayEnabled = false;
    }

    /// <summary>把路径格序列压成「方向段」描述，例如 北x2 → 东x7 → 南x2。</summary>
    private static string Describe(GridPoint[] path)
    {
        if (path.Length < 2)
        {
            return "(起点即终点)";
        }

        var parts = new List<string>();
        var dir = '\0';
        var count = 0;

        for (var i = 1; i < path.Length; i++)
        {
            var dc = path[i].Column - path[i - 1].Column;
            var dr = path[i].Row - path[i - 1].Row;
            var d = (dc, dr) switch
            {
                (0, -1) => '北',
                (0, 1) => '南',
                (1, 0) => '东',
                (-1, 0) => '西',
                _ => '?',
            };

            if (d == dir)
            {
                count++;
            }
            else
            {
                if (dir != '\0')
                {
                    parts.Add($"{dir}x{count}");
                }

                dir = d;
                count = 1;
            }
        }

        parts.Add($"{dir}x{count}");
        return string.Join(" → ", parts);
    }

    private static GridObstacleMap BuildShelfWarehouseMap()
    {
        var map = new GridObstacleMap(36, 24);

        int[][] colBlocks = [[10, 14], [17, 21], [24, 28], [31, 34]];
        int[][] shelfPairs = [[2, 3], [7, 8], [12, 13], [17, 18], [21, 22]];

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
