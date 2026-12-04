using System;
using System.Collections.Generic;
using System.Linq;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 路径规划异常转弯（阶梯状折线 / 狗腿形绕行）专项诊断。
/// </summary>
internal static class PathDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private static readonly RobotPhysicalSpec Spec = RobotPhysicalSpec.Default;
    private static readonly TravelCostModel Model = new(Grid, Spec, maxSpeed: 1.5, acceleration: 1.0);

    public static int Run()
    {
        Console.WriteLine("================================================================");
        Console.WriteLine("=== 路径规划非必要转弯专项诊断：根本原因深度分析 ===");
        Console.WriteLine("================================================================");
        Console.WriteLine();

        Test1_EmptyGridSingleRobot();
        Test2_Screenshot3CloseRangeZigZag();
        Test3_Screenshot2ReplanWithDetourObstacles();
        Test4_CheckReplanAlgorithmMismatch();

        Console.WriteLine();
        Console.WriteLine("PATH DIAG COMPLETE");
        return 0;
    }

    /// <summary>
    /// 测试 1：空旷网格无障碍下，各算法的表现对比。
    /// </summary>
    private static void Test1_EmptyGridSingleRobot()
    {
        Console.WriteLine("--- 实验 1：空旷地图对角寻路 (0, 20) -> (20, 0) ---");
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        var start = new RobotState(new GridPoint(0, 20), GridDirection.East);
        var goal = new GridPoint(20, 0);

        var geoAStar = new AStarPathfinder().Search(map, start.Cell, goal);
        var geoDijkstra = new DijkstraPathfinder().Search(map, start.Cell, goal);
        var timedAStar = new OrientedAStarPathfinder().Search(map, start, goal, Model);
        var timedDijkstra = new OrientedDijkstraPathfinder().Search(map, start, goal, Model);

        Console.WriteLine($"[几何 A*]           步数: {geoAStar.Cost,2} | 拐弯: {CountTurns(geoAStar.Path),2} 次 | 路径: {SummarizePath(geoAStar.Path)}");
        Console.WriteLine($"[几何 Dijkstra]     步数: {geoDijkstra.Cost,2} | 拐弯: {CountTurns(geoDijkstra.Path),2} 次 | 路径: {SummarizePath(geoDijkstra.Path)}");
        Console.WriteLine($"[时间最优 A*]       步数: {timedAStar.MoveCount,2} | 拐弯: {timedAStar.TurnCount,2} 次 | 路径: {SummarizePath(timedAStar.Path)}");
        Console.WriteLine($"[时间最优 Dijkstra] 步数: {timedDijkstra.MoveCount,2} | 拐弯: {timedDijkstra.TurnCount,2} 次 | 路径: {SummarizePath(timedDijkstra.Path)}");
        Console.WriteLine();
    }

    /// <summary>
    /// 测试 2：针对截图 3（近距离阶梯折线，如只差 2 格横向、1 格纵向）。
    /// </summary>
    private static void Test2_Screenshot3CloseRangeZigZag()
    {
        Console.WriteLine("--- 实验 2：截图 3 场景分析 (不同起终点几何 A* vs 时间最优 A*) ---");
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        var geoAStar = new AStarPathfinder();
        var timedAStar = new OrientedAStarPathfinder();

        for (int dx = 2; dx <= 4; dx++)
        {
            for (int dy = -2; dy <= 2; dy++)
            {
                if (dy == 0) continue;
                var start = new GridPoint(10, 10);
                var goal = new GridPoint(10 + dx, 10 + dy);

                var rGeo = geoAStar.Search(map, start, goal);
                var turnsGeo = CountTurns(rGeo.Path);
                var rTimed = timedAStar.Search(map, new RobotState(start, GridDirection.East), goal, Model);

                if (turnsGeo > 1)
                {
                    Console.WriteLine($"[几何A*出现阶梯拐弯] 偏移(dx={dx},dy={dy}): 拐弯={turnsGeo}次");
                    Console.WriteLine($"   几何A*路径: {string.Join(" -> ", rGeo.Path)}");
                    Console.WriteLine($"   时间A*路径: {string.Join(" -> ", rTimed.Path)} (拐弯={rTimed.TurnCount}次)");
                }
            }
        }

        // 另外测试向左反方向偏移
        for (int dx = -4; dx <= -2; dx++)
        {
            for (int dy = -2; dy <= 2; dy++)
            {
                if (dy == 0) continue;
                var start = new GridPoint(10, 10);
                var goal = new GridPoint(10 + dx, 10 + dy);

                var rGeo = geoAStar.Search(map, start, goal);
                var turnsGeo = CountTurns(rGeo.Path);
                var rTimed = timedAStar.Search(map, new RobotState(start, GridDirection.West), goal, Model);

                if (turnsGeo > 1)
                {
                    Console.WriteLine($"[几何A*出现阶梯拐弯(向西)] 偏移(dx={dx},dy={dy}): 拐弯={turnsGeo}次");
                    Console.WriteLine($"   几何A*路径: {string.Join(" -> ", rGeo.Path)}");
                    Console.WriteLine($"   时间A*路径: {string.Join(" -> ", rTimed.Path)} (拐弯={rTimed.TurnCount}次)");
                }
            }
        }
        Console.WriteLine();
    }

    /// <summary>
    /// 测试 3：针对截图 2（ReplanAround 将预约格/拥堵格强行设为障碍时的路径畸变）。
    /// </summary>
    private static void Test3_Screenshot2ReplanWithDetourObstacles()
    {
        Console.WriteLine("--- 实验 3：截图 2 场景分析 (存在他车时空预约投影障碍时的路径) ---");
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);

        // 模拟一条南北走廊：从 (15, 5) 直向南到 (15, 20)
        // 正常情况下原本是一条纯直线：(15, 5) -> (15, 20)，0 次转弯
        var start = new RobotState(new GridPoint(15, 5), GridDirection.South);
        var goal = new GridPoint(15, 20);

        var normalPath = new OrientedAStarPathfinder().Search(map, start, goal, Model);
        Console.WriteLine($"[无他车预约干扰时] 时间最优 A* 拐弯: {normalPath.TurnCount} 次 | 路径: {SummarizePath(normalPath.Path)}");

        // 现在模拟时空预约投影：
        // 比如他车在未来 2 秒后要横穿或占用 (15, 10), (15, 11)
        var detourMap = new GridObstacleMap(Grid.Columns, Grid.Rows);
        detourMap.SetBlocked(new GridPoint(15, 10)); // 投影障碍 1
        detourMap.SetBlocked(new GridPoint(15, 11)); // 投影障碍 2

        // 在 ReplanAround 中，由于硬编码调用了 new AStarPathfinder()
        var replanGeo = new AStarPathfinder().Search(detourMap, start.Cell, goal);
        var replanTimed = new OrientedAStarPathfinder().Search(detourMap, start, goal, Model);

        Console.WriteLine($"[发生重规划时 - 当前代码调用的几何 A*]     拐弯: {CountTurns(replanGeo.Path),2} 次 | 路径: {SummarizePath(replanGeo.Path)}");
        Console.WriteLine($"[发生重规划时 - 若调用时间最优 A*]         拐弯: {replanTimed.TurnCount,2} 次 | 路径: {SummarizePath(replanTimed.Path)}");
        Console.WriteLine();
        Console.WriteLine($"几何 A* 具体绕行节点详情 (正是截图 2 中的狗腿型走法):");
        Console.WriteLine($"  {string.Join(" -> ", replanGeo.Path.Skip(3).Take(10))}");
        Console.WriteLine();
    }

    /// <summary>
    /// 测试 4：代码调用审查 —— 检查哪些入口丢失了时间最优寻路器。
    /// </summary>
    private static void Test4_CheckReplanAlgorithmMismatch()
    {
        Console.WriteLine("--- 实验 4：系统内部 Pathfinder 实际调用一致性审查 ---");
        var robot = new Robot(1, Grid, new GridPoint(0, 0), GridDirection.East);
        var adapter = OrientedPathfinderAdapter.Create(new OrientedDijkstraPathfinder(), Grid, Spec, 1.5, 1.0);
        robot.Pathfinder = adapter;

        Console.WriteLine($"机器人配置的 Pathfinder 名称: {robot.Pathfinder.Name}");
        Console.WriteLine($"机器人初始朝向: {robot.Heading}");

        // 模拟 TrafficCoordinator 中 ReplanAround 代码的行为：
        // 源码 TrafficCoordinator.cs:2412:
        // var probe = new AStarPathfinder().Search(detour, current, goal);
        Console.WriteLine("审查结果:");
        Console.WriteLine("  1. TrafficCoordinator.cs 第 2412 行 (ReplanAround) 硬编码: new AStarPathfinder().Search(...)");
        Console.WriteLine("     -> 结论: 只要触发了避障重规划，就会直接使用【几何版 A*】，机器人配置的【时间最优迪杰斯特拉】完全未被调用！");
        Console.WriteLine("  2. TrafficCoordinator.cs 第 767 行 (PickRandomGoal) 硬编码: new AStarPathfinder().Search(...)");
        Console.WriteLine("  3. ReplanAround 将他车未来 3 秒全部预约格一次性全部设为 2D 静态障碍物 (detour.SetBlocked)，");
        Console.WriteLine("     导致几何 A* 面对这些零散障碍物时走出多段无谓拐弯。");
    }

    private static int CountTurns(IReadOnlyList<GridPoint> path)
    {
        if (path.Count < 3) return 0;
        var turns = 0;
        for (var i = 1; i < path.Count - 1; i++)
        {
            var dx1 = path[i].Column - path[i - 1].Column;
            var dy1 = path[i].Row - path[i - 1].Row;
            var dx2 = path[i + 1].Column - path[i].Column;
            var dy2 = path[i + 1].Row - path[i].Row;
            if (dx1 != dx2 || dy1 != dy2) turns++;
        }
        return turns;
    }

    private static string SummarizePath(IReadOnlyList<GridPoint> path)
    {
        if (path.Count <= 5) return string.Join("->", path);
        return $"{path[0]} -> {path[1]} -> ... ({path.Count}格) ... -> {path[^2]} -> {path[^1]}";
    }
}
