using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Pathfinding.Bench;

/// <summary>
/// 诊断工具：核对基准测试中出现的异常数字。
/// <para>
/// <b>这个类存在的理由很具体：</b>基准报告里出现了两个反常现象——
/// </para>
/// <list type="number">
///   <item>四张地图的路径长度全是 31.90 m，但多转弯地图显然更长；</item>
///   <item>几何 A* 与几何 Dijkstra 在同一张图上转弯数差很多（23 vs 7）。</item>
/// </list>
/// <para>
/// 报告只给数字，不给解释。没有人会把“31.90 m”当成正确结果，
/// 但也很难仅凭数字判断到底是测量写错了还是算法有问题。
/// 所以单独提供一个可运行的诊断入口，把中间量摊开看。
/// </para>
/// </summary>
public static class BenchDiagnostics
{
    public static void Run()
    {
        var grid = BenchMaps.Grid;

        Console.WriteLine("══════════════════════════════════════════════════════════════════════");
        Console.WriteLine("  诊断：核对报告中的异常数字");
        Console.WriteLine("══════════════════════════════════════════════════════════════════════");
        Console.WriteLine();
        Console.WriteLine($"  格距 = {grid.CellMeters} m；58 格 × 格距 = {58 * grid.CellMeters:F2} m");
        Console.WriteLine();

        foreach (var mapCase in BenchMaps.All())
        {
            Console.WriteLine($"=== {mapCase.Name} ===");
            Console.WriteLine($"  障碍格数 = {mapCase.Map.BlockedCount}");
            Console.WriteLine($"  起点 {mapCase.Start} → 终点 {mapCase.Goal}");

            var geoA = new AStarPathfinder().Search(mapCase.Map, mapCase.Start, mapCase.Goal);
            var geoD = new DijkstraPathfinder().Search(mapCase.Map, mapCase.Start, mapCase.Goal);

            Report("几何 A*", geoA);
            Report("几何 Dijkstra", geoD);

            Console.WriteLine($"  代价相同   : {Math.Abs(geoA.Cost - geoD.Cost) < 1e-9}");
            Console.WriteLine($"  路径相同   : {geoA.Path.SequenceEqual(geoD.Path)}");
            Console.WriteLine($"  曼哈顿距离 : {TravelCostModel.ManhattanDistance(mapCase.Start, mapCase.Goal)}");

            if (geoA.Found)
            {
                Console.WriteLine($"  A* 前 8 点 : {Format(geoA.Path.Take(8))}");
                Console.WriteLine($"  A* 中 8 点 : {Format(geoA.Path.Skip(geoA.Path.Length / 2).Take(8))}");
                Console.WriteLine($"  A* 后 8 点 : {Format(geoA.Path.TakeLast(8))}");
            }

            if (geoD.Found && !geoA.Path.SequenceEqual(geoD.Path))
            {
                Console.WriteLine($"  D  前 8 点 : {Format(geoD.Path.Take(8))}");
                Console.WriteLine($"  D  中 8 点 : {Format(geoD.Path.Skip(geoD.Path.Length / 2).Take(8))}");
                Console.WriteLine($"  D  后 8 点 : {Format(geoD.Path.TakeLast(8))}");
            }

            Console.WriteLine();
        }

        static void Report(string label, PathfindingResult result)
        {
            if (!result.Found)
            {
                Console.WriteLine($"  {label,-16}: 不可达");
                return;
            }

            var meters = BenchRunner.MeasureLengthMeters(result.Path, BenchMaps.Grid);
            var turns = BenchRunner.CountDirectionChanges(result.Path);

            Console.WriteLine(
                $"  {label,-16}: 代价 {result.Cost,3:F0} 格  路径点 {result.Path.Length,3}  "
                + $"长度 {meters,6:F2} m  转弯 {turns,2}  扩展 {result.VisitedCount,4}");
        }

        static string Format(IEnumerable<GridPoint> points)
            => string.Join(" ", points.Select(p => $"({p.Column},{p.Row})"));
    }
}
