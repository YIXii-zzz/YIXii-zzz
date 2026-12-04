using Rcs.Checks;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Pathfinding.Bench;

// 统一路径规划基准测试。
//
// 四个算法 × 四张地图 = 16 组测量，外加正确性断言与性能分析。
// 几何版（A* / Dijkstra 按格数）完整保留，作为“优化前”的对照组。

Console.OutputEncoding = System.Text.Encoding.UTF8;

// 支持 `dotnet run -- diagnose`：只跑诊断，不跑基准。
// 这样核对异常数字时不需要临时改主流程，也不必担心污染报告。
if (args.Contains("diagnose"))
{
    BenchDiagnostics.Run();
    Console.WriteLine("DIAGNOSE DONE");
    return 0;
}

var grid = BenchMaps.Grid;
var (model, spec) = BenchRunner.CreateModels(grid);

BenchReport.WriteHeader(verbose: true);

var heading = GridDirection.East;
var cases = BenchMaps.All();

// ── 构造四个算法 ──
// 几何版直接就是 IPathfinder；时间版经适配器包装。
var algorithms = new (string Name, IPathfinder Finder, bool IsTimed)[]
{
    ("A*(几何)", new AStarPathfinder(), false),
    ("Dijkstra(几何)", new DijkstraPathfinder(), false),
    ("A*(时间)", OrientedPathfinderAdapter.Create(
        new OrientedAStarPathfinder(), grid, spec, Robot.DefaultMaxSpeed, Robot.DefaultAcceleration), true),
    ("Dijkstra(时间)", OrientedPathfinderAdapter.Create(
        new OrientedDijkstraPathfinder(), grid, spec, Robot.DefaultMaxSpeed, Robot.DefaultAcceleration), true),
};

// ── 采集 ──
var rows = new List<BenchRow>();

foreach (var mapCase in cases)
{
    foreach (var (name, finder, _) in algorithms)
    {
        // 每个组合都用全新的地图副本，杜绝“上一个算法改了地图”的污染。
        var fresh = new BenchMaps.Case(
            mapCase.Name,
            CloneMap(mapCase.Map),
            mapCase.Start,
            mapCase.Goal,
            mapCase.Purpose);

        rows.Add(BenchRunner.Run(name, fresh, finder, grid, heading));
    }
}

// ── 报告 ──
BenchReport.WriteByMap(rows);
BenchReport.WriteSummary(rows, cases.Select(c => c.Name).ToList());
BenchReport.WriteOptimizationComparison(rows);

// ── 正确性断言 ──
Console.WriteLine("══════════════════════════════════════════════════════════════════════");
Console.WriteLine("  正确性验证");
Console.WriteLine("══════════════════════════════════════════════════════════════════════");
Console.WriteLine();

foreach (var mapCase in cases)
{
    var scope = $"[{mapCase.Name}]";

    var geoA = rows.First(r => r.Algorithm == "A*(几何)" && r.MapName == mapCase.Name);
    var geoD = rows.First(r => r.Algorithm == "Dijkstra(几何)" && r.MapName == mapCase.Name);
    var timeA = rows.First(r => r.Algorithm == "A*(时间)" && r.MapName == mapCase.Name);
    var timeD = rows.First(r => r.Algorithm == "Dijkstra(时间)" && r.MapName == mapCase.Name);

    Console.WriteLine($"  地图：{mapCase.Name} —— {mapCase.Purpose}");

    // 全部四条路径都必须合法
    foreach (var row in new[] { geoA, geoD, timeA, timeD })
    {
        BenchAssertions.AssertPathLegal(row, $"{scope} {row.Algorithm}");
    }

    // 同一代价口径下 A* 与 Dijkstra 必须同代价
    BenchAssertions.AssertEqualOptimalCost(geoD, geoA, $"{scope} 几何");
    BenchAssertions.AssertEqualOptimalCost(timeD, timeA, $"{scope} 时间");

    // 记录几何版对转弯不敏感这一事实，防止有人把它当 bug 去“修”
    BenchAssertions.DocumentGeometricIgnoresTurns(geoD, geoA, $"{scope} 几何");
    BenchAssertions.DocumentGeometricIgnoresTurns(timeD, timeA, $"{scope} 时间");

    // A* 不该比 Dijkstra 扩展更多
    BenchAssertions.AssertAStarExpandsLess(geoD, geoA, $"{scope} 几何");
    BenchAssertions.AssertAStarExpandsLess(timeD, timeA, $"{scope} 时间");

    // 扩展格数的两条硬边界：路径格数 ≤ 扩展格数 ≤ 总格数。
    // 下界抓「状态数 ÷ 4」折算（走 58 格却只扩展 24 格）；
    // 上界抓「状态数直接当格数」（扩展 3026 格而地图只有 900 格）。
    foreach (var row in new[] { geoA, geoD, timeA, timeD })
    {
        BenchAssertions.AssertExpandedCellsCoverPath(row, $"{scope} {row.Algorithm}");
        BenchAssertions.AssertExpandedCellsWithinMap(
            row, grid.Columns * grid.Rows, $"{scope} {row.Algorithm}");
    }

    // 时间最优不慢于几何路径的实测耗时
    BenchAssertions.AssertTimedNotSlowerThanGeometric(geoA, timeA, scope);
    BenchAssertions.AssertTimedNotSlowerThanGeometric(geoD, timeD, scope);

    // 搜索耗时有界
    foreach (var row in new[] { geoA, geoD, timeA, timeD })
    {
        BenchAssertions.AssertSearchTimeReasonable(row, $"{scope} {row.Algorithm}");
    }

    Console.WriteLine();
}

// ── 无障碍地图的曼哈顿距离检验 ──
Console.WriteLine("  无障碍地图最优性检验");
foreach (var row in rows.Where(r => r.MapName == "无障碍"))
{
    BenchAssertions.AssertManhattanOnEmptyMap(row, cases[0].Start, cases[0].Goal);
}

Console.WriteLine();

// ── 方向状态判重验证 ──
Console.WriteLine("  方向状态判重与路径回溯验证");
foreach (var mapCase in cases)
{
    BenchAssertions.AssertHeadingDistinguishesStates(
        mapCase.Map, mapCase.Start, mapCase.Goal, model, $"[{mapCase.Name}]");
}

Console.WriteLine();

// ── 性能瓶颈分析 ──
WriteBottleneckAnalysis(rows, cases);

// ── Markdown 交付 ──
Console.WriteLine("══════════════════════════════════════════════════════════════════════");
Console.WriteLine("  Markdown 表格（可粘贴到文档）");
Console.WriteLine("══════════════════════════════════════════════════════════════════════");
Console.WriteLine();
Console.WriteLine(BenchReport.ToMarkdown(rows));

// ── 退出码 ──
Console.WriteLine();
if (Check.Failures > 0)
{
    Console.WriteLine($"{Check.Failures} CHECK(S) FAILED");
    return 1;
}

Console.WriteLine("ALL BENCH CHECKS PASSED");
return 0;

static GridObstacleMap CloneMap(GridObstacleMap source)
{
    var clone = new GridObstacleMap(source.Columns, source.Rows);
    for (var row = 0; row < source.Rows; row++)
    {
        for (var column = 0; column < source.Columns; column++)
        {
            var cell = new GridPoint(column, row);
            if (source.IsBlocked(cell))
            {
                clone.SetBlocked(cell);
            }
        }
    }

    return clone;
}

static void WriteBottleneckAnalysis(IReadOnlyList<BenchRow> rows, IReadOnlyList<BenchMaps.Case> cases)
{
    Console.WriteLine("══════════════════════════════════════════════════════════════════════");
    Console.WriteLine("  性能瓶颈分析");
    Console.WriteLine("══════════════════════════════════════════════════════════════════════");
    Console.WriteLine();

    // 1) 时间版的超时风险
    Console.WriteLine("  【1】时间预估精度");
    foreach (var row in rows.Where(r => r.EstimatedSeconds.HasValue && r.Found))
    {
        var percent = row.TimeErrorPercent ?? 0;

        // ±15% 以内算可接受：模型是解析近似，不含离散积分的末帧截断。
        var verdict = Math.Abs(percent) <= 15 ? "可接受"
            : percent > 0 ? "低估" : "高估";

        Console.WriteLine($"    {row.MapName,-8} {row.Algorithm,-16} "
            + $"预计 {row.EstimatedSeconds,7:F2}s  实测 {row.SimulatedSeconds,7:F2}s  "
            + $"{percent,+7:F1}%  {verdict}");
    }

    Console.WriteLine();

    // 2) 扩展量随地图复杂度的增长
    Console.WriteLine("  【2】扩展量随地图复杂度的增长（以 Dijkstra 时间版为参照）");
    var baseline = rows.FirstOrDefault(r => r.Algorithm == "Dijkstra(时间)" && r.MapName == "无障碍");
    foreach (var mapCase in cases)
    {
        var row = rows.FirstOrDefault(r => r.Algorithm == "Dijkstra(时间)" && r.MapName == mapCase.Name);
        if (row is null || baseline is null) continue;

        var ratio = baseline.ExpandedCellEquivalents > 0
            ? row.ExpandedCellEquivalents / baseline.ExpandedCellEquivalents
            : 0;

        Console.WriteLine($"    {mapCase.Name,-8} 扩展 {row.ExpandedCellEquivalents,7} 格  "
            + $"相对无障碍 {ratio,5:F2}×  耗时 {row.SearchMilliseconds,7:F2} ms");
    }

    Console.WriteLine();

    // 3) A* 相对 Dijkstra 的加速比
    Console.WriteLine("  【3】A* 相对 Dijkstra 的搜索量节省");
    foreach (var mapCase in cases)
    {
        var d = rows.FirstOrDefault(r => r.Algorithm == "Dijkstra(时间)" && r.MapName == mapCase.Name);
        var a = rows.FirstOrDefault(r => r.Algorithm == "A*(时间)" && r.MapName == mapCase.Name);

        if (d is null || a is null || d.ExpandedCellEquivalents <= 0) continue;

        var saved = (1 - (a.ExpandedCellEquivalents / d.ExpandedCellEquivalents)) * 100;
        Console.WriteLine($"    {mapCase.Name,-8} A* 只用 Dijkstra 的 "
            + $"{a.ExpandedCellEquivalents / d.ExpandedCellEquivalents * 100,5:F1}%  "
            + $"（省 {saved,5:F1}%）");
    }

    Console.WriteLine();

    // 4) 时间版是否真的更优
    Console.WriteLine("  【4】时间代价改造的实际收益");
    foreach (var mapCase in cases)
    {
        var geo = rows.FirstOrDefault(r => r.Algorithm == "A*(几何)" && r.MapName == mapCase.Name);
        var timed = rows.FirstOrDefault(r => r.Algorithm == "A*(时间)" && r.MapName == mapCase.Name);

        if (geo is null || timed is null) continue;

        var savedSeconds = geo.SimulatedSeconds - timed.SimulatedSeconds;
        var savedTurns = geo.TurnCount - timed.TurnCount;

        Console.WriteLine($"    {mapCase.Name,-8} 少转 {savedTurns,3} 次  "
            + $"实测省 {savedSeconds,6:F2}s  "
            + $"（{(savedSeconds > 0 ? "有效" : "无收益")}）");
    }

    Console.WriteLine();
}
