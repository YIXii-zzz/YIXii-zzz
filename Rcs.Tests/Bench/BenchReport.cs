using System.Text;

namespace Rcs.Pathfinding.Bench;

/// <summary>
/// 把基准数据渲染成可读报告。
/// <para>
/// <b>为什么单独抽出来？</b>因为报告格式需要反复调整（列宽、精度、分组），
/// 而采集逻辑不该跟着变。分开之后，改排版不会碰到任何测量代码。
/// </para>
/// <para>
/// 这里同时输出两种视图：<b>按地图分组</b>（看单张图上的表现差异）
/// 与<b>按算法分组</b>（看同一算法跨地图的扩展趋势）。两种切法回答的是不同问题，
/// 只给一种会漏掉信息。
/// </para>
/// </summary>
public static class BenchReport
{
    /// <summary>输出总标题与测试环境信息。</summary>
    public static void WriteHeader(bool verbose = false)
    {
        Console.WriteLine("══════════════════════════════════════════════════════════════════════");
        Console.WriteLine("  路径规划算法基准测试");
        Console.WriteLine("══════════════════════════════════════════════════════════════════════");
        Console.WriteLine();
        Console.WriteLine($"  栅格          : {BenchMaps.Grid.Columns} × {BenchMaps.Grid.Rows}"
            + $" = {BenchMaps.Grid.Columns * BenchMaps.Grid.Rows} 格");
        Console.WriteLine($"  格距          : {BenchMaps.Grid.CellMeters} m");
        Console.WriteLine($"  最大速度      : {Core.Robots.Robot.DefaultMaxSpeed} m/s");
        Console.WriteLine($"  加速度        : {Core.Robots.Robot.DefaultAcceleration} m/s²");
        Console.WriteLine($"  仿真步长      : {Core.Robots.Robot.SimulationStepSeconds} s");

        if (verbose)
        {
            var (model, spec) = BenchRunner.CreateModels(BenchMaps.Grid);
            Console.WriteLine($"  单格移动时间  : {model.CellTimeSeconds:F4} s");
            Console.WriteLine($"  转弯 spin-up  : {model.SpinUpTimeSeconds:F4} s");
            Console.WriteLine($"  转 90°        : {model.TurnTimeSeconds(Math.PI / 2):F4} s");
            Console.WriteLine($"  一次转弯总价  : {model.TurnTimeSeconds(Math.PI / 2) + model.SpinUpTimeSeconds:F4} s");
            Console.WriteLine($"  角速度        : {spec.MaxAngularSpeedRadPerSecond * 180 / Math.PI:F0} °/s");
            Console.WriteLine($"  角加速度      : {spec.AngularAccelerationRadPerSecondSquared * 180 / Math.PI:F0} °/s²");
        }

        Console.WriteLine();
    }

    /// <summary>
    /// 输出「按地图分组」的详细对比表。
    /// </summary>
    public static void WriteByMap(IReadOnlyList<BenchRow> rows)
    {
        foreach (var group in rows.GroupBy(r => r.MapName))
        {
            Console.WriteLine("──────────────────────────────────────────────────────────────────────");
            Console.WriteLine($"  地图：{group.Key}");
            Console.WriteLine("──────────────────────────────────────────────────────────────────────");
            Console.WriteLine();

            Console.WriteLine($"  {"算法",-16} {"路径(m)",9} {"转弯",5} {"预计(s)",9} "
                + $"{"实测(s)",9} {"误差",9} {"状态",7} {"扩展格",7} {"耗时(ms)",9} {"合法",5}");
            Console.WriteLine("  " + new string('-', 96));

            foreach (var row in group)
            {
                var estimate = row.EstimatedSeconds is { } e ? $"{e:F2}" : "-";
                var error = row.TimeErrorPercent is { } p ? $"{p:+0.0;-0.0}%" : "-";
                var legal = row.PathIsLegal ? "是" : "否";

                Console.WriteLine(
                    $"  {row.Algorithm,-16} {row.PathLengthMeters,9:F2} {row.TurnCount,5} {estimate,9} "
                    + $"{row.SimulatedSeconds,9:F2} {error,9} {row.ExpandedNodes,7} "
                    + $"{row.ExpandedCellEquivalents,7:F0} {row.SearchMilliseconds,9:F2} {legal,5}");
            }

            Console.WriteLine();
        }
    }

    /// <summary>
    /// 输出「跨地图汇总」：同一算法在四张地图上的扩展量与耗时趋势。
    /// <para>
    /// 这张表用来发现<b>性能瓶颈</b>：如果某算法的扩展数在某张图上暴涨，
    /// 说明它对该类结构（通常是死路多的迷宫）特别敏感。
    /// </para>
    /// </summary>
    public static void WriteSummary(IReadOnlyList<BenchRow> rows, IReadOnlyList<string> mapNames)
    {
        Console.WriteLine("══════════════════════════════════════════════════════════════════════");
        Console.WriteLine("  跨地图汇总：扩展节点数 / 搜索耗时（ms）");
        Console.WriteLine("══════════════════════════════════════════════════════════════════════");
        Console.WriteLine();

        var algorithms = rows.Select(r => r.Algorithm).Distinct().ToList();

        Console.Write($"  {"算法",-16}");
        foreach (var mapName in mapNames)
        {
            Console.Write($" {mapName,20}");
        }

        Console.WriteLine();
        Console.WriteLine("  " + new string('-', 16 + (mapNames.Count * 21)));

        foreach (var algorithm in algorithms)
        {
            Console.Write($"  {algorithm,-16}");

            foreach (var mapName in mapNames)
            {
                var row = rows.FirstOrDefault(r => r.Algorithm == algorithm && r.MapName == mapName);

                Console.Write(row is null
                    ? $" {"-",20}"
                    : $" {row.ExpandedCellEquivalents,8:F0} 格/{row.SearchMilliseconds,6:F2}ms");
            }

            Console.WriteLine();
        }

        Console.WriteLine();
    }

    /// <summary>
    /// 输出优化前后对比：几何版（按格数）vs 时间版（按秒）。
    /// <para>
    /// 这是<b>需求里明确要求的那张表</b>——“保留基础距离版算法的测试能力，
    /// 以便比较优化前后的效果”。每一行配对显示，便于看出时间版到底改了什么。
    /// </para>
    /// </summary>
    public static void WriteOptimizationComparison(IReadOnlyList<BenchRow> rows)
    {
        Console.WriteLine("══════════════════════════════════════════════════════════════════════");
        Console.WriteLine("  优化前后对比：按格数（几何） vs 按秒（时间）");
        Console.WriteLine("══════════════════════════════════════════════════════════════════════");
        Console.WriteLine();

        var pairs = new (string Geo, string Timed, string Label)[]
        {
            ("A*(几何)", "A*(时间)", "A*"),
            ("Dijkstra(几何)", "Dijkstra(时间)", "Dijkstra"),
        };

        foreach (var mapName in rows.Select(r => r.MapName).Distinct())
        {
            Console.WriteLine($"  【{mapName}】");
            Console.WriteLine($"    {"算法",-10} {"格数",6} {"转弯",5} {"预计(s)",9} "
                + $"{"实测(s)",9} {"扩展格",8}  说明");
            Console.WriteLine("    " + new string('-', 76));

            foreach (var (geoName, timedName, label) in pairs)
            {
                var geo = rows.FirstOrDefault(r => r.Algorithm == geoName && r.MapName == mapName);
                var timed = rows.FirstOrDefault(r => r.Algorithm == timedName && r.MapName == mapName);

                if (geo is not null)
                {
                    Console.WriteLine(
                        $"    {label + "(几何)",-10} {geo.AccumulatedCost,6:F0} {geo.TurnCount,5} "
                        + $"{"-",9} {geo.SimulatedSeconds,9:F2} {geo.ExpandedCellEquivalents,8:F0}  格数最优");
                }

                if (timed is not null)
                {
                    var estimate = timed.EstimatedSeconds is { } e ? $"{e:F2}" : "-";
                    var delta = geo is not null
                        ? $"{(timed.SimulatedSeconds < geo.SimulatedSeconds ? "更快" : "更慢")} "
                          + $"{Math.Abs(timed.SimulatedSeconds - geo.SimulatedSeconds):F2}s"
                          + $"、少转 {geo.TurnCount - timed.TurnCount} 次"
                        : "";

                    Console.WriteLine(
                        $"    {label + "(时间)",-10} {timed.AccumulatedCost,6:F0} {timed.TurnCount,5} "
                        + $"{estimate,9} {timed.SimulatedSeconds,9:F2} {timed.ExpandedCellEquivalents,8:F0}  {delta}");
                }
            }

            Console.WriteLine();
        }
    }

    /// <summary>
    /// 用 Markdown 表格输出，便于粘贴到文档。
    /// </summary>
    public static string ToMarkdown(IReadOnlyList<BenchRow> rows)
    {
        var sb = new StringBuilder();

        sb.AppendLine("| 地图 | 算法 | 路径(m) | 转弯 | 预计(s) | 实测(s) | 误差 | 扩展 | 耗时(ms) | 合法 |");
        sb.AppendLine("|---|---|---:|---:|---:|---:|---:|---:|---:|:---:|");

        foreach (var row in rows)
        {
            var estimate = row.EstimatedSeconds is { } e ? $"{e:F2}" : "—";
            var error = row.TimeErrorPercent is { } p ? $"{p:+0.0;-0.0}%" : "—";

            sb.AppendLine(
                $"| {row.MapName} | {row.Algorithm} | {row.PathLengthMeters:F2} | {row.TurnCount} | "
                + $"{estimate} | {row.SimulatedSeconds:F2} | {error} | {row.ExpandedNodes} | "
                + $"{row.SearchMilliseconds:F2} | {(row.PathIsLegal ? "✓" : "✗")} |");
        }

        return sb.ToString();
    }
}
