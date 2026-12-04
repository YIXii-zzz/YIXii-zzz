using Rcs.Core.Geometry;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Pathfinding.Bench;

/// <summary>
/// 一次基准测试的完整指标（对应需求的 8 个指标）。
/// <para>
/// <b>为什么用一张扁平的记录而不是嵌套结构？</b>因为最终要以表格形式横向比较
/// 四种算法 × 四张地图。扁平结构让“同一指标跨算法对齐”变成一次列选择，
/// 嵌套结构则要为每个算法写一遍取值路径。
/// </para>
/// </summary>
/// <param name="Algorithm">算法名称。</param>
/// <param name="MapName">地图名称。</param>
/// <param name="Found">是否找到路径。</param>
/// <param name="PathLengthMeters">指标 1：路径长度（米）。</param>
/// <param name="TurnCount">指标 2：转弯次数。</param>
/// <param name="EstimatedSeconds">指标 3：预计执行时间（秒）。几何版无此概念，为 null。</param>
/// <param name="SimulatedSeconds">指标 4：实际仿真执行时间（秒）。</param>
/// <param name="ExpandedNodes">指标 5：扩展节点数量（原始口径）。</param>
/// <param name="ExpandedCellEquivalents">
/// 实测的扩展格数（同一格的多个朝向只计一次），可直接与几何版比较。
/// 不能用「状态数 ÷ 4」折算——那会得出「走了 58 格、只扩展 24 格」的错误值。
/// </param>
/// <param name="SearchMilliseconds">指标 6：搜索计算耗时（毫秒）。</param>
/// <param name="PathIsLegal">指标 7：路径合法性。</param>
/// <param name="IllegalReason">不合法时的原因说明。</param>
/// <param name="AccumulatedCost">指标 8：最终累计代价（几何版为格数，时间版为秒）。</param>
/// <param name="CostUnit">累计代价的单位说明。</param>
/// <param name="DistinctPathCells">路径经过的<b>不同</b>格子数，用于校验扩展格数非虚构。</param>
public sealed record BenchRow(
    string Algorithm,
    string MapName,
    bool Found,
    double PathLengthMeters,
    int TurnCount,
    double? EstimatedSeconds,
    double SimulatedSeconds,
    int ExpandedNodes,
    int ExpandedCellEquivalents,
    double SearchMilliseconds,
    bool PathIsLegal,
    string? IllegalReason,
    double AccumulatedCost,
    string CostUnit,
    int DistinctPathCells)
{
    /// <summary>
    /// 预计时间与实际仿真时间的误差（秒）。仅时间版有意义。
    /// <para>
    /// 用「实际 − 预计」，正数表示算法低估了耗时。
    /// </para>
    /// </summary>
    public double? TimeErrorSeconds
        => EstimatedSeconds is { } estimate && SimulatedSeconds > 0
            ? SimulatedSeconds - estimate
            : null;

    /// <summary>相对误差百分比（以预计值为分母）。</summary>
    public double? TimeErrorPercent
        => EstimatedSeconds is { } estimate && estimate > 1e-9 && SimulatedSeconds > 0
            ? ((SimulatedSeconds - estimate) / estimate) * 100d
            : null;
}

/// <summary>
/// 基准测试执行器：<b>同一张地图、同一套机器人参数、同一个成本模型</b>下逐个跑算法。
/// <para>
/// <b>这个类存在的全部意义是“保证公平”。</b>要比较两种算法，就必须让除算法本身
/// 之外的所有条件完全一致——同一张地图实例、同一组速度/加速度、同一个
/// <see cref="TravelCostModel"/>。任何一处不同，比较结果都不可信。
/// 把这件事收敛到一个类里，调用方就不可能“不小心”给某个算法换了参数。
/// </para>
/// </summary>
public static class BenchRunner
{
    /// <summary>仿真步长，与 <see cref="Robot.SimulationStepSeconds"/> 保持一致。</summary>
    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>单次仿真推进的上限，防止算法有问题时死循环。</summary>
    private const double SimulationLimitSeconds = 3000d;

    /// <summary>
    /// 构造两种成本模型：几何版（按格数）与时间版（按秒）。
    /// <para>
    /// 两者共用同一个 <see cref="RobotPhysicalSpec"/> 与同一组速度/加速度，
    /// 这是“公平比较”的物理前提。
    /// </para>
    /// </summary>
    public static (TravelCostModel Model, RobotPhysicalSpec Spec) CreateModels(GridDefinition grid)
    {
        var spec = RobotPhysicalSpec.ForGrid(grid);
        var model = new TravelCostModel(grid, spec, Robot.DefaultMaxSpeed, Robot.DefaultAcceleration);
        return (model, spec);
    }

    /// <summary>
    /// 跑一个算法并采集全部指标。
    /// </summary>
    /// <param name="algorithm">算法名称（用于报告）。</param>
    /// <param name="mapCase">地图用例。</param>
    /// <param name="finder">要测的算法（几何版或时间版，都走 <see cref="IPathfinder"/>）。</param>
    /// <param name="grid">栅格定义。</param>
    /// <param name="heading">起始朝向（几何版忽略）。</param>
    public static BenchRow Run(
        string algorithm,
        BenchMaps.Case mapCase,
        IPathfinder finder,
        GridDefinition grid,
        GridDirection heading = GridDirection.East)
    {
        ArgumentNullException.ThrowIfNull(mapCase);
        ArgumentNullException.ThrowIfNull(finder);

        // 朝向必须每次注入：适配器里存的是“上次用过”的值，
        // 若不显式设置，第一个用例的结果会污染后面的。
        if (finder is OrientedPathfinderAdapter adapter)
        {
            adapter.StartHeading = heading;
        }

        var search = finder.Search(mapCase.Map, mapCase.Start, mapCase.Goal);

        if (!search.Found)
        {
            return new BenchRow(
                algorithm, mapCase.Name, Found: false,
                PathLengthMeters: 0, TurnCount: 0,
                EstimatedSeconds: search.CostSeconds,
                SimulatedSeconds: 0,
                ExpandedNodes: search.VisitedCount,
                ExpandedCellEquivalents: search.ExpandedCellEquivalents,
                SearchMilliseconds: search.ElapsedMilliseconds,
                PathIsLegal: false,
                IllegalReason: "不可达",
                AccumulatedCost: search.Cost,
                CostUnit: search.HasTimeEstimate ? "s" : "格",
                DistinctPathCells: 0);
        }

        // ── 指标 7：路径合法性 ──
        var illegal = ValidatePath(mapCase.Map, mapCase.Start, mapCase.Goal, search.Path);

        // ── 指标 1：路径长度（米）──
        var pathMeters = MeasureLengthMeters(search.Path, grid);

        // ── 指标 2：转弯次数 ──
        var turns = search.HasTimeEstimate
            ? search.TurnCount
            : CountDirectionChanges(search.Path);

        // ── 指标 4：实际仿真执行时间 ──
        var simulated = RunSimulation(mapCase, search, grid, heading);

        return new BenchRow(
            algorithm,
            mapCase.Name,
            Found: true,
            PathLengthMeters: pathMeters,
            TurnCount: turns,
            EstimatedSeconds: search.CostSeconds,
            SimulatedSeconds: simulated,
            ExpandedNodes: search.VisitedCount,
            ExpandedCellEquivalents: search.ExpandedCellEquivalents,
            SearchMilliseconds: search.ElapsedMilliseconds,
            PathIsLegal: illegal is null,
            IllegalReason: illegal,
            AccumulatedCost: search.Cost,
            CostUnit: search.HasTimeEstimate ? "s" : "格",
            DistinctPathCells: search.Path.Distinct().Count());
    }

    /// <summary>
    /// 检查路径是否合法：起点对、终点对、每步四邻域相邻、不穿障碍。
    /// <para>
    /// <b>为什么这四项必须分开检查、并返回具体原因？</b>因为“路径不合法”
    /// 太笼统。曾经的缺陷里就有一类：路径能到终点、也不穿障碍，
    /// 但中间有跳跃（跳过了格子）——只检查首尾是发现不了的。
    /// </para>
    /// </summary>
    /// <returns>合法返回 null，否则返回具体原因。</returns>
    public static string? ValidatePath(
        GridObstacleMap map,
        GridPoint start,
        GridPoint goal,
        GridPoint[] path)
    {
        if (path.Length == 0)
        {
            return "路径为空";
        }

        if (path[0] != start)
        {
            return $"起点不符：期望 {start}，实得 {path[0]}";
        }

        if (path[^1] != goal)
        {
            return $"终点不符：期望 {goal}，实得 {path[^1]}";
        }

        for (var i = 1; i < path.Length; i++)
        {
            var dc = Math.Abs(path[i].Column - path[i - 1].Column);
            var dr = Math.Abs(path[i].Row - path[i - 1].Row);

            if (dc + dr != 1)
            {
                return $"第 {i} 步非四邻域相邻：{path[i - 1]} -> {path[i]}";
            }

            if (map.IsBlocked(path[i]))
            {
                return $"第 {i} 步穿越障碍：{path[i]}";
            }
        }

        return null;
    }

    /// <summary>
    /// 计算路径的几何长度（米）。
    /// <para>
    /// 按格心之间的实际距离累加，而不是「格数 × 格距」。两者在四邻域网格上等价，
    /// 但前者是真正的几何量算，即使将来加入斜向移动也依然正确。
    /// </para>
    /// </summary>
    public static double MeasureLengthMeters(GridPoint[] path, GridDefinition grid)
    {
        var total = 0d;
        for (var i = 1; i < path.Length; i++)
        {
            var a = GridCellGeometry.CenterOf(path[i - 1], grid.CellMeters);
            var b = GridCellGeometry.CenterOf(path[i], grid.CellMeters);
            total += Geometry2D.Distance(a, b);
        }

        return total;
    }

    /// <summary>
    /// 统计路径的方向变化次数（不含起始朝向对齐）。
    /// <para>
    /// 几何版没有朝向状态，因此它的「转弯次数」只能从路径形状推断。
    /// 注意这个口径<b>不含</b>「起步前把车头对准第一段」那一次，
    /// 而时间版的 <c>TurnCount</c> 含。两者比较时必须记得这个差异——
    /// 我在早前的批量验证里就因此得出过“时间版转弯更多”的错误结论。
    /// </para>
    /// </summary>
    public static int CountDirectionChanges(GridPoint[] path)
    {
        var turns = 0;
        for (var i = 2; i < path.Length; i++)
        {
            var d1 = (path[i - 1].Column - path[i - 2].Column, path[i - 1].Row - path[i - 2].Row);
            var d2 = (path[i].Column - path[i - 1].Column, path[i].Row - path[i - 1].Row);

            if (d1 != d2)
            {
                turns++;
            }
        }

        return turns;
    }

    /// <summary>
    /// 让真实 <see cref="Robot"/> 按这条路径跑一遍，返回实际耗时（秒）。
    /// <para>
    /// <b>这是“指标 4”的唯一可信来源。</b>不能用「格数 ÷ 速度」估算——
    /// 那忽略了加速、减速、转弯停车三件事，与实际执行能差好几倍。
    /// </para>
    /// <para>
    /// 用全新的 Robot 实例，避免上一个算法的状态残留。
    /// </para>
    /// </summary>
    public static double RunSimulation(
        BenchMaps.Case mapCase,
        PathfindingResult search,
        GridDefinition grid,
        GridDirection heading)
    {
        if (!search.Found)
        {
            return 0d;
        }

        using var robot = new Robot(1, grid, mapCase.Start, heading);
        robot.SetObstacleMap(mapCase.Map);
        robot.MaxSpeed = Robot.DefaultMaxSpeed;
        robot.Acceleration = Robot.DefaultAcceleration;

        // 用 NavigateAlong 接管已算好的路径，而不是 NavigateTo 重新寻路：
        // 后者会让「测的路径」与「跑的路径」可能不是同一条。
        if (!robot.NavigateAlong(search))
        {
            return 0d;
        }

        var elapsed = 0d;
        while (!robot.Arrived && elapsed < SimulationLimitSeconds)
        {
            robot.Advance(Dt);
            elapsed += Dt;
        }

        // 未到达时返回上限值，让报告能一眼看出“没跑完”，而不是悄悄给个偏小的数。
        return robot.Arrived ? elapsed : SimulationLimitSeconds;
    }
}
