using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// 一次寻路的结果，含路径本身与算法的统计信息。
/// <para>
/// 把统计信息（<see cref="VisitedCount"/>、<see cref="ElapsedMilliseconds"/>）和路径放在一起返回，
/// 是为了能直观对比 Dijkstra 与 A* 的差异：两者得到的最短路径<b>长度必然相同</b>，
/// 真正不同的是「为了找到它，各扩展了多少个节点」。
/// A* 靠启发函数把搜索引向目标方向，因此扩展节点通常明显更少，这就是它更快的根本原因。
/// </para>
/// </summary>
/// <param name="Path">从起点到终点的完整路径（含两端）；不可达时为空数组。</param>
/// <param name="Cost">路径总代价，按四邻域步长计即「走了多少格」；不可达时为 <see cref="double.PositiveInfinity"/>。</param>
/// <param name="VisitedCount">算法从开放集中取出并扩展过的节点数，越小说明搜索越聚焦。</param>
/// <param name="ElapsedMilliseconds">耗时（毫秒），仅供观察，受机器负载影响不适合做严格断言。</param>
/// <param name="CostSeconds">
/// 预计行驶时间（秒）。<b>仅朝向感知寻路会填</b>，几何寻路为 <c>null</c>。
/// </param>
/// <param name="TurnCount">原地转向次数（每次 90°）。几何寻路恒为 0。</param>
/// <param name="MoveCount">实际直行移动的格数。几何寻路时等于 <see cref="Cost"/>。</param>
/// <param name="StatesPerCell">
/// 搜索时一个「节点」对应几个朝向状态：几何寻路为 <b>1</b>（节点就是格子），
/// 朝向感知寻路为 <b>4</b>（节点是「格 × 朝向」）。
/// <para>
/// <b>为什么这个字段必须存在？</b>因为两种算法的 <see cref="VisitedCount"/> 单位不同，
/// 直接并列显示会误导。同一张 30×30 地图上，
/// 几何 A* 扩 517 个「格」，而时间 Dijkstra 扩 996 个「格×朝向」。
/// 两个数字量级不同，看上去像“时间算法慢一倍”，
/// 实际是<b>问的问题不一样</b>——多出来的因子来自朝向维度。
/// </para>
/// </param>
/// <param name="ExpandedCells">
/// 搜索过程中<b>实际展开过的不同格子数</b>（同一格展开多个朝向只算一次）。
/// <para>
/// <b>这个字段是实测的，不是折算的。</b>曾经用 <c>VisitedCount / 4</c> 折算，
/// 结果出现「走了 58 格，扩展只有 24 格」这种物理上不可能的数字：
/// 要找到一条经过 58 个格子的路，至少得展开这 58 个格子各一次。
/// 折算之所以偏小，是因为它假定每格都展开了全部 4 个朝向，
/// 而 A* 靠启发函数直冲目标，大量格子只展开 1~2 个朝向。
/// </para>
/// </param>
public sealed record PathfindingResult(
    GridPoint[] Path,
    double Cost,
    int VisitedCount,
    double ElapsedMilliseconds,
    double? CostSeconds = null,
    int TurnCount = 0,
    int MoveCount = 0,
    int StatesPerCell = 1,
    int ExpandedCells = 0)
{
    /// <summary>是否找到了一条可行路径。</summary>
    public bool Found => Path.Length > 0;

    /// <summary>路径长度（格数），等于 <see cref="Path"/> 长度；无路时为 0。</summary>
    public int StepCount => Path.Length;

    /// <summary>
    /// 搜索碰过的<b>几何格数</b>：某格<b>第一次入队</b>时计一次，之后不再累加。
    /// <para>
    /// 这是两种算法唯一可比的口径，且满足两条硬边界：
    /// </para>
    /// <list type="bullet">
    ///   <item><b>上界 = 地图总格数</b>：按格去重，一格最多贡献 1；</item>
    ///   <item><b>下界 = 路径不同格数</b>：路径上每格都必须入过队，否则回溯不出这条路。</item>
    /// </list>
    /// <para>
    /// <b>为什么按「入队」而不是「出队」？</b>出队计数会漏掉「已入队但搜索提前结束、
    /// 始终没轮到它」的格子，那部分格子确实被搜索考虑过。入队去重才是「搜索触及范围」。
    /// </para>
    /// <para>
    /// <b>这里绝不能用 <c>VisitedCount</c> 推算。</b>历史上两种反常都出自推算：
    /// 除以 4 得到「走 58 格却只扩展 24 格」（A* 不会把每格的 4 个朝向都展开）；
    /// 直接当格数用得到「扩展 3026 格」而上限只有 900（时间版数的是格×朝向）。
    /// </para>
    /// </summary>
    public int ExpandedCellEquivalents => ExpandedCells;
    /// 已被状态栏文案、路径配色、以及十余条既有断言共同依赖。改语义会让旧代码
    /// 静默地显示错误数字（“代价 87 格”实际是 87 秒），而这类错误不会报错、只会误导。
    /// 因此时间作为一个<b>独立的可选字段</b>附加，两种代价并存、各司其职。
    /// </para>
    /// </summary>
    public bool HasTimeEstimate => CostSeconds.HasValue;

    /// <summary>
    /// 构造一个「不可达」的结果。
    /// <para>
    /// 扩展格数仍要如实带上：搜遍全图才发现不可达时，它等于可通行格数，
    /// 这是判断「到底是没搜还是真没路」的关键信息，报 0 会把这个区别抹掉。
    /// </para>
    /// </summary>
    public static PathfindingResult Failed(
        int visitedCount,
        double elapsedMilliseconds,
        int expandedCells = 0)
        => new(
            Array.Empty<GridPoint>(),
            double.PositiveInfinity,
            visitedCount,
            elapsedMilliseconds,
            ExpandedCells: expandedCells);

    /// <summary>
    /// 把朝向感知的寻路结果转换成通用的 <see cref="PathfindingResult"/>。
    /// <para>
    /// <b>为什么用适配而不是让上层直接消费 <see cref="OrientedPathfindingResult"/>？</b>
    /// 因为 <c>Robot</c>、<c>DestinationPlanner</c>、渲染层、状态栏都签在
    /// <see cref="PathfindingResult"/> 上。若让它们改成消费新类型，
    /// 旧算法（A* / Dijkstra 按格数）就必须也构造一份带时间的假数据，
    /// 或者上层分成两套分支——前者会捏造不存在的信息，后者会让调用点翻倍。
    /// 适配一次，上层只多一个 <c>if (result.HasTimeEstimate)</c>。
    /// </para>
    /// </summary>
    public static PathfindingResult FromOriented(OrientedPathfindingResult oriented)
    {
        ArgumentNullException.ThrowIfNull(oriented);

        if (!oriented.Found)
        {
            return Failed(oriented.VisitedCount, oriented.ElapsedMilliseconds);
        }

        // Cost 仍填「格数」（= 实际移动次数），保持与几何寻路的语义一致；
        // 时间单独放在 CostSeconds 里，两个数字都真实存在、都能对上。
        //
        // StatesPerCell = 4：朝向感知搜索的每个状态是「格 × 朝向」，
        // 故扩展数的单位是几何版的 4 倍。这个值必须传下去，
        // 否则上层拿到 996 会以为它能和几何版的 517 直接比。
        //
        // ExpandedCells 必须原样透传搜索时实测的格子数。
        // 不能在这里用 VisitedCount / 4 现算：那会把「走了 58 格却只扩展 24 格」
        // 这种矛盾数字送给界面。
        return new PathfindingResult(
            oriented.Path,
            oriented.MoveCount,
            oriented.VisitedCount,
            oriented.ElapsedMilliseconds,
            oriented.CostSeconds,
            oriented.TurnCount,
            oriented.MoveCount,
            StatesPerCell: 4,
            ExpandedCells: oriented.ExpandedCells);
    }
}
