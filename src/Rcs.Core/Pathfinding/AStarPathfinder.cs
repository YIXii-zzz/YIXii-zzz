using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// A*（A-Star）寻路算法。
///
/// <para><b>一句话原理：</b>在 Dijkstra 的基础上加一个「到终点的估计距离」，
/// 每次都优先扩展「看起来最划得来」的格子（已走代价 + 还剩多远），
/// 于是搜索被拉向目标，需要查看的格子大幅减少。</para>
///
/// <para><b>核心公式：</b><c>f(n) = g(n) + h(n)</c></para>
/// <list type="bullet">
///   <item><c>g(n)</c>：从起点走到 n 的<b>实际</b>代价（本项目中就是走了几格）。</item>
///   <item><c>h(n)</c>：从 n 到终点的<b>估计</b>代价，用曼哈顿距离。</item>
///   <item><c>f(n)</c>：两者之和，作为 n 在优先队列里的排序键，<b>越小越先被扩展</b>。</item>
/// </list>
///
/// <para><b>与 Dijkstra 的唯一差别：</b>下方 <c>priorityOf</c> 里多加了 <c>h</c>。
/// 骨架代码、数据结构和正确性论证都完全一样。可以说
/// 「Dijkstra 就是 h 恒等于 0 的 A*」。</para>
///
/// <para><b>为什么加了 h 还是最优？</b>
/// 前提是 h <b>可采纳（admissible）</b>：估计值永远不高估真实代价。
/// 四邻域移动下，曼哈顿距离恰好是「最少还需几步」的下界，必有 <c>h ≤ 真实剩余代价</c>。
/// 有了这个下界，A* 就绝不会因为「某条路看着更近」而放弃真正更短的路，
/// 因此弹到终点时得到的仍是最短路径，与 Dijkstra 完全一致。</para>
///
/// <para><b>直观对比：</b>地图 30×30 且中间有货架时，Dijkstra 通常要扩展数百个格子
/// 才能摸到右上角，而 A* 往往只需要其中一小部分 —— 这就是启发函数的价值。
/// 具体数字由 <c>PathfindingChecks</c> 里的断言实测并核对。</para>
///
/// <para><b>时间复杂度：</b>O(E log V)，与 Dijkstra 同阶，
/// 但实际常数项（扩展节点数）通常小得多；最坏情况（障碍把目标完全围死）会退化为 Dijkstra。</para>
/// </summary>
public sealed class AStarPathfinder : IPathfinder
{
    /// <summary>算法名称，界面与日志里用它区分两种算法。</summary>
    public string Name => "A*";

    /// <summary>
    /// 本算法使用的启发函数：四邻域下的曼哈顿距离。
    /// <para>
    /// 暴露为公开静态方法有两个实际用途：一是便于断言直接验证「可采纳性」
    /// （h 永不高估真实代价），二是将来若要换成八邻域，只需替换这一处实现。
    /// </para>
    /// </summary>
    public static double Heuristic(GridPoint from, GridPoint to)
        => Math.Abs(from.Column - to.Column) + Math.Abs(from.Row - to.Row);

    /// <summary>
    /// 在 <paramref name="map"/> 上搜索从 <paramref name="start"/> 到 <paramref name="goal"/> 的最短路径。
    /// </summary>
    public PathfindingResult Search(GridObstacleMap map, GridPoint start, GridPoint goal)
    {
        ArgumentNullException.ThrowIfNull(map);

        // 说明为什么把 h 包在局部函数里：GridSearchCore 需要「给定格子算 h」这个能力，
        // 而 goal 是本方法的局部参数，闭包捕获它比给骨架再加一个参数更自然。
        double HeuristicToGoal(GridPoint cell) => Heuristic(cell, goal);

        // 与 Dijkstra 的代码逐行对照，可以看到唯一区别就是priorityOf 里那个 + h。
        //
        //   Dijkstra: priorityOf = (g, _) => g            // 只看已付出的代价
        //   A*      : priorityOf = (g, h) => g + h        // 已付出 + 还需估计
        //
        // g 保证「不会绕远路」，h 保证「朝着目标走」，两者相加就兼顾了最优性与方向性。
        return GridSearchCore.Search(
            map,
            start,
            goal,
            priorityOf: (g, h) => g + h,
            heuristicToGoal: HeuristicToGoal);
    }
}
