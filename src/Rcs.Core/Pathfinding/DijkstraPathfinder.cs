using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// 迪杰斯特拉（Dijkstra）寻路算法。
///
/// <para><b>一句话原理：</b>从起点像「一圈圈涟漪」一样向外扩展，
/// 每次都先把「目前已知离起点最近」的格子确定下来，直到扩散到终点。</para>
///
/// <para><b>算法步骤（对应下面的 <see cref="IPathfinder.Search"/> 调用与骨架代码）：</b></para>
/// <list type="number">
///   <item>把起点放进开放集（一个按代价排序的优先队列），起点代价 g = 0。</item>
///   <item>从优先队列里弹出 g 最小的格子，称它为「当前格」。这就是「确定」了它。</item>
///   <item>若当前格就是终点，沿记录下来的前驱一路回溯，得到路径，结束。</item>
///   <item>否则遍历当前格的四个邻居：新代价 = 当前格 g + 1。
///         若比邻居原记录的 g 更小，就更新邻居的 g，并记下「邻居的前驱是当前格」，
///         然后把邻居按新 g 放进优先队列。</item>
///   <item>重复 2~4，直到到达终点或队列为空（队列空 = 终点被围死，不可达）。</item>
/// </list>
///
/// <para><b>为什么这样得到的是最短路径？</b>
/// 关键在「边权非负」。优先队列每次弹出的都是当前所有候选里 g 最小的，
/// 而任何一条通往它的新路线都只会让代价更大（因为还要再加上非负的一段），
/// 所以它不可能再被改小 —— 弹出即可定案。这就是贪心在此处正确的原因。</para>
///
/// <para><b>它和 A* 的区别：</b>Dijkstra 完全不看终点在哪，向四面八方均匀扩展，
/// 因此必然搜索大量「背对着目标」的格子。它更慢，但好处是
/// 一次搜索就能得到从起点到<b>所有</b>格子的最短距离，适合「单源最短路」类问题。
/// A* 只是把排序键从 g 换成 g + h，就把搜索「拉」向目标，但这个通用性也随之失去。</para>
///
/// <para><b>时间复杂度：</b>O(E log V)，对本项目这种每格 4 条边的栅格，
/// 约等于 O(列数 × 行数 × log(列数 × 行数))。</para>
/// </summary>
public sealed class DijkstraPathfinder : IPathfinder
{
    /// <summary>算法名称，界面与日志里用它区分两种算法。</summary>
    public string Name => "Dijkstra";

    /// <summary>
    /// 在 <paramref name="map"/> 上搜索从 <paramref name="start"/> 到 <paramref name="goal"/> 的最短路径。
    /// </summary>
    public PathfindingResult Search(GridObstacleMap map, GridPoint start, GridPoint goal)
    {
        // Dijkstra 的全部特徴都体现在这两个委托上：
        //
        // 1) 启发函数恒为 0 —— 也就是「我不估计到终点还有多远」。
        //    这一点是 Dijkstra 的本质：它没有任何方向偏好。
        // 2) 优先键只取 g —— f = g + 0 = g，优先扩展「离起点最近」的节点。
        //
        // 换句话说，Dijkstra 就是「启发函数退化为 0 的 A*」。
        // 这句话反过来也成立：A* 是「带方向偏好的 Dijkstra」。
        return GridSearchCore.Search(
            map,
            start,
            goal,
            priorityOf: (g, _) => g,
            heuristicToGoal: _ => 0d);
    }
}
