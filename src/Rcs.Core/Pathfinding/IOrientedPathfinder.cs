using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// <b>朝向感知寻路的契约。</b>与 <see cref="IPathfinder"/> 的区别是起点带朝向、代价是时间。
/// <para>
/// <b>为什么不直接改 <see cref="IPathfinder"/>？</b>
/// 因为它是现有纯格子寻路的稳定抽象，UI 的下拉框、<c>DestinationPlanner</c>、
/// 以及全部既有测试都依赖它。给它加参数会同时波及这些地方。
/// </para>
/// <para>
/// 新开一个接口则让两套寻路体系<b>并存</b>：
/// 旧的按格数最少走，新的按耗时最少走，用户可以在界面上直接对比同一张地图上
/// 两种策略给出的不同路径。这个对比本身就是很有说服力的演示。
/// </para>
/// </summary>
public interface IOrientedPathfinder
{
    /// <summary>算法名称，用于界面显示与日志定位。</summary>
    string Name { get; }

    /// <summary>
    /// 在给定地图上搜索从 <paramref name="start"/>（含朝向）到 <paramref name="goal"/> 的时间最优路径。
    /// </summary>
    /// <param name="map">含障碍的地图。</param>
    /// <param name="start">起始状态：格子 + 车头朝向。</param>
    /// <param name="goal">终点格（不约束到达时的朝向）。</param>
    /// <param name="model">时间代价模型，两个算法共用同一份。</param>
    OrientedPathfindingResult Search(
        GridObstacleMap map,
        RobotState start,
        GridPoint goal,
        TravelCostModel model);
}

/// <summary>
/// 朝向感知的 <b>Dijkstra</b>：只看已经花掉的时间，不看剩余估计。
/// <para>
/// 它对任何代价函数都成立（不需要代价可采纳），因此是最可靠的基准——
/// 拿它的结果去检验 A* 是否真的最优，正是 <c>PathfindingTests</c> 里已有的做法。
/// </para>
/// <para>
/// 代价是扩展状态多：状态空间从 900 格变成 3600 个「格×朝向」，
/// 而 Dijkstra 没有方向感，往往要把大半张图都摸一遍。
/// </para>
/// </summary>
public sealed class OrientedDijkstraPathfinder : IOrientedPathfinder
{
    public string Name => "Dijkstra·时间";

    public OrientedPathfindingResult Search(
        GridObstacleMap map,
        RobotState start,
        GridPoint goal,
        TravelCostModel model)
    {
        // priorityOf 只用 g，不碰 h —— 这就是 Dijkstra 与 A* 的全部差别。
        return OrientedSearchCore.Search(
            map,
            start,
            goal,
            model,
            priorityOf: (g, _) => g,
            useHeuristic: false);
    }
}

/// <summary>
/// 朝向感知的 <b>A*</b>：<c>f = g + h</c>，<c>g</c> 是已花时间，<c>h</c> 是剩余时间下界。
/// <para>
/// <b>正确性前提</b>：<c>h</c> 必须可采纳（永不高估），
/// 这一点由 <see cref="TravelCostModel.HeuristicSeconds"/> 的设计保证，
/// 并在 <c>TravelCostModelTests</c> 里对整张地图做了全量扫描验证。
/// </para>
/// <para>
/// 相比 Dijkstra，它能把搜索拉向目标方向，扩展的状态数明显更少。
/// 但要注意：因为 <c>h</c> 刻意<b>不计入转弯时间</b>（无法安全估计），
/// 它比几何版的曼哈顿启发要"松"一些，因此扩展数优势会比纯格子版小。
/// 这是为了保住最优性而接受的代价。
/// </para>
/// </summary>
public sealed class OrientedAStarPathfinder : IOrientedPathfinder
{
    public string Name => "A*·时间";

    public OrientedPathfindingResult Search(
        GridObstacleMap map,
        RobotState start,
        GridPoint goal,
        TravelCostModel model)
    {
        // 与 Dijkstra 逐行对照，唯一区别是这里多加了 h。
        //
        //   Dijkstra: priorityOf = (g, _) => g        // 只看已付出的时间
        //   A*      : priorityOf = (g, h) => g + h    // 已付出 + 预计剩余
        return OrientedSearchCore.Search(
            map,
            start,
            goal,
            model,
            priorityOf: (g, h) => g + h,
            useHeuristic: true);
    }
}
