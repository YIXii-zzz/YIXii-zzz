// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Pathfinding（寻路）
// ═══════════════════════════════════════════════════════════════════
// 回答「从 A 到 B 怎么走」，两套体系并存、共用地图输入：
//   · 几何版（按格数最少）：IPathfinder（本文件）→ AStarPathfinder /
//     DijkstraPathfinder，共用 GridSearchCore 骨架，差异仅在排序键；
//   · 时间版（按耗时最少）：IOrientedPathfinder.cs → OrientedAStar /
//     OrientedDijkstra，状态含朝向，共用 OrientedSearchCore 骨架，
//     边代价由 TravelCostModel 给出（含转弯耗时与起步加速）；
//   · OrientedPathfinderAdapter.cs —— 把时间版包装成 IPathfinder，
//     让 UI 下拉框与 DestinationPlanner 用同一契约消费四种算法；
//   · PathfindingResult / OrientedPathfindingResult / RobotState —— 结果与状态数据。
// 障碍地图 GridObstacleMap 归属 Grid 包（地图数据归 Grid 域），本包通过 using 引用。
// 依赖方向：Pathfinding → Grid / Robots（车体参数），不被反向依赖。
// ═══════════════════════════════════════════════════════════════════

using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// 一个通用的寻路器契约。
/// <para>
/// <b>为什么要抽接口？</b>因为「找一条从 A 到 B 的路」这件事，上层（UI、机器人、
/// 将来的调度系统）只关心结果，不关心过程。把过程藏在接口后面之后：
/// </para>
/// <list type="bullet">
///   <item>上层代码只依赖 <see cref="Search"/> 这一个方法，换算法不改编排代码；</item>
///   <item>测试可以拿同一个用例同时喂给 Dijkstra 与 A*，直接对比两者结果是否等价；</item>
///   <item>将来加 BFS、JPS、Theta*，只要实现本接口即可插进现有管线。</item>
/// </list>
/// <para>
/// 这正是第四步里 <c>ILayer</c> 那套思路在算法层的复用：
/// 调用方依赖抽象，实现类可替换、可组合、可单独验证。
/// </para>
/// </summary>
public interface IPathfinder
{
    /// <summary>
    /// 算法名称，用于界面显示与日志定位。
    /// </summary>
    string Name { get; }

    /// <summary>
    /// 在给定地图上搜索从 <paramref name="start"/> 到 <paramref name="goal"/> 的路径。
    /// <para>
    /// 约定：返回的路径<b>包含</b>起点与终点，且相邻两点必须在四邻域内相邻一格。
    /// 起点等于终点时返回只含一个点的路径；不可达时返回 <see cref="PathfindingResult.Failed"/>。
    /// 实现不得修改传入的地图。
    /// </para>
    /// </summary>
    /// <param name="map">含边界与障碍物的地图。</param>
    /// <param name="start">起点格。</param>
    /// <param name="goal">终点格。</param>
    PathfindingResult Search(GridObstacleMap map, Grid.GridPoint start, Grid.GridPoint goal);
}
