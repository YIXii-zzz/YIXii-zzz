using System.Drawing;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Navigation;

/// <summary>
/// 手动指定目的地的完整流程：屏幕点击 → 格子 → 合法性检查 → 寻路 → 返回可执行路径。
///
/// <para><b>对应课题要求的七个步骤：</b></para>
/// <list type="number">
///   <item>用户在地图上点击目的地 —— 由 UI 层把鼠标坐标交给本类。</item>
///   <item>屏幕坐标转换为网格坐标 —— <see cref="GridViewport.ScreenToCell"/>。</item>
///   <item>检查目标位置是否合法 —— <see cref="Validate"/>。</item>
///   <item>调用 A* 计算路径 —— 走 <see cref="IPathfinder"/> 抽象。</item>
///   <item>获取路径节点集合 —— <see cref="PathfindingResult.Path"/>。</item>
///   <item>机器人按路径逐点移动 —— 由 <see cref="Robot.NavigateTo"/> 消费。</item>
///   <item>到达目标点，任务完成 —— 通过 <see cref="Robot.Arrived"/> 判定。</item>
/// </list>
///
/// <para><b>为什么把这段流程单独做成一个类，而不直接写在窗体的鼠标事件里？</b>
/// 因为其中 2~5 步全是纯逻辑：坐标换算、边界检查、障碍检查、寻路。
/// 放在 UI 里就只能靠人手点击来验证；抽出来之后可以在无窗口环境下
/// 把每种非法输入（地图外、障碍上、被围死、原地点击）全部断言一遍。
/// 窗体那边只剩下"把 e.Location 递进来"和"把结果贴到状态栏"两件事。</para>
///
/// <para><b>与物理仿真的关系：</b>本类只负责"决定去哪、怎么走"，
/// 不参与"走得多快、如何加速减速"。后者由 <see cref="Robot"/> 内部的
/// 运动学积分负责，两者互不干扰 —— 这正是决策与执行分离。</para>
/// </summary>
public sealed class DestinationPlanner
{
    private readonly GridObstacleMap _map;
    private readonly IPathfinder _pathfinder;

    /// <summary>
    /// 创建规划器。
    /// </summary>
    /// <param name="map">障碍地图，用于判断目标是否合法。</param>
    /// <param name="pathfinder">寻路算法；不传则默认用 A*。</param>
    public DestinationPlanner(GridObstacleMap map, IPathfinder? pathfinder = null)
    {
        _map = map ?? throw new ArgumentNullException(nameof(map));

        // 课题要求"调用 A* 计算路径"，因此默认算法就是 A*。
        // 但类型仍是接口，所以界面上切换成 Dijkstra 也不需要改这里。
        _pathfinder = pathfinder ?? new AStarPathfinder();
    }

    /// <summary>
    /// 把一次屏幕点击换算成目标格。
    /// <para>
    /// 只做换算、不做校验，便于 UI 在用户点击的瞬间就先高亮出"点到了哪一格"，
    /// 即使那一格最终不可用也能给出位置反馈。
    /// </para>
    /// </summary>
    public static GridPoint ToCell(GridViewport viewport, Point screen)
    {
        ArgumentNullException.ThrowIfNull(viewport);

        // Point 是整数坐标，PointF 才是换算函数的参数类型；
        // 这里不做半像素补偿，因为点击本来就只能精确到像素。
        return viewport.ScreenToCell(new PointF(screen.X, screen.Y));
    }

    /// <summary>
    /// 校验目标格是否可用。
    /// <para>
    /// 四个检查按"从便宜到昂贵"排序：越界与障碍是 O(1)，
    /// 而"是否被围死"必须真的跑一次寻路才知道，所以放最后。
    /// </para>
    /// </summary>
    /// <param name="cell">待检查的格子。</param>
    /// <param name="from">机器人当前所在格。</param>
    /// <returns>若前两项就失败，返回带原因的拒绝结果；否则返回 null 表示"还需寻路确认"。</returns>
    public DestinationRequest? Validate(GridPoint cell, GridPoint from)
    {
        // 1) 必须在地图范围内 —— 用户可能点到地图外缘的空白区。
        if (!_map.Contains(cell))
        {
            return DestinationRequest.Reject(DestinationStatus.OutsideMap, cell);
        }

        // 2) 不能是障碍 —— 用户可能点到货架上。
        if (_map.IsBlocked(cell))
        {
            return DestinationRequest.Reject(DestinationStatus.Blocked, cell);
        }

        // 3) 原地点击没有意义，直接告知"已经在目标格"，避免白跑一次寻路。
        if (cell == from)
        {
            return DestinationRequest.Reject(DestinationStatus.AlreadyThere, cell);
        }

        // 4) "是否可达"无法靠局部判断得出（可能是被一圈障碍围住的空地），
        //    必须交给寻路算法。因此这里返回 null 表示"局部检查通过，去跑算法"。
        return null;
    }

    /// <summary>
    /// 完整流程：从屏幕点击到一条可执行的路径。
    /// </summary>
    /// <param name="viewport">当前视图（含缩放与平移），决定点击落在哪一格。</param>
    /// <param name="screen">点击的屏幕坐标。</param>
    /// <param name="from">机器人当前所在格。</param>
    /// <param name="startHeading">
    /// 机器人的当前朝向。<b>仅时间代价寻路需要</b>；按格数寻路会忽略它。
    /// 不传也能工作，但时间代价寻路就只能用适配器里上一次的陈旧朝向。
    /// </param>
    /// <returns>包含状态、说明与路径的结果。</returns>
    public DestinationRequest Plan(
        GridViewport viewport,
        Point screen,
        GridPoint from,
        GridDirection? startHeading = null)
    {
        var cell = ToCell(viewport, screen);
        return PlanToCell(cell, from, startHeading);
    }

    /// <summary>
    /// 从已确定的格子开始规划，供 UI 与断言共用。
    /// </summary>
    /// <param name="cell">目标格。</param>
    /// <param name="from">机器人当前所在格。</param>
    /// <param name="startHeading">机器人的当前朝向（可省略）。</param>
    public DestinationRequest PlanToCell(
        GridPoint cell,
        GridPoint from,
        GridDirection? startHeading = null)
    {
        // 前三个便宜检查。
        if (Validate(cell, from) is { } rejection)
        {
            return rejection;
        }

        // 把朝向交给适配器（如果不是时间代价寻路则什么也不做）。
        // 用模式匹配而不是强制转型，是为了让"按格数寻路"这条旧路径零改动地继续工作。
        if (startHeading is { } heading && _pathfinder is OrientedPathfinderAdapter oriented)
        {
            oriented.StartHeading = heading;
        }

        // 第 4 步：真正调用寻路算法。算法内部会顺带告诉我们是否可达。
        var search = _pathfinder.Search(_map, from, cell);

        if (!search.Found)
        {
            return new DestinationRequest(
                DestinationStatus.Unreachable,
                cell,
                search,
                DestinationRequest.DescribeFailure(DestinationStatus.Unreachable, cell));
        }

        return new DestinationRequest(
            DestinationStatus.Accepted,
            cell,
            search,
            DescribeSuccess(cell, search));
    }

    /// <summary>
    /// 把一次成功规划翻译成给用户看的一句话。
    /// <para>
    /// <b>两种代价口径必须分开表述。</b>按格数寻路只能报“多少格”，
    /// 而时间代价寻路能报“预计多少秒、转几次弯”。后者信息量大得多，
    /// 但也只有在寻路真的计算了时间时才敢报——否则就是捏造数据。
    /// 因此用 <see cref="PathfindingResult.HasTimeEstimate"/> 分流。
    /// </para>
    /// <para>
    /// <b>这里说的是「路径点」而不是「节点」。</b><c>StepCount</c> 是<b>路径上经过</b>
    /// 的格数，而 <c>VisitedCount</c> 是算法<b>搜索过程中展开</b>的节点数——
    /// 两者都用“节点”来称呼会直接混为一谈。实测同一张图：
    /// 路径 59 个点，而 Dijkstra 扩展了 3026 个状态。
    /// 说成“59 个节点”会让人以为算法只跑了 59 步。
    /// </para>
    /// </summary>
    private static string DescribeSuccess(GridPoint cell, PathfindingResult search)
    {
        if (search.CostSeconds is { } seconds)
        {
            return $"目标 ({cell.Column},{cell.Row})：{search.StepCount} 个路径点，"
                + $"预计 {seconds:F1} s，走 {search.Cost:F0} 格，转 {search.TurnCount} 次弯";
        }

        return $"目标 ({cell.Column},{cell.Row})：{search.StepCount} 个路径点，代价 {search.Cost:F0} 格";
    }
}
