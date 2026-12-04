using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.UI.Rendering;

/// <summary>
/// 一帧绘制所需要<b>全部输入</b>的快照集合。
/// <para>
/// 这是渲染层与业务层之间唯一的数据通道：业务对象（<see cref="Robot"/> 等）
/// 从不直接交给图层，而是先转成不可变的 <see cref="RobotSnapshot"/>，
/// 再连同坐标换算器一起打包成这个结构体传下去。
/// </para>
/// <para>
/// <b>为什么做成结构体？</b>它每帧都会构造一次（60 FPS 下每秒 60 个），
/// 字段只是三个引用/值，放在栈上没有堆分配，不会给 GC 制造压力。
/// 又因为所有字段都不可变（<c>record struct</c> 的属性是 init-only），
/// 跨线程传递也不存在撕裂读取问题。
/// </para>
/// <para>
/// <b>为什么把 Robots 的列表也放进来，而不是让图层自己持有？</b>
/// 若图层持有数据，它就从「画家」变成了「有状态的数据仓库」，
/// 数据什么时候更新、是否与视图同步就变得难以推理。
/// 现在图层是纯函数式的：输入相同 → 画面必然相同，因此可以直接用离屏位图做像素级断言。
/// </para>
/// </summary>
/// <param name="Viewport">世界坐标（米）与屏幕像素的双向换算器，所有图层共用同一个，保证图层间绝对对齐。</param>
/// <param name="Robots">本帧要绘制的机器人快照；不允许为 null，无机器人时请传空数组。</param>
/// <param name="HighlightedRobotId">需要高亮的机器人编号；null 表示不高亮任何一台。</param>
/// <param name="ObstacleMap">障碍地图；null 表示不画障碍层。</param>
/// <param name="GoalCell">寻路目标格；null 表示未指定目的地，不画目标标记。</param>
/// <param name="AlgorithmName">当前寻路算法名（"A*" / "Dijkstra"）；用于给路径选择不同配色。</param>
/// <param name="RobotSpec">
/// 车体物理参数。绘制层靠它把"米"换成"像素"，从而画出与实车一致的比例，
/// 并保证渲染上的车身边界与碰撞判定用的是同一个尺寸真源。
/// </param>
/// <param name="ShowClearance">是否绘制安全包络圈（外接圆 + 安全边距）。</param>
/// <param name="ShowRoute">是否绘制剩余路径虚线。关闭后只画车体，地图更干净。</param>
public readonly record struct SceneContext(
    GridViewport Viewport,
    IReadOnlyList<RobotSnapshot> Robots,
    int? HighlightedRobotId,
    GridObstacleMap? ObstacleMap = null,
    GridPoint? GoalCell = null,
    string? AlgorithmName = null,
    RobotPhysicalSpec? RobotSpec = null,
    bool ShowClearance = false,
    bool ShowRoute = true)
{
    /// <summary>
    /// 车体物理参数的兜底值：调用方未提供时使用默认规格。
    /// <para>
    /// 做成属性而不是在 <c>Draw</c> 里到处写 <c>?? RobotPhysicalSpec.Default</c>，
    /// 是为了让图层代码读起来像"取参数"而不是"防御空值"。
    /// </para>
    /// </summary>
    public RobotPhysicalSpec Spec => RobotSpec ?? RobotPhysicalSpec.Default;
}
