using System.Drawing;
using Rcs.Core.Geometry;

// ═══════════════════════════════════════════════════════════════════
// GridCellGeometry.cs —— 格 ↔ 米 的唯一换算实现
// ═══════════════════════════════════════════════════════════════════
// 模块概述见 GridPrimitives.cs 顶部。本文件只做一件事：给「第 c 列第 r 行」
// 这个抽象编号一个确定的物理位置（格心基准），以及反向的 Floor 取整。
// 全项目只允许这一份换算，否则两套取整约定迟早打架。
// ═══════════════════════════════════════════════════════════════════

namespace Rcs.Core.Grid;

/// <summary>
/// 格子编号与真实世界米坐标之间的换算。
/// <para>
/// <b>这是整个物理化改造的地基，只做一件事：给「第 c 列第 r 行」这个抽象编号
/// 一个确定的物理位置。</b>
/// </para>
/// <para>
/// 历史遗留问题：改造前 <c>Robot</c> 把格点直接算成 <c>column * cellMeters</c>，
/// 也就是落在格子的<b>左上角</b>。后果是机器人视觉上永远骑在网格线上，
/// 而且它同时"属于"相邻的四个格子——物理上说不通，也让它与障碍格的距离永远大于 0，
/// 「安全距离」这类判断根本无从下手。
/// </para>
/// <para>
/// 现在统一改成<b>格心</b>：格 (c,r) 的中心是 ((c+0.5)·边长, (r+0.5)·边长)。
/// 这样做有三个好处：
/// </para>
/// <list type="number">
///   <item>机器人站在自己格子的正中央，与四邻格等距，安全距离计算有意义；</item>
///   <item>它是所有格点的<b>统一平移</b>，格间距仍然是 0.55 米不变，
///         因此所有基于距离/时长的断言完全不受影响；</item>
///   <item>格心 ↔ 格编号的互逆只需一次 Floor，不会出现两套取整约定打架。</item>
/// </list>
/// </remarks>
public static class GridCellGeometry
{
    /// <summary>格心的米坐标。</summary>
    public static PointF CenterOf(GridPoint cell, double cellMeters)
        => new(
            (float)((cell.Column + 0.5) * cellMeters),
            (float)((cell.Row + 0.5) * cellMeters));

    /// <summary>
    /// 米坐标落在哪一个格子里。
    /// <para>
    /// 用 <see cref="Math.Floor"/> 而不是 <see cref="Math.Round"/>：
    /// 格子是<b>区间</b>（第 c 列覆盖 [c·边长, (c+1)·边长)），判断「属于哪个区间」
    /// 的正确操作是向下取整。用四舍五入会得到「最近的格心」，
    /// 那在跨格途中会提前半格就宣称自己已经到达下一格——这正是改造前
    /// <c>Robot.CellFromMeters</c> 与 <c>GridViewport.ScreenToCell</c> 两套约定不一致的根源。
    /// </para>
    /// </summary>
    public static GridPoint CellAt(double xMeters, double yMeters, double cellMeters)
        => new(
            (int)Math.Floor(xMeters / cellMeters),
            (int)Math.Floor(yMeters / cellMeters));

    /// <summary>格子占据的世界矩形，用于几何距离计算与渲染。</summary>
    public static RectF BoundsOf(GridPoint cell, double cellMeters)
        => new(
            (float)(cell.Column * cellMeters),
            (float)(cell.Row * cellMeters),
            (float)((cell.Column + 1) * cellMeters),
            (float)((cell.Row + 1) * cellMeters));
}
