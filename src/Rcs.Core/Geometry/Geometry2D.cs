using System.Drawing;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Geometry（二维几何）
// ═══════════════════════════════════════════════════════════════════
// 最底层的纯几何工具，不依赖任何业务模块：
//   · RectF      —— 轴对齐矩形（两条边界表达，避免 Left+Width 的浮点漂移）；
//   · Geometry2D —— 点/线段/矩形之间的距离函数（内部统一升 double，
//                   保证与 0.06 m 级安全边距比较时不抖动）。
// 被 Grid（格边界）、Motion（车身占地）、Navigation（净空判定）共用。
// ═══════════════════════════════════════════════════════════════════

namespace Rcs.Core.Geometry;

/// <summary>
/// 轴对齐矩形（左上角 + 右下角），单位与调用方一致——本项目中一律是「米」。
/// </summary>
/// <remarks>
/// <para>
/// 为什么不用 <see cref="RectangleF"/>？因为它用「左上角 + 宽高」表达，
/// 而本项目所有障碍物的天然描述是「第 c 列到第 c+1 列、第 r 行到第 r+1 行」，
/// 也就是两条边界。<see cref="RectangleF"/>.Right 还会因浮点舍入与 Left+Width 不一致，
/// 距离计算里这种不一致会变成难以复现的偏差。
/// </para>
/// </remarks>
public readonly record struct RectF(float Left, float Top, float Right, float Bottom)
{
    /// <summary>宽度（米）。</summary>
    public float Width => Right - Left;

    /// <summary>高度（米）。</summary>
    public float Height => Bottom - Top;

    /// <summary>几何中心。</summary>
    public PointF Center => new((Left + Right) / 2f, (Top + Bottom) / 2f);

    /// <summary>点是否落在矩形内部（含边界）。</summary>
    public bool Contains(PointF point)
        => point.X >= Left && point.X <= Right && point.Y >= Top && point.Y <= Bottom;

    /// <summary>两个轴对齐矩形是否有重叠（含贴合边界）。</summary>
    public bool Intersects(RectF other)
        => Left <= other.Right && other.Left <= Right && Top <= other.Bottom && other.Top <= Bottom;
}

/// <summary>
/// 二维几何工具：点、线段、矩形之间的距离。
/// <para>
/// <b>为什么需要这一组函数？</b>物理化之后，「机器人能不能站在这里」不再是一个布尔标记，
/// 而是一句几何判断：机器人占的那块区域，到每个障碍物、每面墙的最短距离是否都 ≥ 安全边距。
/// 距离函数把这句话变成可计算、可断言、可单元测试的东西。
/// </para>
/// <para>
/// 全部返回 <see cref="double"/>：输入是 <see cref="PointF"/>（因为路径点用 PointF），
/// 但距离在比较时要和 0.06 米这种量级的安全边距比大小，
/// 用 float 会在临界值附近出现「差 1e-7 就算碰撞」的抖动，所以内部统一升到 double 再算。
/// </para>
/// </summary>
public static class Geometry2D
{
    /// <summary>两点距离。</summary>
    public static double Distance(PointF a, PointF b)
    {
        var dx = (double)b.X - a.X;
        var dy = (double)b.Y - a.Y;
        return Math.Sqrt((dx * dx) + (dy * dy));
    }

    /// <summary>
    /// 点到线段的最短距离。
    /// <para>
    /// 做法是把点投影到线段所在直线上，得到参数 <c>t</c>；
    /// 把 <c>t</c> 夹到 [0,1] 就自然处理了「垂足落在线段外」的情况——
    /// 此时最近点退化到端点，距离就是到端点的距离。
    /// </para>
    /// </summary>
    public static double DistancePointToSegment(PointF point, PointF a, PointF b)
    {
        var abx = (double)b.X - a.X;
        var aby = (double)b.Y - a.Y;

        var lengthSquared = (abx * abx) + (aby * aby);
        if (lengthSquared <= 0d)
        {
            // 退化成点。
            return Distance(point, a);
        }

        var apx = (double)point.X - a.X;
        var apy = (double)point.Y - a.Y;

        var t = ((apx * abx) + (apy * aby)) / lengthSquared;
        t = Math.Clamp(t, 0d, 1d);

        var closestX = a.X + (abx * t);
        var closestY = a.Y + (aby * t);

        var dx = point.X - closestX;
        var dy = point.Y - closestY;
        return Math.Sqrt((dx * dx) + (dy * dy));
    }

    /// <summary>
    /// 点到轴对齐矩形的最短距离。点在矩形内部时返回 0（这与「有向距离」不同，
    /// 我们只关心「有没有越界」，不需要知道越了多深）。
    /// </summary>
    public static double DistancePointToRect(PointF point, RectF rect)
    {
        if (rect.Contains(point))
        {
            // 注意：包含判定用的是闭区间，因此「恰好压在边界上」也会返回 0。
            // 对安全距离判定来说这偏保守（贴着边就算 0 距离），正是我们想要的。
            return 0d;
        }

        // 分别求出 X、Y 方向上「超出矩形」的缺口；两者组合就是到矩形的最近距离。
        //   在区间内 → 缺口 0；在区间左侧 → 缺口 = Left - X；右侧同理。
        var gapX = Math.Max(Math.Max(rect.Left - (double)point.X, (double)point.X - rect.Right), 0d);
        var gapY = Math.Max(Math.Max(rect.Top - (double)point.Y, (double)point.Y - rect.Bottom), 0d);

        return Math.Sqrt((gapX * gapX) + (gapY * gapY));
    }

    /// <summary>
    /// 两条线段之间的最短距离。
    /// <para>
    /// 平面上的两条线段如果不相交，最短距离必然出现在「某个端点到对方线段」上，
    /// 所以先判相交（相交则为 0），否则取四个端点到对方线段距离的最小值。
    /// 这比通用的「线段-线段距离」公式短得多，而且不会有除零分支。
    /// </para>
    /// </summary>
    public static double DistanceSegmentToSegment(PointF a1, PointF a2, PointF b1, PointF b2)
    {
        if (SegmentsIntersect(a1, a2, b1, b2))
        {
            return 0d;
        }

        return Math.Min(
            Math.Min(DistancePointToSegment(a1, b1, b2), DistancePointToSegment(a2, b1, b2)),
            Math.Min(DistancePointToSegment(b1, a1, a2), DistancePointToSegment(b2, a1, a2)));
    }

    /// <summary>线段到轴对齐矩形的最短距离。线段穿过矩形时返回 0。</summary>
    public static double DistanceSegmentToRect(PointF a, PointF b, RectF rect)
    {
        // 任一端点在矩形内，或线段与矩形某条边相交 → 距离为 0。
        if (rect.Contains(a) || rect.Contains(b))
        {
            return 0d;
        }

        var topLeft = new PointF(rect.Left, rect.Top);
        var topRight = new PointF(rect.Right, rect.Top);
        var bottomRight = new PointF(rect.Right, rect.Bottom);
        var bottomLeft = new PointF(rect.Left, rect.Bottom);

        if (SegmentsIntersect(a, b, topLeft, topRight)
            || SegmentsIntersect(a, b, topRight, bottomRight)
            || SegmentsIntersect(a, b, bottomRight, bottomLeft)
            || SegmentsIntersect(a, b, bottomLeft, topLeft))
        {
            return 0d;
        }

        // 不相交时，最近距离一定出现在「端点 ↔ 矩形边」或「端点 ↔ 线段」上。
        return Math.Min(
            Math.Min(DistancePointToRect(a, rect), DistancePointToRect(b, rect)),
            Math.Min(
                Math.Min(DistancePointToSegment(topLeft, a, b), DistancePointToSegment(topRight, a, b)),
                Math.Min(DistancePointToSegment(bottomRight, a, b), DistancePointToSegment(bottomLeft, a, b))));
    }

    /// <summary>
    /// 计算「有朝向的矩形」（机器人车身）的四个角点。
    /// <para>
    /// 角点顺序为：右前、右后、左后、左前（相对于车头方向），
    /// 也就是一个闭合的顺序环，方便直接当作四条边来遍历。
    /// </para>
    /// </summary>
    /// <param name="center">车身中心。</param>
    /// <param name="halfLength">沿车头方向的半长。</param>
    /// <param name="halfWidth">垂直车头方向的半宽。</param>
    /// <param name="headingRadians">
    /// 车头方向弧度。与 <c>GridDirection.HeadingRadians</c> 同一约定：
    /// 0 = 东、π/2 = 南（屏幕 Y 向下）。因此「向右 / 向前」的基向量就是 (cos, sin)。
    /// </param>
    public static PointF[] OrientedRectCorners(PointF center, double halfLength, double halfWidth, double headingRadians)
    {
        // 前向单位向量。
        var forwardX = Math.Cos(headingRadians);
        var forwardY = Math.Sin(headingRadians);

        // 右向单位向量 = 前向顺时针旋转 90°。屏幕 Y 轴向下，
        // 所以顺时针 90° 的旋转矩阵是 (dy, -dx) 的反号，直接写成分量更不容易错。
        var rightX = -forwardY;
        var rightY = forwardX;

        return new[]
        {
            Offset(center, forwardX, forwardY, rightX, rightY, +halfLength, +halfWidth),
            Offset(center, forwardX, forwardY, rightX, rightY, -halfLength, +halfWidth),
            Offset(center, forwardX, forwardY, rightX, rightY, -halfLength, -halfWidth),
            Offset(center, forwardX, forwardY, rightX, rightY, +halfLength, -halfWidth),
        };

        static PointF Offset(
            PointF center,
            double forwardX,
            double forwardY,
            double rightX,
            double rightY,
            double alongLength,
            double alongWidth)
            => new(
                (float)(center.X + (forwardX * alongLength) + (rightX * alongWidth)),
                (float)(center.Y + (forwardY * alongLength) + (rightY * alongWidth)));
    }

    /// <summary>
    /// 有朝向矩形到轴对齐矩形的最短距离（两条边围成的区域之间，而非角点之间）。
    /// </summary>
    public static double DistanceOrientedRectToRect(PointF center, double halfLength, double halfWidth, double headingRadians, RectF rect)
    {
        var corners = OrientedRectCorners(center, halfLength, halfWidth, headingRadians);

        // 中心落在障碍里 → 已经压上去了。
        if (rect.Contains(center))
        {
            return 0d;
        }

        var best = double.PositiveInfinity;
        for (var i = 0; i < corners.Length; i++)
        {
            var from = corners[i];
            var to = corners[(i + 1) % corners.Length];
            best = Math.Min(best, DistanceSegmentToRect(from, to, rect));
            if (best <= 0d)
            {
                return 0d;
            }
        }

        return best;
    }

    /// <summary>
    /// 判断两条线段是否相交。
    /// <para>
    /// 用叉积定侧法：两条线段相交 ⟺ 各自两端点都落在对方所在直线的两侧（或压在线上）。
    /// 用 <c>&lt;= 0</c> 而不是 <c>&lt; 0</c>，把「端点恰好压在另一条线段上」也算相交，
    /// 这与安全距离的保守取向一致。
    /// </para>
    /// </summary>
    public static bool SegmentsIntersect(PointF a1, PointF a2, PointF b1, PointF b2)
    {
        var d1 = Cross(b1, b2, a1);
        var d2 = Cross(b1, b2, a2);
        var d3 = Cross(a1, a2, b1);
        var d4 = Cross(a1, a2, b2);

        if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0))
            && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)))
        {
            return true;
        }

        // 共线/压线的情形：退化成「点是否落在线段上」。
        return (Math.Abs(d1) <= Epsilon && IsOnSegment(b1, b2, a1))
            || (Math.Abs(d2) <= Epsilon && IsOnSegment(b1, b2, a2))
            || (Math.Abs(d3) <= Epsilon && IsOnSegment(a1, a2, b1))
            || (Math.Abs(d4) <= Epsilon && IsOnSegment(a1, a2, b2));
    }

    private const double Epsilon = 1e-12;

    /// <summary>叉积 (b - a) × (c - a)，符号表示 c 在 ab 的哪一侧。</summary>
    private static double Cross(PointF a, PointF b, PointF c)
    {
        var abx = (double)b.X - a.X;
        var aby = (double)b.Y - a.Y;
        var acx = (double)c.X - a.X;
        var acy = (double)c.Y - a.Y;
        return (abx * acy) - (aby * acx);
    }

    /// <summary>点是否落在线段（含端点）上。调用方已保证三点共线。</summary>
    private static bool IsOnSegment(PointF a, PointF b, PointF point)
        => point.X >= Math.Min(a.X, b.X) && point.X <= Math.Max(a.X, b.X)
        && point.Y >= Math.Min(a.Y, b.Y) && point.Y <= Math.Max(a.Y, b.Y);
}
