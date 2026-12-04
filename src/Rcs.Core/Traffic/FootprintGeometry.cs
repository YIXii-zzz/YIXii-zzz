using System.Drawing;
using Rcs.Core.Geometry;
using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Traffic（多机交通协调）
// ═══════════════════════════════════════════════════════════════════
// 回答「多台机器人同时跑，谁此刻能走、走多快、谁让谁」：
//   · TrafficCoordinator.cs —— 预约表 + 每步裁决 + 死锁仲裁 + 随机任务分发，
//     由 SimulationEngine 在每个仿真步开头调用一次（收集 → 裁决 → 提交）；
//   · FootprintGeometry.cs（本文件）—— 车体矩形 × 车体矩形 的精确几何距离，
//     两车避让判定与「车 × 货架」共用同一套有向矩形数学，不是格心近似。
// 约定：所有判定基于矩形边界（含安全边距），预测占用沿未来路径采样位姿，
// 时间窗重叠才构成冲突；预约以格为单位、先到先得，死锁按编号仲裁让行。
// 依赖方向：Traffic → Robots / Grid / Geometry / Pathfinding，不被下层依赖。
// ═══════════════════════════════════════════════════════════════════

/// <summary>
/// 两车车体（有向矩形）之间的精确最短距离。
/// <para>
/// 与 <see cref="Geometry2D.DistanceOrientedRectToRect"/>（车 × 轴对齐障碍格）同族：
/// 中心互含判 0；否则取「A 的四条边到 B 的四条边」与「B 的四条边到 A 的四条边」
/// 的最小段段距离。两个凸多边形不相交时，最近点对必然落在某条边上，
/// 因此边×边枚举是精确解而非采样近似。
/// </para>
/// </summary>
public static class FootprintGeometry
{
    /// <summary>
    /// 两个有向矩形（车体）外轮廓之间的最短距离（米）；相交或互含时为 0。
    /// </summary>
    public static double Distance(
        PointF centerA, double halfLengthA, double halfWidthA, double headingA,
        PointF centerB, double halfLengthB, double halfWidthB, double headingB)
    {
        var a = Geometry2D.OrientedRectCorners(centerA, halfLengthA, halfWidthA, headingA);
        var b = Geometry2D.OrientedRectCorners(centerB, halfLengthB, halfWidthB, headingB);

        // 中心落在对方矩形内 → 已经压上去了（与车×障碍判据同口径）。
        if (ContainsPoint(b, centerA) || ContainsPoint(a, centerB))
        {
            return 0d;
        }

        var best = double.PositiveInfinity;
        for (var i = 0; i < 4; i++)
        {
            var a1 = a[i];
            var a2 = a[(i + 1) % 4];
            for (var j = 0; j < 4; j++)
            {
                var d = Geometry2D.DistanceSegmentToSegment(a1, a2, b[j], b[(j + 1) % 4]);
                if (d < best)
                {
                    best = d;
                    if (best <= 0d)
                    {
                        return 0d;
                    }
                }
            }
        }

        return best;
    }

    /// <summary>点是否在凸四边形（角点按序）内：叉积同侧法，边界算在内。</summary>
    private static bool ContainsPoint(PointF[] corners, PointF p)
    {
        var sign = 0;
        for (var i = 0; i < corners.Length; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % corners.Length];
            var cross = ((b.X - a.X) * (p.Y - a.Y)) - ((b.Y - a.Y) * (p.X - a.X));
            if (Math.Abs(cross) < 1e-9f)
            {
                continue;
            }

            var s = cross > 0 ? 1 : -1;
            if (sign == 0)
            {
                sign = s;
            }
            else if (s != sign)
            {
                return false;
            }
        }

        return true;
    }

    /// <summary>
    /// 两车在给定姿态下是否满足安全间隔：车体距离 &gt; 双方安全边距之和。
    /// </summary>
    public static bool IsClear(
        PointF centerA, RobotPhysicalSpec specA, double headingA,
        PointF centerB, RobotPhysicalSpec specB, double headingB)
    {
        var required = specA.SafetyMarginMeters + specB.SafetyMarginMeters;
        var distance = Distance(
            centerA, specA.HalfLengthMeters, specA.HalfWidthMeters, headingA,
            centerB, specB.HalfLengthMeters, specB.HalfWidthMeters, headingB);
        return distance > required;
    }

    /// <summary>
    /// <see cref="IsClear"/> 的快速版本：先用<b>包围圆</b>粗筛，明显不相交时直接返回 true，
    /// 只有包围圆相交才做精确的矩形边×边距离（16 段段距离）。
    /// <para>
    /// <b>为什么不漏判：</b>有向矩形的外接圆半径是它到中心的最大距离，
    /// 中心距 &gt; 两个外接圆半径之和 + 双方安全边距时，矩形间距必然大于安全边距，
    /// 这是严格的上界推理，不是近似。
    /// </para>
    /// <para>
    /// <b>为什么值得：</b>冲突检查是每台 × 每台的位姿对，调用量正比于 N²×P²。
    /// 精确判定要算 16 次线段距离（实测 0.845 μs），而包围圆粗筛只是一次平方距离比较
    /// （几十 ns）。实测 80 台场景中绝大多数位姿对相距很远，粗筛能拦掉绝大部分。
    /// </para>
    /// </summary>
    public static bool IsClearFast(
        PointF centerA, RobotPhysicalSpec specA, double headingA,
        PointF centerB, RobotPhysicalSpec specB, double headingB)
    {
        var dx = (double)centerB.X - centerA.X;
        var dy = (double)centerB.Y - centerA.Y;
        var squared = (dx * dx) + (dy * dy);

        var reach = specA.CircumscribedRadiusMeters + specB.CircumscribedRadiusMeters
            + specA.SafetyMarginMeters + specB.SafetyMarginMeters;

        // 包围圆相距超过「两圆半径 + 双方边距」→ 矩形必然也相距超过边距，可以早退。
        if (squared > reach * reach)
        {
            return true;
        }

        return IsClear(centerA, specA, headingA, centerB, specB, headingB);
    }

    /// <summary>
    /// 旋转扫掠安全检查：A 正在原地旋转（扫过外接圆），B 的车体（若 B 也在转则取其扫掠圆）
    /// 不得伸进 A 的扫掠圆 + 双方安全边距。返回 true 表示扫掠区空闲、可以转。
    /// <para>
    /// 用「圆心距 − B 的等效半径」与「A 外接圆 + 边距」比较：B 不转时等效半径取
    /// 其外接圆（保守，覆盖任意朝向），B 在转时同样取外接圆。这是圆盘×圆盘判据，
    /// 比矩形×圆盘更保守但绝不会漏判——旋转安全宁可多等不可撞。
    /// </para>
    /// </summary>
    public static bool IsSweepClear(
        PointF centerA, RobotPhysicalSpec specA,
        PointF centerB, RobotPhysicalSpec specB, double headingB, bool bAlsoRotating)
    {
        var dx = centerA.X - centerB.X;
        var dy = centerA.Y - centerB.Y;
        var centerDistance = Math.Sqrt((dx * dx) + (dy * dy));

        var radiusA = specA.CircumscribedRadiusMeters;
        var radiusB = specB.CircumscribedRadiusMeters;
        var required = radiusA + radiusB + specA.SafetyMarginMeters + specB.SafetyMarginMeters;
        return centerDistance > required;
    }

    /// <summary>
    /// 行驶位姿是否落在对方旋转扫掠圆之外：A 的矩形（当前朝向）到 B 圆心的距离
    /// 必须 &gt; B 外接圆 + 双方边距。返回 true 表示不在扫掠区内。
    /// </summary>
    public static bool IsPoseOutsideSweep(
        PointF centerA, RobotPhysicalSpec specA, double headingA,
        PointF centerB, RobotPhysicalSpec specB)
    {
        // 矩形到点（圆心）的精确距离：中心在内判 0，否则取四条边到该点的最短距离。
        var corners = Geometry2D.OrientedRectCorners(
            centerA, specA.HalfLengthMeters, specA.HalfWidthMeters, headingA);

        var distance = double.PositiveInfinity;
        if (ContainsPoint(corners, centerB))
        {
            distance = 0d;
        }
        else
        {
            for (var i = 0; i < 4; i++)
            {
                var d = Geometry2D.DistancePointToSegment(centerB, corners[i], corners[(i + 1) % 4]);
                if (d < distance)
                {
                    distance = d;
                }
            }
        }

        var required = specB.CircumscribedRadiusMeters + specA.SafetyMarginMeters + specB.SafetyMarginMeters;
        return distance > required;
    }
}
