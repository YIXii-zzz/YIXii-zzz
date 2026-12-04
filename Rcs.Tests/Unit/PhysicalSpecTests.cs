using Xunit;
using System.Drawing;
using Rcs.Core.Geometry;
using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 物理参数与几何工具的验证。
/// <para>
/// 这一组测试的作用不是"证明代码能跑"，而是把几个<b>极易算错却极其关键</b>的几何量钉死：
/// 外接圆半径必须用对角线而不是半长、缩放系数必须恰好让旋转放得下、
/// 格心与格编号必须严格互逆。后续所有安全性判断都建立在这些数字上，
/// 错一个就会表现为"机器人在仿真里撞穿货架但测试全绿"。
/// </para>
/// </summary>
public sealed class PhysicalSpecTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static readonly RobotPhysicalSpec Spec = RobotPhysicalSpec.Default;

    // ───────────────────────────── 实车尺寸与缩放 ─────────────────────────────

    [Fact]
    public void 实车尺寸应为图纸的486乘380毫米()
    {
        Assert.Equal(0.486d, RobotPhysicalSpec.RealBodyLengthMeters, 12);
        Assert.Equal(0.380d, RobotPhysicalSpec.RealBodyWidthMeters, 12);
    }

    [Fact]
    public void 缩放系数应恰好让外接圆加边距不超过半格()
    {
        // 期望值硬编码：k = (0.275 − 0.06 − 0.002) / 0.3084623153644542 = 0.6905219515983222
        // 不能用 Spec.CircumscribedRadiusMeters 之类派生量自比——那样改错实现测试也绿。
        Assert.Equal(0.6905219515983222d, Spec.Scale, 9);

        // 缩放后车体尺寸：486×k = 335.5937 mm，380×k = 262.3983 mm
        Assert.Equal(0.335593668476785d, Spec.BodyLengthMeters, 9);
        Assert.Equal(0.262398341607362d, Spec.BodyWidthMeters, 9);

        // 长宽比必须原样保留，否则外形就不再是实车比例。
        Assert.Equal(
            RobotPhysicalSpec.RealBodyLengthMeters / RobotPhysicalSpec.RealBodyWidthMeters,
            Spec.BodyLengthMeters / Spec.BodyWidthMeters,
            9);
    }

    [Fact]
    public void 缩放后外接圆半径应等于半格减边距减余量()
    {
        // 0.275 − 0.06 − 0.002 = 0.213
        Assert.Equal(0.213d, Spec.CircumscribedRadiusMeters, 7);
        Assert.Equal(0.273d, Spec.RotationClearanceMeters, 7);

        // 关键断言：旋转净空必须【严格小于】半格，否则仿真里转不过身。
        Assert.True(
            Spec.RotationClearanceMeters < (Grid.CellMeters / 2d),
            "旋转净空必须严格小于半格，否则边界格全部无法原地转向");
    }

    [Fact]
    public void 外接圆半径必须按对角线计算而不是半长()
    {
        // √(0.1677968² + 0.1311991²) = 0.213
        Assert.True(
            Spec.CircumscribedRadiusMeters > Spec.HalfLengthMeters,
            "外接圆半径必须大于半长；相等说明退化成圆形车体或在用半长充当半径");
    }

    // ──────────────────────── 与 0.55 m 格距的兼容性 ────────────────────────

    [Fact]
    public void 原地转向在最紧身的格心也必须可行()
    {
        // 这是整个缩放设计的核心目标：连「正交四邻全是货架」的格子都能转身。
        Assert.True(
            Spec.CanRotateInTightCell(Grid),
            "缩放后仍无法在紧身格原地转向，说明缩放系数没算对");
    }

    [Fact]
    public void 直行时横向与纵向净空都应满足安全边距()
    {
        // 侧向：0.275 − 0.131199170803681 − 0.06 = 0.0838008291963188
        Assert.Equal(0.0838008291963188d, Spec.LateralClearanceWhenTravelling(Grid), 9);

        // 纵向：0.55 − 0.167796834238392 − 0.06 = 0.322203165761608
        Assert.Equal(0.322203165761608d, Spec.LongitudinalClearanceWhenTravelling(Grid), 9);

        Assert.True(Spec.FitsInHalfCorridor(Grid), "直行必须放得下，否则物理化方案不成立");
    }

    // ───────────────────────────── 旋转耗时曲线 ─────────────────────────────

    [Fact]
    public void 九十度原地旋转耗时应符合旋转曲线公式()
    {
        // 旋转耗时是“加速—匀速—减速”三段曲线，公式分两种情形，
        // 由临界角 θ* = ω²/α 决定：θ ≤ θ* 走三角形（t = 2√(θ/α)），否则走梯形（t = θ/ω + ω/α）。
        //
        // 【为何不再写死 1.5 s】原断言 `Assert.Equal(1.5, ...)` 是 ω=90°/s、α=180°/s² 时的值。
        // 为改善交互观感把参数调成 ω=540°/s、α=1080°/s² 后，临界角从 45° 变成 270°，
        // 于是 90° 从梯形区间搬到了**三角形**区间，耗时从 1.5 s 变成 0.577 s。
        // 写死数字的断言全部失效，而公式本身是对的。
        // 改成“先判区间、再对公式”，验的就是公式而不是某个特定参数下的结果。
        var expected = ExpectedRotationSeconds(Spec, Math.PI / 2);
        Assert.Equal(expected, Spec.RotationTimeSeconds(Math.PI / 2), 12);
    }

    [Fact]
    public void 一百八十度旋转耗时应符合旋转曲线公式()
    {
        var expected = ExpectedRotationSeconds(Spec, Math.PI);
        Assert.Equal(expected, Spec.RotationTimeSeconds(Math.PI), 12);

        // 逻辑不变量（与参数无关）：角度更大必须更耗时。
        Assert.True(Spec.RotationTimeSeconds(Math.PI) > Spec.RotationTimeSeconds(Math.PI / 2));
    }

    /// <summary>
    /// 按“加速—匀速—减速”三段曲线独立复算旋转耗时。
    /// <para>
    /// 这里刻意把公式写一遍而不是调用被测代码，否则就成了自证循环：
    /// 两边同时错也会通过。
    /// </para>
    /// </summary>
    private static double ExpectedRotationSeconds(RobotPhysicalSpec spec, double angle)
    {
        var omega = spec.MaxAngularSpeedRadPerSecond;
        var alpha = spec.AngularAccelerationRadPerSecondSquared;
        var criticalAngle = omega * omega / alpha;

        return angle <= criticalAngle
            ? 2d * Math.Sqrt(angle / alpha)
            : (angle / omega) + (omega / alpha);
    }

    [Fact]
    public void 小角度旋转应走三角形曲线()
    {
        // 临界角 θ* = ω²/α。取远小于临界角的角度，此时车加不到最大角速度就要减速。
        var omega = Spec.MaxAngularSpeedRadPerSecond;
        var alpha = Spec.AngularAccelerationRadPerSecondSquared;
        var criticalAngle = (omega * omega) / alpha;

        var angle = criticalAngle / 8d;
        var expected = 2d * Math.Sqrt(angle / alpha);

        Assert.Equal(expected, Spec.RotationTimeSeconds(angle), 12);

        // 三角形区间的特征：再往下翻倍角度，耗时只增大 √2 倍（而不是翻倍）。
        var doubled = Spec.RotationTimeSeconds(angle * 2d);
        Assert.Equal(Math.Sqrt(2d), doubled / expected, 9);
    }

    [Fact]
    public void 零角度旋转应耗时为0()
    {
        Assert.Equal(0d, Spec.RotationTimeSeconds(0));
    }

    [Fact]
    public void 旋转耗时应对角度单调递增()
    {
        var previous = -1d;
        for (var degrees = 0; degrees <= 180; degrees += 5)
        {
            var seconds = Spec.RotationTimeSeconds(degrees * Math.PI / 180d);
            Assert.True(seconds >= previous, $"{degrees}° 的耗时 {seconds} 小于更小角度的 {previous}");
            previous = seconds;
        }
    }

    [Fact]
    public void 旋转方向应取绝对值从而左右对称()
    {
        Assert.Equal(
            Spec.RotationTimeSeconds(Math.PI / 2),
            Spec.RotationTimeSeconds(-Math.PI / 2),
            12);
    }

    // ───────────────────────── 格心坐标与互逆换算 ─────────────────────────

    [Fact]
    public void 格心坐标应落在格子正中央()
    {
        var cell = new GridPoint(3, 7);
        var center = GridCellGeometry.CenterOf(cell, Grid.CellMeters);

        // (3+0.5)*0.55 = 1.925；(7+0.5)*0.55 = 4.125
        Assert.Equal(1.925f, center.X, 5);
        Assert.Equal(4.125f, center.Y, 5);

        var bounds = GridCellGeometry.BoundsOf(cell, Grid.CellMeters);
        Assert.True(bounds.Contains(center));
        Assert.Equal(bounds.Center.X, center.X, 5);
    }

    [Fact]
    public void 格心坐标换算回格子编号应严格互逆()
    {
        for (var column = 0; column < Grid.Columns; column++)
        {
            for (var row = 0; row < Grid.Rows; row++)
            {
                var cell = new GridPoint(column, row);
                var center = GridCellGeometry.CenterOf(cell, Grid.CellMeters);
                Assert.Equal(cell, GridCellGeometry.CellAt(center.X, center.Y, Grid.CellMeters));
            }
        }
    }

    [Fact]
    public void 跨格途中应仍归属出发格直到越过边界()
    {
        const double y = 0.275d;

        Assert.Equal(new GridPoint(0, 0), GridCellGeometry.CellAt(0.274d, y, Grid.CellMeters));
        Assert.Equal(new GridPoint(0, 0), GridCellGeometry.CellAt(0.549d, y, Grid.CellMeters));
        Assert.Equal(new GridPoint(1, 0), GridCellGeometry.CellAt(0.550d, y, Grid.CellMeters));
    }

    // ─────────────────────────── 几何距离函数 ───────────────────────────

    [Fact]
    public void 点到线段距离应正确处理垂足在线段外的情况()
    {
        var a = new PointF(0f, 0f);
        var b = new PointF(2f, 0f);

        Assert.Equal(1d, Geometry2D.DistancePointToSegment(new PointF(1f, 1f), a, b), 6);
        Assert.Equal(Math.Sqrt(2d), Geometry2D.DistancePointToSegment(new PointF(-1f, 1f), a, b), 6);
        Assert.Equal(1d, Geometry2D.DistancePointToSegment(new PointF(0f, 1f), a, a), 6);
    }

    [Fact]
    public void 点到矩形距离在内部应为0在外部应为缺口长度()
    {
        var rect = new RectF(2f, 2f, 4f, 4f);

        Assert.Equal(0d, Geometry2D.DistancePointToRect(new PointF(3f, 3f), rect), 12);
        Assert.Equal(0d, Geometry2D.DistancePointToRect(new PointF(2f, 3f), rect), 12);
        Assert.Equal(1d, Geometry2D.DistancePointToRect(new PointF(1f, 3f), rect), 12);
        Assert.Equal(Math.Sqrt(2d), Geometry2D.DistancePointToRect(new PointF(1f, 1f), rect), 12);
    }

    [Fact]
    public void 线段穿过矩形时距离应为0()
    {
        var rect = new RectF(2f, 2f, 4f, 4f);

        Assert.Equal(0d, Geometry2D.DistanceSegmentToRect(new PointF(0f, 3f), new PointF(6f, 3f), rect), 12);
        Assert.Equal(0d, Geometry2D.DistanceSegmentToRect(new PointF(3f, 3f), new PointF(6f, 6f), rect), 12);
        Assert.Equal(1d, Geometry2D.DistanceSegmentToRect(new PointF(0f, 5f), new PointF(6f, 5f), rect), 12);
    }

    [Fact]
    public void 有朝向矩形的四个角点应构成正确的包围盒()
    {
        var corners = Geometry2D.OrientedRectCorners(new PointF(1f, 1f), 0.243, 0.190, 0d);

        Assert.Equal(4, corners.Length);

        var minX = corners.Min(p => p.X);
        var maxX = corners.Max(p => p.X);
        var minY = corners.Min(p => p.Y);
        var maxY = corners.Max(p => p.Y);

        Assert.Equal((float)(1 - 0.243), minX, 4);
        Assert.Equal((float)(1 + 0.243), maxX, 4);
        Assert.Equal((float)(1 - 0.190), minY, 4);
        Assert.Equal((float)(1 + 0.190), maxY, 4);
    }

    [Fact]
    public void 车头朝南时有朝向矩形的包围盒应交换长短轴()
    {
        var corners = Geometry2D.OrientedRectCorners(new PointF(1f, 1f), 0.243, 0.190, Math.PI / 2);

        Assert.Equal((float)(0.190 * 2), corners.Max(p => p.X) - corners.Min(p => p.X), 4);
        Assert.Equal((float)(0.243 * 2), corners.Max(p => p.Y) - corners.Min(p => p.Y), 4);
    }

    /// <summary>
    /// 这个用例专门守住一个极易犯的错：把外接圆半径误当成半长，
    /// 会得出「贴着货架也能转身」的错误结论。
    /// </summary>
    [Fact]
    public void 到仅隔半格障碍的距离应小于半长但大于半宽()
    {
        // 车在 (1,1) 格心，正北方 (1,0) 是货架。
        // 格心 y = 0.825，货架下边界 y = 0.55，所以障碍近边距车心 0.275 m（正好半格）。
        var center = GridCellGeometry.CenterOf(new GridPoint(1, 1), Grid.CellMeters);
        var obstacle = GridCellGeometry.BoundsOf(new GridPoint(1, 0), Grid.CellMeters);

        // 车头朝东：此时横向伸出量是半宽 0.131199 → 几何净空 = 0.275 − 0.131199 = 0.143801
        var facingEast = Geometry2D.DistanceOrientedRectToRect(
            center, Spec.HalfLengthMeters, Spec.HalfWidthMeters, headingRadians: 0d, obstacle);
        Assert.Equal(0.14380079507827759d, facingEast, 9);

        // 车头朝北：此时纵向伸出量是半长 0.167797 → 几何净空 = 0.275 − 0.167797 = 0.107203
        // 公差放到 6 位：这个值经过 float 坐标（PointF）转换，尾数只能精确到 float 精度。
        var facingNorth = Geometry2D.DistanceOrientedRectToRect(
            center, Spec.HalfLengthMeters, Spec.HalfWidthMeters, headingRadians: -Math.PI / 2, obstacle);
        Assert.Equal(0.107203165761608d, facingNorth, 6);

        // 而旋转包络是 0.213，比两个姿态的伸出量都大：
        // 0.275 − 0.213 = 0.062 > 0，所以能转——这正是缩放后的关键性质。
        Assert.True(Spec.CircumscribedRadiusMeters > Spec.HalfLengthMeters);
        Assert.True(Spec.CircumscribedRadiusMeters > Spec.HalfWidthMeters);
        Assert.True(0.275d - Spec.CircumscribedRadiusMeters > 0d);
    }

    [Fact]
    public void 缩放系数应由格距反解且随格距单调递增()
    {
        var small = RobotPhysicalSpec.ScaleToFitRotation(new GridDefinition(30, 30, 0.55), 0.06);
        var large = RobotPhysicalSpec.ScaleToFitRotation(new GridDefinition(30, 30, 1.00), 0.06);

        Assert.True(large > small, "格距越大，允许的缩放应越大");

        // 1.00 m 格距下：maxR = 0.5 − 0.06 − 0.002 = 0.438 → k = 0.438 / 0.3084623153644542 = 1.41994654835711
        Assert.Equal(1.41994654835711d, large, 9);
    }
}
