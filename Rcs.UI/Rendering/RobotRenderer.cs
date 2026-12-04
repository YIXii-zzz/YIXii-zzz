using Rcs.Core.Grid;
using Rcs.Core.Robots;
using SkiaSharp;

namespace Rcs.UI.Rendering;

/// <summary>
/// 机器人绘制器（SkiaSharp 版本）。**按实车外形绘制，尺寸随缩放变化。**
/// <para>
/// <b>与改造前的根本区别：</b>旧版本用固定的 9 px 圆 + 三角箭头当图标，
/// 无论地图放大到 800 px/m 还是缩小到 4 px/m，机器人都一样大。
/// 那是"在地图上放一个标记"，不是"画一台有占地面积的机器"。
/// 现在的尺寸<b>从米换算成像素</b>，因此：
/// </para>
/// <list type="bullet">
///   <item>放大时机器人跟着变大，能看清外壳与底盘的层次；</item>
///   <item>缩小时机器人跟着变小，不会遮住整片格子；</item>
///   <item>最重要的是——它与寻路、安全距离用的是<b>同一个尺寸真源</b>
///         （<see cref="RobotPhysicalSpec"/>）。渲染上看到的边界，
///         就是碰撞判定认定的边界。这两者一旦不一致，
///         就会出现"车明明没碰到货架，却判定撞了"或反之。</item>
/// </list>
/// <para>
/// <b>外形依据实车图纸分三层：</b>
/// </para>
/// <list type="number">
///   <item><b>外壳圆</b>：图纸上最外圈的圆形罩，半径取车身矩形的<b>外接圆</b>。
///         这样画既符合图纸，也有物理意义——它恰好是车身旋转时扫过的区域，
///         与 <see cref="RobotPhysicalSpec.CircumscribedRadiusMeters"/> 完全一致。</item>
///   <item><b>矩形底盘</b>：图纸中间那个长 486 mm、宽 380 mm 的矩形，
///         内部装电机与电池。它决定了车头方向。</item>
///   <item><b>车头标记</b>：矩形前缘的一条亮色横杠 + 两根"触须"。
///         不用三角箭头，是因为箭头看起来像"地图指针"而不像车；
///         而实车的前端通常有激光雷达或防撞条。</item>
/// </list>
/// <para>
/// <b>一个必须处理的缩放细节：</b>当视野缩得很小时（例如 4 px/m），
/// 车身只有 0.34 m × 4 = 1.4 px，画出来是看不见的一粒灰。
/// 因此给绘制尺寸设了<b>下限</b>（<see cref="MinBodyPixels"/>）：
/// 保证机器人任何缩放下都至少可见，但<b>不</b>改变它的逻辑尺寸。
/// 这个下限只影响观感，不参与任何碰撞或安全判定。
/// </para>
/// </summary>
public sealed class RobotRenderer : ILayer, IDisposable
{
    /// <summary>图层名称，用于调试定位。</summary>
    public string Name => "robots";

    /// <summary>
    /// 绘制尺寸的像素下限：缩得太小时保证机器人仍可见。
    /// <para>仅影响观感，不参与任何物理判定。</para>
    /// </summary>
    private const float MinBodyPixels = 6f;

    /// <summary>外壳圆到安全包络圈的间隙（像素），仅用于绘制安全包络时的视觉留白。</summary>
    private const float EnvelopeGapPixels = 2f;

    /// <summary>车头横杠的厚度占车长的比例。</summary>
    private const float NoseBarThicknessRatio = 0.16f;

    /// <summary>外壳填充：半透明青，让内部底盘透出来，形成"罩子"的观感。</summary>
    private readonly SKPaint _shellFill = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.RobotShellFill,
        IsAntialias = true,
    };

    /// <summary>外壳描边。</summary>
    private readonly SKPaint _shellStroke = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1.6f,
        Color = Palette.RobotEdge,
        IsAntialias = true,
    };

    /// <summary>底盘填充（实心，比外壳更亮，体现"内部机构"）。</summary>
    private readonly SKPaint _chassisFill = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.RobotBody,
        IsAntialias = true,
    };

    /// <summary>底盘描边。</summary>
    private readonly SKPaint _chassisStroke = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1f,
        Color = Palette.RobotEdge,
        IsAntialias = true,
    };

    /// <summary>车头标记（前缘横杠），用高亮色表示朝向。</summary>
    private readonly SKPaint _nosePaint = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.RobotNose,
        IsAntialias = true,
    };

    /// <summary>底盘中央的驱动舱（深色纵带，模拟电机与电池仓）。</summary>
    private readonly SKPaint _chassisBayPaint = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.RobotBay,
        IsAntialias = true,
    };

    /// <summary>安全包络圈（虚线）。只在 <see cref="SceneContext.ShowClearance"/> 为真时绘制。</summary>
    private readonly SKPaint _envelopePaint = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1f,
        Color = Palette.Clearance,
        IsAntialias = true,
        PathEffect = SKPathEffect.CreateDash(new[] { 3f, 3f }, 0f),
    };

    /// <summary>原地旋转时的旋转指示弧。</summary>
    private readonly SKPaint _rotatePaint = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 2f,
        Color = Palette.Rotating,
        IsAntialias = true,
    };

    /// <summary>剩余路径虚线画笔（默认色，用于未指定算法时）。</summary>
    private readonly SKPaint _routePaint = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1.5f,
        Color = Palette.Route,
        IsAntialias = true,
        PathEffect = SKPathEffect.CreateDash(new[] { 6f, 4f }, 0f),
    };

    /// <summary>
    /// A* 算法的路径画笔（青绿）。
    /// <para>
    /// 两种算法的最短路径<b>长度完全相同</b>，但具体的拐法常常不同（存在多条等长路径）。
    /// 用不同颜色区分后，切换下拉框就能直接看出"刚才那条线换了走法"。
    /// </para>
    /// </summary>
    private readonly SKPaint _routePaintAStar = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 2f,
        Color = Palette.RouteAStar,
        IsAntialias = true,
        PathEffect = SKPathEffect.CreateDash(new[] { 6f, 4f }, 0f),
    };

    /// <summary>Dijkstra 算法的路径画笔（橙黄）。</summary>
    private readonly SKPaint _routePaintDijkstra = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 2f,
        Color = Palette.RouteDijkstra,
        IsAntialias = true,
        PathEffect = SKPathEffect.CreateDash(new[] { 6f, 4f }, 0f),
    };

    /// <summary>时间最优 A* 的路径画笔（亮青），与按格数的 A* 区分开。</summary>
    private readonly SKPaint _routePaintAStarTimed = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 2f,
        Color = Palette.RouteAStarTimed,
        IsAntialias = true,
        PathEffect = SKPathEffect.CreateDash(new[] { 6f, 4f }, 0f),
    };

    /// <summary>时间最优 Dijkstra 的路径画笔（紫霞）。</summary>
    private readonly SKPaint _routePaintDijkstraTimed = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 2f,
        Color = Palette.RouteDijkstraTimed,
        IsAntialias = true,
        PathEffect = SKPathEffect.CreateDash(new[] { 6f, 4f }, 0f),
    };

    /// <summary>受控机器人的金色高亮圈。</summary>
    private readonly SKPaint _highlightPaint = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 2f,
        Color = Palette.Highlight,
        IsAntialias = true,
    };

    /// <summary>机器人编号文字画笔。</summary>
    private readonly SKPaint _labelPaint = new()
    {
        Color = Palette.RobotLabel,
        IsAntialias = true,
    };

    /// <summary>编号字体。定宽字体让多位数编号宽度一致，圆心对齐更稳。</summary>
    private readonly SKFont _labelFont = new(SKTypeface.FromFamilyName("Consolas"), 10f)
    {
        Subpixel = true,
        Edging = SKFontEdging.SubpixelAntialias,
    };

    /// <summary>
    /// 当前受键盘控制的机器人编号。设置后该机器人会额外画一圈金色。
    /// </summary>
    public int? HighlightedId { get; set; }

    /// <summary>绘制一批机器人。</summary>
    public void Draw(SKCanvas canvas, SceneContext context)
    {
        ArgumentNullException.ThrowIfNull(canvas);

        HighlightedId = context.HighlightedRobotId;

        var viewport = context.Viewport;

        var routePaint = context.AlgorithmName switch
        {
            "A*" => _routePaintAStar,
            "Dijkstra" => _routePaintDijkstra,
            "A*·时间" => _routePaintAStarTimed,
            "Dijkstra·时间" => _routePaintDijkstraTimed,
            _ => _routePaint,
        };

        foreach (var robot in context.Robots)
        {
            // 用 context.Spec（带回退）而不是 context.RobotSpec（可为 null）：
            // 调用方忘了传规格时应当画默认车体，而不是让整个界面抛 NullReferenceException。
            // 改造中确实因为这个原因让导出工具崩过一次。
            DrawOne(canvas, viewport, robot, routePaint, context.Spec, context.ShowClearance, context.ShowRoute);
        }
    }

    /// <summary>
    /// 绘制单台机器人：剩余路径 → 安全包络 → 外壳 → 底盘 → 车头 → 旋转指示 → 编号 → 高亮圈。
    /// </summary>
    private void DrawOne(
        SKCanvas canvas,
        GridViewport viewport,
        RobotSnapshot robot,
        SKPaint routePaint,
        RobotPhysicalSpec spec,
        bool showClearance,
        bool showRoute)
    {
        // 1) 剩余路径。首点是当前位置，因此会从机体中心连出去。
        var trail = robot.RouteWorld;
        if (showRoute && trail.Length >= 2)
        {
            using var builder = new SKPathBuilder();

            var first = viewport.WorldToScreen(new System.Drawing.PointF(trail[0].X, trail[0].Y)).ToSKPoint();
            builder.MoveTo(first);

            for (var i = 1; i < trail.Length; i++)
            {
                builder.LineTo(viewport.WorldToScreen(
                    new System.Drawing.PointF(trail[i].X, trail[i].Y)).ToSKPoint());
            }

            using var routePath = builder.Detach();
            canvas.DrawPath(routePath, routePaint);
        }

        // 2) 机心在屏幕上的位置。
        var center = viewport.WorldToScreen(
            new System.Drawing.PointF((float)robot.XMeters, (float)robot.YMeters)).ToSKPoint();

        // 3) 把物理尺寸换算成像素。这是本类与旧版最本质的差别：
        //    尺寸不再是常量，而是跟着视口缩放走。
        //    【多机一致性】所有机器人共用同一份规格（context.Spec，即 1 号车的规格），
        //    形状与尺寸完全一致，只有颜色按编号变化——用户要求「和 1 号小黄人保持一致」。
        var pixelsPerMeter = viewport.PixelsPerCell / viewport.Grid.CellMeters;
        var shellRadius = (float)(spec.CircumscribedRadiusMeters * pixelsPerMeter);
        var halfLength = (float)(spec.HalfLengthMeters * pixelsPerMeter);
        var halfWidth = (float)(spec.HalfWidthMeters * pixelsPerMeter);

        // 缩得太小时的可见性下限：只放大绘制尺寸，不改物理尺寸。
        if (shellRadius < MinBodyPixels)
        {
            var scale = MinBodyPixels / shellRadius;
            shellRadius = MinBodyPixels;
            halfLength *= scale;
            halfWidth *= scale;
        }

        // 4) 安全包络圈（可选）：外接圆 + 安全边距。
        //    它画出来就是"车体旋转时扫过的区域"，是最直观的安全距离可视化。
        if (showClearance)
        {
            var envelopeRadius = (float)(spec.RotationClearanceMeters * pixelsPerMeter);
            canvas.DrawCircle(center, Math.Max(envelopeRadius, shellRadius + EnvelopeGapPixels), _envelopePaint);
        }

        // 5) 【绘制顺序很重要】先画外壳（半透明罩），再画底盘（实心矩形）压在上面。
        //    反过来画会让外壳的半透明色叠在底盘上，机心处得到 0x046A7B 这种混合色，
        //    既看不出"罩子下面有机构"的层次，也让像素断言无法稳定识别底盘。
        //    多机时按编号取色（1 号保持工业黄，与单车像素断言兼容）；
        //    外壳圆所有车都画（用户要求「外部的圆形也要有」），描边/车头/驱动舱
        //    保持与 1 号完全一致的固定色，只有填充色随编号变化。
        var bodyColor = Palette.BodyColorFor(robot.Id);
        _shellFill.Color = bodyColor.WithAlpha(0x60);
        _chassisFill.Color = bodyColor;
        canvas.DrawCircle(center, shellRadius, _shellFill);
        canvas.DrawCircle(center, shellRadius, _shellStroke);

        // 6) 矩形底盘：有朝向的矩形。用旋转画布而不是自己算四个角点——
        //    车头、"前缘"这些概念都以"画布的 +X 方向"为前，
        //    旋转画布后所有绘制代码都按"车头朝东"写，可读性远好于手算旋转。
        canvas.Save();

        // 绕机心旋转画布：SkiaSharp 的重载要求显式给出轴心（旋转中心）。
        canvas.RotateRadians((float)robot.HeadingRadians, center.X, center.Y);

        var chassisRect = new SKRect(
            center.X - halfLength,
            center.Y - halfWidth,
            center.X + halfLength,
            center.Y + halfWidth);

        canvas.DrawRect(chassisRect, _chassisFill);
        canvas.DrawRect(chassisRect, _chassisStroke);

        // 7) 车头标记：前缘一条高亮横杠（模拟防撞条/雷达）。
        //
        //    【触须已取消】最初画了两根伸出外壳的"触须"，但实测发现：
        //    它们让车头方向的墨迹边界与车侧一样都等于外壳半径（93px），
        //    因为外壳圆把触须的起点盖住了，方向性反而看不出来。
        //    现在改为纯前缘横杠——它落在矩形内部、贴在车头边上，
        //    既不会超出外壳又不依赖外壳边缘，方向判别更干净。
        var noseThickness = Math.Max(1.5f, halfLength * NoseBarThicknessRatio);
        var noseBar = new SKRect(
            center.X + halfLength - noseThickness,
            center.Y - (halfWidth * 0.72f),
            center.X + halfLength,
            center.Y + (halfWidth * 0.72f));

        canvas.DrawRect(noseBar, _nosePaint);

        // 底盘中央的"驱动舱"：一小段深色纵带，模拟电机/电池仓，增加实物感。
        var bayWidth = Math.Max(1f, halfWidth * 0.42f);
        var bayLength = Math.Max(1.5f, halfLength * 0.70f);
        var bay = new SKRect(
            center.X - (bayLength / 2f),
            center.Y - (bayWidth / 2f),
            center.X + (bayLength / 2f),
            center.Y + (bayWidth / 2f));

        canvas.DrawRect(bay, _chassisBayPaint);

        canvas.Restore();

        // 8) 原地旋转指示：绕机心画一段弧，明确"正在转向而不是在平移"。
        if (robot.IsRotating)
        {
            var arcRadius = shellRadius + 4f;
            var arcRect = new SKRect(
                center.X - arcRadius,
                center.Y - arcRadius,
                center.X + arcRadius,
                center.Y + arcRadius);

            // 以当前朝向为中心画 ±40° 的弧，直观显示转向进度。
            var headingDegrees = (float)(robot.HeadingRadians * 180d / Math.PI);
            canvas.DrawArc(arcRect, headingDegrees - 40f, 80f, false, _rotatePaint);
        }

        // 9) 编号：只在车体足够大时画，否则会糊成一团。
        if (shellRadius >= 7f)
        {
            canvas.DrawText(
                robot.Id.ToString(),
                center.X,
                center.Y + (_labelFont.Size / 3f),
                SKTextAlign.Center,
                _labelFont,
                _labelPaint);
        }

        // 10) 受控高亮圈。画在外壳之外，不与外壳描边混在一起。
        if (HighlightedId == robot.Id)
        {
            canvas.DrawCircle(center, shellRadius + 4f, _highlightPaint);
        }
    }

    public void Dispose()
    {
        _shellFill.Dispose();
        _shellStroke.Dispose();
        _chassisFill.Dispose();
        _chassisStroke.Dispose();
        _chassisBayPaint.Dispose();
        _nosePaint.Dispose();
        _envelopePaint.Dispose();
        _rotatePaint.Dispose();
        _routePaint.Dispose();
        _routePaintAStar.Dispose();
        _routePaintDijkstra.Dispose();
        _routePaintAStarTimed.Dispose();
        _routePaintDijkstraTimed.Dispose();
        _highlightPaint.Dispose();
        _labelPaint.Dispose();
        _labelFont.Dispose();
    }
}
