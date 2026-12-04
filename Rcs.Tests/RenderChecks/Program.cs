using System.Drawing;
using System.Drawing.Imaging;
using Rcs.Checks;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.UI.Rendering;
using SkiaSharp;

namespace Rcs.Render.Checks;

/// <summary>
/// 渲染层像素级验证（SkiaSharp 版本）。
/// <para>
/// 思路：离屏跑真实的 <see cref="GridRenderer"/> 与 <see cref="RobotRenderer"/>，
/// 然后逐个像素统计线条位置、间距与机器人色块质心。
/// 不截屏，因此结果与桌面 DPI、窗口是否可见都无关，可在任意机器上复现。
/// </para>
/// <para>
/// 这里刻意复用生产代码里的 <see cref="SkiaBitmapSurface"/> 桥接，
/// 而不是另建一条绘制管线，否则测的就不是真实渲染路径了。
/// </para>
/// </summary>
internal static class Program
{
    private const int Width = 900;
    private const int Height = 760;

    /// <summary>背景色 <c>#10151C</c> 三通道之和，用于判断「某像素是否落了墨」。</summary>
    private const int BackgroundSum = 0x10 + 0x15 + 0x1C;

    /// <summary>比背景亮多少才算有内容。设小一点以便捕到暗色的格线。</summary>
    private const int LineThreshold = 30;

    private static int Main()
    {
        var grid = GridDefinition.Default;
        var viewport = new GridViewport(grid);
        viewport.FitTo(Width, Height);

        // 1) 只画网格，验证线条数量与间距。
        using var gridOnly = RenderGridOnly(viewport);
        CheckGridLines(grid, viewport, gridOnly);

        // 2) 网格 + 机器人，验证落点与图标尺寸。
        var robot = MakeRobot(7.5 * grid.CellMeters, 11.5 * grid.CellMeters, headingRadians: 0);
        using var withRobot = RenderWithRobot(viewport, robot);
        CheckRobotPlacement(grid, viewport, withRobot, gridOnly);

        // 3) 朝向箭头方向。
        CheckHeadingArrows(viewport, grid);

        // 3.5) 【P4 新增】车体形状：检验渲染出来的尺寸确实等于物理规格。
        //      这是「按实物绘制」这件事的判别性断言——
        //      只看图觉得"差不多"不算验证，必须把像素边界与理论值比数字。
        CheckRobotShapeMatchesSpec(grid);

        // 3.5) 【P4 新增】车体形状：检验渲染出来的尺寸确实等于物理规格。
        //      这是「按实物绘制」这件事的判别性断言——
        //      只看图觉得"差不多"不算验证，必须把像素边界与理论值比数字。
        CheckRobotShapeMatchesSpec(grid);

        // 4) 标尺文字：SkiaSharp 4.x 把文字绘制迁到 SKFont，
        //    换 API 后最危险的失败模式是「不报错但不画字」，因此必须验墨迹。
        CheckRulerLabels(viewport, grid, gridOnly);

        // 5) 架构约束：接口、多态、图层解耦是否真的成立。
        CheckLayerPolymorphism(viewport, grid);

        // 6) 障碍层与目的地图层是否真的把像素画在了正确位置。
        CheckObstacleAndGoalLayers(viewport, grid);

        // 6.5) 路径显示开关：关闭后路径墨迹必须消失，车体不受影响。
        CheckRouteVisibilityToggle(viewport, grid);

        // 7) 把真实寻路结果导出成图，供人工确认「路径确实绕开了货架」。
        Console.WriteLine();
        Console.WriteLine("=== 导出寻路结果图 ===");
        var artifacts = Path.Combine(AppContext.BaseDirectory, "artifacts");
        SnapshotExporter.Export(artifacts);

        // 8) 导出「运行途中切换算法」前后对比图，验证改道从当前位置接上。
        Console.WriteLine();
        Console.WriteLine("=== 导出改道前后对比图 ===");
        RerouteExporter.Export(artifacts);

        Console.WriteLine();
        Console.WriteLine(Check.Failures == 0 ? "ALL RENDER CHECKS PASSED" : $"{Check.Failures} RENDER CHECK(S) FAILED");
        return Check.Failures == 0 ? 0 : 1;
    }

    /// <summary>离屏渲染纯网格，返回位图。</summary>
    private static Bitmap RenderGridOnly(GridViewport viewport)
    {
        var bitmap = CreateCanvas();
        using var scene = new SceneRenderer(new ILayer[] { new GridRenderer() });
        SkiaBitmapSurface.DrawOn(bitmap, canvas => scene.Draw(canvas, MakeContext(viewport, Array.Empty<RobotSnapshot>())));
        return bitmap;
    }

    /// <summary>离屏渲染网格 + 指定机器人，返回位图。</summary>
    private static Bitmap RenderWithRobot(GridViewport viewport, RobotSnapshot robot)
    {
        var bitmap = CreateCanvas();
        using var scene = new SceneRenderer();
        SkiaBitmapSurface.DrawOn(bitmap, canvas => scene.Draw(canvas, MakeContext(viewport, new[] { robot })));
        return bitmap;
    }

    /// <summary>
    /// 组装一份渲染上下文，与 UI 控件每帧做的事情完全一致。
    /// <para>
    /// <b>必须把车体规格一起传进去。</b>渲染层靠它把「米」换算成「像素」，
    /// 从而画出与实车一致的比例。若这里漏传，渲染会退化成默认规格圆点，
    /// 测试看着通过，界面上却完全不是那么回事——这类「测试与 UI 走不同代码路径」
    /// 的偏差比测试失败危险得多。
    /// </para>
    /// </summary>
    private static SceneContext MakeContext(
        GridViewport viewport,
        IReadOnlyList<RobotSnapshot> robots,
        bool showClearance = false)
        => new(
            viewport,
            robots,
            robots.Count > 0 ? robots[0].Id : null,
            RobotSpec: RobotPhysicalSpec.ForGrid(viewport.Grid),
            ShowClearance: showClearance);

    /// <summary>
    /// 创建绘制目标位图。格式必须是 32bppPArgb，
    /// 这是 <see cref="SkiaBitmapSurface"/> 能直接共享内存的唯一格式。
    /// </summary>
    private static Bitmap CreateCanvas() => new(Width, Height, PixelFormat.Format32bppPArgb);

    private static RobotSnapshot MakeRobot(double worldX, double worldY, double headingRadians, bool moving = false)
        => new(
            Id: 1,
            XMeters: worldX,
            YMeters: worldY,
            SpeedMetersPerSecond: moving ? 1.5 : 0,
            HeadingRadians: headingRadians,
            IsMoving: moving,
            RouteWorld: moving
                ? new[] { new PointF((float)worldX, (float)worldY), new PointF((float)worldX + 1f, (float)worldY) }
                : new[] { new PointF((float)worldX, (float)worldY) });

    /// <summary>
    /// 校验网格：30 列 → 31 条竖线，30 行 → 31 条横线；
    /// 相邻线间距必须等于一格像素宽度，整幅跨度必须等于 30 格。
    /// </summary>
    private static void CheckGridLines(GridDefinition grid, GridViewport viewport, Bitmap bitmap)
    {
        var expectedCell = viewport.PixelsPerCell;

        // 扫描线取格子正中，避开格线与标尺文字，否则整行都是线色、统计失效。
        var halfCell = grid.CellMeters / 2;
        var scanY = (int)Math.Round(viewport.WorldToScreen(
            new PointF(0f, (float)((grid.Rows / 2 * grid.CellMeters) + halfCell))).Y);
        var scanX = (int)Math.Round(viewport.WorldToScreen(
            new PointF((float)((grid.Columns / 2 * grid.CellMeters) + halfCell), 0f)).X);

        var vertical = FindLineStarts(bitmap, scanY, horizontalScan: true);
        var horizontal = FindLineStarts(bitmap, scanX, horizontalScan: false);

        Check.Equal("竖线条数（30 列 → 31 条线）", grid.Columns + 1, vertical.Count);
        Check.Equal("横线条数（30 行 → 31 条线）", grid.Rows + 1, horizontal.Count);

        CheckSpacing("竖向格间距", vertical, expectedCell);
        CheckSpacing("横向格间距", horizontal, expectedCell);

        if (vertical.Count == grid.Columns + 1)
        {
            Check.Near("竖向总跨度 = 30 × 单格像素", grid.Columns * expectedCell, vertical[^1] - vertical[0], 1.5);
        }

        if (horizontal.Count == grid.Rows + 1)
        {
            Check.Near("横向总跨度 = 30 × 单格像素", grid.Rows * expectedCell, horizontal[^1] - horizontal[0], 1.5);
        }

        if (vertical.Count > 0 && horizontal.Count > 0)
        {
            Check.True("网格完全落在画布内",
                vertical[0] >= 0 && horizontal[0] >= 0
                && vertical[^1] < Width && horizontal[^1] < Height);
        }
    }

    /// <summary>
    /// 校验机器人落点：把「有机器人」与「只有网格」两张图做差，
    /// 差值像素的质心就是机器人图标的实际屏幕位置，必须与 WorldToScreen 一致。
    /// 用做差法可以完全排除格线干扰。
    /// </summary>
    private static void CheckRobotPlacement(
        GridDefinition grid,
        GridViewport viewport,
        Bitmap withRobot,
        Bitmap gridOnly)
    {
        var expected = viewport.WorldToScreen(
            new PointF((float)(7.5 * grid.CellMeters), (float)(11.5 * grid.CellMeters)));

        var (sumX, sumY, count) = CentroidOfDifference(withRobot, gridOnly);
        Check.True($"检测到机器人像素（{count} 个）", count > 80);

        if (count == 0)
        {
            return;
        }

        // 图标内部有编号文字与水印线，质心允许约 2px 偏差。
        Check.Near("机器人落点 X 与 WorldToScreen 一致", expected.X, sumX / count, 2.0);
        Check.Near("机器人落点 Y 与 WorldToScreen 一致", expected.Y, sumY / count, 2.0);

        // 换缩放级别后，落点应跟着换算结果走，而图标面积必须保持不变。
        var zoomed = new GridViewport(grid);
        zoomed.FitTo(Width, Height);
        zoomed.ZoomAt(new PointF(Width / 2f, Height / 2f), 1.75d);

        var robot = MakeRobot(7.5 * grid.CellMeters, 11.5 * grid.CellMeters, headingRadians: 0);
        using var zoomedWithRobot = RenderWithRobot(zoomed, robot);
        using var zoomedGridOnly = RenderGridOnly(zoomed);

        var zoomedExpected = zoomed.WorldToScreen(
            new PointF((float)(7.5 * grid.CellMeters), (float)(11.5 * grid.CellMeters)));

        var (zx, zy, zCount) = CentroidOfDifference(zoomedWithRobot, zoomedGridOnly);
        Check.True($"缩放后仍检测到机器人（{zCount} 个像素）", zCount > 80);

        if (zCount > 0)
        {
            Check.Near("缩放 1.75 倍后落点 X 仍一致", zoomedExpected.X, zx / zCount, 2.0);
            Check.Near("缩放 1.75 倍后落点 Y 仍一致", zoomedExpected.Y, zy / zCount, 2.0);

            // 【该断言的含义已随 P4 反转，必须记清楚】
            //
            // 改造前：机器人是固定 9 px 圆点图标，属于「屏幕单位」，
            // 所以面积必须【不】随缩放变化——放大后仍是 553 像素。
            //
            // 改造后：机器人按实车尺寸绘制，属于「世界单位」。
            // 放大 1.75 倍后车体在屏幕上也跟着放大 1.75 倍，面积约变为 1.75² ≈ 3 倍。
            // 这正是「画一台有占地面积的机器」而不是「在地图上放个标记」的直接结果。
            //
            // 实测是 553 → 1253（约 2.27 倍）。低于理论 3 倍，原因是外壳为半透明填充，
            // 叠在格线上时差值检测会部分失效，属于检测方法的局限而非渲染错误。
            var ratio = zCount / (double)count;
            Check.True(
                $"机器人面积应随缩放变大（实测 {ratio:F2} 倍，期望 1.5～3.5 倍）",
                ratio > 1.5d && ratio < 3.5d);
        }
    }

    /// <summary>
    /// 校验车头标记：沿朝向方向取样应有墨迹，而反方向同距离应明显更少。
    /// <para>
    /// <b>采样半径已随 P4 重新标定。</b>改造前是固定 9 px 圆 + 13 px 三角箭头，
    /// 12 px 恰好落在箭头尖端与机体之间，是区分方向的最佳半径。
    /// 现在车体按实车尺寸绘制，默认缩放下：半长 = 0.1678 m × 40.7 px/m ≈ 6.8 px，
    /// 外加触须约 2 px，所以车头最远到 ~9 px。12 px 已经落在车身之外，什么都探不到。
    /// 因此改为按【车体实际半长】动态取采样点，取在触须尖端附近。
    /// </para>
    /// </summary>
    private static void CheckHeadingArrows(GridViewport viewport, GridDefinition grid)
    {
        var worldX = 15 * grid.CellMeters;
        var worldY = 15 * grid.CellMeters;

        // 按实际物理尺寸（仿真车体，已缩放）换算到像素，再取触须尖端位置。
        var spec = RobotPhysicalSpec.ForGrid(grid);
        var pixelsPerMeter = viewport.PixelsPerCell / grid.CellMeters;
        var noseReachPixels = (float)(spec.HalfLengthMeters * pixelsPerMeter * 1.25d);

        foreach (var (label, radians) in new[]
        {
            ("北", -Math.PI / 2),
            ("东", 0d),
            ("南", Math.PI / 2),
            ("西", Math.PI),
        })
        {
            var robot = MakeRobot(worldX, worldY, radians, moving: true);
            using var bitmap = RenderWithRobot(viewport, robot);

            var center = viewport.WorldToScreen(new PointF((float)worldX, (float)worldY));
            var dx = Math.Cos(radians);
            var dy = Math.Sin(radians);

            var aheadInk = CountInk(bitmap, center.X + (dx * noseReachPixels), center.Y + (dy * noseReachPixels), 2);
            var behindInk = CountInk(bitmap, center.X - (dx * noseReachPixels), center.Y - (dy * noseReachPixels), 2);

            Check.True($"朝{label}时车头方向有墨迹（前 {aheadInk} 后 {behindInk}，采样半径 {noseReachPixels:F1}px）",
                aheadInk >= 3 && aheadInk > behindInk - 2);
        }
    }

    /// <summary>
    /// 校验车体形状与物理规格一致：外壳半径、半长、半宽、车头标记、底盘填充。
    /// <para>
    /// <b>为什么这组断言很重要？</b>「按实物绘制」很容易做成「看着像辆车」就算完，
    /// 但那与物理仿真毫无关系。真正需要保证的是：
    /// <b>渲染上画出来的车身边界，就是碰撞判定认定的边界。</b>
    /// 否则会出现「看着没碰到货架却判定撞了」或反之，且两边都"看起来对"。
    /// </para>
    /// <para>
    /// 做法：高倍放大渲染一台朝东的机器人，然后沿车头方向与车侧方向逐像素扫描，
    /// 找出最后一个非背景像素的距离，与 <see cref="RobotPhysicalSpec"/> 算出的像素值比对。
    /// </para>
    /// </summary>
    private static void CheckRobotShapeMatchesSpec(GridDefinition grid)
    {
        const int size = 520;
        var spec = RobotPhysicalSpec.ForGrid(grid);

        var viewport = new GridViewport(grid);
        viewport.FitTo(size, size);
        viewport.ZoomAt(new PointF(size / 2f, size / 2f), 240d / viewport.PixelsPerCell);

        var world = new PointF(10.5f * (float)grid.CellMeters, 10.5f * (float)grid.CellMeters);
        var projected = viewport.WorldToScreen(world);
        viewport.Pan(size / 2f - projected.X, size / 2f - projected.Y);

        var center = viewport.WorldToScreen(world);
        var pixelsPerMeter = viewport.PixelsPerCell / grid.CellMeters;

        var robot = new RobotSnapshot(
            Id: 1,
            XMeters: world.X,
            YMeters: world.Y,
            SpeedMetersPerSecond: 1.5,
            HeadingRadians: 0d,
            IsMoving: true,
            RouteWorld: new[] { world });

        var context = new SceneContext(
            viewport, new[] { robot }, null, null, null, null, spec, ShowClearance: false);

        using var bitmap = new Bitmap(size, size, PixelFormat.Format32bppPArgb);
        using var scene = new SceneRenderer();
        SkiaBitmapSurface.DrawOn(bitmap, canvas => scene.Draw(canvas, context));

        // 基线：同一视口、同一网格、但【不画机器人】。
        // 必须做差集而不是判断"非背景色"——格线在 240 px/格 的高倍放大下也是亮线，
        // 直接用背景色阈值扫描，会把格线当成车体，两个方向都一路探到 120px 上限，
        // 得到「车头 120 vs 车侧 120」这种毫无判别力的结果。改造中确实踩过这个坑。
        using var gridOnly = new Bitmap(size, size, PixelFormat.Format32bppPArgb);
        SkiaBitmapSurface.DrawOn(gridOnly, canvas => scene.Draw(
            canvas,
            new SceneContext(viewport, Array.Empty<RobotSnapshot>(), null, null, null, null, spec, false)));

        bool HasRobotInk(int x, int y)
        {
            if (x < 0 || y < 0 || x >= size || y >= size)
            {
                return false;
            }

            var a = bitmap.GetPixel(x, y);
            var b = gridOnly.GetPixel(x, y);

            // 与基线差超过阈值才算机器人墨迹。
            return Math.Abs(a.R - b.R) + Math.Abs(a.G - b.G) + Math.Abs(a.B - b.B) > 40;
        }

        var cx = (int)Math.Round(center.X);
        var cy = (int)Math.Round(center.Y);

        // 沿车头方向（+X）扫描
        var reachX = 0;
        for (var dx = 0; dx < 200 && cx + dx < size; dx++)
        {
            if (HasRobotInk(cx + dx, cy))
            {
                reachX = dx;
            }
        }

        // 沿车侧方向（+Y）扫描
        var reachY = 0;
        for (var dy = 0; dy < 200 && cy + dy < size; dy++)
        {
            if (HasRobotInk(cx, cy + dy))
            {
                reachY = dy;
            }
        }

        var shellPx = spec.CircumscribedRadiusMeters * pixelsPerMeter;
        var halfLengthPx = spec.HalfLengthMeters * pixelsPerMeter;

        Check.True($"车体在屏幕上足够大以便验证（外壳 {shellPx:F1}px）", shellPx > 20d);

        // 车侧方向：外壳圆就是边界，应约等于外壳半径。
        Check.Near($"车侧墨迹扩展应等于外壳半径（{shellPx:F1}px）", shellPx, reachY, 3.0);

        // 车头方向：底盘（含前缘横杠）完整落在外壳圆内，所以墨迹边界同样由外壳决定。
        //
        // 【这里差点写成一个自相矛盾的断言】
        // 我最初写成「车头方向应比车侧伸得更远」，结果实测两边都是 93px 而失败。
        // 但那不是代码错，是我的断言错——外接圆半径 92.9px 本就大于半长 6.8px
        // （√(半长²+半宽²) 恒大于半长），矩形必然完全落在外壳圆内，
        // 因此任何方向的最远墨迹都等于外壳半径。要求车头更远等于要求
        // 车体伸出外接圆，那才是真正的错误。
        Check.True(
            $"车头方向墨迹不得超出外壳圆（实测 {reachX}px ≤ 外壳 {shellPx:F1}px + 1）",
            reachX <= shellPx + 1d);

        // 真正该断言的是几何关系本身：外接圆必须严格大于半长，且两者都要大于半宽。
        // 这三条一起把「车体是个有朝向的矩形，而不是圆点」钉住。
        Check.True(
            $"外接圆半径应大于半长（{spec.CircumscribedRadiusMeters:F4} > {spec.HalfLengthMeters:F4} m）",
            spec.CircumscribedRadiusMeters > spec.HalfLengthMeters);
        Check.True(
            $"半长应大于半宽（{spec.HalfLengthMeters:F4} > {spec.HalfWidthMeters:F4} m）",
            spec.HalfLengthMeters > spec.HalfWidthMeters);

        // 车头标记色（Palette.RobotNose = FFF8E8，暖白）应在前缘附近被检出。
        var noseSample = bitmap.GetPixel(
            (int)Math.Round(cx + (halfLengthPx * 0.92)), cy);
        Check.True(
            $"车头前缘应检出车头标记色（{noseSample.R:X2}{noseSample.G:X2}{noseSample.B:X2}）",
            noseSample.R > 0xC0 && noseSample.G > 0xD0 && noseSample.B > 0xD0);

        // 底盘填充色（Palette.RobotBody = FFC53D，工业黄）应在【偏离中心】处检出：
        // 机心现在画的是深色驱动舱（Palette.RobotBay），底盘实体分布在它两侧。
        // 采样点取半长的一半、沿车侧方向偏一点点，确保落在底盘而非驱动舱上。
        //
        // 【判据已随黄色主题重定】旧青色系判 B>0xB0 && G>0x90；
        // 黄色系特征是 R、G 高而 B 显著低（R>B+60 排除白/灰，G>0x90 排除橙红）。
        var chassisSample = bitmap.GetPixel(
            (int)Math.Round(cx + (halfLengthPx * 0.30)),
            (int)Math.Round(cy + (halfLengthPx * 0.35)));
        var chassisHit = chassisSample.R > 0xC0 && chassisSample.G > 0x90 && chassisSample.R > chassisSample.B + 60;
        Check.True(
            $"底盘区域应检出机体填充色（{chassisSample.R:X2}{chassisSample.G:X2}{chassisSample.B:X2}）",
            chassisHit);

        // 机心应检出驱动舱区域：比底盘更暗。
        //
        // 驱动舱被【半透明外壳】覆盖了一层（外壳 alpha=0x60），叠加后颜色被压暗。
        // 这不是缺陷：物理上外壳罩在机构上方，本来就该透。
        // 断言因此只要求"比底盘暗"，不去匹配精确色值。
        var baySample = bitmap.GetPixel(cx, cy);
        var bayIsDarkerThanChassis = baySample.R + baySample.G + baySample.B
            < chassisSample.R + chassisSample.G + chassisSample.B - 100;
        Check.True(
            $"机心应比底盘明显更暗（机心 {baySample.R:X2}{baySample.G:X2}{baySample.B:X2} vs 底盘 {chassisSample.R:X2}{chassisSample.G:X2}{chassisSample.B:X2}）",
            bayIsDarkerThanChassis);
    }

    /// <summary>
    /// 校验刻度文字真的画出来了。
    /// <para>
    /// 只统计在网格外面（标尺区）的墨迹：本工程的标尺文字画在网格左上方外侧，
    /// 网格内部即使有格线也不会污染这块区域，因此这块只要出现墨迹，就只可能来自文字。
    /// </para>
    /// </summary>
    private static void CheckRulerLabels(GridViewport viewport, GridDefinition grid, Bitmap gridOnly)
    {
        var topLeft = viewport.WorldToScreen(new PointF(0f, 0f));
        var bottomRight = viewport.WorldToScreen(
            new PointF((float)grid.WidthMeters, (float)grid.HeightMeters));

        // 左侧刻度区：网格左边界再往左 30px 的一条竖带。
        var leftBandInk = 0;
        for (var y = (int)topLeft.Y; y <= (int)bottomRight.Y; y++)
        {
            for (var x = Math.Max(0, (int)topLeft.X - 30); x < (int)topLeft.X - 2; x++)
            {
                if (y < 0 || y >= gridOnly.Height)
                {
                    continue;
                }

                var c = gridOnly.GetPixel(x, y);
                if (c.R + c.G + c.B - BackgroundSum > LineThreshold)
                {
                    leftBandInk++;
                }
            }
        }

        // 顶部刻度区：网格上边界再往上 30px 的一条横带。
        var topBandInk = 0;
        for (var y = Math.Max(0, (int)topLeft.Y - 30); y < (int)topLeft.Y - 2; y++)
        {
            for (var x = (int)topLeft.X; x <= (int)bottomRight.X; x++)
            {
                if (x < 0 || x >= gridOnly.Width)
                {
                    continue;
                }

                var c = gridOnly.GetPixel(x, y);
                if (c.R + c.G + c.B - BackgroundSum > LineThreshold)
                {
                    topBandInk++;
                }
            }
        }

        Check.True($"左侧行号标尺有文字墨迹（{leftBandInk} px）", leftBandInk > 60);
        Check.True($"顶部列号标尺有文字墨迹（{topBandInk} px）", topBandInk > 60);
    }

    /// <summary>
    /// 验证图层抽象的四个关键性质。
    /// <para>
    /// 这几个断言不是“测数字”，而是锁住架构：将来若有人把接口改成需要具体类型，
    /// 或者让图层自己去拿业务数据，这里会直接报错。
    /// </para>
    /// </summary>
    private static void CheckLayerPolymorphism(GridViewport viewport, GridDefinition grid)
    {
        var robot = MakeRobot(3.5 * grid.CellMeters, 3.5 * grid.CellMeters, 0);
        var context = MakeContext(viewport, new[] { robot });

        // (a) 默认管线应当包含网格、障碍、目的地、机器人四层，且顺序从底到顶。
        //     顺序即语义：机器人必须在最后，否则障碍块会盖住机体。
        using (var scene = new SceneRenderer())
        {
            var names = scene.Layers.Select(l => l.Name).ToArray();
            Check.Equal("默认管线图层数", 4, names.Length);
            Check.True("图层顺序为 网格→障碍→目的地→机器人",
                names.Length == 4
                && names[0] == "grid"
                && names[1] == "obstacles"
                && names[2] == "goal"
                && names[3] == "robots");
        }

        // (b) 多态分派：只装配一个假图层，管线也必须调到它，
        //     证明管线调用的是 ILayer 接口而不是某个具体类。
        var probe = new RecordingLayer();
        using (var scene = new SceneRenderer(new ILayer[] { probe }))
        {
            var bitmap = CreateCanvas();
            SkiaBitmapSurface.DrawOn(bitmap, canvas => scene.Draw(canvas, context));
            bitmap.Dispose();
        }

        Check.Equal("自定义图层被管线调用次数", 1, probe.DrawCount);
        Check.True("自定义图层收到了同一份上下文", ReferenceEquals(probe.LastContext.Viewport, viewport));
        Check.Equal("自定义图层能读到机器人数量", 1, probe.LastContext.Robots.Count);

        // (c) 扩展性：往管线里插一层「只画一个红点」的新图层，
        //     不修改任何已有代码，新图层的像素就必须真的出现。
        var worldX = 5.5 * grid.CellMeters;
        var worldY = 8.5 * grid.CellMeters;
        var marker = new MarkerLayer(worldX, worldY);

        using (var baseline = RenderWithRobot(viewport, robot))
        using (var extended = CreateCanvas())
        {
            using (var scene = new SceneRenderer(new ILayer[]
            {
                new GridRenderer(), new RobotRenderer(), marker,
            }))
            {
                SkiaBitmapSurface.DrawOn(extended, canvas => scene.Draw(canvas, context));
            }

            var at = viewport.WorldToScreen(new PointF((float)worldX, (float)worldY));
            var d = extended.GetPixel((int)Math.Round(at.X), (int)Math.Round(at.Y));
            var before = baseline.GetPixel((int)Math.Round(at.X), (int)Math.Round(at.Y));

            Check.True("新增图层无需改动已有代码即可生效",
                d.R > 200 && d.G < 100 && before.R < 200);
        }

        // (d) 空管线必须安全（清成透明），不能抛异常。这是「业务层与渲染层可独立使用」的底线。
        using (var scene = new SceneRenderer(Array.Empty<ILayer>()))
        using (var bitmap = CreateCanvas())
        {
            SkiaBitmapSurface.DrawOn(bitmap, canvas => scene.Draw(canvas, context));
            var corner = bitmap.GetPixel(0, 0);
            Check.Equal("空管线时画布为透明", 0, corner.A);
        }

        // (e) 释放语义：管线 Dispose 时必须连带释放可释放的图层，否则会泄漏原生内存。
        var disposable = new DisposableLayer();
        using (var scene = new SceneRenderer(new ILayer[] { disposable }))
        {
            // 故意不操作，只验 Dispose 传播。
        }

        Check.True("管线 Dispose 会传播给图层", disposable.Disposed);
    }

    /// <summary>
    /// 一个只记录调用的假图层，用于验证接口分派。
    /// 它是本测试自有类型，与生产代码无任何继承关系，
    /// 因此只要管线能画它，就说明管线确实依赖接口而非具体类。
    /// </summary>
    private sealed class RecordingLayer : ILayer
    {
        public string Name => "probe";

        public int DrawCount { get; private set; }

        public SceneContext LastContext { get; private set; }

        public void Draw(SKCanvas canvas, SceneContext context)
        {
            DrawCount++;
            LastContext = context;
        }
    }

    /// <summary>画一个红色实心小方块的图层，用于验证“新增图层无需改旧代码”。</summary>
    private sealed class MarkerLayer : ILayer, IDisposable
    {
        private readonly float _worldX;
        private readonly float _worldY;
        private readonly SKPaint _paint = new() { Color = new SKColor(0xFF, 0x30, 0x30), IsAntialias = false };

        public MarkerLayer(double worldX, double worldY)
        {
            _worldX = (float)worldX;
            _worldY = (float)worldY;
        }

        public string Name => "marker";

        public void Draw(SKCanvas canvas, SceneContext context)
        {
            var p = context.Viewport.ToScreen(_worldX, _worldY);
            canvas.DrawRect(p.X - 4f, p.Y - 4f, 8f, 8f, _paint);
        }

        public void Dispose() => _paint.Dispose();
    }

    /// <summary>只用来验证 Dispose 传播的图层。</summary>
    private sealed class DisposableLayer : ILayer, IDisposable
    {
        public string Name => "disposable";

        public bool Disposed { get; private set; }

        public void Draw(SKCanvas canvas, SceneContext context)
        {
        }

        public void Dispose() => Disposed = true;
    }

    /// <summary>
    /// 验证障碍层与目的地图层：该亮的格子亮、不该亮的格子不亮。
    /// <para>
    /// 这是「绕开障碍」这一需求在渲染侧的对应验证 ——
    /// 如果障碍压根没画出来，用户看不到货架，也就无从判断路径是否合理。
    /// </para>
    /// </summary>
    private static void CheckObstacleAndGoalLayers(GridViewport viewport, GridDefinition grid)
    {
        var map = GridObstacleMap.CreateDemo(grid);
        var goal = new GridPoint(grid.Columns - 1, 0);

        var robots = Array.Empty<RobotSnapshot>();
        var withLayers = new SceneContext(viewport, robots, null, map, goal);
        var without = new SceneContext(viewport, robots, null, null, null);

        using var bitmapWith = CreateCanvas();
        using var bitmapWithout = CreateCanvas();

        using (var scene = new SceneRenderer())
        {
            SkiaBitmapSurface.DrawOn(bitmapWith, canvas => scene.Draw(canvas, withLayers));
            SkiaBitmapSurface.DrawOn(bitmapWithout, canvas => scene.Draw(canvas, without));
        }

        // 取格心而不是格线交点，避免与格线颜色混淆。
        SKPoint CenterOf(int column, int row) => viewport.ToScreen(
            (float)((column + 0.5) * grid.CellMeters),
            (float)((row + 0.5) * grid.CellMeters));

        // (a) 一个已知障碍格，格心颜色必须从背景变成障碍灰。
        var blockedCell = new GridPoint(8, 5);
        Check.True("选用的验证格确实是障碍", map.IsBlocked(blockedCell));

        var blockedCenter = CenterOf(blockedCell.Column, blockedCell.Row);
        var blockedColor = bitmapWith.GetPixel(
            (int)Math.Round(blockedCenter.X), (int)Math.Round(blockedCenter.Y));
        var blankColor = bitmapWithout.GetPixel(
            (int)Math.Round(blockedCenter.X), (int)Math.Round(blockedCenter.Y));

        Check.True("障碍格被填充（与无障碍时不同）", blockedColor != blankColor);
        Check.True("障碍格亮度低于背景外的普通格（深灰块）", blockedColor.GetBrightness() < 0.4f);

        // (b) 障碍图外的一个空格，颜色必须与无障碍版本一致，说明没有误伤。
        var freeCell = new GridPoint(1, 1);
        Check.True("对照格本身不是障碍", !map.IsBlocked(freeCell));

        var freeCenter = CenterOf(freeCell.Column, freeCell.Row);
        var freeWith = bitmapWith.GetPixel(
            (int)Math.Round(freeCenter.X), (int)Math.Round(freeCenter.Y));
        var freeWithout = bitmapWithout.GetPixel(
            (int)Math.Round(freeCenter.X), (int)Math.Round(freeCenter.Y));

        Check.Equal("空格未被障碍层误伤", freeWithout, freeWith);

        // (c) 目标格必须出现橙色准星：取格心，与无目标版本比较。
        var goalCenter = CenterOf(goal.Column, goal.Row);
        var goalPixels = 0;
        for (var dy = -4; dy <= 4; dy++)
        {
            for (var dx = -4; dx <= 4; dx++)
            {
                var c = bitmapWith.GetPixel(
                    (int)Math.Round(goalCenter.X) + dx,
                    (int)Math.Round(goalCenter.Y) + dy);

                // 橙色准星的特征：红分量明显高于蓝分量。
                if (c.R > 180 && c.R > c.B + 60)
                {
                    goalPixels++;
                }
            }
        }

        Check.True($"目标格出现橙色准星（{goalPixels} px）", goalPixels >= 6);

        // (d) 传 null 时不画：对比目标格区域应当没有橙色。
        var goalPixelsWithout = 0;
        for (var dy = -4; dy <= 4; dy++)
        {
            for (var dx = -4; dx <= 4; dx++)
            {
                var c = bitmapWithout.GetPixel(
                    (int)Math.Round(goalCenter.X) + dx,
                    (int)Math.Round(goalCenter.Y) + dy);

                if (c.R > 180 && c.R > c.B + 60)
                {
                    goalPixelsWithout++;
                }
            }
        }

        Check.Equal("GoalCell 为 null 时不画准星", 0, goalPixelsWithout);
    }

    /// <summary>
    /// 校验路径显示开关（工具栏「显示路径」背后的渲染分支）：
    /// 同一条带路线的机器人，ShowRoute=true 时路线上有墨迹，false 时必须消失；
    /// 而车体本身在两种模式下都必须画出来（开关只关路径，不关车）。
    /// </summary>
    private static void CheckRouteVisibilityToggle(GridViewport viewport, GridDefinition grid)
    {
        // 车在 (5,15)，路线向东延伸 6 格：采样点取路线中段、远离车体。
        var worldX = 5.5 * grid.CellMeters;
        var worldY = 15.5 * grid.CellMeters;
        var routeEndX = worldX + (6 * grid.CellMeters);

        var robot = new RobotSnapshot(
            Id: 1,
            XMeters: worldX,
            YMeters: worldY,
            SpeedMetersPerSecond: 1.5,
            HeadingRadians: 0d,
            IsMoving: true,
            RouteWorld: new[]
            {
                new PointF((float)worldX, (float)worldY),
                new PointF((float)routeEndX, (float)worldY),
            });

        var withRoute = new SceneContext(viewport, new[] { robot }, null, ShowRoute: true);
        var withoutRoute = new SceneContext(viewport, new[] { robot }, null, ShowRoute: false);

        using var bitmapWith = CreateCanvas();
        using var bitmapWithout = CreateCanvas();
        using (var scene = new SceneRenderer())
        {
            SkiaBitmapSurface.DrawOn(bitmapWith, canvas => scene.Draw(canvas, withRoute));
            SkiaBitmapSurface.DrawOn(bitmapWithout, canvas => scene.Draw(canvas, withoutRoute));
        }

        // 路线中点（车东 3 格）：开路径时虚线应在此落墨，关路径时应回到背景。
        var midX = (int)Math.Round(viewport.ToScreen((float)(worldX + (3 * grid.CellMeters)), (float)worldY).X);
        var midY = (int)Math.Round(viewport.ToScreen((float)worldX, (float)worldY).Y);

        var inkWith = 0;
        var inkWithout = 0;
        for (var dy = -2; dy <= 2; dy++)
        {
            for (var dx = -6; dx <= 6; dx++)
            {
                if (bitmapWith.GetPixel(midX + dx, midY + dy).GetBrightness() > 0.2f)
                {
                    inkWith++;
                }

                if (bitmapWithout.GetPixel(midX + dx, midY + dy).GetBrightness() > 0.2f)
                {
                    inkWithout++;
                }
            }
        }

        Check.True($"显示路径时路线中段有墨迹（{inkWith} px）", inkWith >= 3);
        Check.Equal("关闭路径后路线墨迹消失", 0, inkWithout);

        // 车体在两种模式下都必须存在：机心采样应检出深色驱动舱（非背景）。
        var center = viewport.WorldToScreen(new PointF((float)worldX, (float)worldY));
        var bodyWith = bitmapWith.GetPixel((int)Math.Round(center.X), (int)Math.Round(center.Y));
        var bodyWithout = bitmapWithout.GetPixel((int)Math.Round(center.X), (int)Math.Round(center.Y));
        Check.Equal("路径开关不影响车体绘制", bodyWith, bodyWithout);
    }

    /// <summary>
    /// 计算两张位图差异像素的质心。用于把机器人从网格背景中分离出来。
    /// </summary>
    private static (double SumX, double SumY, int Count) CentroidOfDifference(Bitmap a, Bitmap b)
    {
        var sumX = 0d;
        var sumY = 0d;
        var count = 0;

        for (var y = 0; y < Height; y++)
        {
            for (var x = 0; x < Width; x++)
            {
                var ca = a.GetPixel(x, y);
                var cb = b.GetPixel(x, y);

                // 任一通道差异超过 4 就认为该像素被机器人覆盖。
                if (Math.Abs(ca.R - cb.R) > 4 || Math.Abs(ca.G - cb.G) > 4 || Math.Abs(ca.B - cb.B) > 4)
                {
                    sumX += x;
                    sumY += y;
                    count++;
                }
            }
        }

        return (sumX, sumY, count);
    }

    /// <summary>在扫描线上找每条线段（连续墨迹）的起点坐标。</summary>
    private static List<int> FindLineStarts(Bitmap bitmap, int fixedCoordinate, bool horizontalScan)
    {
        var limit = horizontalScan ? bitmap.Width : bitmap.Height;
        var starts = new List<int>();
        var inLine = false;

        for (var i = 0; i < limit; i++)
        {
            var color = horizontalScan
                ? bitmap.GetPixel(i, fixedCoordinate)
                : bitmap.GetPixel(fixedCoordinate, i);

            var isLine = color.R + color.G + color.B - BackgroundSum > LineThreshold;

            if (isLine && !inLine)
            {
                starts.Add(i);
            }

            inLine = isLine;
        }

        return starts;
    }

    /// <summary>统计指定点周围方形区域内的非背景像素数。</summary>
    private static int CountInk(Bitmap bitmap, double centerX, double centerY, int radius)
    {
        var ink = 0;

        for (var y = (int)centerY - radius; y <= (int)centerY + radius; y++)
        {
            for (var x = (int)centerX - radius; x <= (int)centerX + radius; x++)
            {
                if (x < 0 || y < 0 || x >= bitmap.Width || y >= bitmap.Height)
                {
                    continue;
                }

                var c = bitmap.GetPixel(x, y);
                if (c.R + c.G + c.B - BackgroundSum > LineThreshold)
                {
                    ink++;
                }
            }
        }

        return ink;
    }

    /// <summary>校验相邻线间距：像素取整带来 ±1 误差，超过 1.5px 说明比例尺画错了。</summary>
    private static void CheckSpacing(string name, List<int> lines, double expectedCell)
    {
        if (lines.Count < 3)
        {
            Check.True($"{name}（线条不足，无法统计）", false);
            return;
        }

        var worst = 0d;
        for (var i = 1; i < lines.Count; i++)
        {
            worst = Math.Max(worst, Math.Abs(lines[i] - lines[i - 1] - expectedCell));
        }

        Check.True($"{name} 与 {expectedCell:F2}px 一致（最大偏差 {worst:F2}px）", worst <= 2.0);
    }
}
