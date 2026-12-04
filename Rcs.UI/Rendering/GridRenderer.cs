using Rcs.Core.Grid;
using SkiaSharp;

namespace Rcs.UI.Rendering;

/// <summary>
/// 栅格绘制器（SkiaSharp 版本，替代原 GDI+ 的 <c>System.Drawing.Graphics</c> 实现）。
/// <para>
/// <b>为什么不用 <see cref="SKCanvas.Translate"/> / <see cref="SKCanvas.Scale"/> 做缩放？</b>
/// 把缩放交给画布变换会让「1 像素宽的线」跟着一起变粗：放大 4 倍就变成 4 像素宽的粗带。
/// 因此这里所有坐标都在 CPU 侧先用 <see cref="GridViewport"/> 换算成屏幕像素，
/// 画布始终保持单位变换。这样线宽、字号天然就是屏幕单位，与缩放倍数无关。
/// </para>
/// <para>
/// <b>抗锯齿策略：</b>网格是轴对齐的直线，开启抗锯齿反而会让 1px 线糊成 2px 灰边，
/// 所以格线用 <see cref="SKPaint.IsAntialias"/> = false 并吸附到整像素；
/// 文字则单独用一个开启抗锯齿与亚像素定位的画笔，否则字形锯齿明显。
/// </para>
/// </summary>
public sealed class GridRenderer : ILayer, IDisposable
{
    /// <summary>
    /// 图层名称，用于调试定位。
    /// </summary>
    public string Name => "grid";

    /// <summary>格线画笔：1px、无抗锯齿、整像素对齐。</summary>
    private readonly SKPaint _cellPaint = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1f,
        Color = Palette.CellLine,
        IsAntialias = false,
    };

    /// <summary>外边框画笔：2px、亮蓝。</summary>
    private readonly SKPaint _borderPaint = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 2f,
        Color = Palette.Border,
        IsAntialias = false,
    };

    /// <summary>标尺文字画笔：只负责颜色，字号与字体由 <see cref="_labelFont"/> 提供。</summary>
    /// <remarks>
    /// SkiaSharp 4.x 起把字号、字体、对齐从 <see cref="SKPaint"/> 拆到了 <see cref="SKFont"/>，
    /// 画笔只保留颜色/渐变等「颜料」职责，因此文字需要「字体 + 画笔」两个对象配合。
    /// </remarks>
    private readonly SKPaint _labelPaint = new()
    {
        Color = Palette.Label,
        IsAntialias = true,
    };

    /// <summary>标尺字体：Consolas 等宽数字，8pt 字号，开启亚像素定位使小字更平滑。</summary>
    private readonly SKFont _labelFont = new(SKTypeface.FromFamilyName("Consolas"), 10f)
    {
        Subpixel = true,
        Edging = SKFontEdging.SubpixelAntialias,
    };

    /// <summary>
    /// 绘制整幅栅格：背景、31 条竖线、31 条横线、外边框、标尺数字。
    /// <para>
    /// 本图层是场景的<b>最底层</b>，负责铺背景（清屏）。
    /// 若将来把它从图层链里去掉，<see cref="SceneRenderer"/> 会改由自己清屏，
    /// 因此其它图层不需要关心「谁铺了底」。
    /// </para>
    /// </summary>
    /// <param name="canvas">目标画布。</param>
    /// <param name="context">本帧上下文；本图层只用到 
    /// <see cref="SceneContext.Viewport"/>，不用机器人数据。</param>
    public void Draw(SKCanvas canvas, SceneContext context)
    {
        ArgumentNullException.ThrowIfNull(canvas);

        var viewport = context.Viewport;

        // 1) 铺背景。用不透明色覆盖，等于清屏。
        canvas.Clear(Palette.Background);

        var grid = viewport.Grid;

        // 2) 先把整幅地图的左上、右下角换算成屏幕像素，并对齐到整像素。
        //    Snap 很关键：若让线落在 x.5 这类半像素位置，1px 线会跨越两个像素而发灰。
        var topLeft = viewport.ToScreen(0f, 0f);
        var bottomRight = viewport.ToScreen(
            (float)grid.WidthMeters,
            (float)grid.HeightMeters);

        var x0 = Snap(topLeft.X);
        var y0 = Snap(topLeft.Y);
        var x1 = Snap(bottomRight.X);
        var y1 = Snap(bottomRight.Y);

        // 3) 画内部竖线。注意从 1 开始、到 Columns 之前结束：
        //    第 0 条与第 Columns 条就是外边框，留给边框画笔单独画，避免两遍重叠加粗。
        for (var column = 1; column < grid.Columns; column++)
        {
            var x = Snap(viewport.ToScreen((float)(column * grid.CellMeters), 0f).X);
            canvas.DrawLine(x, y0, x, y1, _cellPaint);
        }

        // 4) 画内部横线，边界处理同上。
        for (var row = 1; row < grid.Rows; row++)
        {
            var y = Snap(viewport.ToScreen(0f, (float)(row * grid.CellMeters)).Y);
            canvas.DrawLine(x0, y, x1, y, _cellPaint);
        }

        // 5) 外边框。用 DrawRect 而不是四条 DrawLine，接角处不会出现缺口。
        canvas.DrawRect(x0, y0, x1 - x0, y1 - y0, _borderPaint);

        // 6) 标尺数字，每 5 格一个，便于目视核对格数与物理尺寸。
        DrawRulers(canvas, viewport, x0, y0);
    }

    /// <summary>
    /// 绘制标尺：顶部标列号、左侧标行号，均每 5 格一次。
    /// 只画「每 5 格」是为了避免 31 个数字挤在一起完全看不清。
    /// </summary>
    /// <param name="canvas">目标画布。</param>
    /// <param name="viewport">坐标换算器。</param>
    /// <param name="x0">地图左边缘的屏幕 X，用于定位行号。</param>
    /// <param name="y0">地图上边缘的屏幕 Y，用于定位列号。</param>
    private void DrawRulers(SKCanvas canvas, GridViewport viewport, float x0, float y0)
    {
        var grid = viewport.Grid;

        // 列号：从 0 到 30，每 5 个一格，画在地图上方 14px 处并居中对齐。
        for (var column = 0; column <= grid.Columns; column += 5)
        {
            var x = Snap(viewport.ToScreen((float)(column * grid.CellMeters), 0f).X);

            // 用 SKTextAlign.Center 让文字以 x 为轴心居中，无需手工测宽。
            canvas.DrawText(column.ToString(), x, y0 - 14f, SKTextAlign.Center, _labelFont, _labelPaint);
        }

        // 行号：从 5 开始（0 与列号的 0 重叠，省略），画在地图左侧 14px 处并右对齐。
        for (var row = 5; row <= grid.Rows; row += 5)
        {
            var y = Snap(viewport.ToScreen(0f, (float)(row * grid.CellMeters)).Y);

            // 右对齐：文字右边缘贴在地图左侧 14px 处；竖直方向按 1/3 字高近似居中。
            canvas.DrawText(
                row.ToString(),
                x0 - 14f,
                y + (_labelFont.Size / 3f),
                SKTextAlign.Right,
                _labelFont,
                _labelPaint);
        }
    }

    /// <summary>
    /// 把坐标对齐到整像素中心。
    /// 对 1px 宽的轴对齐线来说，落在整数坐标才能保证只覆盖一个像素行/列；
    /// 否则抗锯齿关闭时会横跨两个像素，视觉上变成两倍粗的灰线。
    /// </summary>
    private static float Snap(float value) => MathF.Round(value);

    /// <summary>释放所有 SkiaSharp 原生资源。画笔、字体、字形均持有非托管句柄。</summary>
    public void Dispose()
    {
        _cellPaint.Dispose();
        _borderPaint.Dispose();
        _labelPaint.Dispose();
        _labelFont.Dispose();
    }
}
