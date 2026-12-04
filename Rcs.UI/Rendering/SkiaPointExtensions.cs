using System.Drawing;
using Rcs.Core.Grid;
using SkiaSharp;

namespace Rcs.UI.Rendering;

/// <summary>
/// 坐标类型转换扩展。
/// <para>
/// <see cref="GridViewport"/> 位于 <c>Rcs.Core</c> 中，刻意只用 <see cref="PointF"/>，
/// 不引用 SkiaSharp —— 核心层应当与具体渲染库无关，否则将来换回 GDI+ 或换到别的
/// 图形库（Veldrid、Direct2D）时都要跟着改。转换只发生在渲染层这一处。
/// </para>
/// </summary>
public static class SkiaPointExtensions
{
    /// <summary>世界坐标（米）→ 屏幕像素（SkiaSharp 类型）。</summary>
    public static SKPoint ToScreen(this GridViewport viewport, float worldX, float worldY)
    {
        var point = viewport.WorldToScreen(new PointF(worldX, worldY));
        return new SKPoint(point.X, point.Y);
    }

    /// <summary><see cref="PointF"/> → <see cref="SKPoint"/>，用于把已算好的屏幕坐标交给 Skia。</summary>
    public static SKPoint ToSKPoint(this PointF point) => new(point.X, point.Y);
}
