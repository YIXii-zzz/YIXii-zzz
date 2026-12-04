using System.Drawing.Imaging;
using SkiaSharp;

namespace Rcs.UI.Rendering;

/// <summary>
/// GDI+ 与 SkiaSharp 的桥接层。
/// <para>
/// 背景：项目已从 GDI+ 绘图迁到 SkiaSharp，但 WinForms 的双缓冲、<see cref="Control.OnPaint"/>
/// 里拿到的仍然是 GDI+ 的 <see cref="Graphics"/>。官方 <c>SkiaSharp.Views.WindowsForms</c> 包
/// 只支持 .NET Framework，在 net10.0-windows 上会触发 NU1701 兼容性警告，因此这里自己搭桥。
/// </para>
/// <para>
/// 做法：用 <see cref="Bitmap.LockBits"/> 拿到托管位图的像素首地址，
/// 直接把这块内存交给 <see cref="SKSurface.Create(SKImageInfo, IntPtr, int)"/>。
/// 于是 SkiaSharp 的绘制结果在解锁后就已经躺在 GDI+ 位图里，全程零拷贝、无需逐帧转换。
/// </para>
/// <para>
/// 像素格式必须匹配：GDI+ 的 32bpp（Argb/PArgb）在内存中的字节序是 B,G,R,A，
/// 对应 SkiaSharp 的 <see cref="SKColorType.Bgra8888"/>；<see cref="SKAlphaType.Premul"/>
/// 对应 PArgb，<see cref="SKAlphaType.Unpremul"/> 对应 Argb。这里统一要求调用方使用
/// <see cref="PixelFormat.Format32bppPArgb"/> 以获得最快的绘制路径。
/// </para>
/// </summary>
public static class SkiaBitmapSurface
{
    /// <summary>桥接所需的像素格式。Bgra8888 + Premul 与 GDI+ 的 32bppPArgb 完全对应。</summary>
    private static readonly SKImageInfo SurfaceInfo = new(
        width: 1,
        height: 1,
        colorType: SKColorType.Bgra8888,
        alphaType: SKAlphaType.Premul);

    /// <summary>
    /// 在给定 GDI+ 位图上执行一次 SkiaSharp 绘制。
    /// </summary>
    /// <param name="bitmap">目标位图，格式必须是 <see cref="PixelFormat.Format32bppPArgb"/>。</param>
    /// <param name="draw">绘制回调，参数是已绑定到该位图的 <see cref="SKCanvas"/>。</param>
    /// <exception cref="ArgumentException">位图格式不受支持。</exception>
    public static void DrawOn(Bitmap bitmap, Action<SKCanvas> draw)
    {
        ArgumentNullException.ThrowIfNull(bitmap);
        ArgumentNullException.ThrowIfNull(draw);

        if (bitmap.PixelFormat != PixelFormat.Format32bppPArgb)
        {
            throw new ArgumentException(
                $"位图格式必须是 {PixelFormat.Format32bppPArgb}，当前为 {bitmap.PixelFormat}。",
                nameof(bitmap));
        }

        var bounds = new Rectangle(0, 0, bitmap.Width, bitmap.Height);
        var data = bitmap.LockBits(bounds, ImageLockMode.WriteOnly, bitmap.PixelFormat);

        try
        {
            // 用位图自身的内存创建 surface：SkiaSharp 画进去就是画进 Bitmap。
            var info = SurfaceInfo.WithSize(bitmap.Width, bitmap.Height);
            using var surface = SKSurface.Create(info, data.Scan0, data.Stride);
            if (surface is null)
            {
                throw new InvalidOperationException(
                    $"无法为 {bitmap.Width}×{bitmap.Height} 的位图创建 SkiaSharp 表面。");
            }

            using var canvas = surface.Canvas;

            // 每次绘制前清空，避免上一帧内容残留（Surface 复用了同一块内存）。
            canvas.Clear(SKColors.Transparent);

            draw(canvas);
            canvas.Flush();
        }
        finally
        {
            bitmap.UnlockBits(data);
        }
    }
}
