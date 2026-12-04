using System.Drawing;

namespace Rcs.Core.Grid;

/// <summary>
/// 世界坐标（米）与屏幕坐标（像素）之间的换算，以及缩放、平移状态。
/// 只做纯数学，不依赖任何 UI 类型，便于单独验证。
/// </summary>
public sealed class GridViewport
{
    public const double MinPixelsPerMeter = 4d;
    public const double MaxPixelsPerMeter = 800d;

    public GridViewport(GridDefinition grid)
    {
        Grid = grid ?? throw new ArgumentNullException(nameof(grid));
    }

    public GridDefinition Grid { get; private set; }

    /// <summary>
    /// 换一张尺寸不同的地图（载入地图文件时调用）。
    /// <para>
    /// <b>为什么不重建 <see cref="GridViewport"/>？</b>它被 <c>GridViewControl.Viewport</c>
    /// 以只读属性暴露，且渲染层的每个图层都通过 <c>SceneContext.Viewport</c> 拿同一个实例。
    /// 整体替换实例会让这些引用全部失效。原地换 <see cref="Grid"/> 则天然对所有引用生效。
    /// </para>
    /// <para>
    /// 换图后缩放与原点仍停留在旧地图的数值上，因此调用方应紧接着调用
    /// <see cref="FitTo"/>（或 <see cref="CenterIn"/>）重新铺满视口。
    /// </para>
    /// </summary>
    public void SetGrid(GridDefinition grid)
    {
        Grid = grid ?? throw new ArgumentNullException(nameof(grid));
    }

    /// <summary>每米映射到多少屏幕像素，即缩放因子。</summary>
    public double PixelsPerMeter { get; private set; } = 40d;

    /// <summary>世界原点 (0,0) 在屏幕上的像素位置。</summary>
    public PointF Origin { get; private set; }

    /// <summary>单个栅格在屏幕上的边长（像素）。</summary>
    public double PixelsPerCell => PixelsPerMeter * Grid.CellMeters;

    public PointF WorldToScreen(PointF world) => new(
        (float)(Origin.X + (world.X * PixelsPerMeter)),
        (float)(Origin.Y + (world.Y * PixelsPerMeter)));

    // 注意：渲染层另有一个扩展方法 GridViewport.ToScreen(float,float) → SKPoint。
    // 两者不是重复实现，而是刻意分工：
    //   WorldToScreen  → PointF，属于 Core 层，不引用任何绘图库；
    //   ToScreen       → SKPoint，属于 Render 层，内部仍调用 WorldToScreen 再转类型。
    // 这样 Core 保持渲染库无关，渲染层又不必到处手写 new SKPoint(...) 的样板代码。

    public PointF ScreenToWorld(PointF screen) => new(
        (float)((screen.X - Origin.X) / PixelsPerMeter),
        (float)((screen.Y - Origin.Y) / PixelsPerMeter));

    /// <summary>按屏幕像素位移平移视图。</summary>
    public void Pan(double dxPixels, double dyPixels) => Origin = new PointF(
        (float)(Origin.X + dxPixels),
        (float)(Origin.Y + dyPixels));

    /// <summary>以屏幕某点为锚点缩放，锚点对应的世界坐标保持不动。</summary>
    public void ZoomAt(PointF screenAnchor, double factor)
    {
        var anchorWorld = ScreenToWorld(screenAnchor);
        PixelsPerMeter = Math.Clamp(PixelsPerMeter * factor, MinPixelsPerMeter, MaxPixelsPerMeter);
        Origin = new PointF(
            (float)(screenAnchor.X - (anchorWorld.X * PixelsPerMeter)),
            (float)(screenAnchor.Y - (anchorWorld.Y * PixelsPerMeter)));
    }

    /// <summary>整幅栅格缩放到视口内并居中，预留空间给边缘标尺。</summary>
    public void FitTo(float viewWidth, float viewHeight, float marginPixels = 36f)
    {
        if (viewWidth <= 0 || viewHeight <= 0)
        {
            return;
        }

        var usableWidth = Math.Max(1d, viewWidth - (2d * marginPixels));
        var usableHeight = Math.Max(1d, viewHeight - (2d * marginPixels));
        var scale = Math.Min(usableWidth / Grid.WidthMeters, usableHeight / Grid.HeightMeters);

        PixelsPerMeter = Math.Clamp(scale, MinPixelsPerMeter, MaxPixelsPerMeter);
        CenterIn(viewWidth, viewHeight);
    }

    /// <summary>保持当前缩放，把栅格摆到视口正中。</summary>
    public void CenterIn(float viewWidth, float viewHeight) => Origin = new PointF(
        (float)((viewWidth - (Grid.WidthMeters * PixelsPerMeter)) / 2d),
        (float)((viewHeight - (Grid.HeightMeters * PixelsPerMeter)) / 2d));

    /// <summary>
    /// 把屏幕坐标换算成它落在哪个格子。
    /// <para>
    /// <b>这里必须用 <see cref="Math.Floor"/> 而不是四舍五入。</b>
    /// 格子是「面」而不是「点」：第 0 列占据世界坐标 [0, 0.55) 这整条区间，
    /// 如果用 Round，点在世界坐标 0.3 米处（明明还在第 0 列内）就会被算成第 1 列。
    /// 几何上这是「区间归属」问题，所以取整方向必须向负无穷取。
    /// </para>
    /// <para>
    /// 返回的格可能落在图外（用户点到地图外缘的空白处），
    /// 调用方应配合 <see cref="Contains"/> 判断。
    /// </para>
    /// </summary>
    public GridPoint ScreenToCell(PointF screen)
    {
        var world = ScreenToWorld(screen);

        return new GridPoint(
            (int)Math.Floor(world.X / Grid.CellMeters),
            (int)Math.Floor(world.Y / Grid.CellMeters));
    }

    /// <summary>该格是否落在地图范围内。</summary>
    public bool Contains(GridPoint cell)
        => cell.Column >= 0 && cell.Column < Grid.Columns
        && cell.Row >= 0 && cell.Row < Grid.Rows;
}
