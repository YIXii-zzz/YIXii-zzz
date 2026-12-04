using Rcs.Core.Grid;
using Rcs.Core.Robots;
using SkiaSharp;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Rendering（SkiaSharp 渲染引擎）
// ═══════════════════════════════════════════════════════════════════
// 与业务层零耦合的绘图引擎，唯一入口是 SceneRenderer（本文件）：
//   · ILayer.cs          —— 图层契约：新增图层 = 新增实现 + 装配一行，控件零改动；
//   · SceneContext.cs    —— 一帧全部输入的不可变快照集合（渲染层与业务层唯一数据通道）；
//   · SceneRenderer.cs   —— 管线：按序调用一组 ILayer，可注入自定义组合供测试；
//   · GridRenderer.cs    —— 网格/标尺/边框图层；
//   · MarkLayers.cs      —— 障碍块 + 目的地准星两个标记图层；
//   · RobotRenderer.cs   —— 车体/外壳/车头/安全包络/路径/旋转指示；
//   · Palette.cs         —— 画布配色唯一真源（受像素级断言约束）；
//   · SkiaBitmapSurface.cs + SkiaPointExtensions.cs —— GDI+↔Skia 零拷贝桥与坐标转换。
// 依赖方向：Rendering → Rcs.Core（只读快照）+ SkiaSharp；不反向依赖 UI。
// ═══════════════════════════════════════════════════════════════════

namespace Rcs.UI.Rendering;

/// <summary>
/// 场景渲染管线：按顺序把一组 <see cref="ILayer"/> 画到画布上。
/// <para>
/// <b>它是「绘图引擎」的对外唯一入口</b>。UI 控件只需要：
/// </para>
/// <code>
/// scene.Draw(canvas, context);   // 怎么画由内部图层决定
/// </code>
/// <para>
/// 而不再需要知道「先画网格、再画机器人、各自用哪些画笔」。
/// 这就是业务层（<c>Rcs.Core</c>）与绘图引擎（<c>Rcs.Rendering</c>）之间的解耦点：
/// 控件属于 UI 层，它依赖的是这个管线的<b>抽象能力</b>，而不是具体的 SkiaSharp 绘制细节。
/// </para>
/// <para>
/// <b>依赖方向带来的测试收益：</b>
/// 因为图层列表可以在构造时注入，所以测试既能装配「只有网格」的管线做线条断言，
/// 也能装配「网格 + 机器人」做落点断言，或者塞一个假的记录图层验证调用顺序，
/// 全程不需要窗口、不需要消息循环。
/// </para>
/// </summary>
public sealed class SceneRenderer : IDisposable
{
    /// <summary>按绘制顺序（从底到顶）排列的图层。</summary>
    private readonly List<ILayer> _layers = new();

    private bool _disposed;

    /// <summary>
    /// 用默认图层组合构建管线：从底到顶依次是
    /// 网格 → 障碍 → 目的地 → 机器人。
    /// <para>
    /// 顺序即语义：后画的会覆盖先画的。机器人图层必须在最后，
    /// 否则障碍块会盖住机体，看起来像机器人被货架吞了。
    /// </para>
    /// <para>
    /// 注意这里<b>增加了两个图层，而 <see cref="View.GridViewControl"/> 一行都没改</b>：
    /// 这正是图层接口抽象的收益 —— 控件只认识 <see cref="ILayer"/>，不认识具体图层。
    /// </para>
    /// </summary>
    public SceneRenderer()
        : this(new ILayer[]
        {
            new GridRenderer(),
            new ObstacleLayer(),
            new GoalLayer(),
            new RobotRenderer(),
        })
    {
    }

    /// <summary>
    /// 用自定义图层组合构建管线，供测试与将来扩展使用。
    /// </summary>
    /// <param name="layers">从底到顶的图层序列。允许为空（此时管线只清屏）。</param>
    public SceneRenderer(IEnumerable<ILayer> layers)
    {
        ArgumentNullException.ThrowIfNull(layers);

        _layers.AddRange(layers);

        // 图层数量在构造后基本不再变化，收缩一次底层数组容量，避免长期多占内存。
        _layers.TrimExcess();
    }

    /// <summary>当前图层序列的只读视图。只读是为了防止外部在绘制中途改动顺序。</summary>
    public IReadOnlyList<ILayer> Layers => _layers;

    /// <summary>
    /// 把整帧画出来。
    /// <para>
    /// 这里体现多态：循环体里只有 <c>ILayer</c> 这一个静态类型，
    /// 实际执行哪个 <see cref="ILayer.Draw"/> 由运行时对象类型决定。
    /// 因此往 <see cref="Layers"/> 里加一层“目标点标记”，本方法一个字都不用改。
    /// </para>
    /// <para>
    /// 若图层列表里没有任何图层负责铺背景（例如测试时只装配了一个空列表），
    /// 这里会主动清成透明，避免离屏位图残留上一帧像素。
    /// </para>
    /// </summary>
    /// <param name="canvas">目标画布。</param>
    /// <param name="context">本帧的全部输入。</param>
    public void Draw(SKCanvas canvas, SceneContext context)
    {
        ArgumentNullException.ThrowIfNull(canvas);

        if (_layers.Count == 0)
        {
            canvas.Clear(SKColors.Transparent);
            return;
        }

        foreach (var layer in _layers)
        {
            layer.Draw(canvas, context);
        }
    }

    /// <summary>
    /// 释放管线以及其中所有可释放的图层。
    /// <para>
    /// 这里用 <c>as IDisposable</c> 而不是给 <see cref="ILayer"/> 加 Dispose：
    /// 图层契约只关心“能画”，把资源管理强加给接口会让纯逻辑图层（比如一个
    /// 只做统计计数的假图层）不得不写一个空 Dispose，属于接口污染。
    /// 需要释放的图层自行多实现一个 <see cref="IDisposable"/> 即可。
    /// </para>
    /// </summary>
    public void Dispose()
    {
        if (_disposed)
        {
            return;
        }

        _disposed = true;

        foreach (var layer in _layers)
        {
            if (layer is IDisposable disposable)
            {
                disposable.Dispose();
            }
        }

        _layers.Clear();
    }
}
