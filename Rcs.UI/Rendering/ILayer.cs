using SkiaSharp;

namespace Rcs.UI.Rendering;

/// <summary>
/// 一个可独立绘制的「场景图层」契约。
/// <para>
/// <b>这一层抽象解决的现实问题：</b>
/// 在没有接口之前，<see cref="View.GridViewControl"/> 的绘制代码长这样：
/// <c>_gridRenderer.Draw(...); _robotRenderer.Draw(...);</c>
/// 每加一类新元素（路径高亮、碰撞提示、目标点标记……）都必须改动控件本身的代码，
/// 控件因此变成了一个「总装配厂」，与每种渲染细节死死耦合。
/// </para>
/// <para>
/// 有了 <see cref="ILayer"/> 之后，控件只知道「有一串图层，按顺序各画各的」，
/// 完全不需要知道具体画了什么。新增图层 = 新增一个实现类 + 在组合根里注册一行，
/// <b>控件代码零改动</b>。这就是开闭原则（对扩展开放、对修改关闭）在此处的具体收益。
/// </para>
/// <para>
/// <b>为什么 Draw 要接收 <see cref="SceneContext"/> 而不是零散参数？</b>
/// 若签名固定成 <c>Draw(SKCanvas, GridViewport, IReadOnlyList&lt;RobotSnapshot&gt;, int?)</c>，
/// 将来加一个「是否显示标尺」的开关就得改动接口 → 所有实现类跟着改 → 插件式扩展立刻失效。
/// 把参数收进一个上下文对象后，新增字段不会破坏任何已有实现。
/// </para>
/// <para>
/// <b>多态在这里的价值：</b><see cref="SceneRenderer"/> 持有的是
/// <c>IReadOnlyList&lt;ILayer&gt;</c>，它调用的 <see cref="Draw"/> 在编译期只知道接口，
/// 运行期才通过虚方法表分派到 <see cref="GridRenderer"/> 或 <see cref="RobotRenderer"/>。
/// 因此图层列表可以在运行时任意组装、排序、增删。
/// </para>
/// </summary>
public interface ILayer
{
    /// <summary>
    /// 图层名称。仅用于日志与调试定位（例如某图层画错时能立刻知道是谁），
    /// 不参与绘制逻辑，因此实现为只读属性即可。
    /// </summary>
    string Name { get; }

    /// <summary>
    /// 把本图层的内容画到画布上。
    /// <para>
    /// 实现约定：<b>不得清屏</b>（<c>canvas.Clear</c> 只能由最底层图层或
    /// <see cref="SceneRenderer"/> 负责），因为后续图层的内容会叠加在已有像素之上，
    /// 清屏会把前面图层的成果抹掉。
    /// </para>
    /// </summary>
    /// <param name="canvas">已经建立好的目标画布，坐标系是屏幕像素。</param>
    /// <param name="context">本帧的全部输入数据。</param>
    void Draw(SKCanvas canvas, SceneContext context);
}
