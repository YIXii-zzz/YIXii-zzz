using Rcs.Core.Pathfinding;

namespace Rcs.UI.Controls;

/// <summary>
/// 下拉框中的一个"寻路算法选项"。
///
/// <para><b>为什么需要这个包装类型？</b>
/// 直接把 <see cref="IPathfinder"/> 实例塞进 <c>ComboBox.Items</c> 时，
/// WinForms 没有别的东西可显示，只能调用 <see cref="object.ToString"/>，
/// 得到的是完整的类型名 <c>Rcs.Core.Pathfinding.AStarPathfinder</c>。
/// 这类名字又长又只差在开头之后，配上窄宽度就被截断成两个一模一样的
/// <c>Rcs.Core.Pathfinding.A…</c> —— 这正是"下拉框两项看起来相同"的根因。</para>
///
/// <para>包一层之后，显示文本由 <see cref="Display"/> 决定，与业务类型彻底分开：
/// 算法类不需要为了界面而改名字，界面也不需要靠反射去猜怎么显示。</para>
/// </summary>
/// <param name="Factory">
/// 算法工厂。
/// <para>
/// <b>为什么存工厂而不是现成的实例？</b>因为「按时间寻路」的成本模型依赖
/// <b>当前</b>的最高速度与加速度，而这两个值在界面上可随时调整。
/// 若构造下拉框时就把算法实例固化，用户改完速度再切回时间寻路，
/// 寻路仍在用旧参数——于是状态栏的「预计 5.9 s」会与实际跑出来的时间慢慢脱节，
/// 而且这种脱节不会报错，只会让人以为模型“不太准”。
/// </para>
/// <para>
/// 改成每次取用时重建，就能保证规划参数与执行参数始终一致。
/// 对无状态的 A* / Dijkstra 而言重建几乎零成本。
/// </para>
/// </param>
/// <param name="Display">显示在下拉框里的中文名称。</param>
internal sealed record PathfinderChoice(Func<IPathfinder> Factory, string Display)
{
    /// <summary>
    /// 便捷构造：直接给一个现成的算法实例。
    /// <para>
    /// 供无状态算法（A* / Dijkstra）使用——它们没有需要随界面参数刷新的东西。
    /// </para>
    /// </summary>
    public PathfinderChoice(IPathfinder finder, string Display)
        : this(() => finder, Display)
    {
        ArgumentNullException.ThrowIfNull(finder);
    }

    /// <summary>按当前界面参数构造一个算法实例。</summary>
    public IPathfinder CreateFinder() => Factory();

    /// <summary>
    /// 显式重写 ToString，让 WinForms 的默认渲染直接显示中文名。
    /// 这样即使不设置 <c>DisplayMember</c> 也能正确显示。
    /// </summary>
    public override string ToString() => Display;
}
