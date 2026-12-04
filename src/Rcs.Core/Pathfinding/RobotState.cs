using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// 寻路状态：<b>所在格 + 车头朝向</b>。
/// <para>
/// <b>为什么朝向必须进入状态空间？</b>这是本次改造的核心。举例：
/// 机器人在格 (5,5)，目的地是格 (8,5)（正东三格）。
/// </para>
/// <list type="bullet">
///   <item>若它当前<b>朝东</b>，可以直接开过去，代价 = 三格直行；</item>
///   <item>若它当前<b>朝西</b>，第一步就得先原地掉头 180°，多花 2.5 秒。</item>
/// </list>
/// <para>
/// 这两种情况的「位置」完全相同，都是格 (5,5)。如果状态里只存坐标，
/// 算法会把它们当作同一个状态，从而得出「代价相同」的错误结论，
/// 并按错误的前提规划路径。加入朝向后，它们成为两个不同的状态，
/// 各有各的累计代价，算法才能选对。
/// </para>
/// <para>
/// <b>为什么是 record struct？</b>它在搜索过程中会被创建数十万次
/// （30×30×4 = 3600 个状态，每个都可能被多次访问）。值类型放在栈上，
/// 不产生堆分配，也不会给 GC 制造压力。
/// </para>
/// </summary>
/// <param name="Cell">所在格。</param>
/// <param name="Heading">车头朝向。</param>
public readonly record struct RobotState(GridPoint Cell, GridDirection Heading)
{
    /// <summary>
    /// 在扁平数组里的下标：<c>(row * columns + column) * 4 + heading</c>。
    /// <para>
    /// 状态总数是「格数 × 4」。用一维数组而不是字典索引状态，
    /// 是因为栅格问题的状态空间是稠密的，数组读写是 O(1) 且无哈希开销，
    /// 这与原始 <c>GridSearchCore</c> 用数组存 gScore 的理由完全一致。
    /// </para>
    /// </summary>
    public int Index(int columns) => (((Cell.Row * columns) + Cell.Column) * 4) + (int)Heading;

    /// <summary>按朝向沿当前车头方向前进一格后的格子。</summary>
    public GridPoint ForwardCell()
    {
        var (deltaColumn, deltaRow) = Heading.Delta();
        return new GridPoint(Cell.Column + deltaColumn, Cell.Row + deltaRow);
    }

    public override string ToString() => $"({Cell.Column},{Cell.Row}) {Heading.DisplayName()}";
}
