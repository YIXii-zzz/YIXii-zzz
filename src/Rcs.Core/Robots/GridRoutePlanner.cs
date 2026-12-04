using Rcs.Core.Grid;

namespace Rcs.Core.Robots;

/// <summary>
/// 无障碍的「先竖后横」直连折线生成器。
///
/// <para><b>⚠ 这不是生产用的寻路算法，不要用它决定机器人怎么走。</b></para>
///
/// <para><b>它为什么还在？</b>
/// 本项目的正式路径一律由 <see cref="Pathfinding.IPathfinder"/>（A* / Dijkstra）计算，
/// 因为那两种算法会绕开货架。本类完全不看障碍，若把两个对角格子交给它，
/// 得到的就是一条直接穿墙的折线。它保留下来只用于两类场景：</para>
/// <list type="bullet">
///   <item><b>测试基线</b>：断言速度曲线、加速度、到达判定等运动学行为时，
///         需要一条长度可手算、结构最简单的路径。用 A* 反而会引入障碍布局这个额外变量。</item>
///   <item><b>诊断对照</b>：想看"如果没有障碍，最短会是什么样"时用它生成对照线。</item>
/// </list>
///
/// <para><b>与寻路算法的区别（这正是最容易混淆的地方）：</b></para>
/// <list type="bullet">
///   <item>本类：确定性折线，O(路径长度)，不看障碍，只保证"逐格相邻"。</item>
///   <item>A* / Dijkstra：最短路径搜索，O(E log V)，会绕障碍，保证最优。</item>
/// </list>
///
/// <para>名字里的 Route 指"折线走法"，Pathfinding 指"搜索出的最短路径"，
/// 两者刻意用不同词根区分。</para>
/// </summary>
public static class GridRoutePlanner
{
    /// <summary>
    /// 生成从 <paramref name="from"/> 到 <paramref name="to"/> 的折线：
    /// 先沿列方向逐格移动，再沿行方向逐格移动。
    /// </summary>
    /// <remarks>
    /// 返回的列表不含起点、含终点，每步恰好一格。
    /// 不检查障碍，因此返回的格子可能落在货架上 —— 见类型注释。
    /// </remarks>
    public static List<GridPoint> Plan(GridPoint from, GridPoint to)
    {
        var route = new List<GridPoint>();
        var column = from.Column;
        var row = from.Row;

        while (column != to.Column)
        {
            column += Math.Sign(to.Column - column);
            route.Add(new GridPoint(column, row));
        }

        while (row != to.Row)
        {
            row += Math.Sign(to.Row - row);
            route.Add(new GridPoint(column, row));
        }

        return route;
    }
}
