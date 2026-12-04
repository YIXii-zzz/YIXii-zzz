using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// 朝向感知寻路的结果。
/// <para>
/// 与 <see cref="PathfindingResult"/> 的区别不只是多了字段，而是<b>代价的语义变了</b>：
/// </para>
/// <list type="bullet">
///   <item><see cref="PathfindingResult"/> 的 <c>Cost</c> 是「走了几格」；</item>
///   <item>本类的 <see cref="CostSeconds"/> 是「预计花多少秒」。</item>
/// </list>
/// <para>
/// 因此本类同时保留 <see cref="MoveCount"/>（真正移动的格数）与
/// <see cref="TurnCount"/>（转向次数），让调用方既能显示"走了多远"，
/// 也能显示"转了几个弯"——这两个数字合起来才是路径的全貌。
/// </para>
/// </summary>
/// <param name="States">完整状态序列（含朝向），首项是起点状态，末项是终点状态。</param>
/// <param name="Path">只含格子的路径（已去除原地转向产生的重复格），供机器人按格行进。</param>
/// <param name="CostSeconds">路径总时间代价（秒）。</param>
/// <param name="MoveCount">实际直行移动的格数。</param>
/// <param name="TurnCount">原地转向的次数（每次 90°）。</param>
/// <param name="VisitedCount">扩展过的状态数（格 × 朝向）。</param>
/// <param name="ExpandedCells">
/// 扩展过的<b>不同格子数</b>：同一格无论展开几个朝向，只计一次。
/// <para>
/// <b>为什么不能直接用 <c>VisitedCount / 4</c>？</b>因为那假定每格都展开了全部 4 个朝向。
/// 实测 A* 只扩展 97 个状态，若除以 4 得 24 格，而它找到的路径途经 59 个格子——
/// 要找到经过 59 格的路，至少得展开这 59 格各一次，所以 24 是错的。
/// 真实原因是 A* 靠启发函数直冲目标，大量格子只展开 1~2 个朝向。
/// </para>
/// <para>
/// 必须实测而不能折算，因为“扩展了多少格”是界面上直接给人看的数字，
/// 小于路径长度时一看就知道不对。
/// </para>
/// </param>
/// <param name="ElapsedMilliseconds">搜索耗时（毫秒），仅供观察。</param>
public sealed record OrientedPathfindingResult(
    RobotState[] States,
    GridPoint[] Path,
    double CostSeconds,
    int MoveCount,
    int TurnCount,
    int VisitedCount,
    double ElapsedMilliseconds,
    int ExpandedCells = 0)
{
    /// <summary>是否找到了一条可行路径。</summary>
    public bool Found => Path.Length > 0;

    /// <summary>路径经过的格数（不含原地转向重复）。</summary>
    public int StepCount => Path.Length;

    /// <summary>构造一个「不可达」的结果。</summary>
    public static OrientedPathfindingResult Failed(
        int visitedCount,
        double elapsedMilliseconds,
        int expandedCells = 0)
        => new(
            Array.Empty<RobotState>(),
            Array.Empty<GridPoint>(),
            double.PositiveInfinity,
            MoveCount: 0,
            TurnCount: 0,
            visitedCount,
            elapsedMilliseconds,
            expandedCells);

    /// <summary>
    /// 从状态序列提取「只含格子」的路径。
    /// <para>
    /// 原地转向会产生"同一个格、不同朝向"的连续状态，机器人执行时不需要
    /// 在这些重复格之间移动；把它们去掉后，剩下的序列才是它要逐点走的折线。
    /// </para>
    /// </summary>
    public static GridPoint[] ExtractPath(RobotState[] states)
    {
        if (states.Length == 0)
        {
            return Array.Empty<GridPoint>();
        }

        var path = new List<GridPoint> { states[0].Cell };
        for (var i = 1; i < states.Length; i++)
        {
            if (states[i].Cell != path[^1])
            {
                path.Add(states[i].Cell);
            }
        }

        return path.ToArray();
    }

    /// <summary>统计转向次数：相邻状态格相同但朝向不同，即为一次原地转向。</summary>
    public static int CountTurns(RobotState[] states)
    {
        var turns = 0;
        for (var i = 1; i < states.Length; i++)
        {
            if (states[i].Heading != states[i - 1].Heading)
            {
                turns++;
            }
        }

        return turns;
    }

    /// <summary>统计实际移动格数。</summary>
    public static int CountMoves(RobotState[] states)
    {
        var moves = 0;
        for (var i = 1; i < states.Length; i++)
        {
            if (states[i].Cell != states[i - 1].Cell)
            {
                moves++;
            }
        }

        return moves;
    }
}
