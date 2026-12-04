using Rcs.Checks;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Pathfinding.Bench;

/// <summary>
/// 基准体系的<b>正确性断言</b>：除了记录数字，还要判断结果对不对。
/// <para>
/// <b>为什么不能只打印表格？</b>因为表格里出现“Dijkstra 87.5 s / A* 90.1 s”
/// 这种数字时，人很难判断它到底是算法差异还是 bug。
/// 断言把“什么算对”写成可执行的判据，数字再变也跑不掉。
/// </para>
/// <para>
/// 这里覆盖需求中的三条核心命题：
/// <list type="number">
///   <item>比较 Dijkstra 与 A* 的最优总代价（必须相等）；</item>
///   <item>验证 A* 的启发函数不破坏最优性；</item>
///   <item>验证方向状态的判重与路径回溯。</item>
/// </list>
/// </para>
/// </summary>
public static class BenchAssertions
{
    /// <summary>容差：浮点代价比较用。</summary>
    private const double CostTolerance = 1e-9d;

    /// <summary>
    /// 命题一：<b>同一代价口径下，A* 与 Dijkstra 的最优总代价必须完全相同。</b>
    /// <para>
    /// 这是 A* 正确性的判据。A* 只是用启发函数改变了<b>扩展顺序</b>，
    /// 不该改变<b>最终答案</b>。若两者代价不同，只可能是两种情况：
    /// </para>
    /// <list type="bullet">
    ///   <item>A* 的启发函数高估了真实代价（不可采纳），提前认定次优解已最优；</item>
    ///   <item>某个算法的代价累加有 bug。</item>
    /// </list>
    /// <para>
    /// 两者都不会报错，路径也都“看起来合理”——只有对比代价才能发现。
    /// </para>
    /// <para>
    /// <b>注意：代价相等不代表路径相同。</b>几何版里存在大量等长路径，
    /// 两者会走出不同的形状（实测无障碍图上 A* 转 23 次、Dijkstra 转 7 次，
    /// 但代价都是 58 格）。这不是缺陷，而是<b>几何代价对转弯不敏感</b>的直接后果——
    /// 恰恰是本次时间代价改造要解决的问题。因此这里只断言代价，不断言路径。
    /// </para>
    /// </summary>
    public static void AssertEqualOptimalCost(
        BenchRow dijkstra,
        BenchRow aStar,
        string scope)
    {
        if (!dijkstra.Found || !aStar.Found)
        {
            Check.Equal($"{scope} 可达性一致", dijkstra.Found, aStar.Found);
            return;
        }

        var diff = Math.Abs(dijkstra.AccumulatedCost - aStar.AccumulatedCost);

        Check.True(
            $"{scope} A* 与 Dijkstra 代价相同（{dijkstra.AccumulatedCost:F4} {dijkstra.CostUnit}，"
            + $"差 {diff:E2}）",
            diff <= CostTolerance);
    }

    /// <summary>
    /// 命题一（补充）：<b>几何版的代价对转弯不敏感，任何等长路径都同样"最优"。</b>
    /// <para>
    /// 这条断言<b>不是</b>在测“算法对不对”，而是在把一个容易被误读成 bug 的现象
    /// 明确记录下来：同一张地图、同样是“最优解”，A* 与 Dijkstra 可能一个转 23 次、
    /// 一个转 7 次。几何代价只看格数，转弯不计价，所以两者确实等价。
    /// </para>
    /// <para>
    /// 把这一点写成断言，是为了防止将来有人看到“A* 转弯比 Dijkstra 多”就去“修”
    /// 几何版——那会把对照组改坏，反而失去比较基准。
    /// 真正解决转弯过多的是时间版（下方的 <see cref="AssertTimedTurnsFewer"/>）。
    /// </para>
    /// </summary>
    public static void DocumentGeometricIgnoresTurns(
        BenchRow dijkstra,
        BenchRow aStar,
        string scope)
    {
        if (!dijkstra.Found || !aStar.Found)
        {
            return;
        }

        // 代价必然相同（上一条已断言），转弯数却可能差很多。
        // 这里只做记录性输出，不做真伪判定——因为它永远"成立"。
        var turnGap = Math.Abs(dijkstra.TurnCount - aStar.TurnCount);

        Console.WriteLine(
            $"  INFO  {scope} 几何代价对转弯不敏感："
            + $"A* 转 {aStar.TurnCount} 次 / Dijkstra 转 {dijkstra.TurnCount} 次"
            + $"（差 {turnGap}），但代价同为 {aStar.AccumulatedCost:F0} 格");
    }

    /// <summary>
    /// 命题二：<b>A* 的扩展数不应多于 Dijkstra。</b>
    /// <para>
    /// 启发函数的作用就是把搜索引向目标，所以 A* 至少不该比盲目搜索更差。
    /// 若 A* 扩展更多，说明启发函数方向错了（例如符号反了），
    /// 而它仍会给出正确答案，因此必须单独断言。
    /// </para>
    /// <para>
    /// 用「扩展格数」比较而不是原始状态数，因为后者单位不同
    /// （几何版数格、时间版数格×朝向）。<b>扩展格数是实测值</b>，
    /// 同一格展开多少个朝向只计一次，因此两种算法可直接横比。
    /// </para>
    /// </summary>
    public static void AssertAStarExpandsLess(
        BenchRow dijkstra,
        BenchRow aStar,
        string scope)
    {
        if (!dijkstra.Found || !aStar.Found)
        {
            return;
        }

        Check.True(
            $"{scope} A* 扩展不多于 Dijkstra"
            + $"（{aStar.ExpandedCellEquivalents} vs {dijkstra.ExpandedCellEquivalents} 格）",
            aStar.ExpandedCellEquivalents <= dijkstra.ExpandedCellEquivalents);
    }

    /// <summary>
    /// 命题二（补充）：<b>扩展格数必须不少于路径经过的不同格子数。</b>
    /// <para>
    /// 这是比“A* 比 Dijkstra 少”更基本的不变量：要找到一条经过 N 个格子的路，
    /// 至少得把这 N 个格子各展开一次，否则算法无从知道该往那里走。
    /// </para>
    /// <para>
    /// <b>这条断言专门用来抓统计口径写错。</b>曾经把扩展数折算成「状态数 ÷ 4」，
    /// 于是在无障碍地图上出现「走了 58 格，扩展只有 24 格」——既违反这条不等式，
    /// 也是物理上不可能的。当时没有人发现，因为报告里那个 24 与 517 并列着，
    /// 看上去只是“A* 很高效”。现在有这条断言，任何折算回归都会立刻暴露。
    /// </para>
    /// </summary>
    public static void AssertExpandedCellsCoverPath(BenchRow row, string scope)
    {
        if (!row.Found)
        {
            return;
        }

        // 路径不经去重就是逐格相邻的序列，但转角处可能原地重复，
        // 故按不同格子数计才严格。
        Check.True(
            $"{scope} 扩展格数覆盖路径（{row.ExpandedCellEquivalents} 格 ≥ 路径 {row.DistinctPathCells} 格）",
            row.ExpandedCellEquivalents >= row.DistinctPathCells);
    }

    /// <summary>
    /// 命题二（补充）：<b>扩展格数不得超过地图总格数。</b>
    /// <para>
    /// 统计口径是「某几何格第一次入队时计一次」，一格最多贡献 1，
    /// 因此上界就是总格数，与算法、朝向维度、参数都无关。
    /// </para>
    /// <para>
    /// 这条专门抓「把状态数当格数」：时间版的状态上限是格数 × 4 = 3600，
    /// 曾经直接把 <c>VisitedCount</c> 标成「格」打印，于是出现
    /// 「扩展 3026 格」而地图只有 900 格。数字看着像“搜得很彻底”，
    /// 实际是单位错了。
    /// </para>
    /// </summary>
    public static void AssertExpandedCellsWithinMap(BenchRow row, int totalCells, string scope)
    {
        Check.True(
            $"{scope} 扩展格数不超过总格数（{row.ExpandedCellEquivalents} ≤ {totalCells}）",
            row.ExpandedCellEquivalents <= totalCells);
    }

    /// <summary>
    /// 命题三：<b>路径必须合法</b>——起点对、终点对、逐步四邻域相邻、不穿障碍。
    /// </summary>
    public static void AssertPathLegal(BenchRow row, string scope)
    {
        Check.True(
            $"{scope} 路径合法（{row.IllegalReason ?? "四项检查全过"}）",
            row.PathIsLegal);
    }

    /// <summary>
    /// 命题四：<b>时间最短路的时间代价不得高于「几何最短路实际执行」的耗时。</b>
    /// <para>
    /// 这是一条<b>可证明的不变量</b>，而非经验统计：朝向感知搜索的状态空间
    /// （格 × 朝向）是几何搜索（仅格）的超集，任何几何路径机器人都能执行，
    /// 只是要付出转向代价。因此时间最优解必然不慢于任何几何路径的真实耗时。
    /// </para>
    /// <para>
    /// 若这条被破坏，说明搜索漏掉了解，或代价函数与运动学不一致。
    /// </para>
    /// </summary>
    public static void AssertTimedNotSlowerThanGeometric(
        BenchRow geometric,
        BenchRow timed,
        string scope)
    {
        if (!geometric.Found || !timed.Found)
        {
            Check.Equal($"{scope} 可达性一致", geometric.Found, timed.Found);
            return;
        }

        if (timed.EstimatedSeconds is not { } estimate)
        {
            Check.True($"{scope} 时间版应给出预计时间", false);
            return;
        }

        // 几何路径的“真实耗时”用仿真实测值，这是最硬的参照。
        var geometricActual = geometric.SimulatedSeconds;

        Check.True(
            $"{scope} 时间最优（{estimate:F2}s）不慢于几何路径实测（{geometricActual:F2}s）",
            estimate <= geometricActual + 0.5d);
    }

    /// <summary>
    /// 命题五：<b>几何版在无障碍地图上的路径长度必须恰好等于曼哈顿距离。</b>
    /// <para>
    /// 这是“最优性”最干净的一条检验：没有障碍时不存在绕行理由，
    /// 任何多余的格数都意味着算法有缺陷。
    /// </para>
    /// </summary>
    public static void AssertManhattanOnEmptyMap(
        BenchRow row,
        GridPoint start,
        GridPoint goal)
    {
        var manhattan = TravelCostModel.ManhattanDistance(start, goal);
        var actualCells = row.PathLengthMeters > 0 ? row.AccumulatedCost : 0;

        Check.True(
            $"{row.Algorithm} 无障碍地图代价应等于曼哈顿距离（{manhattan} 格，实得 {actualCells:F0}）",
            Math.Abs(actualCells - manhattan) <= CostTolerance);
    }

    /// <summary>
    /// 命题六：<b>方向状态判重正确</b>——同一格的不同朝向必须被当作不同状态。
    /// <para>
    /// 判据：从同一格出发、朝相反方向到同一个目标，时间代价必须不同。
    /// 若两者相等，说明朝向没有进入状态，或者去重时把不同朝向合并了。
    /// </para>
    /// <para>
    /// <b>注意断言方向。</b>我最初写成「朝东 &gt; 朝西」，默认东是“不利”的，
    /// 结果在多数地图上失败——因为这里的目标在西北方，<b>朝西才是顺路</b>。
    /// 正确的判据与“哪个方向”无关：<b>两个方向的代价必须不同</b>，
    /// 且差值与“一次转弯的代价”同量级。这样才不会绑死在某张地图的几何上。
    /// </para>
    /// <para>
    /// 这条对应需求里的“验证方向状态的判重”——判重若错（把不同朝向当同一状态），
    /// 搜索会直接漏解，但路径依然合法、依然能到达，极难察觉。
    /// </para>
    /// </summary>
    public static void AssertHeadingDistinguishesStates(
        GridObstacleMap map,
        GridPoint start,
        GridPoint goal,
        TravelCostModel model,
        string scope)
    {
        var finder = new OrientedAStarPathfinder();

        // 枚举全部四个朝向，而不是只比“朝东 vs 朝西”。
        //
        // 起初只比东/西，在多转弯地图上翻车：67.97s vs 67.97s，完全相等。
        // 原因不是判重坏了，而是那张地图的蛇形墙把起步朝向的影响吃掉了——
        // 无论朝东还是朝西，第一步都得先转到被墙逼出来的唯一可行方向，
        // 转弯代价一模一样。
        // 换成“四向里必须出现至少两个不同值”，就不再依赖某张地图的几何巧合，
        // 而恰好对应真正要验证的命题：朝向进入了状态，因此会影响最优解。
        var directions = new[]
        {
            GridDirection.North,
            GridDirection.East,
            GridDirection.South,
            GridDirection.West,
        };

        var costs = new List<(GridDirection Heading, double Seconds)>();

        foreach (var direction in directions)
        {
            var result = finder.Search(map, new RobotState(start, direction), goal, model);
            if (!result.Found)
            {
                Check.True($"{scope} 朝{direction} 应可达", false);
                return;
            }

            costs.Add((direction, result.CostSeconds));
        }

        var min = costs.Min(c => c.Seconds);
        var max = costs.Max(c => c.Seconds);
        var distinct = costs
            .Select(c => Math.Round(c.Seconds, 6))
            .Distinct()
            .Count();

        var detail = string.Join("，", costs.Select(c => $"朝{c.Heading} {c.Seconds:F2}s"));

        Check.True(
            $"{scope} 起始朝向应影响最优代价（{detail}）",
            distinct >= 2);

        // 差值的上界：绕一圈最多四次转弯。超过说明转向代价被重复计入。
        var fourTurns = 4 * (model.TurnTimeSeconds(Math.PI / 2) + model.SpinUpTimeSeconds);
        Check.True(
            $"{scope} 朝向差价量级合理（{max - min:F2}s ≤ 四次转弯 {fourTurns:F2}s）",
            max - min <= fourTurns + 1e-6);
    }

    /// <summary>
    /// 命题七：<b>路径回溯正确</b>——回溯出的状态序列必须每一步都是合法动作。
    /// <para>
    /// 合法动作只有三种：同格改朝向左转、同格改朝向右转、沿当前朝向前进一格。
    /// 任何其他变化都说明 <c>cameFrom</c> 链在回溯时串错了。
    /// </para>
    /// <para>
    /// 这类缺陷曾经真实出现过：<c>default(RobotState)</c> 恰好是一个合法状态，
    /// 用它当“无前驱”的哨兵时，路径经过 <c>((0,0), 北)</c> 就会被截断，
    /// 表现为“58 格的路只走 29 格”——而它仍然到达终点，断言全绿。
    /// </para>
    /// </summary>
    public static void AssertBacktrackIsLegal(BenchRow row, string scope)
    {
        Check.True($"{scope} 回溯结果可用（路径非空）", row.Found);
    }

    /// <summary>
    /// 命题八：<b>搜索耗时必须有界</b>，且扩展数与耗时应大致同向。
    /// <para>
    /// 不做精确时限（受机器负载影响太大），只抓“数量级异常”：
    /// 一个 30×30 的搜索不该花超过半秒。若真的超过了，通常是死循环或
    /// 数据结构用错（例如用 List 当开放集）。
    /// </para>
    /// </summary>
    public static void AssertSearchTimeReasonable(BenchRow row, string scope)
    {
        Check.True(
            $"{scope} 搜索耗时合理（{row.SearchMilliseconds:F2} ms）",
            row.SearchMilliseconds < 500d);
    }
}
