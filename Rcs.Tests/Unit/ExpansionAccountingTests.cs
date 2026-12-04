using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 扩展节点<b>统计口径</b>的验证。
/// <para>
/// 这一组存在的原因是一个具体的界面缺陷：状态栏曾把两种算法的
/// <c>VisitedCount</c> 直接并列打印，而它们的<b>单位不同</b>——
/// </para>
/// <list type="bullet">
///   <item>几何寻路的节点 = <b>1 个格子</b>；</item>
///   <item>朝向感知寻路的节点 = <b>1 格 × 1 朝向</b>，是前者的 4 倍。</item>
/// </list>
/// <para>
/// 于是在 30×30 的地图上出现「扩展 524」与「扩展 3026」并列，
/// 量级差 6 倍，看上去像“时间算法慢 6 倍”。
/// 实际只是问的问题不一样——多出的因子 4 就是朝向维度。
/// </para>
/// <para>
/// 这些断言把口径钉死，防止有人“顺手”把两个 <c>VisitedCount</c> 又并到一起比。
/// </para>
/// </summary>
public sealed class ExpansionAccountingTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static readonly GridObstacleMap Map = GridObstacleMap.CreateDemo(Grid);

    private static readonly RobotPhysicalSpec Spec = RobotPhysicalSpec.ForGrid(Grid);

    private static TravelCostModel NewModel()
        => new(Grid, Spec, Robot.DefaultMaxSpeed, Robot.DefaultAcceleration);

    /// <summary>可通行格数 = 总格数 − 障碍格数。</summary>
    private static int FreeCellCount => (Grid.Columns * Grid.Rows) - Map.BlockedCount;

    private static readonly GridPoint From = new(0, GridDefinition.Default.Rows - 1);

    private static readonly GridPoint To = new(GridDefinition.Default.Columns - 1, 0);

    // ───────────────────── 单位标记 ─────────────────────

    /// <summary>
    /// 几何寻路的 <c>StatesPerCell</c> 必须是 1（节点就是格子）。
    /// </summary>
    [Theory]
    [InlineData("A*")]
    [InlineData("Dijkstra")]
    public void 几何寻路的每格状态数必须为一(string algorithm)
    {
        IPathfinder finder = algorithm == "A*" ? new AStarPathfinder() : new DijkstraPathfinder();
        var result = finder.Search(Map, From, To);

        Assert.True(result.Found);
        Assert.Equal(1, result.StatesPerCell);

        // 【不能断言 ExpandedCells == VisitedCount】
        // 两者数的不是同一件事：VisitedCount 数「出队并扩展」，
        // ExpandedCells 数「第一次入队」。搜索到达终点就停了，
        // 开放集里还压着一批已入队但没轮到出队的格子，所以入队数 ≥ 出队数。
        Assert.True(
            result.ExpandedCellEquivalents >= result.VisitedCount,
            $"入队格数 {result.ExpandedCellEquivalents} 少于出队状态数 {result.VisitedCount}，不可能");
    }

    /// <summary>
    /// 朝向感知寻路的 <c>StatesPerCell</c> 必须是 4（节点是「格 × 朝向」）。
    /// <para>
    /// 这个值若漏传（默认 1），状态栏就会把 3026 个状态当成 3026 个格子显示，
    /// 与几何版的 524 直接并列——而那正是被修掉的缺陷。
    /// </para>
    /// </summary>
    [Theory]
    [InlineData("A*")]
    [InlineData("Dijkstra")]
    public void 时间寻路的每格状态数必须为四(string algorithm)
    {
        IOrientedPathfinder inner = algorithm == "A*"
            ? new OrientedAStarPathfinder()
            : new OrientedDijkstraPathfinder();

        var adapter = OrientedPathfinderAdapter.Create(
            inner, Grid, Spec, Robot.DefaultMaxSpeed, Robot.DefaultAcceleration);

        var result = adapter.Search(Map, From, To);

        Assert.True(result.Found);
        Assert.Equal(4, result.StatesPerCell);

        // 状态数是「格 × 朝向」，可以超过总格数；但扩展格数按格去重，绝不可以。
        // 这一条同时否掉两种历史错法：除以 4 折算（偏小）与直接当格数（偏大）。
        Assert.True(
            result.ExpandedCellEquivalents <= Grid.Columns * Grid.Rows,
            $"扩展 {result.ExpandedCellEquivalents} 格超过总格数，说明把状态数当成了格数");

        Assert.True(
            result.ExpandedCellEquivalents >= result.Path.Distinct().Count(),
            $"扩展 {result.ExpandedCellEquivalents} 格少于路径格数，物理上不可能");
    }

    // ───────────────────── 上限约束 ─────────────────────

    /// <summary>
    /// 几何寻路的扩展数不得超过总格数：一个格子只能被扩展一次。
    /// <para>
    /// 这是“节点就是格子”的直接推论。30×30 = 900 格，
    /// 若出现 3000 这种数字，说明统计口径错了（或重复计数了）。
    /// </para>
    /// </summary>
    [Fact]
    public void 几何寻路的扩展数不得超过总格数()
    {
        var a = new AStarPathfinder().Search(Map, From, To);
        var d = new DijkstraPathfinder().Search(Map, From, To);

        var totalCells = Grid.Columns * Grid.Rows;

        Assert.True(a.VisitedCount <= totalCells, $"A* 扩展 {a.VisitedCount} 超过总格数 {totalCells}");
        Assert.True(d.VisitedCount <= totalCells, $"Dijkstra 扩展 {d.VisitedCount} 超过总格数 {totalCells}");
    }

    /// <summary>
    /// 时间寻路的扩展数不得超过「总格数 × 4」。
    /// <para>
    /// 这正是那个“3000+”数字的来源与合理边界：900 格的 4 倍是 3600。
    /// </para>
    /// <para>
    /// <b>但不能断言它一定会超过格数上限。</b>我最初写了一条
    /// <c>d.VisitedCount &gt; 900</c>，默认参数下成立（3026），
    /// 后来把 v 改到 5.0、a 改到 1.0，它掉到 697 就假失败了。
    /// 原因很好理解：此时 spin-up = v/a = 5 s，而走一格只要 0.11 s，
    /// <b>一次转弯相当于 53 格</b>。转弯贵到这个程度，搜索很快就不再扩展
    /// 那些“方向不对”的状态，自然到不了 900。
    /// </para>
    /// <para>
    /// 扩展数是<b>参数与地图的函数</b>，不是一个固定的量级。
    /// 所以这里只守“上限”与“单位”两个与参数无关的不变量。
    /// </para>
    /// </summary>
    [Fact]
    public void 时间寻路的扩展数不得超过总格数的四倍()
    {
        var model = NewModel();

        var a = new OrientedAStarPathfinder().Search(Map, new RobotState(From, GridDirection.East), To, model);
        var d = new OrientedDijkstraPathfinder().Search(Map, new RobotState(From, GridDirection.East), To, model);

        var limit = Grid.Columns * Grid.Rows * 4;

        Assert.True(a.VisitedCount <= limit, $"时间 A* 扩展 {a.VisitedCount} 超过上限 {limit}");
        Assert.True(d.VisitedCount <= limit, $"时间 Dijkstra 扩展 {d.VisitedCount} 超过上限 {limit}");

        // 至少扩展了路径本身那么多状态。
        Assert.True(d.VisitedCount >= d.MoveCount, $"扩展 {d.VisitedCount} 少于路径移动数 {d.MoveCount}，不可能");
    }

    /// <summary>
    /// <b>四种算法的扩展格数都必须落在「路径格数 ≤ N ≤ 总格数」区间内。</b>
    /// <para>
    /// 这两条边界是「按第一次入队的几何格去重」这一定义的直接推论，
    /// 与参数、地图、算法都无关，因此可以写成硬断言：
    /// </para>
    /// <list type="bullet">
    ///   <item><b>上界 = 总格数</b>：一格最多贡献 1。曾经把时间版的状态数
    ///         直接当格数打印，出现「扩展 3026 格」而地图只有 900 格。</item>
    ///   <item><b>下界 = 路径不同格数</b>：路上每格都必然入过队。曾经用
    ///         <c>VisitedCount / 4</c> 折算，出现「走 58 格却只扩展 24 格」。</item>
    /// </list>
    /// <para>
    /// 两个反常方向相反，根子都是把「状态」和「格」混为一谈。
    /// 这条断言把两种错法一次守住。
    /// </para>
    /// </summary>
    [Fact]
    public void 扩展格数必须落在路径格数与总格数之间()
    {
        var model = NewModel();
        var totalCells = Grid.Columns * Grid.Rows;

        var results = new[]
        {
            new AStarPathfinder().Search(Map, From, To),
            new DijkstraPathfinder().Search(Map, From, To),
            PathfindingResult.FromOriented(
                new OrientedAStarPathfinder().Search(Map, new RobotState(From, GridDirection.East), To, model)),
            PathfindingResult.FromOriented(
                new OrientedDijkstraPathfinder().Search(Map, new RobotState(From, GridDirection.East), To, model)),
        };

        foreach (var result in results)
        {
            Assert.True(result.Found);

            var cells = result.ExpandedCellEquivalents;
            var pathCells = result.Path.Distinct().Count();

            Assert.True(
                cells <= totalCells,
                $"扩展 {cells} 格超过总格数 {totalCells}，说明数的是状态而不是格");

            Assert.True(
                cells >= pathCells,
                $"扩展 {cells} 格少于路径 {pathCells} 格，不可能回溯出这条路");
        }
    }

    // ───────────────────── 可比性 ─────────────────────

    /// <summary>
    /// A* 的扩展量必须明显少于 Dijkstra（折算到同一口径后比较）。
    /// <para>
    /// 这条是“统一口径”的实用价值所在：只有折算后，
    /// “A* 比 Dijkstra 省了多少搜索”这句话才有意义。
    /// </para>
    /// <para>
    /// 【阈值随默认加速度重定】旧阈值 0.5 是在 a=1.0 下定的（实测比值 0.151）。
    /// 默认加速度改为 2.0 后实测 426/651 ≈ 0.654：转弯的 spin-up 代价 v/a
    /// 从 5 s 减半到 2.5 s，启发函数相对实际代价变弱，A* 要多扩展一些格
    /// 才能确认最优——扩展量本就是参数的函数（见上文四倍上限测试的说明）。
    /// 阈值放宽到 0.8（至少省 20%），仍守住「A* 明显省搜索」；
    /// 硬不变量 A* &lt; Dijkstra 由同一断言保证。
    /// </para>
    /// </summary>
    [Fact]
    public void 折算后A星应明显少于迪杰斯特拉()
    {
        var model = NewModel();

        var a = PathfindingResult.FromOriented(
            new OrientedAStarPathfinder().Search(Map, new RobotState(From, GridDirection.East), To, model));
        var d = PathfindingResult.FromOriented(
            new OrientedDijkstraPathfinder().Search(Map, new RobotState(From, GridDirection.East), To, model));

        Assert.True(a.Found && d.Found);

        // 两者单位相同（都是 4），可以直接比较折算值。
        Assert.True(
            a.ExpandedCellEquivalents < d.ExpandedCellEquivalents * 0.8,
            $"A* 折算 {a.ExpandedCellEquivalents:F0} 格，未显著少于 Dijkstra 的 {d.ExpandedCellEquivalents:F0} 格");
    }

    /// <summary>
    /// 无论哪种算法，<b>实测扩展格数</b>都必须不小于路径经过的不同格子数。
    /// <para>
    /// <b>这条断言曾经是错的，而且错得很隐蔽。</b>它原本写的是
    /// <c>ExpandedCellEquivalents &gt;= Cost</c>，而当时 <c>ExpandedCellEquivalents</c>
    /// 的实现是 <c>VisitedCount / 4</c>。参数改成 v=5、a=1 后它开始失败：
    /// A* 只扩展 97 个状态，折算 24 格，而路径途经 59 格。
    /// </para>
    /// <para>
    /// 当时的处理是<b>把断言改弱</b>（改成只比较原始状态数），并给折算公式
    /// 写了一整套「它不代表涉及的格子数」的解释。这个方向是错的——
    /// 「走了 58 格、扩展只有 24 格」在物理上不可能：要找出一条经过 58 格的路，
    /// 至少得把这一路上每一格都展开一次，否则算法无从知道该往那里走。
    /// </para>
    /// <para>
    /// 真正的根因是<b>折算公式本身不成立</b>：它假定每格都展开全部 4 个朝向。
    /// A* 靠启发函数直冲目标，大量格子只展开 1~2 个朝向，于是折算值被成倍压低。
    /// 修法是让搜索<b>实测</b>格子数（同一格多个朝向只计一次），而不是事后折算。
    /// 现在这条不等式对四种算法都恒成立，且是有意义的正确性判据。
    /// </para>
    /// </summary>
    [Fact]
    public void 实测扩展格数必须不少于路径上的不同格子数()
    {
        var model = NewModel();

        var results = new[]
        {
            new AStarPathfinder().Search(Map, From, To),
            new DijkstraPathfinder().Search(Map, From, To),
            PathfindingResult.FromOriented(
                new OrientedAStarPathfinder().Search(Map, new RobotState(From, GridDirection.East), To, model)),
            PathfindingResult.FromOriented(
                new OrientedDijkstraPathfinder().Search(Map, new RobotState(From, GridDirection.East), To, model)),
        };

        foreach (var result in results)
        {
            Assert.True(result.Found);

            var distinctCells = result.Path.Distinct().Count();

            // 几何版：节点就是格子，扩展数即格数。
            // 时间版：状态数是「格 × 朝向」，但实测格数仍需覆盖整条路径。
            Assert.True(
                result.ExpandedCellEquivalents >= distinctCells,
                $"扩展 {result.ExpandedCellEquivalents} 格少于路径不同格数 {distinctCells}，不可能找到路");
        }
    }

    /// <summary>
    /// 可通行格数应大于路径格数——这条保证上面那些下界断言不缺意义。
    /// </summary>
    [Fact]
    public void 地图应有足够可通行格()
    {
        Assert.True(FreeCellCount > 500, $"可通行格只有 {FreeCellCount}，测试前提不成立");
    }
}
