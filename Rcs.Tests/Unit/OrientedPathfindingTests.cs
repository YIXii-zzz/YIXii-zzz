using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 朝向感知（时间代价）寻路的验证。
/// <para>
/// 核心命题三条，每条都对应一个真实的失败模式：
/// </para>
/// <list type="number">
///   <item><b>最优性</b>：A* 与 Dijkstra 必须得到相同时间代价。否则启发函数不可采纳。</item>
///   <item><b>代价可加</b>：路径总代价必须等于逐边代价之和。否则转向边或移动边算错了。</item>
///   <item><b>偏好少转弯</b>：时间最短路应明显比几何最短路转弯少。否则代价函数没起作用。</item>
/// </list>
/// </summary>
public sealed class OrientedPathfindingTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static readonly GridObstacleMap Map = GridObstacleMap.CreateDemo(Grid);

    private static readonly RobotPhysicalSpec Spec = RobotPhysicalSpec.Default;

    private static readonly TravelCostModel Model = new(Grid, Spec, maxSpeed: 1.5, acceleration: 1.0);

    /// <summary>两种朝向感知算法，用于 Theory 遍历。</summary>
    public static TheoryData<string> Algorithms => new() { "A*", "Dijkstra" };

    private static IOrientedPathfinder Create(string name) => name switch
    {
        "A*" => new OrientedAStarPathfinder(),
        "Dijkstra" => new OrientedDijkstraPathfinder(),
        _ => throw new ArgumentOutOfRangeException(nameof(name), name, "未知算法"),
    };

    // ───────────────────────── 基本可达性与路径合法性 ─────────────────────────

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 应能在演示地图上找到路径(string algorithm)
    {
        var finder = Create(algorithm);
        var start = new RobotState(new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        var goal = new GridPoint(Grid.Columns - 1, 0);

        var result = finder.Search(Map, start, goal, Model);

        Assert.True(result.Found, $"{algorithm} 应找到路径");
        Assert.True(result.CostSeconds > 0d);
        Assert.Equal(start.Cell, result.Path[0]);
        Assert.Equal(goal, result.Path[^1]);
    }

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 路径不得穿越障碍格(string algorithm)
    {
        var finder = Create(algorithm);
        var start = new RobotState(new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        var goal = new GridPoint(Grid.Columns - 1, 0);

        var result = finder.Search(Map, start, goal, Model);
        Assert.True(result.Found);

        foreach (var cell in result.Path)
        {
            Assert.False(Map.IsBlocked(cell), $"{algorithm} 的路径经过了障碍格 {cell}");
        }
    }

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 路径中相邻两格必须四邻域相邻(string algorithm)
    {
        var finder = Create(algorithm);
        var start = new RobotState(new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        var goal = new GridPoint(Grid.Columns - 1, 0);

        var result = finder.Search(Map, start, goal, Model);
        Assert.True(result.Found);

        for (var i = 1; i < result.Path.Length; i++)
        {
            var delta = Math.Abs(result.Path[i].Column - result.Path[i - 1].Column)
                + Math.Abs(result.Path[i].Row - result.Path[i - 1].Row);

            Assert.Equal(1, delta);
        }
    }

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 状态序列中每一步都必须是合法动作(string algorithm)
    {
        // 合法的相邻状态只有三种：前进一格（朝向不变）、原地左转、原地右转。
        var finder = Create(algorithm);
        var start = new RobotState(new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        var goal = new GridPoint(Grid.Columns - 1, 0);

        var result = finder.Search(Map, start, goal, Model);
        Assert.True(result.Found);

        for (var i = 1; i < result.States.Length; i++)
        {
            var previous = result.States[i - 1];
            var current = result.States[i];

            var isMove = current.Cell == previous.ForwardCell() && current.Heading == previous.Heading;
            var isTurnLeft = current.Cell == previous.Cell && current.Heading == previous.Heading.TurnLeft();
            var isTurnRight = current.Cell == previous.Cell && current.Heading == previous.Heading.TurnRight();

            Assert.True(
                isMove || isTurnLeft || isTurnRight,
                $"第 {i} 步 {previous} → {current} 不是合法动作");
        }
    }

    // ─────────────────────────── 最优性 ───────────────────────────

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 路径总代价必须等于逐边代价之和(string algorithm)
    {
        // 这条断言直接抓住「转向边多收了一次移动费」那类错误。
        // 改造中确实犯过：朝东起步只需转 1 次，却算出比朝北起步多 2.983 s。
        var finder = Create(algorithm);
        var start = new RobotState(new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        var goal = new GridPoint(Grid.Columns - 1, 0);

        var result = finder.Search(Map, start, goal, Model);
        Assert.True(result.Found);

        var sum = 0d;
        for (var i = 1; i < result.States.Length; i++)
        {
            sum += Model.EdgeCostSeconds(result.States[i - 1], result.States[i]);
        }

        Assert.Equal(result.CostSeconds, sum, 6);
    }

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 代价应等于移动数乘单格时间加转向数乘转弯成本(string algorithm)
    {
        var finder = Create(algorithm);
        var start = new RobotState(new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        var goal = new GridPoint(Grid.Columns - 1, 0);

        var result = finder.Search(Map, start, goal, Model);
        Assert.True(result.Found);

        // 每次转向的完整代价 = 旋转本身 + 转完从静止重新加速到巡航。
        // 早期版本只算了旋转，结果端到端实测发现预估严重偏低（因为漏掉了
        // “转弯必须先停车、停车后必须重新加速”这笔固定开销）。
        var turnCost = Model.TurnTimeSeconds(Math.PI / 2) + Model.SpinUpTimeSeconds;
        var expected = (result.MoveCount * Model.CellTimeSeconds) + (result.TurnCount * turnCost);

        Assert.Equal(expected, result.CostSeconds, 6);
    }

    /// <summary>
    /// <b>A* 与 Dijkstra 必须给出相同的总代价。</b>
    /// 这是启发函数可采纳性的经验检验——h 一旦高估，A* 就会返回更差的结果。
    /// </summary>
    [Fact]
    public void 两种算法在演示地图上应得到相同代价()
    {
        var start = new RobotState(new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        var goal = new GridPoint(Grid.Columns - 1, 0);

        var astar = new OrientedAStarPathfinder().Search(Map, start, goal, Model);
        var dijkstra = new OrientedDijkstraPathfinder().Search(Map, start, goal, Model);

        Assert.True(astar.Found);
        Assert.True(dijkstra.Found);
        Assert.Equal(dijkstra.CostSeconds, astar.CostSeconds, 6);
    }

    /// <summary>
    /// 在大量随机起终点上交叉验证两种算法。
    /// <para>
    /// 单张地图的验证力很弱——改造中曾出现过"演示地图上两算法一致，
    /// 但随机地图上 A* 返回更差结果"的情况。批量验证才能暴露可采纳性缺陷。
    /// </para>
    /// </summary>
    [Fact]
    public void 两种算法在随机起终点上应始终得到相同代价()
    {
        var random = new Random(20261120);
        var astar = new OrientedAStarPathfinder();
        var dijkstra = new OrientedDijkstraPathfinder();

        var comparable = 0;
        var mismatches = 0;
        var worstGap = 0d;

        for (var trial = 0; trial < 120; trial++)
        {
            var from = new GridPoint(random.Next(Grid.Columns), random.Next(Grid.Rows));
            var to = new GridPoint(random.Next(Grid.Columns), random.Next(Grid.Rows));

            if (Map.IsBlocked(from) || Map.IsBlocked(to))
            {
                continue;
            }

            var heading = (GridDirection)random.Next(4);
            var state = new RobotState(from, heading);

            var a = astar.Search(Map, state, to, Model);
            var d = dijkstra.Search(Map, state, to, Model);

            if (!a.Found || !d.Found)
            {
                Assert.Equal(a.Found, d.Found);
                continue;
            }

            comparable++;
            var gap = Math.Abs(a.CostSeconds - d.CostSeconds);
            worstGap = Math.Max(worstGap, gap);

            if (gap > 1e-6)
            {
                mismatches++;
            }
        }

        Assert.True(comparable >= 60, $"可比较样本只有 {comparable} 组，太少");
        Assert.True(mismatches == 0, $"{mismatches}/{comparable} 组代价不一致，最大差异 {worstGap:E3} s");
    }

    [Fact]
    public void A星应比迪杰斯特拉扩展更少状态()
    {
        var start = new RobotState(new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        var goal = new GridPoint(Grid.Columns - 1, 0);

        var astar = new OrientedAStarPathfinder().Search(Map, start, goal, Model);
        var dijkstra = new OrientedDijkstraPathfinder().Search(Map, start, goal, Model);

        Assert.True(astar.VisitedCount < dijkstra.VisitedCount * 0.5,
            $"A* 扩展 {astar.VisitedCount}，Dijkstra 扩展 {dijkstra.VisitedCount}，启发函数似乎没起作用");
    }

    // ─────────────────────────── 朝向的真实影响 ───────────────────────────

    /// <summary>
    /// <b>这是本次改造最核心的行为断言。</b>
    /// 同一个起点、同一个终点，仅起始朝向不同，时间代价必须不同。
    /// 若相同，说明朝向没有真正进入状态空间——那就白改了。
    /// </summary>
    [Fact]
    public void 仅起始朝向不同时间代价就必须不同()
    {
        var cell = new GridPoint(5, 25);
        var goal = new GridPoint(5, 20); // 正北五格

        var headingNorth = new RobotState(cell, GridDirection.North);
        var headingSouth = new RobotState(cell, GridDirection.South);

        var astar = new OrientedAStarPathfinder();

        var north = astar.Search(Map, headingNorth, goal, Model);
        var south = astar.Search(Map, headingSouth, goal, Model);

        Assert.True(north.Found);
        Assert.True(south.Found);

        // 朝北可以直接开过去，朝南必须掉头（两次 90°）。
        Assert.True(
            north.CostSeconds < south.CostSeconds,
            $"朝北 {north.CostSeconds:F3}s 应快于朝南 {south.CostSeconds:F3}s");

        Assert.Equal(0, north.TurnCount);
        Assert.True(south.TurnCount >= 2, $"朝南起步应至少转 2 次，实际 {south.TurnCount} 次");
    }

    [Fact]
    public void 朝向有利时的时间差应正好等于一次转弯的完整成本()
    {
        // 朝北起步不用转；朝东起步要转 1 次 90°。差值应精确等于一次转弯的完整成本。
        var cell = new GridPoint(0, 29);
        var goal = new GridPoint(0, 25); // 正北四格

        var astar = new OrientedAStarPathfinder();

        var north = astar.Search(Map, new RobotState(cell, GridDirection.North), goal, Model);
        var east = astar.Search(Map, new RobotState(cell, GridDirection.East), goal, Model);

        Assert.True(north.Found);
        Assert.True(east.Found);

        Assert.Equal(0, north.TurnCount);
        Assert.Equal(1, east.TurnCount);

        // 一次转弯的完整代价 = 旋转 1.5 s + 转完从静止重新加速 1.5 s = 3.0 s。
        //
        // 这条断言原先期望 1.5 s（只算旋转）。改成 3.0 s 不是因为放宽了标准，
        // 而是补上了一笔真实存在却被漏计的时间：转弯必须先停车，
        // 停车之后一定得重新加速。端到端实测也支持这一点——
        // 只算旋转时预估 24.27s vs 实际 25.05s，补上 spin-up 后残差才降到 3% 量级。
        var turnCost = Model.TurnTimeSeconds(Math.PI / 2) + Model.SpinUpTimeSeconds;
        var gap = east.CostSeconds - north.CostSeconds;
        Assert.Equal(turnCost, gap, 6);
    }

    // ─────────────────────────── 偏好少转弯 ───────────────────────────

    /// <summary>
    /// 时间最短路应尽量少转弯，即使格数相同也一样。
    /// <para>
    /// 演示地图上从 (0,29) 到 (29,0)：几何最短路是 58 格但有 20 多次转向，
    /// 时间最短路同样是 58 格却只有 1 次转向。
    /// 这正是"代价从几何距离改为时间"带来的实质性改变。
    /// </para>
    /// </summary>
    [Fact]
    public void 时间最短路应显著少于几何最短路的转弯次数()
    {
        var from = new GridPoint(0, Grid.Rows - 1);
        var to = new GridPoint(Grid.Columns - 1, 0);

        var geometric = new AStarPathfinder().Search(Map, from, to);
        var timed = new OrientedAStarPathfinder().Search(
            Map, new RobotState(from, GridDirection.East), to, Model);

        Assert.True(geometric.Found);
        Assert.True(timed.Found);

        var geometricTurns = CountDirectionChanges(geometric.Path);

        Assert.True(
            timed.TurnCount < geometricTurns,
            $"时间最优 {timed.TurnCount} 次转向 并不少于几何最优 {geometricTurns} 次，代价函数未生效");

        // 两者格数应相同（都是曼哈顿最短），但转向次数差异明显。
        Assert.Equal(geometric.Cost, timed.MoveCount);
    }

    /// <summary>
    /// 批量验证<b>时间最优性</b>：时间最短路的时间代价，不应超过
    /// 「把几何最短路真的让机器人开一遍」所花的时间。
    /// <para>
    /// 这是一个<b>可证明的不变量</b>，而非经验统计：朝向感知搜索的状态空间
    /// （格子 × 朝向）是几何搜索状态空间（仅格子）的超集——任何几何路径机器人
    /// 都能执行，只是要付出转向代价。因此时间最优解必然不劣于任何几何路径。
    /// 如果这条不变量被破坏，说明搜索漏掉了解，或代价函数不可加。
    /// </para>
    /// <para>
    /// <b>为什么不直接比较"转弯次数"或"格数"？</b>因为那两种口径都不公平，
    /// 我在调试时先后踩了两个坑：
    /// </para>
    /// <list type="number">
    ///   <item>
    ///     <b>格数口径错误。</b>起初断言"时间最短路格数不得增加"，结果 16/125 组失败。
    ///     核查后发现那是正确行为：转弯 1.5000 s &gt; 走一格 1.4832 s，
    ///     所以"多走一格换少转一次"确实净省 0.017 s。这恰恰是本改造的目的。
    ///   </item>
    ///   <item>
    ///     <b>转弯次数口径错误。</b>几何路径没有"起始朝向"概念，它的方向变化计数
    ///     <b>不含</b>「起步前把车头对准第一段方向」这一次转向；而时间最短路必然付出它。
    ///     补上这个对齐项后，125/125 组全部成立，证明此前的 111/125 只是口径不公平。
    ///   </item>
    /// </list>
    /// <para>
    /// 因此最终统一到时间维度比较——这是唯一对两者都公平的口径。
    /// </para>
    /// </summary>
    [Fact]
    public void 时间最短路应不劣于任何几何路径折算成的时间()
    {
        var random = new Random(777);
        var astar = new OrientedAStarPathfinder();
        var geometricAStar = new AStarPathfinder();

        var comparable = 0;
        var noWorse = 0;
        var strictlyBetter = 0;
        var geometricTurnTime = 0d;
        var timedTurnTime = 0d;

        for (var trial = 0; trial < 150; trial++)
        {
            var from = new GridPoint(random.Next(Grid.Columns), random.Next(Grid.Rows));
            var to = new GridPoint(random.Next(Grid.Columns), random.Next(Grid.Rows));

            if (Map.IsBlocked(from) || Map.IsBlocked(to) || from == to)
            {
                continue;
            }

            var heading = (GridDirection)random.Next(4);
            var geometric = geometricAStar.Search(Map, from, to);
            var timed = astar.Search(Map, new RobotState(from, heading), to, Model);

            if (!geometric.Found || !timed.Found)
            {
                continue;
            }

            comparable++;

            // 把几何路径当成真的指令序列执行一遍，累计时间。
            var geometricCost = RouteTimeSeconds(geometric.Path, heading, Model);

            if (timed.CostSeconds <= geometricCost + 1e-9)
            {
                noWorse++;

                if (geometricCost - timed.CostSeconds > 1e-6)
                {
                    strictlyBetter++;
                }
            }

            geometricTurnTime += geometric.Path.Length > 1
                ? RouteTurnTimeSeconds(geometric.Path, heading, Model)
                : 0d;
            timedTurnTime += timed.TurnCount * Model.TurnTimeSeconds(Math.PI / 2);
        }

        Assert.True(comparable >= 80, $"可比较样本只有 {comparable} 组");

        // 核心断言：时间最优解不劣于任何几何路径。100%，不允许有例外。
        Assert.Equal(comparable, noWorse);

        // 且必须真的更优（否则说明 TurnTimeSeconds 返回 0，代价函数退化成按格数算）。
        Assert.True(
            strictlyBetter >= comparable * 0.5,
            $"只有 {strictlyBetter}/{comparable} 组时间最短路严格优于几何路径，代价函数可能未生效");

        // 收益必须来自"少转弯"，而不是别的地方。
        Assert.True(
            timedTurnTime < geometricTurnTime,
            $"时间路径转向耗时 {timedTurnTime:F2}s 未少于几何路径 {geometricTurnTime:F2}s");
    }

    /// <summary>
    /// 把一条格子路径当成指令序列交给机器人执行，算出总时间。
    /// 顺序：起步前先对齐第一段方向 → 逐格前进 → 每次换向付一次 90° 转向。
    /// </summary>
    private static double RouteTimeSeconds(GridPoint[] path, GridDirection startHeading, TravelCostModel model)
        => RouteMoveTimeSeconds(path, model) + RouteTurnTimeSeconds(path, startHeading, model);

    private static double RouteMoveTimeSeconds(GridPoint[] path, TravelCostModel model)
        => Math.Max(0, path.Length - 1) * model.CellTimeSeconds;

    private static double RouteTurnTimeSeconds(GridPoint[] path, GridDirection startHeading, TravelCostModel model)
    {
        if (path.Length < 2)
        {
            return 0d;
        }

        // 每次转向的代价 = 旋转本身 + 转完从静止重新加速到巡航。
        // 早先只算了旋转（1.5 s），导致把几何路径的折算时间算低了，
        // 于是「时间最优 ≤ 几何折算」这条断言在 97/125 组上假失败。
        var turnCost = model.TurnTimeSeconds(Math.PI / 2) + model.SpinUpTimeSeconds;
        var heading = startHeading;
        var quarterTurns = 0;

        for (var i = 1; i < path.Length; i++)
        {
            var direction = DirectionOf(path[i - 1], path[i]);
            quarterTurns += QuarterTurns(heading, direction);
            heading = direction;
        }

        return quarterTurns * turnCost;
    }

    private static GridDirection DirectionOf(GridPoint a, GridPoint b)
    {
        var columnDelta = b.Column - a.Column;
        var rowDelta = b.Row - a.Row;

        if (columnDelta > 0)
        {
            return GridDirection.East;
        }

        if (columnDelta < 0)
        {
            return GridDirection.West;
        }

        return rowDelta > 0 ? GridDirection.South : GridDirection.North;
    }

    /// <summary>两个朝向之间最少需要转几个 90°（取顺时针/逆时针的较小值）。</summary>
    private static int QuarterTurns(GridDirection from, GridDirection to)
    {
        var steps = Math.Abs((int)from - (int)to) % 4;
        return Math.Min(steps, 4 - steps);
    }

    // ─────────────────────────── 边界情形 ───────────────────────────

    [Fact]
    public void 起点即终点时应立即到达且代价为零()
    {
        var cell = new GridPoint(5, 5);
        var result = new OrientedAStarPathfinder().Search(
            Map, new RobotState(cell, GridDirection.East), cell, Model);

        Assert.True(result.Found);
        Assert.Equal(0d, result.CostSeconds);
        Assert.Equal(0, result.MoveCount);
        Assert.Equal(0, result.TurnCount);
    }

    [Fact]
    public void 起点或终点在障碍上时应返回不可达()
    {
        var blocked = new GridPoint(6, 5); // 演示地图里的货架
        Assert.True(Map.IsBlocked(blocked));

        var free = new GridPoint(5, 20);

        var fromBlocked = new OrientedAStarPathfinder().Search(
            Map, new RobotState(blocked, GridDirection.East), free, Model);
        Assert.False(fromBlocked.Found);

        var toBlocked = new OrientedAStarPathfinder().Search(
            Map, new RobotState(free, GridDirection.East), blocked, Model);
        Assert.False(toBlocked.Found);
    }

    [Fact]
    public void 被完全封死的终点应返回不可达()
    {
        // 手工造一张图：把 (2,2) 四周全部封住。
        var map = new GridObstacleMap(5, 5);
        map.SetBlocked(new GridPoint(1, 2));
        map.SetBlocked(new GridPoint(3, 2));
        map.SetBlocked(new GridPoint(2, 1));
        map.SetBlocked(new GridPoint(2, 3));

        var result = new OrientedAStarPathfinder().Search(
            map,
            new RobotState(new GridPoint(0, 0), GridDirection.East),
            new GridPoint(2, 2),
            new TravelCostModel(Grid, RobotPhysicalSpec.ForGrid(Grid), 1.5, 1.0));

        Assert.False(result.Found);
    }

    [Fact]
    public void 搜索不得修改传入的地图()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        var before = map.BlockedCount;

        new OrientedAStarPathfinder().Search(
            map,
            new RobotState(new GridPoint(0, 0), GridDirection.East),
            new GridPoint(10, 10),
            Model);

        Assert.Equal(before, map.BlockedCount);
    }

    private static int CountDirectionChanges(IReadOnlyList<GridPoint> path)
    {
        if (path.Count < 3) return 0;
        var turns = 0;
        for (var i = 1; i < path.Count - 1; i++)
        {
            var dx1 = path[i].Column - path[i - 1].Column;
            var dy1 = path[i].Row - path[i - 1].Row;
            var dx2 = path[i + 1].Column - path[i].Column;
            var dy2 = path[i + 1].Row - path[i].Row;
            if (dx1 != dx2 || dy1 != dy2) turns++;
        }
        return turns;
    }
}
