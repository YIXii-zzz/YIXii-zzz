using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 寻路算法的正确性验证。核心有两条：
/// <list type="number">
///   <item><b>最优性</b>：A* 与 Dijkstra 必须给出<b>相同的最短长度</b>。
///         这是最强的交叉验证 —— 任何一个写错都会让两者不等。</item>
///   <item><b>可行性</b>：路径必须逐步相邻且不穿过任何障碍。</item>
/// </list>
/// <para>
/// 另外单独验证 A* 相对 Dijkstra 的<b>效率优势</b>（扩展节点更少），
/// 以及启发函数的<b>可采纳性</b>（不高估），后者是 A* 最优性的数学前提。
/// </para>
/// </summary>
public sealed class PathfindingTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    /// <summary>课题场景：左下角出发，右上角为目的，中间有货架。</summary>
    private static GridObstacleMap DemoMap() => GridObstacleMap.CreateDemo(Grid);

    private static GridPoint BottomLeft => new(0, Grid.Rows - 1);

    private static GridPoint TopRight => new(Grid.Columns - 1, 0);

    /// <summary>两种算法并排遍历，保证每条断言都对两者同时成立。</summary>
    public static TheoryData<string> Algorithms => new() { "A*", "Dijkstra" };

    private static IPathfinder Create(string name) => name switch
    {
        "A*" => new AStarPathfinder(),
        "Dijkstra" => new DijkstraPathfinder(),
        _ => throw new ArgumentOutOfRangeException(nameof(name), name, "未知算法"),
    };

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 应能找到从左下角到右上角的路径(string algorithm)
    {
        var finder = Create(algorithm);
        var result = finder.Search(DemoMap(), BottomLeft, TopRight);

        Assert.True(result.Found, $"{algorithm} 未能找到路径");
        Assert.Equal(BottomLeft, result.Path[0]);
        Assert.Equal(TopRight, result.Path[^1]);
    }

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 路径不得穿过任何障碍(string algorithm)
    {
        var map = DemoMap();
        var result = Create(algorithm).Search(map, BottomLeft, TopRight);

        var blocked = result.Path.Where(map.IsBlocked).ToArray();

        Assert.True(blocked.Length == 0,
            $"{algorithm} 路径穿过了 {blocked.Length} 个障碍格，首个为 ({blocked.FirstOrDefault().Column},{blocked.FirstOrDefault().Row})");
    }

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 路径相邻点必须恰好相差一格(string algorithm)
    {
        var result = Create(algorithm).Search(DemoMap(), BottomLeft, TopRight);

        for (var i = 1; i < result.Path.Length; i++)
        {
            var delta = Math.Abs(result.Path[i].Column - result.Path[i - 1].Column)
                + Math.Abs(result.Path[i].Row - result.Path[i - 1].Row);

            Assert.True(delta == 1,
                $"第 {i} 步跳跃了 {delta} 格：({result.Path[i - 1].Column},{result.Path[i - 1].Row}) → "
                + $"({result.Path[i].Column},{result.Path[i].Row})");
        }
    }

    [Fact]
    public void 两种算法的最短长度必须完全相同()
    {
        // 这是最强的一条交叉验证：最优性由定义排除差异，
        // 任何一方实现有误都会表现为两者长度不等。
        var map = DemoMap();

        var aStar = new AStarPathfinder().Search(map, BottomLeft, TopRight);
        var dijkstra = new DijkstraPathfinder().Search(map, BottomLeft, TopRight);

        Assert.True(aStar.Found);
        Assert.True(dijkstra.Found);
        Assert.Equal(dijkstra.Cost, aStar.Cost, precision: 9);
    }

    [Fact]
    public void 两种算法在演示地图上走出的具体路线应不同()
    {
        // 长度相同不代表路径相同：等长最短路径可能有多条，
        // 谁被选中取决于各自的扩展顺序。这条用例把"可分辨"这个演示需求固化成回归。
        var map = DemoMap();

        var aStar = new AStarPathfinder().Search(map, BottomLeft, TopRight);
        var dijkstra = new DijkstraPathfinder().Search(map, BottomLeft, TopRight);

        Assert.False(aStar.Path.SequenceEqual(dijkstra.Path),
            "两条路径逐点相同。若演示地图或扩展顺序被改动，这条断言会失效，需重新评估展示效果");
    }

    [Fact]
    public void A星扩展的节点数应明显少于迪杰斯特拉()
    {
        var map = DemoMap();

        var aStar = new AStarPathfinder().Search(map, BottomLeft, TopRight);
        var dijkstra = new DijkstraPathfinder().Search(map, BottomLeft, TopRight);

        Assert.True(aStar.VisitedCount < dijkstra.VisitedCount,
            $"A* 扩展 {aStar.VisitedCount} 个节点，Dijkstra 扩展 {dijkstra.VisitedCount} 个，A* 应更少");

        // 留 30% 余量：具体数字会随实现细节浮动，但"省下可观数量"这个性质必须稳定。
        Assert.True(aStar.VisitedCount <= dijkstra.VisitedCount * 0.7,
            $"A* 只节省了 {100.0 * (dijkstra.VisitedCount - aStar.VisitedCount) / dijkstra.VisitedCount:F1}%，少于此阈值");
    }

    [Fact]
    public void 启发函数必须可采纳即从不高估真实代价()
    {
        // A* 最优性的前提。若 h 在某格高估，A* 可能提前认定次优路径已最优。
        var map = DemoMap();
        var dijkstra = new DijkstraPathfinder();
        var goal = TopRight;

        var violations = 0;

        for (var row = 0; row < map.Rows; row += 2)
        {
            for (var column = 0; column < map.Columns; column += 2)
            {
                var cell = new GridPoint(column, row);
                if (map.IsBlocked(cell))
                {
                    continue;
                }

                var actual = dijkstra.Search(map, cell, goal);
                if (!actual.Found)
                {
                    continue;
                }

                if (AStarPathfinder.Heuristic(cell, goal) > actual.Cost + 1e-9)
                {
                    violations++;
                }
            }
        }

        Assert.Equal(0, violations);
    }

    [Theory]
    [InlineData(0, 0, 0, 0)]
    [InlineData(0, 0, 5, 0)]
    [InlineData(0, 0, 0, 5)]
    [InlineData(0, 0, 3, 4)]
    public void 无障碍时最短长度应等于曼哈顿距离(int fromColumn, int fromRow, int toColumn, int toRow)
    {
        // 无障碍时曼哈顿距离既是下界也可达，所以它就是最短长度。
        var map = new GridObstacleMap(20, 20);
        var from = new GridPoint(fromColumn, fromRow);
        var to = new GridPoint(toColumn, toRow);

        var expected = Math.Abs(to.Column - from.Column) + Math.Abs(to.Row - from.Row);

        foreach (var algorithm in new[] { "A*", "Dijkstra" })
        {
            var result = Create(algorithm).Search(map, from, to);
            Assert.Equal(expected, result.Cost, precision: 9);
        }
    }

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 终点被完全围死时应判定不可达(string algorithm)
    {
        var map = new GridObstacleMap(10, 10);
        var goal = new GridPoint(5, 5);

        foreach (var neighbor in new[]
        {
            new GridPoint(5, 4), new GridPoint(5, 6), new GridPoint(4, 5), new GridPoint(6, 5),
        })
        {
            map.SetBlocked(neighbor);
        }

        var result = Create(algorithm).Search(map, new GridPoint(0, 0), goal);

        Assert.False(result.Found);
        Assert.Empty(result.Path);
        Assert.True(double.IsPositiveInfinity(result.Cost));
    }

    [Theory]
    [MemberData(nameof(Algorithms))]
    public void 起点等于终点时应返回单点路径(string algorithm)
    {
        var map = DemoMap();
        var cell = new GridPoint(3, 20);
        Assert.False(map.IsBlocked(cell));

        var result = Create(algorithm).Search(map, cell, cell);

        Assert.True(result.Found);
        Assert.Single(result.Path);
        Assert.Equal(cell, result.Path[0]);
        Assert.Equal(0d, result.Cost, precision: 9);
    }

    [Fact]
    public void 强制绕行时代价必须严格大于直线距离()
    {
        // 单行地图中间堵一格：可走矩形退化成一条线，唯一办法是绕行，
        // 因此代价必然大于曼哈顿下界，且可精确算出为 10 + 1 + 1 = 12。
        var map = new GridObstacleMap(20, 5);
        map.SetBlocked(new GridPoint(5, 0));

        var from = new GridPoint(0, 0);
        var to = new GridPoint(10, 0);

        foreach (var algorithm in new[] { "A*", "Dijkstra" })
        {
            var result = Create(algorithm).Search(map, from, to);

            Assert.True(result.Found);
            Assert.Equal(12d, result.Cost, precision: 9);
            Assert.Equal(0, result.Path.Count(map.IsBlocked));
        }
    }

    [Fact]
    public void 两种算法在一批随机障碍地图上应始终给出相同的最短长度()
    {
        // 为什么需要这条：只测演示地图不够。
        // 反向验证时把启发函数夸大成曼哈顿距离的 5 倍，演示地图上"两算法长度相同"
        // 竟然仍然通过 —— 说明那张图的障碍布局恰好没能暴露高估问题。
        // 用固定种子的随机地图批量交叉比对，才能真正压住 A* 的最优性。
        const int seed = 20261119;
        var random = new Random(seed);
        var compared = 0;

        for (var trial = 0; trial < 40; trial++)
        {
            var map = new GridObstacleMap(14, 14);

            // 随机撒点障碍，密度控制在 25% 左右：太低没难度，太高容易全被围死。
            for (var row = 0; row < map.Rows; row++)
            {
                for (var column = 0; column < map.Columns; column++)
                {
                    if (random.NextDouble() < 0.25)
                    {
                        map.SetBlocked(new GridPoint(column, row));
                    }
                }
            }

            var from = new GridPoint(random.Next(map.Columns), random.Next(map.Rows));
            var to = new GridPoint(random.Next(map.Columns), random.Next(map.Rows));

            // 起终点必须在空地上，否则两个算法都会直接判不可达，比不出东西。
            map.ClearBlocked(from);
            map.ClearBlocked(to);

            var aStar = new AStarPathfinder().Search(map, from, to);
            var dijkstra = new DijkstraPathfinder().Search(map, from, to);

            // 可达性判断也必须一致。
            Assert.Equal(dijkstra.Found, aStar.Found);

            if (!dijkstra.Found)
            {
                continue;
            }

            Assert.Equal(dijkstra.Cost, aStar.Cost, precision: 9);
            compared++;
        }

        // 确保这批用例真的产生了足够多的可比样本，而不是大部分都被判不可达而空转。
        Assert.True(compared >= 25, $"仅 {compared} 个样本可比，用例覆盖不足");
    }

    [Fact]
    public void 寻路不得修改传入的地图()
    {
        var map = DemoMap();
        var before = map.BlockedCount;

        new AStarPathfinder().Search(map, BottomLeft, TopRight);
        new DijkstraPathfinder().Search(map, BottomLeft, TopRight);

        Assert.Equal(before, map.BlockedCount);
    }

    [Fact]
    public void 机器人沿算法路径行进应最终抵达目标格并停下()
    {
        // 算法正确不代表执行正确：这条把寻路结果真正喂给 Robot 跑一遍。
        var map = DemoMap();
        var result = new AStarPathfinder().Search(map, BottomLeft, TopRight);

        using var robot = new Robot(1, Grid, BottomLeft);
        robot.SetObstacleMap(map);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.SetRoute(result.Path.Skip(1).ToArray());

        var steps = 0;
        while (steps < 200_000 && robot.Advance(Robot.SimulationStepSeconds))
        {
            steps++;
        }

        Assert.True(robot.Arrived, "机器人未在限制步数内抵达");
        Assert.Equal(TopRight, robot.CurrentCell);
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond, precision: 9);

        // 顺带核对：实际走过的米数应与路径代价一致（每格 0.55 m）。
        var expectedMeters = result.Cost * Grid.CellMeters;
        var actualX = robot.Snapshot.XMeters;
        var actualY = robot.Snapshot.YMeters;
        var straightDistance = Math.Sqrt(
            (actualX - (BottomLeft.Column * Grid.CellMeters)) *
            (actualX - (BottomLeft.Column * Grid.CellMeters))
            + (actualY - (BottomLeft.Row * Grid.CellMeters)) *
            (actualY - (BottomLeft.Row * Grid.CellMeters)));

        // 只做粗略上限检查：路径有拐弯，直线距离必然小于等于路径长度。
        Assert.True(straightDistance <= expectedMeters + 1e-6);
    }
}
