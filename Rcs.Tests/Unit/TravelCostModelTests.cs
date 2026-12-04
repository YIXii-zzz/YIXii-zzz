using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 时间代价模型的验证。
/// <para>
/// 这一组测试守住的核心命题是：<b>转弯比直行贵</b>。
/// 只要这条成立，寻路就会自然偏好「少转弯」的路径；
/// 一旦有人改了参数让转弯变便宜，路径选择行为会静默改变，
/// 而所有"能到达"的断言仍然通过——所以必须在这里把数字钉死。
/// </para>
/// </summary>
public sealed class TravelCostModelTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static readonly RobotPhysicalSpec Spec = RobotPhysicalSpec.Default;

    private static readonly TravelCostModel Model = new(Grid, Spec, maxSpeed: 1.5, acceleration: 1.0);

    // ─────────────────────────── 直行时间 ───────────────────────────

    [Fact]
    public void 单格移动应只收边际成本而非起步停车全程()
    {
        // 0.55 m、v=1.5、a=1.0：连续行驶的解析解是 t(L) = L/v + v/a，
        // 对 L 求导得边际成本 1/v，所以每多走一格只收 0.55/1.5 = 0.36667 s。
        //
        // 这个数字改过两次，每次都值得记：
        //   最初用「每格完整起步停车」（2√0.55 = 1.4832 s），结果预估值高估 3.5 倍，
        //   且把转弯的相对代价低估 4 倍（寻路仍偏好多转弯，正好背离改造目的）。
        //   改成边际成本后，端到端偏差从 -71% 降到 +3%。
        Assert.Equal(0.3666666666666667d, Model.CellTimeSeconds, 9);
    }

    /// <summary>
    /// 转弯的完整代价必须包含“停车后重新加速”那笔固定开销。
    /// <para>
    /// 这正是 <see cref="TravelCostModel.StraightTimeSeconds"/> 梯形公式里的 <c>v/a</c> 项。
    /// 它真实存在（物理上转弯必须先停车），但发生在“加速”而非“走”的过程中，
    /// 所以必须挂在转弯这个动作上，否则会被整个漏计。
    /// </para>
    /// </summary>
    [Fact]
    public void 转弯成本必须包含停车后重新加速的时间()
    {
        // spin-up = v/a = 1.5 / 1.0 = 1.5 s
        Assert.Equal(1.5d, Model.SpinUpTimeSeconds, 9);

        // 从东转到北、再向北走一格：边代价应为 spin-up + 旋转 + 移动。
        var from = new RobotState(new GridPoint(5, 5), GridDirection.East);
        var to = new RobotState(new GridPoint(5, 4), GridDirection.North);

        var expected = Model.SpinUpTimeSeconds
            + Model.TurnTimeSeconds(Math.PI / 2)
            + Model.CellTimeSeconds;

        Assert.Equal(expected, Model.EdgeCostSeconds(from, to), 9);
    }

    /// <summary>
    /// 同向直行不得收取 spin-up：车没有停过，不需要重新加速。
    /// <para>
    /// 这条防的是一个很容易犯的错：为了“把加速时间补上”，
    /// 把 spin-up 无条件加到每条边上——那样每条直行边都被多收 1.5 s，
    /// 等于变相把直行变得极贵，寻路会疯狂地为了省格数而乱转弯。
    /// </para>
    /// </summary>
    [Fact]
    public void 同向直行不得收取重新加速时间()
    {
        var from = new RobotState(new GridPoint(5, 5), GridDirection.East);
        var to = new RobotState(new GridPoint(6, 5), GridDirection.East);

        Assert.Equal(Model.CellTimeSeconds, Model.EdgeCostSeconds(from, to), 9);
    }

    [Fact]
    public void 临界距离以内的直行应走三角形曲线()
    {
        // 临界距离 v²/a = 2.25 m。取 1.0 m（明显小于临界值）。
        var expected = 2d * Math.Sqrt(1.0d / 1.0d);
        Assert.Equal(expected, Model.StraightTimeSeconds(1.0d), 9);

        // 超过临界距离后应切换到梯形公式。
        // 3.0 m：t = 3.0/1.5 + 1.5/1.0 = 2.0 + 1.5 = 3.5 s
        Assert.Equal(3.5d, Model.StraightTimeSeconds(3.0d), 9);
    }

    [Fact]
    public void 零距离与负距离的直行时间应为零()
    {
        Assert.Equal(0d, Model.StraightTimeSeconds(0d));
        Assert.Equal(0d, Model.StraightTimeSeconds(-1d));
    }

    [Fact]
    public void 直行时间应对距离单调递增()
    {
        var previous = -1d;
        for (var meters = 0.1d; meters <= 10d; meters += 0.1d)
        {
            var seconds = Model.StraightTimeSeconds(meters);
            Assert.True(seconds > previous, $"{meters:F1} m 的耗时 {seconds:F4} 未大于前一个 {previous:F4}");
            previous = seconds;
        }
    }

    // ─────────────────────────── 转弯时间 ───────────────────────────

    [Fact]
    public void 九十度转弯应等于规格给出的旋转耗时()
    {
        // 时间代价模型必须与车体规格用**同一个公式**，
        // 否则会出现“寻路以为转一次 1.5 秒、实际转了 2 秒”的静默偏差。
        var expected = Spec.RotationTimeSeconds(Math.PI / 2);

        Assert.Equal(expected, Model.TurnTimeSeconds(Math.PI / 2), 12);
        Assert.Equal(expected, Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.North), 12);
        Assert.Equal(expected, Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.South), 12);
    }

    [Fact]
    public void 同方向不应产生转弯时间()
    {
        foreach (var direction in new[] { GridDirection.North, GridDirection.East, GridDirection.South, GridDirection.West })
        {
            Assert.Equal(0d, Model.TurnTimeBetweenSeconds(direction, direction));
        }
    }

    [Fact]
    public void 掉头应取较短一侧而不是固定270度()
    {
        // 东 → 西 = 180°，应走 180° 的耗时，而不是 270°。
        Assert.Equal(Spec.RotationTimeSeconds(Math.PI), Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.West), 12);

        // 东 → 南 的枚举差是 1，但几何上是右转 90°，
        // 必须与东 → 北（左转 90°）耗时相同。
        Assert.Equal(
            Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.North),
            Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.South),
            12);

        // 逻辑不变量：掉头必须比转 90° 更耗时。
        Assert.True(
            Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.West)
                > Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.North));
    }

    [Fact]
    public void 转弯时间应对称即左右转耗时相同()
    {
        // 东→北（左转）与 东→南（右转）都应是 1.5 s。
        var left = Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.North);
        var right = Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.South);
        Assert.Equal(left, right, 12);
    }

    /// <summary>
    /// <b>这是整个改动最关键的一条断言。</b>
    /// 转弯必须比走一格更贵，否则寻路会偏好"少走一格但多转一次弯"的路径，
    /// 而那条路径在实际执行时反而更慢——优化目标就失效了。
    /// </summary>
    [Fact]
    public void 转弯必须比走一格更耗时()
    {
        var cellTime = Model.CellTimeSeconds;
        var turnTime = Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.North);

        Assert.True(
            turnTime > cellTime,
            $"转弯 {turnTime:F4}s 必须大于走一格 {cellTime:F4}s，否则时间代价模型失去意义");
    }

    [Fact]
    public void 转弯一格的代价应等于直行一格加上转弯成本()
    {
        // 从「东」走到「北」相邻格：先转 90°，再走一格。
        var from = new RobotState(new GridPoint(5, 5), GridDirection.East);

        // 目标状态：格 (5,4)（正北一格），朝向仍然是北（走完不额外转）。
        var to = new RobotState(new GridPoint(5, 4), GridDirection.North);

        var expected = Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.North)
            + Model.SpinUpTimeSeconds
            + Model.CellTimeSeconds;

        Assert.Equal(expected, Model.EdgeCostSeconds(from, to), 9);
    }

    // ─────────────────────────── 启发函数可采纳性 ───────────────────────────

    /// <summary>
    /// <b>可采纳性（admissibility）是 A* 最优性的唯一保证。</b>
    /// h 必须永不高估真实剩余代价，否则 A* 可能提前认定次优路径已最优。
    /// 这里在整张地图上做全量扫描验证。
    /// </summary>
    [Fact]
    public void 启发函数在整张地图上都不得高估真实代价()
    {
        var goal = new GridPoint(Grid.Columns - 1, 0);

        // 真实代价下界：每格至少要移动一次，而每条<b>移动边</b>的代价
        // 恰好等于 CellTimeSeconds（转向额外收，只会更高）。
        // 所以 曼哈顿距离 × CellTimeSeconds 是真实剩余代价的合法下界。
        var cheapestCellTime = Model.CellTimeSeconds;

        var checkedCount = 0;
        for (var row = 0; row < Grid.Rows; row++)
        {
            for (var column = 0; column < Grid.Columns; column++)
            {
                var cell = new GridPoint(column, row);

                foreach (var heading in new[] { GridDirection.North, GridDirection.East, GridDirection.South, GridDirection.West })
                {
                    var state = new RobotState(cell, heading);
                    var h = Model.HeuristicSeconds(state, goal);

                    var manhattan = TravelCostModel.ManhattanDistance(cell, goal);
                    var realLowerBound = manhattan * cheapestCellTime;

                    Assert.True(
                        h <= realLowerBound + 1e-9,
                        $"状态 {state} 的 h={h:F4} 超过了真实下界 {realLowerBound:F4}，破坏可采纳性");

                    checkedCount++;
                }
            }
        }

        Assert.Equal(Grid.Columns * Grid.Rows * 4, checkedCount);
    }

    /// <summary>
    /// h 不得依赖 spin-up：它只在转弯时收，而 h 假设“全程不转弯”。
    /// <para>
    /// 若 h 偷偷把 spin-up 算进去（例如用 <c>StraightTimeSeconds</c>），
    /// 遇到“终点就在前方、一步不用转”的情形就会高估，直接破坏可采纳性。
    /// </para>
    /// </summary>
    [Fact]
    public void 启发函数不得包含重新加速时间()
    {
        var goal = new GridPoint(10, 5);
        var state = new RobotState(new GridPoint(9, 5), GridDirection.East);

        // 末格就在正前方一步：h 必须恰好是一格的移动代价，不含 spin-up。
        Assert.Equal(Model.CellTimeSeconds, Model.HeuristicSeconds(state, goal), 9);
        Assert.True(Model.HeuristicSeconds(state, goal) < Model.SpinUpTimeSeconds);
    }

    [Fact]
    public void 启发函数在终点处应为零()
    {
        var goal = new GridPoint(10, 10);

        foreach (var heading in new[] { GridDirection.North, GridDirection.East, GridDirection.South, GridDirection.West })
        {
            Assert.Equal(0d, Model.HeuristicSeconds(new RobotState(goal, heading), goal), 12);
        }
    }

    [Fact]
    public void 启发函数应与朝向无关()
    {
        // 这是刻意的设计：朝向影响的是"还要转几次弯"，而转弯次数未知，
        // 无法安全地估进 h。因此 h 只由格位置决定。
        var goal = new GridPoint(20, 5);
        var cell = new GridPoint(5, 5);

        var values = new[]
        {
            Model.HeuristicSeconds(new RobotState(cell, GridDirection.North), goal),
            Model.HeuristicSeconds(new RobotState(cell, GridDirection.East), goal),
            Model.HeuristicSeconds(new RobotState(cell, GridDirection.South), goal),
            Model.HeuristicSeconds(new RobotState(cell, GridDirection.West), goal),
        };

        Assert.All(values, v => Assert.Equal(values[0], v, 12));
    }

    [Fact]
    public void 启发函数应等于曼哈顿距离乘单格移动时间()
    {
        var goal = new GridPoint(10, 5);
        var state = new RobotState(new GridPoint(3, 2), GridDirection.East);

        // 曼哈顿距离 = |10-3| + |5-2| = 7 + 3 = 10
        // 单格移动时间 = 0.55 / 1.5 = 0.3666667
        // h = 10 × 0.3666667 = 3.666667
        Assert.Equal(3.6666666666666665d, Model.HeuristicSeconds(state, goal), 9);
    }

    [Fact]
    public void 启发函数应为真实代价的合法下界且不为零()
    {
        // h 用单格移动时间作下界（而非更松的自由通过时间），
        // 因此在「全程不需转弯」的路径上 h 恰好等于真实代价，
        // 在「需要转弯」的路径上严格小于真实代价。两者都满足可采纳性。
        var goal = new GridPoint(Grid.Columns - 1, Grid.Rows - 1);
        var state = new RobotState(new GridPoint(0, 0), GridDirection.East);

        var h = Model.HeuristicSeconds(state, goal);
        var manhattan = TravelCostModel.ManhattanDistance(state.Cell, goal);
        var moveOnlyTime = manhattan * Model.CellTimeSeconds;

        Assert.True(h > 0d, "h 不应为零，否则没有方向性");

        // h 必须≤纯移动时间，因为转向只会增加真实代价。
        Assert.True(
            h <= moveOnlyTime + 1e-9,
            $"h={h:F4} 超过了纯移动时间 {moveOnlyTime:F4}，破坏可采纳性");

        // 而且必须是【紧】的：若 h 只有真实代价的零头，A* 会退化成 Dijkstra。
        Assert.True(
            h >= moveOnlyTime - 1e-9,
            $"h={h:F4} 远小于纯移动时间 {moveOnlyTime:F4}，启发过于宽松");
    }

    // ─────────────────────────── 参数敏感性 ───────────────────────────

    /// <summary>
    /// 提高最大速度会<b>缩短</b>边际移动时间（因为它是 格距/v_max）。
    /// <para>
    /// 这条断言的预期曾经完全相反，值得记下来：早先移动边按「每格完整起步停车」算，
    /// 那是三角形曲线 <c>t = 2√(d/a)</c>，<b>只依赖加速度、与 v_max 无关</b>，
    /// 所以当时断言的是"提速不改变单格时间"。
    /// 改成边际成本 <c>格距/v_max</c> 后，速度自然就生效了。
    /// </para>
    /// </summary>
    [Fact]
    public void 提高最大速度应缩短单格移动时间()
    {
        var fast = new TravelCostModel(Grid, Spec, maxSpeed: 3.0, acceleration: 1.0);

        // 0.55 m：v=1.5 → 0.3667 s；v=3.0 → 0.1833 s，正好减半。
        Assert.Equal(0.18333333333333335d, fast.CellTimeSeconds, 9);
        Assert.True(fast.CellTimeSeconds < Model.CellTimeSeconds, "提速应缩短单格移动时间");

        // 长距离同样受益。
        Assert.True(
            fast.StraightTimeSeconds(20d) < Model.StraightTimeSeconds(20d),
            "长距离下提速应缩短时间");
    }

    [Fact]
    public void 提高加速度应缩短转弯后重新加速的时间()
    {
        // spin-up = v/a，a 越大越小。
        var brisk = new TravelCostModel(Grid, Spec, maxSpeed: 1.5, acceleration: 4.0);

        Assert.True(brisk.SpinUpTimeSeconds < Model.SpinUpTimeSeconds);

        // 但边际移动时间 格距/v 与加速度无关——这是三角形/梯形公式的性质，
        // 早期版本把这两件事混在一起断言，导致改动时误判。
        Assert.Equal(Model.CellTimeSeconds, brisk.CellTimeSeconds, 9);
    }

    [Fact]
    public void 提高角速度应缩短转弯时间()
    {
        // 把角速度与角加速度都按 2 倍缩放，转弯时间应缩短。
        // 注意必须**两者同时**提：只提角速度而角加速度不变时，
        // 加速段占比变大，缩短幅度会被部分抵消（仍会变短，但不直观）。
        var agileSpec = Spec with
        {
            MaxAngularSpeedRadPerSecond = Spec.MaxAngularSpeedRadPerSecond * 2d,
            AngularAccelerationRadPerSecondSquared = Spec.AngularAccelerationRadPerSecondSquared * 2d,
        };
        var agile = new TravelCostModel(Grid, agileSpec, maxSpeed: 1.5, acceleration: 1.0);

        Assert.True(
            agile.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.North)
                < Model.TurnTimeBetweenSeconds(GridDirection.East, GridDirection.North));
    }

    [Fact]
    public void 状态索引在整张地图上应互不相同()
    {
        // 索引冲突会让 gScore 数组互相覆盖，产生极难发现的错误。
        var seen = new HashSet<int>();

        for (var row = 0; row < Grid.Rows; row++)
        {
            for (var column = 0; column < Grid.Columns; column++)
            {
                foreach (var heading in new[] { GridDirection.North, GridDirection.East, GridDirection.South, GridDirection.West })
                {
                    var state = new RobotState(new GridPoint(column, row), heading);
                    Assert.True(seen.Add(state.Index(Grid.Columns)), $"状态 {state} 的索引重复");
                }
            }
        }

        Assert.Equal(Grid.Columns * Grid.Rows * 4, seen.Count);
    }

    [Fact]
    public void 沿车头方向前进应返回正确的相邻格()
    {
        var cell = new GridPoint(5, 5);

        Assert.Equal(new GridPoint(5, 4), new RobotState(cell, GridDirection.North).ForwardCell());
        Assert.Equal(new GridPoint(6, 5), new RobotState(cell, GridDirection.East).ForwardCell());
        Assert.Equal(new GridPoint(5, 6), new RobotState(cell, GridDirection.South).ForwardCell());
        Assert.Equal(new GridPoint(4, 5), new RobotState(cell, GridDirection.West).ForwardCell());
    }
}
