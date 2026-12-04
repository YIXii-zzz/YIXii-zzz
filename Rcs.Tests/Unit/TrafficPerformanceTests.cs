using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Navigation;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 多机协调的性能优化回归：<b>时域采样截断 / 位姿缓存 / 格级与时域粗筛</b>。
/// <para>
/// 优化前实测：80 台每步 <b>104 ms</b>，而引擎步长是 10 ms——仿真时间只有真实时间的 8%，
/// 表现为「车越多越卡，几乎不动」。根因是冲突检查的 <c>N² × P²</c> 结构：
/// 每台车按<b>整条剩余路径</b>采样未来位姿，且每对车组合都重采一次。
/// </para>
/// <para>
/// 本组测试钉住两件事：
/// </para>
/// <list type="number">
///   <item><b>优化必须真的有效</b>：80 台的每步耗时要在预算内（否则回归立刻红灯）；</item>
///   <item><b>优化不得牺牲正确性</b>：安全间隔全程不得被突破，且车要能正常到达。</item>
/// </list>
/// <para>
/// 只断言「快」会漏掉「快但撞」的退化，只断言「不撞」会漏掉性能回退，因此两者都要。
/// </para>
/// </summary>
public sealed class TrafficPerformanceTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>收集可原地旋转的通行格，作为不重叠出生点池（与 UI 的 PickSpawnCell 同判据）。</summary>
    private static List<GridPoint> BuildSpawnPool(GridObstacleMap map, RobotPhysicalSpec spec)
    {
        var pool = new List<GridPoint>();
        var policy = new ClearancePolicy(map, Grid, spec);
        for (var row = 0; row < Grid.Rows; row++)
        {
            for (var col = 0; col < Grid.Columns; col++)
            {
                var cell = new GridPoint(col, row);
                if (!map.IsBlocked(cell) && policy.CanRotateInPlace(cell))
                {
                    pool.Add(cell);
                }
            }
        }

        return pool;
    }

    private static (TrafficCoordinator Traffic, List<Robot> Robots) BuildFleet(
        int count,
        GridObstacleMap map,
        RobotPhysicalSpec spec,
        List<GridPoint> pool,
        int seed,
        bool roam = true)
    {
        var traffic = new TrafficCoordinator(Grid, map, seed: seed) { RoamEnabled = roam };
        var robots = new List<Robot>(count);

        for (var i = 0; i < count; i++)
        {
            var robot = new Robot(i + 1, Grid, pool[i * pool.Count / count], GridDirection.East)
            {
                Pathfinder = OrientedPathfinderAdapter.Create(
                    new OrientedDijkstraPathfinder(), Grid, spec,
                    Robot.DefaultMaxSpeed, Robot.DefaultAcceleration),
            };
            robot.SetObstacleMap(map);
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = roam;
        }

        return (traffic, robots);
    }

    /// <summary>
    /// 80 台的每步协调耗时必须远低于优化前的水平。
    /// <para>
    /// <b>阈值为什么是 30 ms 而不是 10 ms：</b>10 ms 是引擎步长的硬边界，但它只在
    /// Release + 独占 CPU 时可比。这组测试跑在 Debug 下、且 xUnit 默认并行执行其他测试，
    /// 实测同一份代码在「单独跑」与「全量并行跑」之间能差 7~10 倍（1.5 ms vs 10.3 ms）。
    /// 把阈值钉在 10 ms 会让测试因机器负载而随机失败——那是测试在报告环境，不是报告代码。
    /// </para>
    /// <para>
    /// 取 30 ms 仍然足以捕获真正的回退：优化前实测 <b>104 ms</b>，取消时域截断会退回
    /// <b>65 ms</b>，两者都远超 30 ms。也就是说这条断言守的是「优化没有被拆掉」，
    /// 而不是去卡一个与运行环境强相关的绝对值。
    /// </para>
    /// </summary>
    [Fact]
    public void 八十台每步协调耗时应远低于优化前水平()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        var spec = RobotPhysicalSpec.ForGrid(Grid);
        var pool = BuildSpawnPool(map, spec);
        Assert.True(pool.Count >= 80, $"前置：可通行出生格应不少于 80（实际 {pool.Count}）");

        var (traffic, robots) = BuildFleet(80, map, spec, pool, seed: 4242);

        // 预热：让随机派题与路径落地，测的是稳态而非首步寻路。
        for (var i = 0; i < 40; i++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }
        }

        const int steps = 200;
        var watch = System.Diagnostics.Stopwatch.StartNew();
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
        }

        watch.Stop();

        var perStepMs = watch.Elapsed.TotalMilliseconds / steps;
        Assert.True(
            perStepMs < 30d,
            $"80 台每步协调 {perStepMs:F2} ms——接近优化前的 104 ms，"
            + "说明时域截断或粗筛被削弱了（优化后 Release 实测约 1.5 ms）");

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    /// <summary>
    /// 优化不得突破安全间隔：80 台连续运行全程，任意两车车体（含边距）都不得相交。
    /// <para>
    /// 这是「快」的对价检查。粗筛若把「未来会相遇」的车对误判为无关，速度会变得更快，
    /// 但碰撞会立刻出现——本用例就是用碰撞代价来约束粗筛的贪心程度。
    /// </para>
    /// </summary>
    [Fact]
    public void 八十台持续运行不得发生车体相交()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        var spec = RobotPhysicalSpec.ForGrid(Grid);
        var pool = BuildSpawnPool(map, spec);

        var (traffic, robots) = BuildFleet(80, map, spec, pool, seed: 777);

        const int steps = 300;
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            // 每 10 步抽检一次全量两两间隔：80 台两两检查每步都做会让测试本身成为瓶颈。
            if (i % 10 != 0)
            {
                continue;
            }

            for (var a = 0; a < robots.Count; a++)
            {
                for (var b = a + 1; b < robots.Count; b++)
                {
                    var sa = robots[a].Snapshot;
                    var sb = robots[b].Snapshot;
                    var clear = FootprintGeometry.IsClear(
                        new System.Drawing.PointF((float)sa.XMeters, (float)sa.YMeters), spec, sa.HeadingRadians,
                        new System.Drawing.PointF((float)sb.XMeters, (float)sb.YMeters), spec, sb.HeadingRadians);
                    Assert.True(
                        clear,
                        $"第 {i} 步车体相交：R{robots[a].Id:00} × R{robots[b].Id:00}"
                        + "——粗筛把会相遇的车对误判为无关");
                }
            }
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    /// <summary>
    /// 时域截断不得改变「采样末点」的语义：末点仍须覆盖到时域边界，
    /// 否则时间窗内最远处的占用会被漏检。
    /// </summary>
    [Fact]
    public void 采样上限应截断覆盖到时域边界()
    {
        using var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East)
        {
            Pathfinder = new AStarPathfinder(),
        };
        robot.SetObstacleMap(GridObstacleMap.From(Grid));
        Assert.True(robot.NavigateTo(new GridPoint(28, 15)).Found);
        Assert.True(robot.RemainingRouteMeters > 5d, "前置：应持有一条长路径");

        const double limit = 2.0;
        var limited = robot.SampleFuturePoses(0.275, limit);
        var full = robot.SampleFuturePoses(0.275);

        Assert.NotEmpty(limited);
        Assert.True(limited.Count < full.Count, "截断后点数必须少于全量采样");

        // 末点的弧长不得超过上限太远（允许一个采样间距的余量）。
        var last = limited[^1].DistanceAlong;
        Assert.True(last <= limit + 0.275 + 1e-9, $"末点弧长 {last:F3} 超出上限 {limit} 过多");

        // 末点必须存在（调用方据此估算最远到达时间）。
        Assert.True(last > 0, "截断后仍须有末点");
    }

    /// <summary>
    /// 不传上限时必须保持原语义（覆盖整条剩余路径）——这是既有调用方的契约。
    /// </summary>
    [Fact]
    public void 不传上限时应覆盖整条剩余路径()
    {
        using var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East)
        {
            Pathfinder = new AStarPathfinder(),
        };
        robot.SetObstacleMap(GridObstacleMap.From(Grid));
        Assert.True(robot.NavigateTo(new GridPoint(28, 15)).Found);

        var poses = robot.SampleFuturePoses(0.275);
        var away = robot.RemainingRouteMeters;

        Assert.NotEmpty(poses);
        Assert.Equal(away, poses[^1].DistanceAlong, 3);
    }

    /// <summary>
    /// 快速判定必须与精确判定结论一致：只在「明显无关」时早退，不得漏判。
    /// </summary>
    [Fact]
    public void 快速净空判定应与精确判定一致()
    {
        var spec = RobotPhysicalSpec.ForGrid(Grid);
        var random = new Random(20261127);

        for (var i = 0; i < 2000; i++)
        {
            var a = new System.Drawing.PointF(
                (float)(random.NextDouble() * 16d), (float)(random.NextDouble() * 16d));
            var b = new System.Drawing.PointF(
                (float)(random.NextDouble() * 16d), (float)(random.NextDouble() * 16d));
            var ha = random.NextDouble() * Math.PI * 2d;
            var hb = random.NextDouble() * Math.PI * 2d;

            var exact = FootprintGeometry.IsClear(a, spec, ha, b, spec, hb);
            var fast = FootprintGeometry.IsClearFast(a, spec, ha, b, spec, hb);

            Assert.True(
                exact == fast,
                $"快速判定与精确判定不一致：A({a.X:F2},{a.Y:F2}) B({b.X:F2},{b.Y:F2}) "
                + $"精确={exact} 快速={fast}");
        }
    }
}
