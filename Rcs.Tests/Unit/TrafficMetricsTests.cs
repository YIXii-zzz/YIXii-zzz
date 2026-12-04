using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 交通度量本身的回归：锁住「三分互斥」这一不变量。
/// <para>
/// <b>为什么值得为度量写测试：</b>度量是后续所有优化的目标函数。
/// 旧口径把「被限速但仍在动」和「真正停住」都记为 blocked，
/// 逐车比例相加会超过 100%（实测 R01 = 104.8%），这种数字无法用来判断改动好坏。
/// 这里断言三项之和约等于 1，任何重新引入重叠计数的改动都会立刻失败。
/// </para>
/// </summary>
public sealed class TrafficMetricsTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    [Fact]
    public void 三分口径应互斥_移动加停让加空闲约等于一()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261127) { RoamEnabled = true };

        var spawns = new[]
        {
            new GridPoint(2, 2), new GridPoint(15, 2), new GridPoint(27, 2),
            new GridPoint(2, 15), new GridPoint(27, 15),
            new GridPoint(2, 27), new GridPoint(15, 27), new GridPoint(27, 27),
        };

        var robots = new List<Robot>(spawns.Length);
        foreach (var (start, i) in spawns.Select((s, i) => (s, i)))
        {
            var robot = new Robot(i + 1, Grid, start, GridDirection.East);
            robot.SetObstacleMap(map);
            robot.Pathfinder = new AStarPathfinder();
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        var steps = (int)Math.Round(20.0 / Dt);
        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }
        }

        var metrics = traffic.Metrics;

        // 有实际运行量，否则下面的比例断言会是空断言（0 == 0 永远通过）。
        Assert.True(metrics.TotalSteps > 0, "TotalSteps 应大于 0");

        foreach (var robot in robots)
        {
            var id = robot.Id;
            var sum = metrics.MovingRatioOf(id)
                + metrics.TrafficStoppedRatioOf(id)
                + metrics.NonTrafficIdleRatioOf(id);

            Assert.InRange(sum, 0.98, 1.02);
        }

        // 全队口径同样互斥。
        var fleetSum = metrics.FleetMovingRatio
            + metrics.FleetTrafficStoppedRatio
            + metrics.FleetNonTrafficIdleRatio;
        Assert.InRange(fleetSum, 0.98, 1.02);

        // 旋转是「运动学地板」子维度，不是三分中的第四项：
        // 旋转期间速度必然为 0，若此刻又被判阻塞，则同时计入 stopped 与 rot。
        // 因此不变量是 rot ⊆ (idle ∪ stopped)，而不是 rot ⊆ idle
        // ——实测确实出现过 rot(38.2%) &gt; idle(37.5%)，差额正是「被调度卡住无法转身」的步数。
        Assert.True(
            metrics.FleetRotatingIdleRatio
                <= metrics.FleetNonTrafficIdleRatio + metrics.FleetTrafficStoppedRatio + 1e-9,
            $"旋转占比 {metrics.FleetRotatingIdleRatio:P1} 不应超过空闲+停让占比 "
            + $"{(metrics.FleetNonTrafficIdleRatio + metrics.FleetTrafficStoppedRatio):P1}");

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    [Fact]
    public void 停让原因直方图应与零速停让步总数一致()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261127) { RoamEnabled = true };

        var spawns = new[]
        {
            new GridPoint(2, 2), new GridPoint(27, 2), new GridPoint(2, 27), new GridPoint(27, 27),
        };

        var robots = new List<Robot>(spawns.Length);
        foreach (var (start, i) in spawns.Select((s, i) => (s, i)))
        {
            var robot = new Robot(i + 1, Grid, start, GridDirection.East);
            robot.SetObstacleMap(map);
            robot.Pathfinder = new AStarPathfinder();
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        var steps = (int)Math.Round(20.0 / Dt);
        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }
        }

        var metrics = traffic.Metrics;
        var reasonSum = metrics.BlockedReasons.Sum(r => r.Steps);

        // 原因直方图只在「真正零速」的步上累加，因此必须与 stopped 总步数严格相等；
        // 不等说明有零速停让步漏记了原因，后续按原因排序优化就会指错方向。
        Assert.Equal(metrics.TrafficStoppedStepsTotal, reasonSum);

        if (metrics.TrafficStoppedStepsTotal > 0)
        {
            Assert.NotEmpty(metrics.ReasonLines());
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }
}
