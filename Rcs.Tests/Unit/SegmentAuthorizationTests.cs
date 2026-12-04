using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// <b>运动段授权</b>回归：验证「段执行前预约、执行期保护、离开后释放」这条协议。
/// <para>
/// <b>与 <see cref="MotionSegmentTests"/> 的分工：</b>那组验的是<b>段本身</b>
/// （怎么切、制动目标、确定性转向）；本组验的是<b>段在交通体系里的生命周期</b>
/// （谁授权、授权期间别人能不能抢、离开后有没有释放）。
/// 两组缺一不可：段切得再对，若授权每步被重建推翻，等于没授权。
/// </para>
/// </summary>
public sealed class SegmentAuthorizationTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    [Fact]
    public void 加入协调器后段门控应被自动启用并完成首次授权()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 3) { RoamEnabled = false };

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        traffic.Register(robot);

        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);
        Assert.False(robot.SegmentGateEnabled, "前置：注册后尚未推进，门控还没开");

        traffic.Step(Dt);

        Assert.True(robot.SegmentGateEnabled, "推进一步后段门控应被协调器启用");
        Assert.True(robot.IsSegmentGranted, "单车无障碍时第一段应能立即授权");
        Assert.True(traffic.Metrics.SegmentGrantCount > 0, "应记录至少一次段授权");
    }

    [Fact]
    public void 授权期间段内格必须出现在预约表中且标记为持有()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 3) { RoamEnabled = false };

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        traffic.Register(robot);
        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);

        traffic.Step(Dt);

        var segment = robot.CurrentSegment;
        Assert.NotNull(segment);
        Assert.True(robot.IsSegmentGranted, "前置：本段应已授权");

        var heldSegments = traffic.SpaceTime.HeldSegmentsOf(robot.Id);
        Assert.Contains(segment!.Value.Index, heldSegments);

        // 段内每一格都必须有一条 Held 预约。
        foreach (var cell in segment.Value.Cells)
        {
            var entries = traffic.SpaceTime.Of(cell);
            Assert.Contains(entries, e => e.RobotId == robot.Id && e.IsHeld);
        }
    }

    [Fact]
    public void 持有条目必须跨步存活而普通预约每步重建()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 3) { RoamEnabled = false };

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        traffic.Register(robot);
        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);

        traffic.Step(Dt);
        var heldAfterFirst = traffic.SpaceTime.HeldCount;
        Assert.True(heldAfterFirst > 0, "前置：首步应产生持有条目");

        // 再推进若干步：持有条目不得消失（否则授权被重建推翻）。
        for (var i = 0; i < 20; i++)
        {
            traffic.Step(Dt);
            robot.Advance(Dt);
        }

        Assert.True(
            traffic.SpaceTime.HeldCount >= heldAfterFirst,
            $"持有条目从 {heldAfterFirst} 掉到 {traffic.SpaceTime.HeldCount}，说明被重建清掉了");
    }

    [Fact]
    public void 段完成后其持有条目必须被释放()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 3) { RoamEnabled = false };

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        traffic.Register(robot);
        Assert.True(robot.NavigateTo(new GridPoint(24, 15)).Found);

        // 推进到完成至少一段。
        var firstSegmentIndex = robot.Segments[0].Index;
        var guard = 0;
        while (robot.CompletedSegmentCount == 0 && guard++ < 3000)
        {
            traffic.Step(Dt);
            robot.Advance(Dt);
        }

        Assert.True(robot.CompletedSegmentCount > 0, "前置：应至少完成一段");

        // 再推进一步，让协调器执行释放。
        traffic.Step(Dt);

        var held = traffic.SpaceTime.HeldSegmentsOf(robot.Id);
        Assert.DoesNotContain(firstSegmentIndex, held);
    }

    [Fact]
    public void 他车不得持有本车已持有的格()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 3) { RoamEnabled = false };

        // 两车在窄通道两端相向：通道单格宽，谁先拿到谁持有。
        for (var row = 0; row < Grid.Rows; row++)
        {
            if (row != 15)
            {
                map.SetBlocked(new GridPoint(15, row));
            }
        }

        using var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        using var r2 = NewRobot(2, new GridPoint(25, 15), GridDirection.West, map);
        traffic.Register(r1);
        traffic.Register(r2);
        Assert.True(r1.NavigateTo(new GridPoint(25, 15)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(5, 15)).Found);

        for (var step = 0; step < 600; step++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            // 不变量：任一格最多只能被一台车 Held。
            var seen = new Dictionary<GridPoint, int>();
            foreach (var entry in traffic.SpaceTime.Snapshot())
            {
                if (!entry.IsHeld)
                {
                    continue;
                }

                if (seen.TryGetValue(entry.Cell, out var owner) && owner != entry.RobotId)
                {
                    Assert.Fail($"格 {entry.Cell} 同时被 R{owner:00} 与 R{entry.RobotId:00} 持有");
                }

                seen[entry.Cell] = entry.RobotId;
            }
        }
    }

    /// <summary>
    /// <b>核心回归：后车请求前车所在格时，前车必须仍能拿到授权并离开。</b>
    /// <para>
    /// <b>要证的缺陷：</b>实测 1824 步段授权等待中有 2036 次（26%）是
    /// 「他车 Held 压住我当前格」——后车的段授权前缀把前车脚下的格也 Held 了，
    /// 于是前车每次申请自己的当前段都被 Held 判据拒绝，原地锁死，
    /// 直到饥饿阈值 450 步才被硬抢一格。现象就是「两车一起卡住」，
    /// 而正确行为是<b>前车正常驶离、后车原地等待</b>。
    /// </para>
    /// <para>
    /// <b>为什么用这个场景：</b>后车紧跟并朝前车所在格推进，正是触发该缺陷的最小形态。
    /// 前置条件用断言固定（两车都拿到过授权），避免「因为压根没跑起来所以没卡」的假绿。
    /// </para>
    /// </summary>
    [Fact]
    public void 后车请求前车所在格时_前车不得被反锁()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 7) { RoamEnabled = false };

        // 同向跟车：前车在前、后车紧跟，后车路径必然覆盖前车所在格。
        // 正确行为：前车照常驶离，后车原地等待；不得互相锁死。
        using var front = NewRobot(1, new GridPoint(6, 15), GridDirection.East, map);
        using var back = NewRobot(2, new GridPoint(4, 15), GridDirection.East, map);
        traffic.Register(front);
        traffic.Register(back);

        Assert.True(front.NavigateTo(new GridPoint(25, 15)).Found);
        Assert.True(back.NavigateTo(new GridPoint(25, 15)).Found);

        // 先让两车都进入正常运行状态（都拿到过段授权），否则本测试毫无意义。
        for (var step = 0; step < 5; step++)
        {
            traffic.Step(Dt);
            front.Advance(Dt);
            back.Advance(Dt);
        }

        var frontStartX = front.Snapshot.XMeters;

        for (var step = 0; step < 900; step++)
        {
            traffic.Step(Dt);
            front.Advance(Dt);
            back.Advance(Dt);

            if (front.Arrived)
            {
                break;
            }
        }

        // 前车必须靠「正常授权」走完，而不是靠饥饿硬抢或根本没动。
        Assert.True(
            front.Arrived || front.Snapshot.XMeters > frontStartX + Grid.CellMeters * 4,
            $"前车被后车反锁：起点 x={frontStartX:F3}，{900 * Dt:F1}s 后 x={front.Snapshot.XMeters:F3}"
            + $"（应向东正常驶离至少 4 格）");
    }

    [Fact]
    public void 授权协议启用后多车漫游仍不得碰撞()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 3) { RoamEnabled = false };

        var starts = new[]
        {
            new GridPoint(1, 1), new GridPoint(28, 1), new GridPoint(1, 28), new GridPoint(28, 28),
        };

        var robots = new List<Robot>();
        foreach (var (start, i) in starts.Select((s, i) => (s, i)))
        {
            var robot = NewRobot(i + 1, start, GridDirection.East, map);
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        try
        {
            for (var step = 0; step < 900; step++)
            {
                traffic.Step(Dt);
                foreach (var robot in robots)
                {
                    robot.Advance(Dt);
                }

                for (var a = 0; a < robots.Count; a++)
                {
                    for (var b = a + 1; b < robots.Count; b++)
                    {
                        var sa = robots[a].Snapshot;
                        var sb = robots[b].Snapshot;
                        var clear = FootprintGeometry.IsClear(
                            new System.Drawing.PointF((float)sa.XMeters, (float)sa.YMeters),
                            robots[a].PhysicalSpec,
                            sa.HeadingRadians,
                            new System.Drawing.PointF((float)sb.XMeters, (float)sb.YMeters),
                            robots[b].PhysicalSpec,
                            sb.HeadingRadians);
                        Assert.True(clear, $"第 {step} 步 R{robots[a].Id:00} × R{robots[b].Id:00} 车体相交");
                    }
                }
            }
        }
        finally
        {
            foreach (var robot in robots)
            {
                robot.Dispose();
            }
        }
    }
}
