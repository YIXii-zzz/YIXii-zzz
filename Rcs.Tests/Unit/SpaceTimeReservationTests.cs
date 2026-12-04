using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 时空预约内核的回归（阶段 1）。
/// <para>
/// <b>这组测试守的是什么：</b>预约表从「格级独占」升级为「格 × 时间窗」之后，
/// 有两条互相拉扯的性质必须同时成立，且都不能只靠端到端漫游间接证明：
/// </para>
/// <list type="number">
///   <item><b>错时复用</b>：同一格在不同时段被不同车使用必须被允许。
///         否则升级毫无意义——那就是旧的格级独占。</item>
///   <item><b>同时独占</b>：时间窗重叠时必须拒绝。否则升级换来的是漏判，
///         车会直接开进别人车体。这条必须独立断言，不能被「端到端没碰撞」覆盖——
///         整队漫游里大量车距很远，漏判可能恰好不触发。</item>
/// </list>
/// <para>
/// 另外守两条「预测必须是可信的」性质：时间参数化预测的到达时刻要与真实仿真吻合，
/// 且对同一份路径是确定性的。预约的时间窗完全建立在它之上，
/// 它一旦飘，整个协议就变成随机数。
/// </para>
/// </summary>
public sealed class SpaceTimeReservationTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap? map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    /// <summary>
    /// 错时复用：同一格两段不重叠的时间窗必须被接受。
    /// 这是「不同机器人在不同时间使用同一资源」的最小证据。
    /// </summary>
    [Fact]
    public void 同一格不同时段可被不同车预约()
    {
        var table = new SpaceTimeTable();
        var cell = new GridPoint(10, 10);

        table.Add(new Reservation(cell, 1, 0d, 1.0d, 0));
        table.Add(new Reservation(cell, 2, 1.5d, 2.5d, 0));

        Assert.Equal(2, table.Count);
        Assert.Equal(2, table.Of(cell).Count);

        // 第三台车要 1.2~1.8 秒用这一格：与前一段不重叠、与后一段重叠 → 必须被拒。
        Assert.Equal(2, table.FindConflict(cell, 3, 1.2d, 1.8d));

        // 第三台车要 2.6~3.0 秒：与前两段都不重叠 → 允许。
        Assert.Equal(0, table.FindConflict(cell, 3, 2.6d, 3.0d));
    }

    /// <summary>
    /// 同时独占：时间窗重叠必须拒绝，且「自己查自己」不算冲突。
    /// 后一条很关键——每步重建预约表时，车主会反复查询自己刚登记的窗口。
    /// </summary>
    [Fact]
    public void 时间窗重叠拒绝且不与自己冲突()
    {
        var table = new SpaceTimeTable();
        var cell = new GridPoint(5, 5);

        table.Add(new Reservation(cell, 1, 1.0d, 2.0d, 0));

        // 他车重叠：拒绝，并报出冲突方编号。
        Assert.Equal(1, table.FindConflict(cell, 2, 1.5d, 2.5d));

        // 他车边界恰好相接：半开区间 [1,2) 与 [2,3) 不算重叠。
        Assert.Equal(0, table.FindConflict(cell, 2, 2.0d, 3.0d));

        // 本车查询自己的窗口：不算冲突。
        Assert.Equal(0, table.FindConflict(cell, 1, 1.0d, 2.0d));

        // 未登记的格：永远无冲突。
        Assert.Equal(0, table.FindConflict(new GridPoint(6, 5), 2, 0d, 99d));
    }

    /// <summary>
    /// 时间参数化预测的到达时刻必须与真实仿真吻合。
    /// <para>
    /// 容差 10%：预测是「理想最快」的解析曲线，真实控制每步离散、有反应延迟，
    /// 必然略慢（实测直线偏 0.4%）。若某次改动让预测偏离 10% 以上，
    /// 预约时间窗就整体失去意义——它要么把整段路据为己有，要么让别人以为格空着。
    /// </para>
    /// </summary>
    [Theory]
    [InlineData(2, 15, 20, 15)]   // 直线 18 格
    [InlineData(2, 2, 11, 11)]    // L 形，含多次 90° 转弯
    [InlineData(14, 14, 17, 14)]  // 短途 3 格，三角形速度曲线
    public void 预测到达时刻与真实仿真吻合(int fromX, int fromY, int toX, int toY)
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(fromX, fromY), GridDirection.East, map);

        var route = robot.NavigateTo(new GridPoint(toX, toY));
        Assert.True(route.Found, "寻路应成功");

        var predicted = robot.PredictTimedPoses(Grid.CellMeters * 0.25, 120d);
        Assert.NotEmpty(predicted);
        var predictedTotal = predicted[^1].TimeSeconds;
        Assert.True(predictedTotal > 0d, "预测总时长应为正");

        // 逐帧推进到「弧长走满 + 停稳 + 不在旋转」，而不是看 Arrived——
        // Arrived 可能在末段转弯尚未完成时就为 true，会低估真实耗时。
        var elapsed = 0d;
        var steps = (int)(120d / Dt);
        for (var i = 0; i < steps; i++)
        {
            robot.Advance(Dt);
            elapsed += Dt;
            if (robot.RemainingRouteMeters <= 1e-9d && robot.CurrentSpeed <= 1e-9d && !robot.IsRotatingNow)
            {
                break;
            }
        }

        var error = Math.Abs(elapsed - predictedTotal) / predictedTotal;
        Assert.True(
            error <= 0.10d,
            $"预测 {predictedTotal:F3}s 与实际 {elapsed:F3}s 偏差 {error:P1}，超过 10% 容差");
    }

    /// <summary>
    /// 预测必须是确定性的：同一位姿连续两次调用得到完全相同的结果。
    /// 预约表每步重建，若预测本身带随机或时序依赖，同一步内不同车会看到互相矛盾的未来。
    /// </summary>
    [Fact]
    public void 预测结果可重复()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(3, 3), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(12, 12)).Found);

        var first = robot.PredictTimedPoses(Grid.CellMeters * 0.25, 5d);
        var second = robot.PredictTimedPoses(Grid.CellMeters * 0.25, 5d);

        Assert.Equal(first.Count, second.Count);
        for (var i = 0; i < first.Count; i++)
        {
            Assert.Equal(first[i].XMeters, second[i].XMeters, 12);
            Assert.Equal(first[i].YMeters, second[i].YMeters, 12);
            Assert.Equal(first[i].TimeSeconds, second[i].TimeSeconds, 12);
        }
    }

    /// <summary>
    /// 时域截断：时域越小，返回的采样点越少，且最后一点不超出时域。
    /// 冲突检查只读时域内的位姿，预测若不受时域约束就会白白拉长每步耗时。
    /// </summary>
    [Fact]
    public void 预测受时域约束()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        var shortHorizon = robot.PredictTimedPoses(Grid.CellMeters * 0.25, 1d);
        var longHorizon = robot.PredictTimedPoses(Grid.CellMeters * 0.25, 5d);

        Assert.NotEmpty(shortHorizon);
        Assert.NotEmpty(longHorizon);
        Assert.True(longHorizon.Count > shortHorizon.Count, "时域更长的预测应覆盖更多采样点");
        Assert.True(shortHorizon[^1].TimeSeconds <= 1d + Dt, "短时域预测不得超出时域");
    }

    /// <summary>
    /// 停机的车不产生未来占用（预测为空），但当前格仍被预约表独占。
    /// 这两件事必须分开：前方没路权是「未来」，站在这里是「现在」。
    /// </summary>
    [Fact]
    public void 停机车无未来占用但保留当前格()
    {
        var map = GridObstacleMap.From(Grid);
        var parked = NewRobot(1, new GridPoint(10, 10), GridDirection.East, map);
        var mover = NewRobot(2, new GridPoint(9, 10), GridDirection.East, map);
        using var _1 = parked;
        using var _2 = mover;

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 5);
        engine.Traffic = traffic;
        traffic.Register(parked).RoamEnabled = false;
        traffic.Register(mover).RoamEnabled = false;

        parked.SetStopped(true);
        Assert.True(mover.NavigateTo(new GridPoint(16, 10)).Found);

        traffic.Step(Dt);

        Assert.Empty(parked.PredictTimedPoses(Grid.CellMeters * 0.25, 5d));

        var reservations = traffic.SnapshotReservations();
        Assert.True(reservations.TryGetValue(new GridPoint(10, 10), out var owner));
        Assert.Equal(parked.Id, owner);
    }

    /// <summary>
    /// 两车相向必须最终都到达，且全程车体不相交。
    /// 这是「时空预约没有把协议改松到漏判」的端到端证据。
    /// <para>
    /// 必须开 <c>RoamEnabled</c>：让行后退会丢弃路径（切手动），恢复分支在
    /// <c>DispatchRandomGoals</c> 的 <c>RoamEnabled</c> 检查之后，
    /// 关掉漫游就等于让被让行的车永远没有路径——那是既有缺陷，不是本阶段引入，
    /// 也与时空预约无关（见报告中的独立问题清单）。
    /// </para>
    /// </summary>
    [Fact]
    public void 相向两车时空预约后仍无碰撞且都能到达()
    {
        var map = GridObstacleMap.From(Grid);
        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(20, 15), GridDirection.West, map);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 3);
        engine.Traffic = traffic;
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        Assert.True(r1.NavigateTo(new GridPoint(20, 15)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(10, 15)).Found);

        var steps = (int)(90d / Dt);
        var r1Arrived = false;
        var r2Arrived = false;
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            var s1 = r1.Snapshot;
            var s2 = r2.Snapshot;
            Assert.True(
                FootprintGeometry.IsClear(
                    new System.Drawing.PointF((float)s1.XMeters, (float)s1.YMeters),
                    r1.PhysicalSpec,
                    s1.HeadingRadians,
                    new System.Drawing.PointF((float)s2.XMeters, (float)s2.YMeters),
                    r2.PhysicalSpec,
                    s2.HeadingRadians),
                $"第 {i} 步车体相交：R01({s1.XMeters:F3},{s1.YMeters:F3}) × R02({s2.XMeters:F3},{s2.YMeters:F3})");

            r1Arrived |= r1.Arrived;
            r2Arrived |= r2.Arrived;
            if (r1Arrived && r2Arrived)
            {
                break;
            }
        }

        Assert.True(r1Arrived, "R01 应最终到达");
        Assert.True(r2Arrived, "R02 应最终到达（时空预约不得把相向互锁变成永久死锁）");
    }

    /// <summary>
    /// 注销机器人必须清掉它的全部时空预约。
    /// 残留一条预约会让其他车永远绕开那个格的时间窗——是看不见的慢性拥堵源。
    /// </summary>
    [Fact]
    public void 注销机器人清空其全部预约()
    {
        var table = new SpaceTimeTable();
        table.Add(new Reservation(new GridPoint(1, 1), 7, 0d, 2d, 0));
        table.Add(new Reservation(new GridPoint(2, 2), 7, 0d, 2d, 0));
        table.Add(new Reservation(new GridPoint(3, 3), 8, 0d, 2d, 0));

        Assert.Equal(2, table.CountOf(7));

        table.RemoveAllOf(7);

        Assert.Equal(0, table.CountOf(7));
        Assert.Equal(1, table.Count);
        Assert.Equal(0, table.FindConflict(new GridPoint(1, 1), 9, 0d, 2d));
    }
}
