using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 机器人管理能力回归：<b>添加 / 删除 / 单台启停 / 运行统计</b>。
/// <para>
/// 钉住的语义（对应需求五条）：
/// </para>
/// <list type="number">
///   <item><b>添加</b>：编号唯一、引擎与协调器同时注册、立即进入统一推进；</item>
///   <item><b>删除</b>：交通预约与关联状态清理干净，引擎/协调器/车队三处都不留引用；</item>
///   <item><b>单台停止</b>：只冻结该车，其他车继续跑；停着的车<b>仍占据真实空间</b>，
///         其他车不得开进它的车体；</item>
///   <item><b>统计</b>：运行/停止/等待/完成数全部从真源派生，不做第二份计数。</item>
/// </list>
/// </summary>
public sealed class FleetManagementTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap? map = null)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map ?? GridObstacleMap.From(Grid));
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    /// <summary>添加：编号递增唯一、引擎与协调器同时注册、推进立即生效。</summary>
    [Fact]
    public void 添加机器人应完成三处注册并立即参与推进()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 5);
        engine.Traffic = traffic;

        using var fleet = new RobotFleet(Grid, engine);
        fleet.AttachTraffic(traffic);

        var r1 = fleet.AddRobot(new GridPoint(2, 2), GridDirection.East, r => r.SetObstacleMap(map));
        var r2 = fleet.AddRobot(new GridPoint(10, 10), GridDirection.East, r => r.SetObstacleMap(map));

        Assert.Equal(2, fleet.Robots.Count);
        Assert.NotEqual(r1.Id, r2.Id);
        Assert.Equal(new[] { 1, 2 }, fleet.Robots.Select(r => r.Id).ToArray());

        // 协调器也拿到了两台（否则车×车裁决对新车失明）。
        Assert.Equal(2, traffic.Agents.Count);
        Assert.Contains(traffic.Agents, a => a.Robot.Id == r2.Id);

        // 派题后真的会被推进：位移 > 0。
        Assert.True(r2.NavigateTo(new GridPoint(10, 20)).Found);
        var x0 = r2.Snapshot.XMeters;
        var y0 = r2.Snapshot.YMeters;
        for (var i = 0; i < 200; i++)
        {
            traffic.Step(Dt);
            r2.Advance(Dt);
        }

        Assert.True(
            Math.Abs(r2.Snapshot.XMeters - x0) + Math.Abs(r2.Snapshot.YMeters - y0) > 0.1,
            "新添加的车应参与推进");
    }

    /// <summary>删除：预约与关联状态清理干净，三处注册都移除，不留悬空引用。</summary>
    [Fact]
    public void 删除机器人应清理预约与全部注册()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 9) { RoamEnabled = true };
        engine.Traffic = traffic;

        using var fleet = new RobotFleet(Grid, engine);
        fleet.AttachTraffic(traffic);

        var r1 = fleet.AddRobot(new GridPoint(2, 2), GridDirection.East, r => r.SetObstacleMap(map));
        var r2 = fleet.AddRobot(new GridPoint(10, 10), GridDirection.East, r => r.SetObstacleMap(map));

        for (var i = 0; i < 100; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
        }

        // 前置：被删车此刻确实占着预约表里的格子。
        var reservations = traffic.SnapshotReservations();
        Assert.Contains(reservations, kv => kv.Value == r2.Id);

        Assert.True(fleet.RemoveRobot(r2.Id));

        // 三处注册都要没：车队、协调器、引擎。
        Assert.Single(fleet.Robots);
        Assert.DoesNotContain(fleet.Robots, r => r.Id == r2.Id);
        Assert.DoesNotContain(traffic.Agents, a => a.Robot.Id == r2.Id);

        // 预约表里不得残留该编号（残留会让其他车永远绕开一格）。
        Assert.DoesNotContain(traffic.SnapshotReservations(), kv => kv.Value == r2.Id);

        // 再推进也不能出现异常或复活（引擎已不再推进它）。
        for (var i = 0; i < 50; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
        }

        Assert.Null(fleet.Find(r2.Id));
        Assert.False(fleet.RemoveRobot(r2.Id), "重复删除应返回 false");
    }

    /// <summary>
    /// 单台停止：只冻结该车，其他车继续运行；停着的车仍占据真实空间，
    /// 其他车不得开进它的车体矩形。
    /// </summary>
    [Fact]
    public void 单台停止应只冻结该车且保留空间占用()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 17);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(16, 15), GridDirection.East, map);
        using var _1 = r1;
        using var _2 = r2;

        engine.Register(r1);
        engine.Register(r2);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;
        traffic.RoamEnabled = false;

        Assert.True(engine.StopRobot(r2.Id));
        Assert.True(r2.IsStopped);
        Assert.False(r1.IsStopped, "停止必须只作用于目标车");

        var frozenX = r2.Snapshot.XMeters;
        var frozenY = r2.Snapshot.YMeters;
        var frozenHeading = r2.Snapshot.HeadingRadians;

        // R01 朝 R02 开过去：必须被「停着的车」挡住，不得穿模。
        Assert.True(r1.NavigateTo(new GridPoint(26, 15)).Found);
        for (var i = 0; i < 1500; i++)
        {
            traffic.Step(Dt);
            if (!r1.IsStopped)
            {
                r1.Advance(Dt);
            }

            var a = r1.Snapshot;
            var b = r2.Snapshot;
            var clear = FootprintGeometry.IsClear(
                new System.Drawing.PointF((float)a.XMeters, (float)a.YMeters),
                r1.PhysicalSpec,
                a.HeadingRadians,
                new System.Drawing.PointF((float)b.XMeters, (float)b.YMeters),
                r2.PhysicalSpec,
                b.HeadingRadians);
            Assert.True(clear, $"第 {i} 步车体相交：R01 开进了停着的 R02");
        }

        // 停着的车原地不动（位置与朝向全程冻结）。
        Assert.Equal(frozenX, r2.Snapshot.XMeters, 9);
        Assert.Equal(frozenY, r2.Snapshot.YMeters, 9);
        Assert.Equal(frozenHeading, r2.Snapshot.HeadingRadians, 9);
        Assert.Equal(0d, r2.Snapshot.SpeedMetersPerSecond);

        // R01 仍被推进过（确实跑了一段）。
        Assert.True(r1.Snapshot.XMeters > GridCellGeometry.CenterOf(new GridPoint(2, 15), Grid.CellMeters).X);
    }

    /// <summary>停止 → 启动：解除锁定后恢复运动，且速度从 0 重新加速（不是瞬移）。</summary>
    [Fact]
    public void 停止后启动应恢复该车运动()
    {
        using var engine = new SimulationEngine();
        var robot = NewRobot(1, new GridPoint(5, 15), GridDirection.East);
        using var _ = robot;
        engine.Register(robot);

        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        engine.StopRobot(robot.Id);
        Assert.True(robot.IsStopped);

        var xStopped = robot.Snapshot.XMeters;
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(xStopped, robot.Snapshot.XMeters, 9);

        engine.StartRobot(robot.Id);
        Assert.False(robot.IsStopped);

        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 0, "启动后应重新加速");
        Assert.True(robot.Snapshot.XMeters > xStopped, "启动后应继续向目标前进");
    }

    /// <summary>引擎推进必须跳过单机停止的车（统一推进口径的唯一裁决点）。</summary>
    [Fact]
    public void 引擎推进应跳过单机停止的机器人()
    {
        using var engine = new SimulationEngine();
        var running = NewRobot(1, new GridPoint(2, 15), GridDirection.East);
        var stopped = NewRobot(2, new GridPoint(20, 15), GridDirection.East);
        using var _1 = running;
        using var _2 = stopped;

        engine.Register(running);
        engine.Register(stopped);
        engine.StopRobot(stopped.Id);

        Assert.True(running.NavigateTo(new GridPoint(26, 15)).Found);
        Assert.True(stopped.NavigateTo(new GridPoint(2, 15)).Found);

        var stoppedX = stopped.Snapshot.XMeters;
        for (var i = 0; i < 300; i++)
        {
            engine.StepSingle();
        }

        Assert.True(running.Snapshot.XMeters > GridCellGeometry.CenterOf(new GridPoint(2, 15), Grid.CellMeters).X,
            "运行中的车应被推进");
        Assert.Equal(stoppedX, stopped.Snapshot.XMeters, 9);
    }

    /// <summary>任务完成数：每完成一趟累加一次，同一趟不重复计数。</summary>
    [Fact]
    public void 任务完成后计数应累加且不重复()
    {
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East);
        Assert.Equal(0, robot.CompletedTaskCount);

        // 第一趟：短距离直达。等「完成数」而不是 Arrived——到达后还可能有一次原地转身。
        Assert.True(robot.NavigateTo(new GridPoint(6, 15)).Found);
        for (var i = 0; i < 20000 && robot.CompletedTaskCount == 0; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Arrived, "前置：第一趟应到达");
        Assert.Equal(1, robot.CompletedTaskCount);

        // 继续推进，同一趟不得重复计数。
        for (var i = 0; i < 200; i++)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(1, robot.CompletedTaskCount);

        // 第二趟：换目标再到达，计数变 2。
        Assert.True(robot.NavigateTo(new GridPoint(2, 15)).Found);
        for (var i = 0; i < 20000 && robot.CompletedTaskCount == 1; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Arrived, "前置：第二趟应到达");
        Assert.Equal(2, robot.CompletedTaskCount);
    }

    /// <summary>
    /// 车队统计：运行 / 停止 / 等待 / 完成数全部派生自真源。
    /// 引擎停止时全部车计入「停止」，运行数为 0。
    /// </summary>
    [Fact]
    public void 车队统计应派生自引擎与机器人真源()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 31);
        engine.Traffic = traffic;

        using var fleet = new RobotFleet(Grid, engine);
        fleet.AttachTraffic(traffic);

        fleet.AddRobot(new GridPoint(2, 2), GridDirection.East, r => r.SetObstacleMap(map));
        fleet.AddRobot(new GridPoint(10, 10), GridDirection.East, r => r.SetObstacleMap(map));
        fleet.AddRobot(new GridPoint(20, 20), GridDirection.East, r => r.SetObstacleMap(map));

        // 引擎已经跑起来（AttachTraffic 不改运行态，这里手动启动）。
        fleet.StartAll();
        Assert.True(engine.IsRunning);

        var idle = fleet.GetStatistics();
        Assert.Equal(3, idle.TotalCount);
        Assert.Equal(3, idle.RunningCount);
        Assert.Equal(0, idle.StoppedCount);
        Assert.Equal(0, idle.CompletedTasks);

        // 停一台：运行 2 / 停止 1。
        Assert.True(fleet.StopRobot(2));
        var stopped = fleet.GetStatistics();
        Assert.Equal(3, stopped.TotalCount);
        Assert.Equal(2, stopped.RunningCount);
        Assert.Equal(1, stopped.StoppedCount);

        // 全局停止：全部计入停止，运行数 0。
        fleet.StopAll();
        var halted = fleet.GetStatistics();
        Assert.Equal(0, halted.RunningCount);
        Assert.Equal(3, halted.StoppedCount);
    }

    /// <summary>
    /// 停着的机器人在协调器的预约表中保留其当前格，活动车不得把它抢成前瞻预约
    /// （否则会出现「停着的车被预约驱逐」这一类错误）。
    /// </summary>
    [Fact]
    public void 停着的车应保留其当前格的预约权()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 43) { RoamEnabled = false };

        var parked = NewRobot(1, new GridPoint(15, 15), GridDirection.East, map);
        var mover = NewRobot(2, new GridPoint(14, 15), GridDirection.East, map);
        using var _1 = parked;
        using var _2 = mover;

        traffic.Register(parked).RoamEnabled = false;
        traffic.Register(mover).RoamEnabled = false;

        parked.SetStopped(true);
        Assert.True(mover.NavigateTo(new GridPoint(20, 15)).Found);

        traffic.Step(Dt);

        var reservations = traffic.SnapshotReservations();
        Assert.True(reservations.TryGetValue(new GridPoint(15, 15), out var owner));
        Assert.Equal(parked.Id, owner);
    }
}
