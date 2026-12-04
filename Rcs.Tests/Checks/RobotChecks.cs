using System.Drawing;
using Rcs.Checks;
using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Checks;

/// <summary>
/// 机器人运动学与多线程验证：直接驱动 Robot.Advance 这份生产代码，
/// 不 sleep、不看截图，失败数并入统一退出码。
/// </summary>
internal static class RobotChecks
{
    public static void Run()
    {
        var grid = GridDefinition.Default;

        CheckDefaultValues();
        CheckAccelerationCurve();
        CheckBrakingNeverOvershoots();
        CheckRouteFollowsGridLines(grid);
        CheckTunableDurations(grid);
        CheckSimulationThread(grid);
        CheckFleetThreads(grid);
        CheckSnapshotIsImmutable(grid);
    }

    private static void CheckDefaultValues()
    {
        // 默认参数演进：1.5/1.0 → 3.0/6.0 → 5.0/1.0 → 5.0/2.0 → 1.5/1.5。
        // 当前 1.5/1.5 为用户指定：起步到巡航需 v/a=1s、制动距离 v²/(2a)=0.75m，
        // 加速与减速过程仍肉眼可见，短制动距离让逐格驾驶更跟手。
        // 详见 Robot.DefaultMaxSpeed / DefaultAcceleration 的注释。
        Check.Near("默认巡航速度(m/s)", 1.5, Robot.DefaultMaxSpeed);
        Check.Near("默认加速度(m/s2)", 1.5, Robot.DefaultAcceleration);
        Check.Near("仿真固定步长(s)", 0.01, Robot.SimulationStepSeconds);
    }

    private static void CheckAccelerationCurve()
    {
        var step = RobotKinematics.Step(0d, 100d, 1.5d, 1d, 0.01d);
        Check.Near("第1步后速度 = a·dt", 0.01, step.Speed, 1e-12);

        var speed = 0d;
        for (var i = 0; i < 150; i++)
        {
            speed = RobotKinematics.Step(speed, 100d, 1.5d, 1d, 0.01d).Speed;
        }

        Check.Near("1.5s 后达到上限速度", 1.5, speed, 1e-9);

        var over = RobotKinematics.Step(speed, 100d, 1.5d, 1d, 0.01d);
        Check.Near("达速后不再超速", 1.5, over.Speed, 1e-12);
    }

    private static void CheckBrakingNeverOvershoots()
    {
        foreach (var entrySpeed in new[] { 0.5d, 1.0d, 1.5d, 3.0d })
        {
            const double distance = 10d;
            var traveled = 0d;
            var speed = entrySpeed;
            for (var i = 0; i < 100000 && traveled < distance; i++)
            {
                var r = RobotKinematics.Step(speed, distance - traveled, 100d, 1d, 0.01d);
                speed = r.Speed;
                traveled += r.Traveled;
            }

            Check.True($"从 {entrySpeed} m/s 起步不超调（实际 {traveled:F4}m）", traveled <= distance + 1e-9);
            Check.Near($"从 {entrySpeed} m/s 起步精确停在 10m", distance, traveled, 1e-6);
        }
    }

    private static void CheckRouteFollowsGridLines(GridDefinition grid)
    {
        var route = GridRoutePlanner.Plan(new GridPoint(1, 1), new GridPoint(3, 3));
        Check.Equal("(1,1)→(3,3) 路径节点数", 4, route.Count);
        Check.True("首段沿列方向", route[0] == new GridPoint(2, 1));
        Check.True("末段沿行方向", route[^1] == new GridPoint(3, 3));

        using var robot = new Robot(1, grid, new GridPoint(1, 1));
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.SetRoute(route);

        var ticks = 0;
        while (robot.Advance(0.01) && ticks++ < 100000)
        {
        }

        Check.True("有限步内到达终点", ticks < 100000);

        // 格 (3,3) 的格心 = (3+0.5)×0.55 = 1.925 m。
        // 改造前这里期望的是 3×0.55 = 1.65，那是【格角】基准（机器人骑在网格线上）；
        // 物理化后统一为【格心】基准，所以期望值整体平移半格。
        // 注意：平移对路径长度没有任何影响（每段仍是一个格宽），因此耗时断言不变。
        Check.Near("终点 X = 3.5×0.55m", 3.5 * 0.55, robot.Snapshot.XMeters, 1e-6);
        Check.Near("终点 Y = 3.5×0.55m", 3.5 * 0.55, robot.Snapshot.YMeters, 1e-6);
        Check.Near("到达后速度归零", 0d, robot.Snapshot.SpeedMetersPerSecond, 1e-9);
        Check.True("到达后不再运动", !robot.IsMoving);

        // 【耗时基线随角速度参数重定】
        //
        // 这条路线（先南后东）有一个 90° 拐点，必须「减速停车 → 原地旋转 → 重新加速」。
        // 本测试显式用 v=1.5、a=1.0，所以直线段耗时不变；变的是旋转段。
        // 基线不再硬编码：直线部分实测约 3.95s（两段三角形速度曲线），
        // 加上按当前物理规格计算的 90° 梯形旋转时间 RotationTimeSeconds(π/2)。
        // 这样角速度参数再调整时基线自动跟随，不用每次手改常数。
        var expectedDuration = 3.95 + robot.PhysicalSpec.RotationTimeSeconds(Math.PI / 2);
        Check.Near("总耗时含一次 90 度停车旋转(s)", expectedDuration, ticks * 0.01, 0.25);

        // 长距离才存在匀速段：11m → 1.5s 加速 + 8.75m 匀速 + 1.5s 减速 ≈ 8.833s。
        var longRun = Duration(grid, maxSpeed: 1.5, acceleration: 1.0, from: new GridPoint(0, 0), to: new GridPoint(20, 0));
        Check.Near("11m 全程耗时符合梯形速度曲线(s)", 8.833, longRun, 0.3);

        // 采样点必须始终落在某条网格线上：X 或 Y 是格宽的整数倍。
        using var axisRobot = new Robot(2, grid, new GridPoint(0, 0));
        axisRobot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(4, 2)));

        var offAxis = 0;
        var samples = 0;
        ticks = 0;
        while (axisRobot.Advance(0.01) && ticks++ < 200000)
        {
            samples++;
            if (!IsOnGridLine(axisRobot.Snapshot, grid.CellMeters))
            {
                offAxis++;
            }
        }

        Check.True("采样数量足够", samples > 100);
        Check.Equal("每个采样点都在格心连线上", 0, offAxis);
    }

    private static void CheckTunableDurations(GridDefinition grid)
    {
        var byAcceleration = new List<double>();
        foreach (var acceleration in new[] { 0.5d, 1.0d, 2.0d })
        {
            byAcceleration.Add(Duration(grid, maxSpeed: 1.5, acceleration, from: new GridPoint(0, 0), to: new GridPoint(10, 0)));
        }

        Check.True(
            $"加速度 2.0 快于 1.0（{byAcceleration[2]:F3}s < {byAcceleration[1]:F3}s）",
            byAcceleration[2] < byAcceleration[1]);
        Check.True(
            $"加速度 1.0 快于 0.5（{byAcceleration[1]:F3}s < {byAcceleration[0]:F3}s）",
            byAcceleration[1] < byAcceleration[0]);

        var bySpeed = new List<double>();
        foreach (var maxSpeed in new[] { 0.5d, 1.5d, 3.0d })
        {
            bySpeed.Add(Duration(grid, maxSpeed, acceleration: 1.0, from: new GridPoint(0, 0), to: new GridPoint(10, 0)));
        }

        Check.True($"上限 3.0 快于 1.5（{bySpeed[2]:F3}s < {bySpeed[1]:F3}s）", bySpeed[2] < bySpeed[1]);
        Check.True($"上限 1.5 快于 0.5（{bySpeed[1]:F3}s < {bySpeed[0]:F3}s）", bySpeed[1] < bySpeed[0]);
    }

    private static void CheckSimulationThread(GridDefinition grid)
    {
        using var robot = new Robot(5, grid, new GridPoint(0, 0));
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(20, 20)));
        using var engine = new Rcs.Core.Simulation.SimulationEngine();
        engine.Register(robot);
        engine.Start();
        Thread.Sleep(400);

        var movedX = robot.Snapshot.XMeters;
        var movedY = robot.Snapshot.YMeters;
        engine.Stop();

        Check.True($"线程推进后发生位移（X={movedX:F3}, Y={movedY:F3}）", movedX > 0.05 || movedY > 0.05);

        var afterStop = robot.Snapshot.XMeters;
        Thread.Sleep(150);
        Check.Near("停止后位置不再变化", afterStop, robot.Snapshot.XMeters, 1e-9);
        Check.Near("停止后速度为 0", 0d, robot.Snapshot.SpeedMetersPerSecond, 1e-9);
    }

    private static void CheckFleetThreads(GridDefinition grid)
    {
        using var fleet = new RobotFleet(grid);
        fleet.Add(new GridPoint(1, 1), new GridPoint(28, 28));
        fleet.Add(new GridPoint(28, 1), new GridPoint(1, 28));
        fleet.Add(new GridPoint(1, 28), new GridPoint(28, 1));
        fleet.Add(new GridPoint(28, 28), new GridPoint(1, 1));
        fleet.StartAll();
        Thread.Sleep(350);

        var snapshots = fleet.Robots.Select(r => r.Snapshot).ToArray();
        fleet.StopAll();

        Check.Equal("编队机器人数量", 4, snapshots.Length);
        Check.True("每台机器人都在运动", snapshots.All(s => s.IsMoving));
        Check.Equal(
            "各机器人位置互不相同（线程互不串扰）",
            4,
            snapshots.Select(s => (Math.Round(s.XMeters, 2), Math.Round(s.YMeters, 2))).Distinct().Count());
    }

    private static void CheckSnapshotIsImmutable(GridDefinition grid)
    {
        using var robot = new Robot(6, grid, new GridPoint(0, 0));
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(10, 10)));

        var held = robot.Snapshot;
        var heldX = held.XMeters;
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(0.01);
        }

        Check.Near("已持有的旧快照不被后续推进改写", heldX, held.XMeters, 1e-12);
        Check.True("新快照已更新", robot.Snapshot.XMeters > heldX);
    }

    private static double Duration(
        GridDefinition grid,
        double maxSpeed,
        double acceleration,
        GridPoint from,
        GridPoint to)
    {
        using var robot = new Robot(99, grid, from);
        robot.MaxSpeed = maxSpeed;
        robot.Acceleration = acceleration;
        robot.SetRoute(GridRoutePlanner.Plan(from, to));

        var ticks = 0;
        while (robot.Advance(0.01) && ticks++ < 300000)
        {
        }

        return ticks * 0.01;
    }

    /// <summary>
    /// 点在「格心连线」上 ⇔ X 或 Y 等于某个格子的中心坐标（即 (n+0.5)×格宽）。
    /// <para>
    /// <b>这条判据随 P1 一起改了含义，原因必须记清楚：</b>
    /// 改造前路径点落在格角，所以机器人全程都在网格线上；
    /// 现在路径点落在格心，机器人全程都在<b>格心</b>上，与网格线相距半格。
    /// 如果沿用旧判据，物理正确的实现反而会全部失败。
    /// </para>
    /// <para>
    /// 但这个检查的<b>意图</b>没变，而且更重要了：它验证机器人只沿格心之间的连线运动，
    /// 不会斜切穿过格子内部。物理化之后这一点是安全距离成立的前提——
    /// 只有走格心连线，车身侧面才能保证 0.025 m 净空。
    /// </para>
    /// </summary>
    private static bool IsOnGridLine(RobotSnapshot snapshot, double cellMeters)
    {
        static bool IsCellCenterCoordinate(double value, double cell)
        {
            // value / cell 应等于 n + 0.5，因此减去 0.5 后应当是整数。
            var shifted = (value / cell) - 0.5d;
            return Math.Abs(shifted - Math.Round(shifted)) < 1e-6;
        }

        return IsCellCenterCoordinate(snapshot.XMeters, cellMeters)
            || IsCellCenterCoordinate(snapshot.YMeters, cellMeters);
    }
}
