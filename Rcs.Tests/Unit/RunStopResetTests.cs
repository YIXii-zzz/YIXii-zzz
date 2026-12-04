using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 「停止」语义的回归套件：停止 = <b>结束本次运行、清空任务现场</b>，与暂停严格区分。
/// <para>
/// 对应实现的两半（UI 的停止按钮把它们串起来）：
/// <see cref="IRobot.ResetRoute"/> 清机器人侧的任务/运动残余，
/// <see cref="TrafficCoordinator.ResetState"/> 清协调侧的预约/拥堵/派题现场。
/// </para>
/// <para>
/// 为什么这些断言必须存在：暂停与停止都让车「停下来」，若停止后仍残留
/// 目的地、挂起任务或协调器的 Goal，再按启动会沿着旧任务继续跑，
/// 两个按钮在用户眼里就没有区别——而这恰恰是停止要表达的东西。
/// </para>
/// </summary>
public sealed class RunStopResetTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading)
    {
        var robot = new Robot(id, Grid, start, heading)
        {
            Pathfinder = new AStarPathfinder(),
        };
        robot.SetObstacleMap(GridObstacleMap.From(Grid));
        return robot;
    }

    /// <summary>
    /// 停止必须清任务、保位置：速度归零、路径/目的地/挂起全部作废，
    /// 但车的坐标与朝向原地不动（要回到起点那是「复位」的语义）。
    /// </summary>
    [Fact]
    public void 停止应清空任务但保留位置与朝向()
    {
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East);

        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Dt);
        }

        // 前置：确实在跑、确实有任务。
        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 0.5, "前置：应已巡航起来");
        Assert.True(robot.RemainingRouteMeters > 0, "前置：应有剩余路段");
        Assert.NotNull(robot.NavigationDestination);

        var x = robot.Snapshot.XMeters;
        var y = robot.Snapshot.YMeters;
        var heading = robot.Snapshot.HeadingRadians;

        robot.ResetRoute();

        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
        Assert.Equal(0d, robot.AngularSpeed);
        Assert.Equal(0d, robot.RemainingRouteMeters, 9);
        Assert.Null(robot.NavigationDestination);
        Assert.False(robot.HasSuspendedNavigation);
        Assert.False(robot.IsMoving);

        // 位置与朝向保留：停止结束的是任务，不是把车搬回起点。
        Assert.Equal(x, robot.Snapshot.XMeters, 9);
        Assert.Equal(y, robot.Snapshot.YMeters, 9);
        Assert.Equal(heading, robot.Snapshot.HeadingRadians, 9);

        // 停下之后再推进也不会凭空动起来（没有任务、没有按键）。
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(x, robot.Snapshot.XMeters, 9);
        Assert.Equal(y, robot.Snapshot.YMeters, 9);
    }

    /// <summary>
    /// 停止必须丢弃手动接管的挂起任务与按键状态，否则再启动时
    /// 「等用户点恢复导航」的挂起标记会让协调器永久停止派题。
    /// </summary>
    [Fact]
    public void 停止应丢弃手动挂起任务与按键状态()
    {
        using var robot = NewRobot(2, new GridPoint(2, 15), GridDirection.East);

        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);
        robot.Press(DriveCommand.Forward);

        Assert.True(robot.HasSuspendedNavigation, "前置：手动接管应挂起原任务");
        Assert.True(robot.IsUnderManualControl, "前置：此刻应处于用户接管态");

        robot.ResetRoute();

        Assert.False(robot.HasSuspendedNavigation);
        Assert.Null(robot.NavigationDestination);
        Assert.False(robot.IsUnderManualControl);
        Assert.False(robot.IsKeyHeld(DriveCommand.Forward));

        // 按键状态真的清了：再推进不会因为「键还按着」而继续加速。
        robot.Advance(Dt);
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
    }

    /// <summary>
    /// 停止必须清掉旋转残余：原地旋转中按下停止，不能出现「再启动时接着转」
    /// 或「停着不停转」的僵局。
    /// </summary>
    [Fact]
    public void 停止应清除旋转残余()
    {
        using var robot = NewRobot(3, new GridPoint(2, 15), GridDirection.East);

        robot.Press(DriveCommand.TurnLeft);
        for (var i = 0; i < 20; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.IsRotating, "前置：应已开始旋转");
        Assert.True(Math.Abs(robot.AngularSpeed) > 0, "前置：应有角速度");

        robot.ResetRoute();

        Assert.False(robot.IsRotating);
        Assert.Equal(0d, robot.AngularSpeed);

        // 停止后朝向冻结：再推进也不会继续转。
        var heading = robot.Snapshot.HeadingRadians;
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(heading, robot.Snapshot.HeadingRadians, 9);
    }

    /// <summary>
    /// 协调层的停止必须清空每台车的任务与仲裁计数：残留 Goal 会让
    /// 再启动时车队沿旧题目继续跑。
    /// </summary>
    [Fact]
    public void 停止应清空协调器的任务与拥堵记忆()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 11);

        var r1 = NewRobot(1, new GridPoint(2, 15), GridDirection.East);
        var r2 = NewRobot(2, new GridPoint(24, 15), GridDirection.West);
        using var _1 = r1;
        using var _2 = r2;

        var a1 = traffic.Register(r1);
        var a2 = traffic.Register(r2);
        a1.RoamEnabled = true;
        a2.RoamEnabled = true;
        traffic.RoamEnabled = true;

        // 跑到两车都拿到任务、且产生过争抢（拥堵记忆/资历）。
        for (var i = 0; i < 600; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
        }

        Assert.NotNull(a1.Goal);
        Assert.NotNull(a2.Goal);

        traffic.ResetState();

        foreach (var agent in traffic.Agents)
        {
            Assert.Null(agent.Goal);
            Assert.Null(agent.LastGoal);
            Assert.Null(agent.PrevGoal);
            Assert.Equal(0, agent.WaitSteps);
            Assert.Equal(0, agent.WaitTenureSteps);
            Assert.Equal(0, agent.ConsecutiveReplans);
            Assert.False(agent.RetreatPending);
            Assert.Null(agent.LastReason);
        }

        Assert.Empty(traffic.Congestion);
        Assert.Null(traffic.LastArbitration);
    }

    /// <summary>
    /// 停止 + 再启动的完整语义：车原地待命，协调器<b>重新派题</b>，
    /// 而不是接着旧目的地继续跑（后者等于「假停止」）。
    /// </summary>
    [Fact]
    public void 停止后重新启动应重新派题而不是接着旧任务()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 23);

        var r1 = NewRobot(1, new GridPoint(2, 15), GridDirection.East);
        using var _1 = r1;

        var a1 = traffic.Register(r1);
        a1.RoamEnabled = true;
        traffic.RoamEnabled = true;

        for (var i = 0; i < 200; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
        }

        Assert.NotNull(a1.Goal);

        // 停止：UI 的两步——协调器清现场、机器人清任务。
        traffic.ResetState();
        r1.ResetRoute();

        Assert.Null(a1.Goal);
        Assert.Null(r1.NavigationDestination);
        Assert.Equal(0d, r1.RemainingRouteMeters, 9);

        // 再启动一步：任务应被重新派发并落地成可执行路径，
        // 而不是留着上轮的 Goal 却没有任何路线可走。
        traffic.Step(Dt);

        Assert.NotNull(a1.Goal);
        Assert.NotNull(r1.NavigationDestination);
        Assert.Equal(a1.Goal, r1.NavigationDestination);
        Assert.True(r1.RemainingRouteMeters > 0, "派题后应有可执行路径");
    }
}
