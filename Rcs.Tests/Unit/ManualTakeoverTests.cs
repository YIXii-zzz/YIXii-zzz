using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 「手动控制优先 + 目的地保留 + 恢复导航」的回归套件。
/// <para>
/// 钉住的三条语义（对应需求 a/c）：
/// </para>
/// <list type="number">
///   <item><b>手动接管即暂停自动导航</b>：按键后切到手动、路径丢弃、速度与位置连续，
///         自动巡航不得再与键盘指令同时作用；</item>
///   <item><b>手动干预期间保留原目的地</b>：<see cref="IRobot.NavigationDestination"/>
///         不被清空，<see cref="IRobot.HasSuspendedNavigation"/> 为 true；</item>
///   <item><b>退出手动后恢复导航</b>：松键停稳自动恢复，或显式
///         <see cref="IRobot.ResumeNavigation"/> 立即恢复，都对原目的地重新寻路。</item>
/// </list>
/// <para>
/// 另有一条「不误恢复」的护栏：已到达的任务不因手动开走而变成幽灵任务。
/// </para>
/// </summary>
public sealed class ManualTakeoverTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    private static Robot NewRobot(GridPoint start, GridDirection heading, int id = 1)
    {
        var robot = new Robot(id, Grid, start, heading)
        {
            Pathfinder = new AStarPathfinder(),
        };
        robot.SetObstacleMap(GridObstacleMap.From(Grid));
        return robot;
    }

    /// <summary>推进到静止（速度归零、无键按住），返回步数。</summary>
    private static int RunUntilSettled(Robot robot, int maxTicks = 40_000)
    {
        var ticks = 0;
        do
        {
            robot.Advance(Dt);
            ticks++;
        }
        while (robot.Snapshot.SpeedMetersPerSecond > 1e-9 && ticks < maxTicks);

        return ticks;
    }

    /// <summary>手动接管必须立刻切模式并清空路径，速度不得跳变（接管≠急停）。</summary>
    [Fact]
    public void 按键接管应切手动并保留连续速度()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);

        // 先跑自动，等真正开起来（有速度、有剩余路段）。
        var plan = robot.NavigateTo(new GridPoint(26, 15));
        Assert.True(plan.Found);
        for (var i = 0; i < 2000 && robot.Snapshot.SpeedMetersPerSecond < 0.5; i++)
        {
            robot.Advance(Dt);
        }

        var speedBefore = robot.Snapshot.SpeedMetersPerSecond;
        var xBefore = robot.Snapshot.XMeters;
        Assert.True(speedBefore > 0.5, $"接管前应已在自动巡航（v={speedBefore:F3}）");

        Assert.True(robot.Press(DriveCommand.Forward));

        Assert.Equal(RobotMode.Manual, robot.Mode);
        Assert.Equal(0d, robot.RemainingRouteMeters, 9);
        // 接管不等于急停：速度与位置都由上一帧延续，不得被清零或瞬移。
        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 0.5,
            $"接管后速度应连续（{robot.Snapshot.SpeedMetersPerSecond:F3}）");
        Assert.True(Math.Abs(robot.Snapshot.XMeters - xBefore) < 1e-9, "接管不得改变位置");

        robot.Release(DriveCommand.Forward);
    }

    /// <summary>手动接管期间目的地必须保留，并可通过 HasSuspendedNavigation 观察到。</summary>
    [Fact]
    public void 手动接管应挂起原目的地()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);
        var goal = new GridPoint(20, 15);

        Assert.True(robot.NavigateTo(goal).Found);
        Assert.Equal(goal, robot.NavigationDestination);
        Assert.False(robot.HasSuspendedNavigation);

        robot.Press(DriveCommand.Forward);
        try
        {
            Assert.Equal(goal, robot.NavigationDestination);
            Assert.True(robot.HasSuspendedNavigation, "用户接管期间任务应处于挂起态");
        }
        finally
        {
            robot.Release(DriveCommand.Forward);
        }
    }

    /// <summary>
    /// 松键停稳后<b>不</b>自动恢复：手动控制结束后车留原地待命，
    /// 任务仍处于挂起态、目的地保留，等用户点「恢复导航」才续航。
    /// <para>
    /// 这条是需求「不用立刻自动恢复导航」的直接断言：之前这里会自动跑回原目标，
    /// 会违背用户「我就想把它停这儿」的意图。
    /// </para>
    /// </summary>
    [Fact]
    public void 松键停稳后不应自动恢复导航()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);
        var goal = new GridPoint(20, 15);

        Assert.True(robot.NavigateTo(goal).Found);

        // 人工干预：往前开一段，再原地转 90°，把车开离原路径。
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 120; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        RunUntilSettled(robot);

        robot.Press(DriveCommand.TurnRight);
        for (var i = 0; i < 60; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.TurnRight);

        // 停稳 + 无按键：会话结束，但绝不自动续航。
        var xAfterManual = 0d;
        var yAfterManual = 0d;
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Dt);
        }

        xAfterManual = robot.Snapshot.XMeters;
        yAfterManual = robot.Snapshot.YMeters;

        Assert.Equal(RobotMode.Manual, robot.Mode);
        Assert.True(robot.HasSuspendedNavigation, "任务应继续挂起等用户点按钮");
        Assert.Equal(goal, robot.NavigationDestination);
        Assert.False(robot.IsUnderManualControl, "手动会话应已结束，协调器可以重新参与");

        // 再跑一段也不得擅自开动（没有任何自主推导的导航）。
        for (var i = 0; i < 300; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(Math.Abs(robot.Snapshot.XMeters - xAfterManual) < 1e-9, "不得擅自移动 X");
        Assert.True(Math.Abs(robot.Snapshot.YMeters - yAfterManual) < 1e-9, "不得擅自移动 Y");
    }

    /// <summary>
    /// 手动结束后点击「恢复导航」：对原目的地重新寻路并真正跑回去。
    /// 车已被人开偏（位置与朝向都变了），恢复必须从当前姿态重新起算。
    /// </summary>
    [Fact]
    public void 手动结束后恢复导航应跑回原目的地()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);
        var goal = new GridPoint(20, 15);

        Assert.True(robot.NavigateTo(goal).Found);

        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 120; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        RunUntilSettled(robot);

        robot.Press(DriveCommand.TurnRight);
        for (var i = 0; i < 60; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.TurnRight);
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.HasSuspendedNavigation);

        // 用户点「恢复导航」：已停稳，应当当场切自动并重新寻路。
        var result = robot.ResumeNavigation();
        Assert.True(result.Found, "恢复导航应找到可行路径");
        Assert.Equal(RobotMode.Auto, robot.Mode);
        Assert.False(robot.HasSuspendedNavigation);
        Assert.Equal(goal, robot.NavigationDestination);
        Assert.True(robot.RemainingRouteMeters > 0, "恢复后应有剩余路段");

        for (var i = 0; i < 40_000 && !robot.Arrived; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Arrived, $"恢复导航后应抵达原目的地，实际格={robot.CurrentCell.Column},{robot.CurrentCell.Row}");
    }

    /// <summary>
    /// 车仍在滑行时点「恢复导航」：受理但不当场切自动，等停稳后自行接上。
    /// 带速度切自动会让起步对齐沿手动遗留朝向制动，画出斜向位移，
    /// 而导航只允许四方向移动。
    /// </summary>
    [Fact]
    public void 滑行中恢复导航应等停稳后接管()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);
        var goal = new GridPoint(24, 15);

        Assert.True(robot.NavigateTo(goal).Found);

        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 80; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        Assert.True(robot.HasSuspendedNavigation);
        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 1e-6, "前置：车仍在滑行");

        // 滑行中请求恢复：只登记，不切自动。
        var result = robot.ResumeNavigation();
        Assert.False(result.Found, "滑行中不应当场接管");
        Assert.Equal(RobotMode.Manual, robot.Mode);
        Assert.True(robot.HasSuspendedNavigation, "任务仍应保留");

        // 继续推进到停稳：此时才真正切自动并重新寻路。
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(RobotMode.Auto, robot.Mode);
        Assert.False(robot.HasSuspendedNavigation);
        Assert.Equal(goal, robot.NavigationDestination);
    }

    /// <summary>无挂起任务时恢复导航返回失败且不动车（界面按钮灰掉的语义对应物）。</summary>
    [Fact]
    public void 无挂起任务时恢复导航应失败且不动()
    {
        using var robot = NewRobot(new GridPoint(4, 20), GridDirection.North);

        var x = robot.Snapshot.XMeters;
        var y = robot.Snapshot.YMeters;
        var mode = robot.Mode;
        var result = robot.ResumeNavigation();

        Assert.False(result.Found);
        Assert.False(robot.HasSuspendedNavigation);
        Assert.Equal(mode, robot.Mode);
        Assert.True(Math.Abs(robot.Snapshot.XMeters - x) < 1e-9);
        Assert.True(Math.Abs(robot.Snapshot.YMeters - y) < 1e-9);
    }

    /// <summary>
    /// 已到达的任务不挂起：任务完成后再手动开走，不能留下一个会自己开回去的
    /// 幽灵任务（用户完全无法理解车为什么又动了）。
    /// </summary>
    [Fact]
    public void 已到达任务再手动接管不应挂起()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);
        Assert.True(robot.NavigateTo(new GridPoint(6, 15)).Found);

        for (var i = 0; i < 40_000 && !robot.Arrived; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Arrived);

        robot.Press(DriveCommand.Forward);
        try
        {
            Assert.False(robot.HasSuspendedNavigation, "已到达的任务不应被挂起");
        }
        finally
        {
            robot.Release(DriveCommand.Forward);
        }

        // 松键停稳后也不得自动开回旧目标。
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(RobotMode.Manual, robot.Mode);
    }

    /// <summary>
    /// 协调器让行/解卡触发的「非用户」切手动必须仍然清空目的地：
    /// 那条链路由协调器负责对原目标重导航，挂起标记留给真正的人。
    /// </summary>
    [Fact]
    public void 协调器让行后退不产生用户挂起标记()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);
        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);

        robot.YieldRetreatOneCell();

        Assert.Equal(RobotMode.Manual, robot.Mode);
        Assert.False(robot.HasSuspendedNavigation, "让行后退由协调器恢复，不是用户挂起");
        Assert.Null(robot.NavigationDestination);
    }

    /// <summary>
    /// 「人在开车」与「有挂起任务」是两件事：刚到达、还没有新任务的车被人接管时
    /// 没有目的地可挂起，但 <see cref="IRobot.IsUnderManualControl"/> 必须为 true，
    /// 否则协调器会立刻派新题把车抢回自动（按键看起来毫无反应）。
    /// </summary>
    [Fact]
    public void 无任务时接管也应标识手动控制中()
    {
        using var robot = NewRobot(new GridPoint(4, 20), GridDirection.East);
        Assert.False(robot.IsUnderManualControl);

        robot.Press(DriveCommand.Forward);
        try
        {
            Assert.True(robot.IsUnderManualControl, "人已按键接管，协调器必须停手");
            Assert.False(robot.HasSuspendedNavigation, "此车没有未完成任务可挂起");
            Assert.Null(robot.NavigationDestination);
        }
        finally
        {
            robot.Release(DriveCommand.Forward);
        }

        // 开一段再停稳：会话结束，车留在原地待命，不会自己开回任何地方。
        for (var i = 0; i < 200; i++)
        {
            robot.Advance(Dt);
        }

        Assert.False(robot.IsUnderManualControl);
        Assert.Equal(RobotMode.Manual, robot.Mode);
        Assert.Null(robot.NavigationDestination);
    }

    /// <summary>
    /// 手动按键必须真能把车开动——交通层不得把用户接管车压成 0 速度。
    /// <para>
    /// <b>钉住的缺陷：</b>协调器曾经对手动车照常下发「让行冷却」与「段门控」，
    /// 而这两条判断排在手动豁免之前，于是人一按方向键就被自己上一次让行的冷却
    /// 压成 0，看起来就是「按键失效」。这里把车挂进协调器，先人为给它一个
    /// 让行冷却与段门控，再按键，断言车仍然能前进。
    /// </para>
    /// </summary>
    [Fact]
    public void 手动按键不受交通让行冷却与段门控压制()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);
        var traffic = new TrafficCoordinator(Grid, GridObstacleMap.From(Grid), seed: 3);
        var agent = traffic.Register(robot);
        agent.RoamEnabled = false;
        traffic.RoamEnabled = false;

        // 前置：制造「交通层想压住这台车」的现场。
        robot.SegmentGateEnabled = true;
        agent.YieldCooldownSteps = 200;
        agent.RetreatPending = false;

        Assert.True(robot.Press(DriveCommand.Forward));
        Assert.True(robot.IsUnderManualControl, "前置：按过键即进入用户接管态");

        // 单步：本步裁决给到手动的直接读数必须是「不限制」。
        traffic.Step(Dt);
        Assert.Equal(0, agent.YieldCooldownSteps);
        Assert.Null(agent.LastReason);

        // 再跑一段：位移必须真的发生。
        var xStart = robot.Snapshot.XMeters;
        for (var i = 0; i < 400; i++)
        {
            traffic.Step(Dt);
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);

        Assert.True(
            robot.Snapshot.XMeters - xStart > 0.2,
            $"手动按键必须真的开动（位移 {robot.Snapshot.XMeters - xStart:F3} m）");
    }

    /// <summary>
    /// 多机随机跑下不能因为「用户接管」而让协调器永久停派题：
    /// 停稳后会话结束，同一台车必须重新被派题（否则车队规模悄悄少一台）。
    /// </summary>
    [Fact]
    public void 接管结束应恢复参与随机派题()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new Rcs.Core.Simulation.SimulationEngine();
        var traffic = new Rcs.Core.Traffic.TrafficCoordinator(Grid, map, seed: 7);
        engine.Traffic = traffic;

        using var a = NewRobot(new GridPoint(2, 2), GridDirection.East, id: 1);
        using var b = NewRobot(new GridPoint(27, 27), GridDirection.West, id: 2);
        var agentA = traffic.Register(a);
        traffic.Register(b);
        agentA.RoamEnabled = true;
        traffic.RoamEnabled = true;

        // 先让协调器派一次题，再开始用户接管（模拟「跑着跑着被接管」）。
        for (var i = 0; i < 20; i++)
        {
            traffic.Step(Dt);
            a.Advance(Dt);
            b.Advance(Dt);
        }

        Assert.NotNull(agentA.Goal);

        // 用户接管 A：接管期间协调器不得把车抢回自动。
        a.Press(DriveCommand.Forward);
        var pulledBack = false;
        for (var i = 0; i < 120; i++)
        {
            traffic.Step(Dt);
            a.Advance(Dt);
            b.Advance(Dt);

            if (!a.IsUnderManualControl)
            {
                pulledBack = true;
            }
        }

        Assert.False(pulledBack, "接管期间不得被协调器切回自动");

        a.Release(DriveCommand.Forward);
        for (var i = 0; i < 400; i++)
        {
            traffic.Step(Dt);
            a.Advance(Dt);
            b.Advance(Dt);
        }

        Assert.False(a.IsUnderManualControl, "停稳后手动会话应结束");

        // 手动结束后任务仍挂起（不自动恢复），协调器必须尊重这一点、不替用户开回原目标。
        if (a.HasSuspendedNavigation)
        {
            Assert.False(a.IsUnderManualControl);
            Assert.Equal(RobotMode.Manual, a.Mode);

            // 用户点按钮后才重新参赛；这里只验证「挂起期间协调器没有偷偷接管」。
            a.ResumeNavigation();
        }

        Assert.True(agentA.Goal is not null, "恢复/结束后应重新参与派题");
    }

    /// <summary>
    /// 恢复导航后<b>只允许四方向移动</b>：手动可以把车停在任意朝向（这里停在 37°），
    /// 恢复后的第一段必须是轴对齐的引导段，不得沿该斜角直行。
    /// <para>
    /// 这是「刚恢复自动导航时斜向行驶」的回归护栏：回轴引导曾按真实朝向
    /// （cos/sin(heading)）推进，于是恢复瞬间车就斜着飘出去。
    /// 现在引导段先量化到最近的格轴（≤45° 转向），之后全程沿格轴。
    /// </para>
    /// </summary>
    [Fact]
    public void 恢复导航后全程只走四方向()
    {
        using var robot = NewRobot(new GridPoint(2, 15), GridDirection.East);
        var goal = new GridPoint(22, 15);
        Assert.True(robot.NavigateTo(goal).Found);

        // 手动把车开到斜向 37°，并停在离轴处（既不贴格心、朝向也非四方向）。
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 80; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        RunUntilSettled(robot);

        robot.Press(DriveCommand.TurnRight);
        // 最大角速度 × 步数取一个非 90° 倍数的小角度，制造任意朝向。
        for (var i = 0; i < 12; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.TurnRight);
        RunUntilSettled(robot);

        var headingDegrees = robot.Snapshot.HeadingRadians * 180d / Math.PI;
        var offAxis = Math.Abs(headingDegrees % 90d);
        if (offAxis > 45d)
        {
            offAxis = 90d - offAxis;
        }

        Assert.True(offAxis > 1d, $"前置：朝向应为非四方向，实际 {headingDegrees:F2}°");

        Assert.True(robot.HasSuspendedNavigation);

        // 用户点「恢复导航」（已停稳 → 当场接管）。
        var resume = robot.ResumeNavigation();
        Assert.True(resume.Found, "恢复导航应找到可行路径");

        // 逐帧校验：位移必须单轴（含引导段与后续巡航）。
        const double AxisTolerance = 1e-4;
        var previous = robot.Snapshot;
        var steps = 0;
        while (!robot.Arrived && steps < 60_000)
        {
            robot.Advance(Dt);
            var current = robot.Snapshot;
            var dx = Math.Abs(current.XMeters - previous.XMeters);
            var dy = Math.Abs(current.YMeters - previous.YMeters);
            Assert.True(
                dx <= AxisTolerance || dy <= AxisTolerance,
                $"第 {steps} 步出现斜向位移：Δx={dx:F6}, Δy={dy:F6}（朝向 {headingDegrees:F1}°）");
            previous = current;
            steps++;
        }

        Assert.True(robot.Arrived, "应抵达原目的地");
    }
}
