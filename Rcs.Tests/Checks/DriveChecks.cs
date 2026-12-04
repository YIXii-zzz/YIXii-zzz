using System.Drawing;
using Rcs.Checks;
using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Robots;

namespace Rcs.Core.Checks;

/// <summary>
/// 键盘驾驶与卡片控制验证：方向映射、按键去重、按住时长判定单步/持续、
/// 从自动巡航接管为手动、边界、失焦、多机器人独立与线程安全。
/// 全部直接驱动生产代码。
/// </summary>
internal static class DriveChecks
{
    private const double Step = Robot.SimulationStepSeconds;

    /// <summary>
    /// 第 <paramref name="index"/> 条格线所对应格子的<b>格心</b>坐标（米）。
    /// <para>
    /// <b>存在的理由：</b>P1 把位置基准从格角改成了格心，所有坐标断言都从
    /// <c>n × 0.55</c> 变成 <c>(n + 0.5) × 0.55</c>。如果每个断言里都手写一遍
    /// <c>(n + 0.5) * grid.CellMeters</c>，那么一旦将来基准再变（或者有人抄错一处），
    /// 会得到一堆看不出哪里不一致的失败。集中成一个命名清晰的函数，
    /// 让「我要的是格 n 的格心」这个意图直接写在断言里。
    /// </para>
    /// </summary>
    private static double CenterOf(int index, GridDefinition grid) => (index + 0.5) * grid.CellMeters;

    public static void Run()
    {
        CheckDirectionMapping();
        CheckInputStateTiming();
        CheckTapMovesContinuously();
        CheckHoldBecomesContinuous();
        CheckAutoRepeatDeduplicated();
        CheckTakeoverFromAuto();
        CheckTurnIsContinuousSpin();
        CheckBoundary();
        CheckFocusReset();
        CheckSwitchingRobotIsolation();
        CheckResetTo();
        CheckThreaded();
    }

    private static void CheckDirectionMapping()
    {
        Check.Equal("北左转 = 西", GridDirection.West, GridDirection.North.TurnLeft());
        Check.Equal("北右转 = 东", GridDirection.East, GridDirection.North.TurnRight());
        Check.Equal("东左转 = 北", GridDirection.North, GridDirection.East.TurnLeft());
        Check.Equal("西右转 = 北", GridDirection.North, GridDirection.West.TurnRight());
        Check.Equal("连按四次左转回到原位", GridDirection.North,
            GridDirection.North.TurnLeft().TurnLeft().TurnLeft().TurnLeft());

        Check.Equal("北的增量", (0, -1), GridDirection.North.Delta());
        Check.Equal("东的增量", (1, 0), GridDirection.East.Delta());
        Check.Equal("南的增量", (0, 1), GridDirection.South.Delta());
        Check.Equal("西的增量", (-1, 0), GridDirection.West.Delta());
        Check.Near("北的绘制弧度", -Math.PI / 2, GridDirection.North.HeadingRadians(), 1e-12);

        // 弧度 ↔ 朝向必须互逆：这是接管/渲染的关键换算，出错会整体偏 90°。
        foreach (var direction in Enum.GetValues<GridDirection>())
        {
            Check.Equal(
                $"{direction.DisplayName()}的弧度转回朝向仍是自己",
                direction,
                Robot.DirectionFromRadians(direction.HeadingRadians()));
        }
    }

    /// <summary>按键状态机自身：去重与按住时长记录。</summary>
    private static void CheckInputStateTiming()
    {
        var state = new DriveInputState();

        Check.True("首次按下被接受", state.OnKeyDown(DriveCommand.Forward));
        Check.True("重复按下被拒绝（系统自动重复）", !state.OnKeyDown(DriveCommand.Forward));
        Check.Near("刚按下时按住时长为 0", 0d, state.HeldSeconds(DriveCommand.Forward), 1e-9);

        // 按住时长按仿真时间累积，与墙钟无关。
        for (var i = 0; i < 50; i++)
        {
            state.AdvanceHeldTime(0.01);
        }

        Check.Near("推进 0.5s 后按住时长", 0.5, state.HeldSeconds(DriveCommand.Forward), 1e-9);
        Check.Near("抬起返回累计时长", 0.5, state.OnKeyUp(DriveCommand.Forward), 1e-9);
        Check.True("抬起后不再处于按住状态", !state.IsHeld(DriveCommand.Forward));
        Check.Near("未按下时按住时长为 0", 0d, state.HeldSeconds(DriveCommand.Forward), 1e-9);

        // ── 单指令语义：无等待队列，同一时刻只保存一条指令 ──

        // 同时按下：只保留前进（优先级最高），后按的转向被拒绝。
        state.OnKeyDown(DriveCommand.Forward);
        Check.True("同按时转向被拒绝", !state.OnKeyDown(DriveCommand.TurnLeft));
        Check.Equal("同时按下只保存一条指令", 1, state.HeldCount);
        Check.Equal("生效指令是前进", DriveCommand.Forward, state.ActiveCommand);
        state.AdvanceHeldTime(0.3);
        Check.Near("前进键按住 0.3s", 0.3, state.HeldSeconds(DriveCommand.Forward), 1e-9);
        Check.Near("被拒绝的转向时长恒为 0", 0d, state.HeldSeconds(DriveCommand.TurnLeft), 1e-9);
        state.Reset();

        // 先后按下：新指令抢占旧指令，旧指令时长作废、不排队。
        state.OnKeyDown(DriveCommand.TurnLeft);
        state.AdvanceHeldTime(0.4);
        Check.True("先后按下时转向可抢占（此时未按前进）", state.OnKeyDown(DriveCommand.TurnRight));
        Check.Equal("抢占后只保留一条指令", 1, state.HeldCount);
        Check.Equal("生效指令已切到右转", DriveCommand.TurnRight, state.ActiveCommand);
        Check.Near("被抢占的左转时长已作废", 0d, state.HeldSeconds(DriveCommand.TurnLeft), 1e-9);
        Check.Near("新指令时长从 0 重新计", 0d, state.HeldSeconds(DriveCommand.TurnRight), 1e-9);

        // 松开被抢占的旧键不得影响当前生效指令。
        Check.Near("松开非生效键返回 0", 0d, state.OnKeyUp(DriveCommand.TurnLeft), 1e-9);
        Check.Equal("松开旧键后新指令仍生效", DriveCommand.TurnRight, state.ActiveCommand);

        // 松开当前生效指令则无指令，且不自动顶替为仍按着的旧键（队列已禁止）。
        Check.Near("松开生效键返回其时长", 0d, state.OnKeyUp(DriveCommand.TurnRight), 1e-9);
        Check.Equal("无生效指令", 0, state.HeldCount);
        Check.True("不存在隐式排队顶替", state.ActiveCommand is null);

        // 同键 OS 自动重复不得重置累计时长，也不得被当成「新指令」。
        state.OnKeyDown(DriveCommand.TurnRight);
        state.AdvanceHeldTime(0.25);
        Check.True("同键自动重复被拒绝", !state.OnKeyDown(DriveCommand.TurnRight));
        Check.Near("自动重复不得重置累计时长", 0.25, state.HeldSeconds(DriveCommand.TurnRight), 1e-9);

        state.Reset();
        Check.Equal("重置后清空", 0, state.HeldCount);
    }

    /// <summary>短按前进：连续模型下走一小段（速度积分），松键后停稳，不再按格计量。</summary>
    private static void CheckTapMovesContinuously()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(1, grid, new GridPoint(5, 5), GridDirection.East);
        robot.Acceleration = 1.0;
        robot.MaxSpeed = 1.5;

        var startX = robot.Snapshot.XMeters;
        Check.True("按下被接受", robot.Press(DriveCommand.Forward));

        // 按住 0.2s（加速到 0.2 m/s，走约 0.02 m）再松键。
        RunFor(robot, 0.2d);
        robot.Release(DriveCommand.Forward);
        RunUntilIdle(robot);

        var moved = robot.Snapshot.XMeters - startX;
        Check.True($"短按产生连续位移（{moved:F4} m）", moved > 0.01 && moved < grid.CellMeters);
        Check.Near("Y 不变", CenterOf(5, grid), robot.Snapshot.YMeters, 1e-6);

        // 再跑一会儿，确认不会继续走。
        var settled = robot.Snapshot.XMeters;
        RunFor(robot, 1.0d);
        Check.Near("松键后不再继续移动", settled, robot.Snapshot.XMeters, 1e-6);
    }

    /// <summary>按住前进应连续巡航（新模型无 1 秒阈值，纯物理加速）。</summary>
    private static void CheckHoldBecomesContinuous()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(2, grid, new GridPoint(2, 5), GridDirection.East);

        // 【基线已按连续运动模型重定】
        //
        // 旧实现用 HoldThresholdSeconds=1s 区分轻点/长按，并用 ∞ 加速度做「理想传送」。
        // 新模型里按键只决定目标速度，加速纯由物理积分产生，没有人为阈值：
        // 按住就持续加速到巡航，松开就滑行减速。∞ 加速度会被夹到极大有限值（防 NaN）。
        // 因此这里改用默认加速度，验证「按住 2.2s 明显走多格」与「松开后停住」。
        robot.Acceleration = 1.0;
        robot.MaxSpeed = 1.5;

        var startX = robot.Snapshot.XMeters;
        robot.Press(DriveCommand.Forward);

        // 按住 2.2s：1.5s 加速到 1.5 m/s（走 1.125 m）+ 0.7s 匀速（1.05 m）≈ 2.175 m ≈ 4 格。
        RunFor(robot, 2.2d);
        var total = robot.Snapshot.XMeters - startX;
        Check.True($"按住 2.2s 已走多格（实际 {total / grid.CellMeters:F2} 格）", total >= grid.CellMeters * 3);

        robot.Release(DriveCommand.Forward);
        RunUntilIdle(robot);
        var stopped = robot.Snapshot.XMeters;
        RunFor(robot, 1.0d);
        Check.Near("松开后停止", stopped, robot.Snapshot.XMeters, 1e-6);
    }

    /// <summary>系统自动重复的 KeyDown 不得重复触发动作。</summary>
    private static void CheckAutoRepeatDeduplicated()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(3, grid, new GridPoint(5, 5), GridDirection.East);
        robot.Acceleration = double.PositiveInfinity;

        var accepted = 0;
        for (var i = 0; i < 20; i++)
        {
            if (robot.Press(DriveCommand.Forward))
            {
                accepted++;
            }
        }

        Check.Equal("20 次 KeyDown 只接受 1 次", 1, accepted);

        robot.Release(DriveCommand.Forward);
        RunUntilIdle(robot);

        // 自动重复被去重：20 次 KeyDown 只算一次按住，位移与单次短按同量级。
        Check.True("未因自动重复走出多格",
            robot.Snapshot.XMeters - CenterOf(5, grid) <= grid.CellMeters * 2.5);
        Check.True("松手后可再次按下", robot.Press(DriveCommand.Forward));
    }

    /// <summary>自动巡航中的机器人被按键接管后转为手动。</summary>
    private static void CheckTakeoverFromAuto()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(4, grid, new GridPoint(5, 5), GridDirection.East);
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(5, 5), new GridPoint(15, 5)));

        // 先自动跑一段。
        RunFor(robot, 1.0d);
        Check.Equal("接管前是自动模式", RobotMode.Auto, robot.Mode);
        Check.True("接管前已在自动巡航中前进", robot.Snapshot.XMeters > CenterOf(5, grid));

        // 按下方向键即接管（保持按住，无极旋转）。
        robot.Press(DriveCommand.TurnLeft);
        Check.Equal("按键后切到手动模式", RobotMode.Manual, robot.Mode);

        // 先等巡航速度刹停（手动减速度），再旋转到约朝北（π/2 / ω 秒）后松键。
        var settle = 0;
        while (robot.Snapshot.SpeedMetersPerSecond > 1e-9 && settle++ < 5000)
        {
            robot.Advance(Step);
        }

        var omega = robot.PhysicalSpec.MaxAngularSpeedRadPerSecond;
        RunFor(robot, Math.PI / 2d / omega);
        robot.Release(DriveCommand.TurnLeft);
        robot.Advance(Step);
        Check.True("接管并旋转后朝向约朝北", Math.Abs(robot.Snapshot.HeadingRadians + Math.PI / 2) < 0.05);

        // 手动模式下朝北前进一段，Y 应减小（连续位移，不再要求落格心）。
        var yBefore = robot.Snapshot.YMeters;
        robot.Press(DriveCommand.Forward);
        RunFor(robot, 0.5d);
        robot.Release(DriveCommand.Forward);
        RunUntilIdle(robot);
        Check.True("手动前进后 Y 减小（朝北）", robot.Snapshot.YMeters < yBefore - 0.1);

        // 可以切回自动巡航。这里直接用 NavigateTo，它是唯一的自动巡航入口
        // （旧的 ResumeAuto 只是它的别名，已删除以免出现两个近义 API）。
        robot.NavigateTo(new GridPoint(20, 20));
        Check.Equal("NavigateTo 切回自动", RobotMode.Auto, robot.Mode);
    }

    /// <summary>转向是无极旋转：按住持续转，松键即停，可超过 360°。</summary>
    private static void CheckTurnIsContinuousSpin()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(5, grid, new GridPoint(5, 5), GridDirection.East);
        var omega = robot.PhysicalSpec.MaxAngularSpeedRadPerSecond;

        // 按住左转 2s：按帧解卷绕累计转角 = ω·2s（与 ω 取值无关，避免归一化朝向的 ±π 回绕误判）。
        robot.Press(DriveCommand.TurnLeft);
        var accumulated = 0d;
        var previous = robot.Snapshot.HeadingRadians;
        var holdSteps = (int)Math.Round(2.0d / Step);
        for (var i = 0; i < holdSteps; i++)
        {
            robot.Advance(Step);
            var current = robot.Snapshot.HeadingRadians;
            var delta = current - previous;
            if (delta > Math.PI)
            {
                delta -= 2d * Math.PI;
            }
            else if (delta < -Math.PI)
            {
                delta += 2d * Math.PI;
            }

            accumulated += delta;
            previous = current;
        }

        var headingAfterHold = robot.Snapshot.HeadingRadians;
        robot.Release(DriveCommand.TurnLeft);
        robot.Advance(Step);

        Check.Near("按住 2s 累计转角 = ω·2s（远超 90°）", -omega * 2.0d, accumulated, 1e-6);
        Check.True("累计转角远超 90°", Math.Abs(accumulated) > Math.PI / 2 + 0.5);
        Check.Near("松键后朝向保持", headingAfterHold, robot.Snapshot.HeadingRadians, 1e-9);
        Check.Equal("松键后角速度归零", 0d, robot.AngularSpeed);

        // 再按住右转 0.2s：朝向应反向变化（按解卷绕增量判断，避免 ±π 回绕误判）。
        robot.Press(DriveCommand.TurnRight);
        RunFor(robot, 0.2d);
        robot.Release(DriveCommand.TurnRight);
        robot.Advance(Step);
        var rightDelta = robot.Snapshot.HeadingRadians - headingAfterHold;
        if (rightDelta > Math.PI)
        {
            rightDelta -= 2d * Math.PI;
        }
        else if (rightDelta < -Math.PI)
        {
            rightDelta += 2d * Math.PI;
        }

        Check.True("右转使朝向增大", rightDelta > 0.3);
    }

    private static void CheckBoundary()
    {
        var grid = GridDefinition.Default;
        var spec = RobotPhysicalSpec.ForGrid(grid);

        // 【基线已按安全停止线重定】
        //
        // 旧断言期望车停在格心。新模型里车停在<b>停止线</b>：车头距墙恰好一个安全边距，
        // 而不是退回格心。这才是真实业务要求——保持安全距离停住，不撞墙也不无故后退。
        // 判据改为「车头距墙 = 安全边距」且「车头不越墙」。

        // 贴东边界，朝东前进（按住）：车头应停在距右墙一个安全边距处。
        using var east = new Robot(6, grid, new GridPoint(grid.Columns - 1, 5), GridDirection.East);
        east.Press(DriveCommand.Forward);
        RunFor(east, 3.0d);
        east.Release(DriveCommand.Forward);
        RunUntilIdle(east);
        var eastWall = grid.Columns * grid.CellMeters;
        var eastNose = east.Snapshot.XMeters + spec.HalfLengthMeters;
        Check.Near("东边界车头保持安全边距", spec.SafetyMarginMeters, eastWall - eastNose, 1e-3);
        Check.True("东边界车头不越墙", eastNose <= eastWall + 1e-6);

        // 贴北边界，朝北前进（按住）：车头应停在距上墙一个安全边距处。
        using var north = new Robot(7, grid, new GridPoint(5, 0), GridDirection.North);
        north.Press(DriveCommand.Forward);
        RunFor(north, 3.0d);
        north.Release(DriveCommand.Forward);
        RunUntilIdle(north);
        var northNose = north.Snapshot.YMeters - spec.HalfLengthMeters;
        Check.Near("北边界车头保持安全边距", spec.SafetyMarginMeters, northNose, 1e-3);
        Check.True("北边界车头不越墙", northNose >= -1e-6);

        // 贴北墙停止线处键盘转向必须能转（与自动巡航同一套规则：原地旋转不查静态扫掠）。
        north.Press(DriveCommand.TurnRight);
        RunFor(north, 0.3d);
        north.Release(DriveCommand.TurnRight);
        north.Advance(Step);
        Check.True("贴北墙停止线处键盘转向能旋转", north.Snapshot.HeadingRadians > -Math.PI / 2 + 0.3);

        // 换一台开阔处的车验证「转向后能沿新方向前进」。
        using var open = new Robot(11, grid, new GridPoint(15, 15), GridDirection.North);
        open.Press(DriveCommand.TurnRight);
        RunFor(open, Math.PI / 2d / open.PhysicalSpec.MaxAngularSpeedRadPerSecond);
        open.Release(DriveCommand.TurnRight);
        open.Advance(Step);
        Check.True("开阔处右转约 90° 到东", Math.Cos(open.Snapshot.HeadingRadians) > 0.9);
        var openX = open.Snapshot.XMeters;
        open.Press(DriveCommand.Forward);
        RunFor(open, 1.0d);
        open.Release(DriveCommand.Forward);
        RunUntilIdle(open);
        Check.True("转向后可前进", open.Snapshot.XMeters > openX + 0.1);
    }

    private static void CheckFocusReset()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(8, grid, new GridPoint(5, 5), GridDirection.East);

        robot.Press(DriveCommand.Forward);
        Check.True("按下后处于按住状态", robot.IsKeyHeld(DriveCommand.Forward));

        // 模拟按住时切走窗口，KeyUp 永远不会到来。
        robot.ResetInput();
        Check.True("重置后不再处于按住状态", !robot.IsKeyHeld(DriveCommand.Forward));

        RunUntilIdle(robot);
        var settled = robot.Snapshot.XMeters;
        RunFor(robot, 1.5d);
        Check.Near("失焦后不会持续前进", settled, robot.Snapshot.XMeters, 1e-6);

        Check.True("重置后可重新按下", robot.Press(DriveCommand.Forward));
    }

    /// <summary>切换受控机器人时，指令只作用于目标机，另一台不受影响。</summary>
    private static void CheckSwitchingRobotIsolation()
    {
        var grid = GridDefinition.Default;
        using var fleet = new RobotFleet(grid);
        var a = fleet.Add(new GridPoint(5, 5), new GridPoint(25, 5));
        var b = fleet.Add(new GridPoint(5, 10), new GridPoint(25, 10));

        a.Acceleration = double.PositiveInfinity;
        b.Acceleration = double.PositiveInfinity;

        // 只对 A 发指令。
        a.Press(DriveCommand.Forward);
        a.Release(DriveCommand.Forward);
        RunUntilIdle(a);
        RunFor(b, 0.3d);

        Check.Equal("A 切到手动", RobotMode.Manual, a.Mode);
        Check.Equal("B 仍是自动", RobotMode.Auto, b.Mode);
        Check.Near("B 的行未被 A 的指令影响", CenterOf(10, grid), b.Snapshot.YMeters, 1e-6);
    }

    /// <summary>复位后应回到指定格心并清空按键与路径。</summary>
    private static void CheckResetTo()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(10, grid, new GridPoint(3, 3), GridDirection.East);

        robot.Press(DriveCommand.Forward);
        RunFor(robot, 1.0d);
        robot.Release(DriveCommand.Forward);
        RunUntilIdle(robot);
        Check.True("复位前已离开起始格", robot.Snapshot.XMeters > CenterOf(3, grid) + 1e-6);

        robot.ResetTo(new GridPoint(15, 15), GridDirection.North);

        Check.Near("复位后 X 回到格心", CenterOf(15, grid), robot.Snapshot.XMeters, 1e-6);
        Check.Near("复位后 Y 回到格心", CenterOf(15, grid), robot.Snapshot.YMeters, 1e-6);
        Check.Equal("复位后朝向恢复", GridDirection.North, robot.Heading);
        Check.True("复位后不再移动", !robot.IsMoving);
        Check.Near("复位后速度为 0", 0d, robot.Snapshot.SpeedMetersPerSecond, 1e-9);
        Check.True("复位后按键状态已清空", !robot.IsKeyHeld(DriveCommand.Forward));
    }

    private static void CheckThreaded()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(9, grid, new GridPoint(2, 2), GridDirection.East);
        robot.Acceleration = double.PositiveInfinity;
        using var engine = new Rcs.Core.Simulation.SimulationEngine();
        engine.Register(robot);
        engine.Start();

        var startX = robot.Snapshot.XMeters;

        // UI 线程视角：投递按键并读取快照，不应抛异常或读到撕裂状态。
        robot.Press(DriveCommand.Forward);
        Thread.Sleep(600);
        robot.Release(DriveCommand.Forward);
        robot.Press(DriveCommand.TurnRight);

        // 无极旋转：按住约 π/2/ω 秒转到约朝南（东→南 = +90°）。
        Thread.Sleep((int)(Math.PI / 2d / robot.PhysicalSpec.MaxAngularSpeedRadPerSecond * 1000) + 200);
        robot.Release(DriveCommand.TurnRight);
        Thread.Sleep(200);

        var snapshot = robot.Snapshot;
        engine.Stop();

        Check.True($"线程推进后发生位移（X={snapshot.XMeters:F2}）", Math.Abs(snapshot.XMeters - startX) > 0.1);
        Check.True("线程中旋转生效（约朝南）", Math.Abs(snapshot.HeadingRadians - Math.PI / 2) < 0.3);
        Check.Equal("线程中已切到手动", RobotMode.Manual, robot.Mode);

        var reads = 0;
        for (var i = 0; i < 2000; i++)
        {
            var snap = robot.Snapshot;
            if (snap.RouteWorld is not null && snap.XMeters >= 0)
            {
                reads++;
            }
        }

        Check.Equal("并发读取快照全部有效", 2000, reads);
    }

    /// <summary>推进到不再跨格为止。</summary>
    private static void RunUntilIdle(IRobot robot)
    {
        // 必须先推进一次：积压指令要到 Advance 才执行，此时 IsMoving 仍可能为 false。
        robot.Advance(Step);

        for (var i = 0; i < 600 && robot.IsMoving; i++)
        {
            robot.Advance(Step);
        }
    }

    /// <summary>按仿真步长推进指定秒数。</summary>
    private static void RunFor(IRobot robot, double seconds)
    {
        var steps = (int)Math.Round(seconds / Step);
        for (var i = 0; i < steps; i++)
        {
            robot.Advance(Step);
        }
    }
}
