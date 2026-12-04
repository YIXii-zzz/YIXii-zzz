using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Motion;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 三个运动控制缺陷的专项回归（对应排查报告的问题 1/2/3）。
/// <para>
/// 每条测试都钉住一个<b>曾经真实发生</b>的错误行为，而不是泛泛的"能到达"：
/// </para>
/// <list type="number">
///   <item><b>问题 1</b>：车停在格心偏东时导航，起点格心在身后，旧逻辑先转 180°
///         倒退一格再转回来。修复后首段必须直接朝目标方向，零多余旋转。</item>
///   <item><b>问题 2</b>：回到起点漏清 <c>_stepTargetAxis</c>/旋转残余，复位后仍自动前进。
///         修复后复位必须是完整状态重置，复位后推进多帧纹丝不动。</item>
///   <item><b>问题 3</b>：高速按转向键，停车点钉在 ≤0.55 m 的最近格心，常规减速度
///         来不及，位移夹断把速度瞬间归零。修复后必须先按减速度制动到可达格心再转。</item>
/// </list>
/// </summary>
public sealed class MotionControlFixTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    private static int RunUntilIdle(Robot robot, int maxTicks = 30_000)
    {
        var ticks = 0;
        do
        {
            robot.Advance(Dt);
            ticks++;
        }
        while (robot.IsMoving && ticks < maxTicks);

        return ticks;
    }

    // ───────────────────────── 问题 1：导航多余旋转 / 倒退 ─────────────────────────

    /// <summary>
    /// 车停在格心偏东 0.2 m（起点格心在身后），朝东导航到正东目标：
    /// 首段必须直接朝东，不得出现 180° 起步对齐，也不得倒退。
    /// </summary>
    [Fact]
    public void 格心偏东时导航不应倒退或多余旋转()
    {
        using var robot = new Robot(1, Grid, new GridPoint(5, 5), GridDirection.East);

        // 把车放到 (5,5) 格心偏东 0.2 m：起点格心 (3.025) 在身后，车在 3.225。
        var center = GridCellGeometry.CenterOf(new GridPoint(5, 5), Grid.CellMeters);
        robot.ResetTo(new GridPoint(5, 5), GridDirection.East);
        // ResetTo 吸附到格心；用 SetRoute 之前的真实位置构造：先手动前进一点点再停。
        // 这里直接用 NavigateTo，起点格由 CurrentCell 给出 (5,5)，路径含 (5,5) 格心。
        // 为制造"格心在身后"，先把车手动挪到格心东侧：轻点前进会走一整格，改用自动巡航中途接管。
        robot.SetRoute(new[] { new GridPoint(6, 5), new GridPoint(7, 5) });
        for (var i = 0; i < 30; i++)
        {
            robot.Advance(Dt);
        }

        // 接管为手动，保留连续位置（此时车在 (5,5) 格心东侧某处）。
        robot.Press(DriveCommand.Forward);
        robot.Release(DriveCommand.Forward);
        RunUntilIdle(robot);
        var xBefore = robot.Snapshot.XMeters;
        Assert.True(xBefore > center.X, "前置：车应停在起点格心东侧");

        // 朝东导航到 (12,5)。旧逻辑：首段朝西（回起点格心）→ 转 180° 倒退。
        // 连续模型允许「回轴引导」产生的至多两次 90° 旋转（驶入格轴 + 对齐首段），
        // 但绝不允许 180° 掉头，也不得倒退。
        var rotations = 0;
        var wasRotating = false;
        var minX = xBefore;
        var result = robot.NavigateTo(new GridPoint(12, 5));
        Assert.True(result.Found);

        var guard = 0;
        while (!robot.Arrived && guard++ < 30_000)
        {
            robot.Advance(Dt);
            if (robot.IsRotating && !wasRotating)
            {
                rotations++;
            }

            wasRotating = robot.IsRotating;
            minX = Math.Min(minX, robot.Snapshot.XMeters);
        }

        Assert.True(robot.Arrived, "应到达目标");
        Assert.True(rotations <= 2, $"纯东向路径至多两次回轴旋转，实际 {rotations} 次（疑似 180° 掉头）");
        Assert.True(minX >= xBefore - 1e-3, $"不得倒退：最小 X={minX:F4} < 起点 {xBefore:F4}");
    }

    /// <summary>朝向与首段一致时直接行驶，不产生起步对齐旋转。</summary>
    [Theory]
    [InlineData(GridDirection.East, 12, 5)]
    [InlineData(GridDirection.North, 5, 0)]
    public void 同向导航应零旋转直达(GridDirection heading, int goalCol, int goalRow)
    {
        using var robot = new Robot(2, Grid, new GridPoint(5, 5), heading);

        var rotations = 0;
        var wasRotating = false;
        var result = robot.NavigateTo(new GridPoint(goalCol, goalRow));
        Assert.True(result.Found);

        var guard = 0;
        while (!robot.Arrived && guard++ < 30_000)
        {
            robot.Advance(Dt);
            if (robot.IsRotating && !wasRotating)
            {
                rotations++;
            }

            wasRotating = robot.IsRotating;
        }

        Assert.True(robot.Arrived);
        Assert.Equal(0, rotations);
    }

    /// <summary>反向导航（朝东却要去正西）应只转一次 180°，而不是多次。</summary>
    [Fact]
    public void 反向导航应只转一次180度()
    {
        using var robot = new Robot(3, Grid, new GridPoint(5, 5), GridDirection.East);

        var rotations = 0;
        var wasRotating = false;
        var result = robot.NavigateTo(new GridPoint(1, 5));
        Assert.True(result.Found);

        var guard = 0;
        while (!robot.Arrived && guard++ < 30_000)
        {
            robot.Advance(Dt);
            if (robot.IsRotating && !wasRotating)
            {
                rotations++;
            }

            wasRotating = robot.IsRotating;
        }

        Assert.True(robot.Arrived);
        Assert.Equal(1, rotations); // 起步对齐一次 180°，之后直行
        Assert.Equal(Math.PI, Math.Abs(robot.Snapshot.HeadingRadians), 6);
    }

    /// <summary>连续两次导航不应携带上一次的陈旧朝向/旋转残余。</summary>
    [Fact]
    public void 连续导航不应有陈旧旋转残余()
    {
        using var robot = new Robot(4, Grid, new GridPoint(5, 5), GridDirection.East);

        // 第一次：向北（需要左转 90°）。
        robot.NavigateTo(new GridPoint(5, 1));
        RunUntilIdle(robot);
        Assert.Equal(-Math.PI / 2d, robot.Snapshot.HeadingRadians, 6);

        // 第二次：向东（需要右转 90°）。若携带陈旧残余，会出现多余旋转。
        var rotations = 0;
        var wasRotating = false;
        robot.NavigateTo(new GridPoint(9, 1));

        var guard = 0;
        while (!robot.Arrived && guard++ < 30_000)
        {
            robot.Advance(Dt);
            if (robot.IsRotating && !wasRotating)
            {
                rotations++;
            }

            wasRotating = robot.IsRotating;
        }

        Assert.True(robot.Arrived);
        Assert.True(rotations <= 1, $"仅应一次右转，实际 {rotations} 次（陈旧残余）");
        Assert.Equal(0d, robot.Snapshot.HeadingRadians, 6);
    }

    // ───────────────────────── 问题 2：回到起点完整重置 ─────────────────────────

    /// <summary>手动行进中复位：复位后推进 500 帧必须纹丝不动（按键/速度/旋转残余全清）。</summary>
    [Fact]
    public void 手动移动中复位后应保持静止()
    {
        using var robot = new Robot(5, Grid, new GridPoint(5, 5), GridDirection.East);

        // 按住前进，车开始连续运动。
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 20; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.IsMoving, "前置：应仍在行进途中");

        robot.ResetTo(new GridPoint(0, Grid.Rows - 1), GridDirection.East);

        var x0 = robot.Snapshot.XMeters;
        var y0 = robot.Snapshot.YMeters;
        for (var i = 0; i < 500; i++)
        {
            robot.Advance(Dt);
            Assert.Equal(x0, robot.Snapshot.XMeters, 9);
            Assert.Equal(y0, robot.Snapshot.YMeters, 9);
            Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
        }

        Assert.False(robot.IsMoving);
    }

    /// <summary>自动巡航中复位：路径、弧长、速度全部清空，复位后静止。</summary>
    [Fact]
    public void 自动巡航中复位后应保持静止()
    {
        using var robot = new Robot(6, Grid, new GridPoint(0, Grid.Rows - 1), GridDirection.East);
        robot.NavigateTo(new GridPoint(20, 0));

        for (var i = 0; i < 200; i++)
        {
            robot.Advance(Dt);
        }

        robot.ResetTo(new GridPoint(0, Grid.Rows - 1), GridDirection.East);

        Assert.Equal(CruisePhase.Idle, robot.Phase);
        Assert.Equal(RobotMode.Manual, robot.Mode);
        Assert.False(robot.Arrived);

        var x0 = robot.Snapshot.XMeters;
        var y0 = robot.Snapshot.YMeters;
        for (var i = 0; i < 500; i++)
        {
            robot.Advance(Dt);
            Assert.Equal(x0, robot.Snapshot.XMeters, 9);
            Assert.Equal(y0, robot.Snapshot.YMeters, 9);
        }
    }

    /// <summary>旋转中复位：按键与旋转残余必须清空，朝向保持复位值。</summary>
    [Fact]
    public void 旋转中复位后朝向不应被旧目标覆盖()
    {
        using var robot = new Robot(7, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.Press(DriveCommand.TurnLeft);

        // 推进到旋转中途（无极旋转，键仍按着）。
        for (var i = 0; i < 20; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.IsRotating, "前置：应正在旋转");

        robot.ResetTo(new GridPoint(0, Grid.Rows - 1), GridDirection.North);

        // 复位后朝向必须是 North，且推进多帧不被旧旋转残余覆盖。
        for (var i = 0; i < 200; i++)
        {
            robot.Advance(Dt);
            Assert.Equal(-Math.PI / 2d, robot.Snapshot.HeadingRadians, 9);
            Assert.Equal(0d, robot.AngularSpeed);
        }

        Assert.Equal(GridDirection.North, robot.Heading);
    }

    /// <summary>复位后应能重新驾驶（状态干净，不是卡死）。</summary>
    [Fact]
    public void 复位后应能重新驾驶()
    {
        using var robot = new Robot(8, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        robot.ResetTo(new GridPoint(5, 5), GridDirection.East);
        RunUntilIdle(robot);

        // 重新按住前进，应正常加速位移。
        var x0 = robot.Snapshot.XMeters;
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        RunUntilIdle(robot);

        Assert.True(robot.Snapshot.XMeters > x0 + 0.3, "复位后重新驾驶应正常前进");
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
    }

    /// <summary>复位应清除循环模式与最近寻路结果。</summary>
    [Fact]
    public void 复位应清除循环模式与寻路结果()
    {
        using var robot = new Robot(9, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.LoopRoute = true;
        robot.NavigateTo(new GridPoint(9, 5));
        Assert.NotNull(robot.LastSearch);

        robot.ResetTo(new GridPoint(0, Grid.Rows - 1), GridDirection.East);

        Assert.False(robot.LoopRoute);
        Assert.Null(robot.LastSearch);
        Assert.Null(robot.LastSafetyDecision);
    }

    // ───────────────────────── 问题 3：高速转向先制动 ─────────────────────────

    /// <summary>
    /// 高速前进时按住转向键：不得瞬间归零，必须按手动减速度逐帧制动，
    /// 真正停稳（v=0）后才开始旋转（位置可以是任意点，不再要求格心）。
    /// </summary>
    [Fact]
    public void 高速转向必须先制动到停稳再旋转()
    {
        using var robot = new Robot(10, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 5.0;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);

        // 加速到高速（>3 m/s）。
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Dt);
        }

        var vAtTurn = robot.Snapshot.SpeedMetersPerSecond;
        Assert.True(vAtTurn > 3.0, $"前置：应已高速，实际 {vAtTurn:F3}");

        robot.Release(DriveCommand.Forward);
        robot.Press(DriveCommand.TurnLeft); // 保持按住，停稳后自动进入旋转

        // 逐帧推进直到开始旋转，记录最大单步速度降。
        // 手动减速度大于加速度，阈值按手动减速度·dt 取 5 倍余量。
        var maxStepDrop = 0d;
        var prevV = vAtTurn;
        var guard = 0;
        while (!robot.IsRotating && guard++ < 30_000)
        {
            robot.Advance(Dt);
            var v = robot.Snapshot.SpeedMetersPerSecond;
            maxStepDrop = Math.Max(maxStepDrop, prevV - v);
            prevV = v;
        }

        Assert.True(robot.IsRotating, "应最终进入旋转");
        Assert.True(
            maxStepDrop <= 5d * robot.ManualDeceleration * Dt,
            $"出现瞬间停止：单步速度降 {maxStepDrop:F3} m/s 远超手动减速度·dt，疑似把高速一帧砸零");

        // 旋转启动时必须已停稳。
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
        robot.Release(DriveCommand.TurnLeft);
    }

    /// <summary>低速转向同样不得瞬间归零（单步减速度受手动减速度约束）。</summary>
    [Fact]
    public void 低速转向不得瞬间归零()
    {
        using var robot = new Robot(11, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);

        for (var i = 0; i < 120; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        robot.Press(DriveCommand.TurnRight);

        var maxStepDrop = 0d;
        var prevV = robot.Snapshot.SpeedMetersPerSecond;
        var guard = 0;
        while (!robot.IsRotating && guard++ < 30_000)
        {
            robot.Advance(Dt);
            var v = robot.Snapshot.SpeedMetersPerSecond;
            maxStepDrop = Math.Max(maxStepDrop, prevV - v);
            prevV = v;
        }

        Assert.True(robot.IsRotating);
        Assert.True(
            maxStepDrop <= 5d * robot.ManualDeceleration * Dt,
            $"低速瞬间停止：单步速度降 {maxStepDrop:F3} m/s 远超手动减速度·dt");
        robot.Release(DriveCommand.TurnRight);
    }

    /// <summary>转向完成后应能继续前进（状态干净）。</summary>
    [Fact]
    public void 高速转向完成后应能继续前进()
    {
        using var robot = new Robot(12, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 5.0;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        robot.Press(DriveCommand.TurnLeft);

        // 先等直线停稳（IsMoving 含旋转，不能用 RunUntilIdle——它会一直转到键松开）。
        var settle = 0;
        while (robot.Snapshot.SpeedMetersPerSecond > 1e-9 && settle++ < 30_000)
        {
            robot.Advance(Dt);
        }

        // 停稳后再旋转约 90°（无极旋转，按住时长决定角度）。
        var omega = robot.PhysicalSpec.MaxAngularSpeedRadPerSecond;
        var quarterSteps = (int)Math.Round(Math.PI / 2d / omega / Dt);
        for (var i = 0; i < quarterSteps; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.TurnLeft);
        robot.Advance(Dt);

        Assert.True(Math.Abs(robot.Snapshot.HeadingRadians + Math.PI / 2) < 0.05, "应约朝北");
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);

        // 转完朝北按住前进，应正常位移。
        var yBefore = robot.Snapshot.YMeters;
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        Assert.True(robot.Snapshot.YMeters < yBefore - 0.3, "转完后应能朝北前进");
    }

    /// <summary>高速转向前方有障碍：制动全程不得越过停止线。</summary>
    [Fact]
    public void 高速转向遇障碍不得越过停止线()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        for (var row = 0; row < Grid.Rows; row++)
        {
            map.SetBlocked(new GridPoint(20, row)); // 正东一列障碍墙
        }

        using var robot = new Robot(13, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.MaxSpeed = 5.0;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        robot.Press(DriveCommand.TurnLeft);

        var stopLine = 20 * Grid.CellMeters - robot.PhysicalSpec.HalfLengthMeters - robot.PhysicalSpec.SafetyMarginMeters;
        var guard = 0;
        while (robot.IsMoving && guard++ < 30_000)
        {
            robot.Advance(Dt);
            Assert.True(
                robot.Snapshot.XMeters <= stopLine + 1e-3,
                $"第 {guard} 帧车头越过停止线：X={robot.Snapshot.XMeters:F4} > {stopLine:F4}");
        }
    }

    /// <summary>
    /// 移动中改道需转向时，必须先平滑制动、停稳后才旋转，不得把速度直接赋 0。
    /// <para>
    /// 【断言修订·经用户确认】旧版断言"必须经过 Aligning 阶段"依赖斜线 bug：
    /// 垂直改道曾造出对角首段→朝向差触发 Aligning，测试恰好在错误行为上通过。
    /// 斜线修复+制动可达拐点后，制动由 Driving 的正常速度曲线完成（物理语义不变：
    /// 先减速停稳、后旋转），不再经过 Aligning。故改断言为：
    /// ① 行驶途中单步速降 ≤ 5·a·dt（不得瞬停）；
    /// ② 进入旋转的那一步之前速度已 ≈ 0（停稳后才转）；
    /// ③ 拐角停车步的离散残余归零允许 ≤ √(2·a·格宽)（与全系统正常拐角同口径）。
    /// </para>
    /// </summary>
    [Fact]
    public void 移动中改道转向应先制动后旋转()
    {
        using var robot = new Robot(14, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 3.0;
        robot.Acceleration = 1.0;
        robot.NavigateTo(new GridPoint(25, 15)); // 朝东巡航

        for (var i = 0; i < 250; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 1.5, "前置：应已在巡航");

        // 改道去正北方向的目标，首段需要转向。
        robot.NavigateTo(new GridPoint(robot.CurrentCell.Column, 2));

        // 改道瞬间不得把速度直接归零（应进入制动过程）。
        var vAfterReplan = robot.Snapshot.SpeedMetersPerSecond;
        Assert.True(vAfterReplan > 0.5, $"改道瞬间速度被清零：{vAfterReplan:F3}");

        // 拐角停车步允许的离散残余：最后一步落在格心时速度归零，上限 √(2·a·格宽)。
        var cornerStopAllowance = Math.Sqrt(2d * robot.Acceleration * Grid.CellMeters);

        var maxDrivingDrop = 0d;
        var prevV = vAfterReplan;
        var guard = 0;
        while (!robot.IsRotating && guard++ < 30_000)
        {
            robot.Advance(Dt);
            var v = robot.Snapshot.SpeedMetersPerSecond;
            var drop = prevV - v;

            if (robot.IsRotating)
            {
                // 进入旋转的这一步：必须是"停稳后才转"。速度要么已 ≈0，
                // 要么是本步刚完成的拐角停车（离散残余 ≤ 允许值）。
                Assert.True(
                    prevV <= cornerStopAllowance + 1e-6,
                    $"未停稳就旋转：进入旋转前一步速度 {prevV:F3} m/s");
            }
            else
            {
                maxDrivingDrop = Math.Max(maxDrivingDrop, drop);
            }

            prevV = v;
        }

        Assert.True(robot.IsRotating, "改道后应真的发生转向");
        Assert.True(
            maxDrivingDrop <= 5d * robot.Acceleration * Dt,
            $"改道后瞬停：行驶中单步速度降 {maxDrivingDrop:F3} m/s 远超 a·dt={robot.Acceleration * Dt:F3}");
    }

    // ─────────────────── 松键制动（与自动转弯前同减速度） ───────────────────

    /// <summary>
    /// 松开前进键后必须<b>立即以设定减速度制动</b>——与自动巡航转弯前同一条 v²/(2a) 曲线，
    /// 不得加速、不得超过 MaxSpeed、不得长距离滑行。
    /// <para>
    /// 【这条测试钉住的真实缺陷】旧实现把松键后的目标速度设为安全曲线值：
    /// 前方空旷时曲线高于当前速度甚至高于 MaxSpeed，于是松键后的车先<b>加速</b>
    /// 再匀速滑行，直到贴近障碍才开始减速——实测 MaxSpeed=1.5 的车松键后冲到
    /// 2.38 m/s、滑行 612 帧（约 6 秒）才停。表现为「松手后溜车很远才减速」。
    /// </para>
    /// </summary>
    [Fact]
    public void 松键后应立即制动而不是加速滑行()
    {
        using var robot = new Robot(15, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);

        // 加速到巡航。
        for (var i = 0; i < 200; i++)
        {
            robot.Advance(Dt);
        }

        var vAtRelease = robot.Snapshot.SpeedMetersPerSecond;
        var xAtRelease = robot.Snapshot.XMeters;
        Assert.True(vAtRelease >= 1.5 - 1e-6, $"前置：应已达巡航，实际 {vAtRelease:F3}");

        robot.Release(DriveCommand.Forward);

        // 逐帧观察制动过程。
        var maxV = 0d;
        var maxStepDrop = 0d;
        var prevV = vAtRelease;
        var guard = 0;
        while (robot.IsMoving && guard++ < 30_000)
        {
            robot.Advance(Dt);
            var v = robot.Snapshot.SpeedMetersPerSecond;
            maxV = Math.Max(maxV, v);
            maxStepDrop = Math.Max(maxStepDrop, prevV - v);
            prevV = v;
        }

        // 1) 松键后不得加速：速度不得超过松键时刻（旧缺陷会冲到 2.38）。
        Assert.True(
            maxV <= vAtRelease + 1e-6,
            $"松键后速度从 {vAtRelease:F3} 冲到 {maxV:F3}，超过 MaxSpeed={robot.MaxSpeed}，疑似沿安全曲线加速滑行");

        // 2) 制动减速度就是手动设定值（大于加速度，松键尽快停），单步速度降 ≈ d·dt。
        Assert.True(
            maxStepDrop <= 5d * robot.ManualDeceleration * Dt,
            $"单步速度降 {maxStepDrop:F3} m/s 远超手动减速度·dt，疑似瞬停");

        // 3) 停车距离不超过物理制动距离 v²/(2d) 加少量容差（不得长距离滑行）。
        var stopDistance = robot.Snapshot.XMeters - xAtRelease;
        var braking = (vAtRelease * vAtRelease) / (2d * robot.ManualDeceleration);
        Assert.True(
            stopDistance <= braking + 0.1d,
            $"松键后滑行 {stopDistance:F2} m，远超制动距离 {braking:F2} m，疑似溜车");

        // 4) 最终停稳。
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
    }
}
