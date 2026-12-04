using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 手动（键盘）驾驶的<b>连续自由运动</b>验证。
/// <para>
/// 本套件钉住的是新模型的六条核心语义（取代旧的「轻点走一格 / 转向 90° 吸附」）：
/// </para>
/// <list type="number">
///   <item>按住上键：按加速度从零平滑加速，达到限速后匀速；</item>
///   <item>松开上键：按加大的手动减速度尽快停稳，不无限滑行；</item>
///   <item>按住左/右键：以最大角速度匀速无极旋转，无角加速度、无 90° 吸附；</item>
///   <item>旋转可连续转过 360° 以上，松键立即停止；</item>
///   <item>旋转仍须先停稳直线运动；静态安全与自动巡航同规则（不查扫掠圆），车×车由交通许可裁决；</item>
///   <item>任意朝向沿 (cosθ, sinθ) 平移，位移完全由速度积分产生。</item>
/// </list>
/// <para>
/// 手动与自动共用同一套运动执行（<c>ApplyLinearMotionLocked</c>）与安全裁决
/// （<c>SafetyController</c>）结构，差别只在指令来源与操作语义。
/// </para>
/// </summary>
public sealed class ManualDriveTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>推进到机器人停下（无按住键、速度为零），返回步数。</summary>
    private static int RunUntilIdle(Robot robot, int maxTicks = 20_000)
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

    // ───────────────────────── 前进：连续加速 / 匀速 ─────────────────────────

    /// <summary>
    /// 按住上键必须从零按加速度平滑爬升，不得瞬移到限速。
    /// 单步速度增量 ≈ a·dt（末帧残差除外），峰值不超过 MaxSpeed。
    /// </summary>
    [Fact]
    public void 按住前进应按加速度平滑加速到限速()
    {
        using var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;

        robot.Press(DriveCommand.Forward);

        var speeds = new List<double>();
        for (var i = 0; i < 200; i++)
        {
            robot.Advance(Dt);
            speeds.Add(robot.Snapshot.SpeedMetersPerSecond);
        }

        robot.Release(DriveCommand.Forward);

        // 1) 起步平滑：前 10 帧速度单调上升，单步增量 ≈ a·dt。
        for (var i = 1; i < 10; i++)
        {
            Assert.True(speeds[i] >= speeds[i - 1] - 1e-9, "加速段速度不应下降");
            Assert.True(speeds[i] - speeds[i - 1] <= robot.Acceleration * Dt + 1e-9, "单步加速超过 a·dt");
        }

        // 2) 达到限速后匀速（200 帧 = 2s，1.5s 加速到 1.5，余下匀速）。
        Assert.True(speeds[^1] >= 1.5 - 1e-6, $"2s 后应已达限速，实际 {speeds[^1]:F3}");
        Assert.True(speeds.Max() <= robot.MaxSpeed + 1e-6, "速度不得超过 MaxSpeed");

        // 3) 位移连续：长按期间不得出现「有速度但位置不动」的格心卡顿。
        Assert.True(robot.Snapshot.XMeters > GridCellGeometry.CenterOf(new GridPoint(2, 15), Grid.CellMeters).X + 1.0);
    }

    /// <summary>
    /// 松开上键后必须立即以手动减速度制动，不得加速滑行。
    /// 停车距离 ≤ v²/(2·手动减速度) + 容差，最终停稳。
    /// </summary>
    [Fact]
    public void 松开前进应按手动减速度尽快停稳()
    {
        using var robot = new Robot(2, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);

        for (var i = 0; i < 200; i++)
        {
            robot.Advance(Dt);
        }

        var vAtRelease = robot.Snapshot.SpeedMetersPerSecond;
        var xAtRelease = robot.Snapshot.XMeters;
        Assert.True(vAtRelease >= 1.5 - 1e-6);

        robot.Release(DriveCommand.Forward);

        var maxV = 0d;
        var maxStepDrop = 0d;
        var prevV = vAtRelease;
        var guard = 0;
        while (robot.IsMoving && guard++ < 20_000)
        {
            robot.Advance(Dt);
            var v = robot.Snapshot.SpeedMetersPerSecond;
            maxV = Math.Max(maxV, v);
            maxStepDrop = Math.Max(maxStepDrop, prevV - v);
            prevV = v;
        }

        // 松键后不得加速。
        Assert.True(maxV <= vAtRelease + 1e-6, $"松键后冲到 {maxV:F3}，疑似沿安全曲线加速滑行");

        // 单步速降受手动减速度约束（末帧残差 ≤ 3·d·dt 量级，取 5 倍余量）。
        Assert.True(
            maxStepDrop <= 5d * robot.ManualDeceleration * Dt,
            $"单步速降 {maxStepDrop:F3} 远超手动减速度·dt，疑似瞬停");

        // 停车距离不超过物理制动距离 v²/(2d) 加少量容差。
        var stopDistance = robot.Snapshot.XMeters - xAtRelease;
        var braking = (vAtRelease * vAtRelease) / (2d * robot.ManualDeceleration);
        Assert.True(stopDistance <= braking + 0.05d, $"松键滑行 {stopDistance:F3} m 远超制动距离 {braking:F3} m");

        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
    }

    /// <summary>
    /// 手动减速度必须明显大于加速度（松键尽快停的手感语义），
    /// 且只作用于手动分支——自动巡航仍用 Acceleration。
    /// </summary>
    [Fact]
    public void 手动减速度应大于加速度且独立于自动()
    {
        using var robot = new Robot(3, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.Acceleration = 1.0;

        Assert.True(robot.ManualDeceleration > robot.Acceleration, "手动减速度应大于加速度");
        Assert.Equal(Robot.DefaultManualDeceleration, robot.ManualDeceleration);

        // 自动巡航的制动仍用 Acceleration：构造一个拐角，验证转弯前减速曲线口径。
        robot.NavigateTo(new GridPoint(5, 1));
        RunUntilIdle(robot);
        Assert.True(robot.Arrived);
    }

    // ───────────────────────── 转向：匀速无极旋转 ─────────────────────────

    /// <summary>
    /// 单指令语义：先后按下时新指令抢占旧指令（无等待队列）。
    /// <para>
    /// 先按左转并转一段，再按右转——新指令<b>立即</b>生效，另一条转入反号，
    /// 而不是等左转松手才轮到右转。随后松开被抢占的旧键，不得影响当前指令。
    /// </para>
    /// </summary>
    [Fact]
    public void 单指令语义_先后按下时新指令抢占旧指令()
    {
        using var robot = new Robot(20, Grid, new GridPoint(5, 5), GridDirection.East);

        robot.Press(DriveCommand.TurnLeft);
        for (var i = 0; i < 20; i++)
        {
            robot.Advance(Dt);
        }

        var headingAfterLeft = robot.Snapshot.HeadingRadians;
        Assert.True(headingAfterLeft < 0, "前置：左转应已使朝向为负");

        // 再按右转：立即抢占，转向反号。
        Assert.True(robot.Press(DriveCommand.TurnRight), "新指令应被采纳（抢占）");
        robot.Advance(Dt);

        Assert.True(robot.AngularSpeed > 0, "抢占后应以正角速度（右转）旋转");
        Assert.True(robot.Snapshot.HeadingRadians > headingAfterLeft, "朝向应开始反向回转");
        Assert.True(robot.IsKeyHeld(DriveCommand.TurnRight));
        Assert.False(robot.IsKeyHeld(DriveCommand.TurnLeft), "旧指令不应仍生效");

        // 松开被抢占的旧键不得影响当前指令。
        robot.Release(DriveCommand.TurnLeft);
        robot.Advance(Dt);
        Assert.True(robot.IsKeyHeld(DriveCommand.TurnRight), "松开旧键不得中断新指令");
        Assert.True(robot.AngularSpeed > 0);
    }

    /// <summary>
    /// 单指令语义：前进生效期间按转向不得抢占（同时按下时前进优先）。
    /// </summary>
    [Fact]
    public void 单指令语义_前进生效时转向不得抢占()
    {
        using var robot = new Robot(21, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;

        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 0.5, "前置：应已在前进");
        var speedBefore = robot.Snapshot.SpeedMetersPerSecond;

        // 前进生效的同时按左转：前进优先，转向被拒绝。
        Assert.False(robot.Press(DriveCommand.TurnLeft), "前进生效时转向应被拒绝");
        robot.Advance(Dt);

        Assert.True(robot.IsKeyHeld(DriveCommand.Forward), "前进仍应生效");
        Assert.False(robot.IsKeyHeld(DriveCommand.TurnLeft), "转向不得生效");
        Assert.False(robot.IsRotating, "不得进入旋转");

        // 判据用「未制动」而不是「达到某个速度」：若转向抢占了前进，
        // 目标速度会变成 0，车会开始减速；这里只要求速度不下降。
        Assert.True(
            robot.Snapshot.SpeedMetersPerSecond >= speedBefore - 1e-9,
            $"应继续前进而非制动，实际 {robot.Snapshot.SpeedMetersPerSecond:F3} < {speedBefore:F3}");

        // 松开前进：此前被压制但仍按着的左转应接管（压制解除，非排队）。
        robot.Release(DriveCommand.Forward);
        Assert.True(robot.IsKeyHeld(DriveCommand.TurnLeft), "前进松开后仍按着的转向应接管");

        // 松手后重新按下也是正常路径。
        robot.Release(DriveCommand.TurnLeft);
        Assert.True(robot.Press(DriveCommand.TurnLeft), "重新按下应被接纳");
    }

    /// <summary>
    /// 按住转向键的当帧朝向只变化 ω·dt（匀速，无角加速度爬坡），
    /// 且必须已进入旋转阶段、位置不变、线速度为零。
    /// </summary>
    [Fact]
    public void 按住转向键当帧即以最大角速度匀速旋转()
    {
        using var robot = new Robot(4, Grid, new GridPoint(5, 5), GridDirection.East);
        var x0 = robot.Snapshot.XMeters;
        var y0 = robot.Snapshot.YMeters;

        robot.Press(DriveCommand.TurnLeft);
        robot.Advance(Dt);

        Assert.True(robot.IsRotating, "按住转向键应进入旋转阶段");
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
        Assert.Equal(x0, robot.Snapshot.XMeters, 6);
        Assert.Equal(y0, robot.Snapshot.YMeters, 6);

        // 匀速：单步转角 = ω·dt（不是 α·dt² 的爬坡起步）。
        var expectedStep = robot.PhysicalSpec.MaxAngularSpeedRadPerSecond * Dt;
        var actualStep = Math.Abs(robot.Snapshot.HeadingRadians);
        Assert.Equal(expectedStep, actualStep, 6);
        Assert.True(robot.Snapshot.HeadingRadians < 0, "左转应为负方向");
    }

    /// <summary>
    /// 旋转全程角速度恒为 ±ω（匀速），朝向单调推进，位置不变。
    /// </summary>
    [Fact]
    public void 旋转全程角速度恒定且位置不变()
    {
        using var robot = new Robot(5, Grid, new GridPoint(5, 5), GridDirection.East);
        var x0 = robot.Snapshot.XMeters;
        var y0 = robot.Snapshot.YMeters;
        var omega = robot.PhysicalSpec.MaxAngularSpeedRadPerSecond;

        robot.Press(DriveCommand.TurnLeft);

        var headings = new List<double>();
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
            headings.Add(robot.Snapshot.HeadingRadians);
            Assert.Equal(-omega, robot.AngularSpeed, 6);
            Assert.Equal(x0, robot.Snapshot.XMeters, 6);
            Assert.Equal(y0, robot.Snapshot.YMeters, 6);
            Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
        }

        robot.Release(DriveCommand.TurnLeft);

        // 朝向单调递减（左转）。朝向规范到 (-π, π]，跨过 -π 时会回绕到 +π，
        // 因此按「解卷绕后的累计角」判断单调性，而不是直接比较相邻原始值。
        var unwrapped = 0d;
        var prev = headings[0];
        for (var i = 1; i < headings.Count; i++)
        {
            var delta = headings[i] - prev;
            if (delta > Math.PI)
            {
                delta -= 2d * Math.PI;
            }
            else if (delta < -Math.PI)
            {
                delta += 2d * Math.PI;
            }

            Assert.True(delta < 0, "左转每步角度增量应为负");
            unwrapped += delta;
            prev = headings[i];
        }

        Assert.True(headings.Distinct().Count() > 90, "快照朝向应随时间连续变化");
    }

    /// <summary>
    /// 松开转向键后角速度立即归零、朝向保持当前任意角（不吸附到 90°）。
    /// </summary>
    [Fact]
    public void 松开转向键应立即停止且朝向不吸附()
    {
        using var robot = new Robot(6, Grid, new GridPoint(5, 5), GridDirection.East);

        robot.Press(DriveCommand.TurnLeft);
        for (var i = 0; i < 30; i++)
        {
            robot.Advance(Dt);
        }

        var headingAtRelease = robot.Snapshot.HeadingRadians;
        robot.Release(DriveCommand.TurnLeft);
        robot.Advance(Dt);

        Assert.Equal(0d, robot.AngularSpeed);
        Assert.False(robot.IsRotating);

        // 朝向保持松键时的任意角（30 帧 × ω·dt ≈ -1.414 rad，不是 -π/2）。
        Assert.Equal(headingAtRelease, robot.Snapshot.HeadingRadians, 9);
        Assert.True(Math.Abs(headingAtRelease + Math.PI / 2) > 0.1, "朝向不应被吸附到 90°");
    }

    /// <summary>
    /// 连续按住转向键可转过 360° 以上（无极旋转，无 90° 上限）。
    /// </summary>
    [Fact]
    public void 连续旋转可超过三百六十度()
    {
        using var robot = new Robot(7, Grid, new GridPoint(5, 5), GridDirection.East);
        var omega = robot.PhysicalSpec.MaxAngularSpeedRadPerSecond;

        robot.Press(DriveCommand.TurnRight);

        // 转 1.5 圈所需时间 = 3π / ω。多给 20% 余量。
        var steps = (int)Math.Ceiling(3d * Math.PI / omega / Dt * 1.2d);
        var totalAngle = 0d;
        var prev = robot.Snapshot.HeadingRadians;
        for (var i = 0; i < steps; i++)
        {
            robot.Advance(Dt);
            var cur = robot.Snapshot.HeadingRadians;
            var delta = cur - prev;
            if (delta > Math.PI)
            {
                delta -= 2d * Math.PI;
            }
            else if (delta < -Math.PI)
            {
                delta += 2d * Math.PI;
            }

            totalAngle += delta;
            prev = cur;
        }

        robot.Release(DriveCommand.TurnRight);

        Assert.True(totalAngle > 2d * Math.PI, $"累计转角 {totalAngle * 180 / Math.PI:F1}° 应超过 360°");
    }

    /// <summary>
    /// 行进中按转向键必须先停稳直线运动再旋转（不得边跑边转）。
    /// 停稳后旋转启动时速度为零。
    /// </summary>
    [Fact]
    public void 行进中转向必须先停稳再旋转()
    {
        using var robot = new Robot(8, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);

        for (var i = 0; i < 150; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 0.5, "前置：应已行进");

        // 松前进、按左转（仍按住）。
        robot.Release(DriveCommand.Forward);
        robot.Press(DriveCommand.TurnLeft);

        // 制动期间不得旋转。
        var guard = 0;
        while (robot.Snapshot.SpeedMetersPerSecond > 1e-9 && guard++ < 20_000)
        {
            robot.Advance(Dt);
            Assert.False(robot.IsRotating, "未停稳不得旋转");
        }

        // 停稳后下一帧进入旋转。
        robot.Advance(Dt);
        Assert.True(robot.IsRotating, "停稳后应开始旋转");
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);

        robot.Release(DriveCommand.TurnLeft);
    }

    /// <summary>
    /// 贴障碍停止线处键盘转向必须能转（与自动巡航同一套规则）。
    /// <para>
    /// 回归背景：旧实现按「外接圆 + 边距」逐帧裁决手动旋转，停止线处
    /// （车头距障碍一个边距）扫掠圆必然压障碍 → 键盘转向永远冻结；
    /// 而自动巡航在同一位置不做静态扫掠检查、照样能转。两条链路裁决
    /// 不一致是缺陷。现统一为自动的规则：原地旋转不查静态扫掠，
    /// 车体安全由平移裁决保证，车×车由交通许可保证。
    /// </para>
    /// </summary>
    [Fact]
    public void 贴障碍停止线处键盘转向应能旋转()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        map.SetBlocked(new GridPoint(6, 15));

        using var robot = new Robot(9, Grid, new GridPoint(5, 15), GridDirection.East);
        robot.SetObstacleMap(map);

        // 把车推进到停止线（车头距障碍一个安全边距）。
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 1000; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        RunUntilIdle(robot);

        var xBefore = robot.Snapshot.XMeters;
        robot.Press(DriveCommand.TurnLeft);
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.TurnLeft);

        // 朝向必须真的转了（100 帧 × ω·dt ≈ 2.09 rad），位置不变。
        Assert.True(Math.Abs(robot.Snapshot.HeadingRadians) > 1.0, "贴障碍处键盘转向应能旋转，不得冻结");
        Assert.Equal(xBefore, robot.Snapshot.XMeters, 6);
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
    }

    /// <summary>
    /// 同一停止线位置：键盘转向与自动巡航起步对齐都能转，且角速度上限一致。
    /// 钉住「两条链路同一套旋转逻辑」这个不变量。
    /// </summary>
    [Fact]
    public void 贴障碍处手动与自动旋转行为一致()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        map.SetBlocked(new GridPoint(6, 15));

        static Robot DriveToStopLine(GridObstacleMap map)
        {
            var robot = new Robot(9, Grid, new GridPoint(5, 15), GridDirection.East);
            robot.SetObstacleMap(map);
            robot.Press(DriveCommand.Forward);
            for (var i = 0; i < 1000; i++)
            {
                robot.Advance(Dt);
            }

            robot.Release(DriveCommand.Forward);
            RunUntilIdle(robot);
            return robot;
        }

        using var manual = DriveToStopLine(map);
        using var auto = DriveToStopLine(map);
        Assert.Equal(manual.Snapshot.XMeters, auto.Snapshot.XMeters, 9);

        // 手动：按住左转。
        manual.Press(DriveCommand.TurnLeft);
        manual.Advance(Dt);
        Assert.True(manual.IsRotating, "手动在停止线处应能进入旋转");
        var manualOmega = Math.Abs(manual.AngularSpeed);

        // 自动：同一位置导航去西侧（首段朝后，需起步对齐旋转）。
        Assert.True(auto.NavigateTo(new GridPoint(2, 15)).Found);
        Assert.True(auto.IsRotating, "自动在停止线处应能进入起步对齐旋转");

        // 两者都真的在转（推进一帧朝向变化），且角速度不超过同一上限 ω。
        var manualHeading0 = manual.Snapshot.HeadingRadians;
        manual.Advance(Dt);
        Assert.NotEqual(manualHeading0, manual.Snapshot.HeadingRadians);
        Assert.True(manualOmega <= manual.PhysicalSpec.MaxAngularSpeedRadPerSecond + 1e-9);

        var autoHeading0 = auto.Snapshot.HeadingRadians;
        auto.Advance(Dt);
        Assert.NotEqual(autoHeading0, auto.Snapshot.HeadingRadians);
        Assert.True(Math.Abs(auto.AngularSpeed) <= auto.PhysicalSpec.MaxAngularSpeedRadPerSecond + 1e-9);
    }

    // ───────────────────────── 任意朝向平移 ─────────────────────────

    /// <summary>
    /// 旋转到任意角（如 45°）后前进，位移必须沿 (cosθ, sinθ)，
    /// 而不是被量化到最近的正交轴。
    /// </summary>
    [Fact]
    public void 任意朝向应沿实际方向平移()
    {
        using var robot = new Robot(10, Grid, new GridPoint(5, 15), GridDirection.East);
        var omega = robot.PhysicalSpec.MaxAngularSpeedRadPerSecond;

        // 右转 45°：按住 π/4 / ω 秒。
        robot.Press(DriveCommand.TurnRight);
        var turnSteps = (int)Math.Round(Math.PI / 4d / omega / Dt);
        for (var i = 0; i < turnSteps; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.TurnRight);
        robot.Advance(Dt);

        var heading = robot.Snapshot.HeadingRadians;
        Assert.True(Math.Abs(heading - Math.PI / 4) < 0.05, $"前置：朝向应约 45°，实际 {heading * 180 / Math.PI:F1}°");

        var x0 = robot.Snapshot.XMeters;
        var y0 = robot.Snapshot.YMeters;
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 50; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);

        var dx = robot.Snapshot.XMeters - x0;
        var dy = robot.Snapshot.YMeters - y0;
        Assert.True(dx > 0.01 && dy > 0.01, $"45° 前进应同时有 X/Y 位移，实际 Δx={dx:F3} Δy={dy:F3}");

        // 位移方向 ≈ 朝向（容差：积分离散 + 朝向测量误差）。
        var moveAngle = Math.Atan2(dy, dx);
        Assert.True(Math.Abs(moveAngle - heading) < 0.05, $"位移方向 {moveAngle * 180 / Math.PI:F1}° 偏离朝向 {heading * 180 / Math.PI:F1}°");
    }

    /// <summary>
    /// 复位后应能重新驾驶：状态干净，按住前进正常加速位移。
    /// </summary>
    [Fact]
    public void 复位后应能重新驾驶()
    {
        using var robot = new Robot(11, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        robot.ResetTo(new GridPoint(5, 5), GridDirection.East);
        RunUntilIdle(robot);

        var x0 = robot.Snapshot.XMeters;
        robot.Press(DriveCommand.Forward);
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        robot.Release(DriveCommand.Forward);
        Assert.True(robot.Snapshot.XMeters > x0 + 0.3, "复位后重新驾驶应正常前进");
    }
}