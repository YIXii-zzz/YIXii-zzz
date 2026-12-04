using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 转向运动学的验证：证明「零秒转弯」已被彻底消除。
/// <para>
/// 改造前的行为是：路径折线方向一变，朝向立刻跟上——机器人可以在 0 秒内完成 90° 转弯。
/// 物理世界里没有任何机构能做到这件事。这些测试把真实动作序列钉死：
/// 减速停车 → 原地旋转（线速度为 0、位置不变）→ 重新加速。
/// </para>
/// </summary>
public sealed class RotationTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>构造一条「向东走三格，然后向北走两格」的 L 形路径。</summary>
    private static Robot CreateLRobot()
    {
        var robot = new Robot(1, Grid, new GridPoint(0, 29), GridDirection.East);
        robot.SetRoute(new[]
        {
            new GridPoint(1, 29),
            new GridPoint(2, 29),
            new GridPoint(3, 29),
            new GridPoint(3, 28),
            new GridPoint(3, 27),
        });

        return robot;
    }

    /// <summary>推进到指定阶段，返回经过的步数；超时返回 -1。</summary>
    private static int AdvanceUntilPhase(Robot robot, CruisePhase phase, int maxTicks = 10_000)
    {
        for (var i = 0; i < maxTicks; i++)
        {
            if (robot.Phase == phase)
            {
                return i;
            }

            robot.Advance(Dt);
        }

        return robot.Phase == phase ? maxTicks : -1;
    }

    // ───────────────────────────── 核心行为 ─────────────────────────────

    [Fact]
    public void 拐弯时必须先进入旋转阶段而不是瞬间转向()
    {
        using var robot = CreateLRobot();

        var ticks = AdvanceUntilPhase(robot, CruisePhase.Rotating);
        Assert.True(ticks > 0, $"应当进入旋转阶段，实际阶段恒为 {robot.Phase}");

        // 进入旋转时朝向仍是原方向（正东，0 rad），尚未转过去。
        Assert.Equal(0d, robot.Snapshot.HeadingRadians, 6);
    }

    [Fact]
    public void 旋转期间线速度必须严格为零()
    {
        using var robot = CreateLRobot();

        Assert.True(AdvanceUntilPhase(robot, CruisePhase.Rotating) > 0);

        var samples = 0;
        while (robot.Phase == CruisePhase.Rotating && samples < 10_000)
        {
            Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
            robot.Advance(Dt);
            samples++;
        }

        Assert.True(samples > 50, $"旋转步数 {samples} 太少，可能仍在瞬间转向");
    }

    [Fact]
    public void 旋转期间位置必须完全不变()
    {
        using var robot = CreateLRobot();

        Assert.True(AdvanceUntilPhase(robot, CruisePhase.Rotating) > 0);

        var x0 = robot.Snapshot.XMeters;
        var y0 = robot.Snapshot.YMeters;

        // 旋转发生在 (3,29) 的格心：(3+0.5)*0.55 = 1.925，(29+0.5)*0.55 = 16.225
        Assert.Equal(1.925d, x0, 4);
        Assert.Equal(16.225d, y0, 4);

        while (robot.Phase == CruisePhase.Rotating)
        {
            robot.Advance(Dt);

            // 旋转中位置一个微米都不能动。
            Assert.Equal(x0, robot.Snapshot.XMeters, 9);
            Assert.Equal(y0, robot.Snapshot.YMeters, 9);
        }
    }

    [Fact]
    public void 九十度转弯的旋转耗时应接近理论值()
    {
        using var robot = CreateLRobot();

        Assert.True(AdvanceUntilPhase(robot, CruisePhase.Rotating) > 0);

        var rotationTicks = 0;
        while (robot.Phase == CruisePhase.Rotating && rotationTicks < 10_000)
        {
            robot.Advance(Dt);
            rotationTicks++;
        }

        var seconds = rotationTicks * Dt;

        // 理论值从规格算（现在是 540°/s、1080°/s² → 0.577 s），不写死。
        var expected = robot.PhysicalSpec.RotationTimeSeconds(Math.PI / 2);

        // 容差取“理论值 ±1 个仿真步长 + 10%”。
        //
        // 【为何不再用 ±0.15 s 的固定容差】那个数字是配合旧参数（1.5 s）定的，
        // 相当 10%。角速度调大后理论值降到 0.577 s，而离散积分的固有误差
        // （最后一帧被截断、浮点累积多走一两步）并**不会**随参数一起缩小，
        // 固定 ±0.15 s 就变成 ±26%，断言形同虚设。按比例 + 一步长重新定，
        // 既保留了对“没真的转向”的敏感，又不会因参数调整而假失败。
        var tolerance = Math.Max(Dt, expected * 0.1d);
        Assert.InRange(seconds, expected - tolerance, expected + tolerance);
    }

    [Fact]
    public void 旋转后朝向应精确对齐到北()
    {
        using var robot = CreateLRobot();

        Assert.True(AdvanceUntilPhase(robot, CruisePhase.Rotating) > 0);
        AdvanceUntilPhase(robot, CruisePhase.Driving, 10_000);

        // 北 = -π/2。必须精确吸附，不能留 1e-16 的残余。
        Assert.Equal(-Math.PI / 2d, robot.Snapshot.HeadingRadians, 12);
    }

    [Fact]
    public void 旋转结束后必须从零速重新加速()
    {
        using var robot = CreateLRobot();

        Assert.True(AdvanceUntilPhase(robot, CruisePhase.Rotating) > 0);
        AdvanceUntilPhase(robot, CruisePhase.Driving, 10_000);

        // 刚回到行驶态时速度应当是 0（或极小），而不是保持转弯前的高速。
        var speedAfterRotation = Math.Abs(robot.Snapshot.SpeedMetersPerSecond);
        Assert.True(speedAfterRotation < 0.3d, $"旋转结束后速度 {speedAfterRotation} 应接近 0");

        // 再走几步，速度必须单调上升（重新起步）。
        var previous = speedAfterRotation;
        var rises = 0;
        for (var i = 0; i < 20; i++)
        {
            robot.Advance(Dt);
            var current = Math.Abs(robot.Snapshot.SpeedMetersPerSecond);
            if (current > previous + 1e-9)
            {
                rises++;
            }

            previous = current;
        }

        Assert.True(rises >= 15, $"只有 {rises}/20 步在加速，说明没有重新起步");
    }

    [Fact]
    public void 朝向在旋转过程中应单调变化且不跳变()
    {
        using var robot = CreateLRobot();

        Assert.True(AdvanceUntilPhase(robot, CruisePhase.Rotating) > 0);

        var previous = robot.Snapshot.HeadingRadians;
        var decreases = 0;
        var maxStep = 0d;

        while (robot.Phase == CruisePhase.Rotating)
        {
            robot.Advance(Dt);
            var current = robot.Snapshot.HeadingRadians;
            var delta = current - previous;

            if (delta < -1e-12)
            {
                decreases++;
            }

            maxStep = Math.Max(maxStep, Math.Abs(delta));
            previous = current;
        }

        // 从 0° 转到 -90°：全程朝负方向单调变化。
        Assert.True(decreases > 5, $"只有 {decreases} 步在朝负方向转，方向不一致");

        // 单步最大角度变化必须远小于 90°：上限 = ω × dt × 3 倍余量。
        //
        // 【为何不再写死 3°】那个值对应 ω=90°/s、dt=10ms（0.9°/步）。
        // 角速度调到 540°/s 后单步就是 5.4°，固定 3° 必然假失败——
        // 而且它本来就不该是个固定角度：正确的判据是“单步不超过
        // 一个时间步该转的量”，这才与参数无关。
        var spec = robot.PhysicalSpec;
        var perStepLimit = spec.MaxAngularSpeedRadPerSecond * Dt * 3d;

        // 同时保底：无论如何单步不得跨过半个 90°（那才是真正的“跳变”）。
        var absoluteLimit = Math.PI / 4d;
        var limit = Math.Min(perStepLimit, absoluteLimit);

        Assert.True(maxStep < limit, $"单步转了 {maxStep * 180 / Math.PI:F3}°，超过上限 {limit * 180 / Math.PI:F3}°，疑似跳变");
    }

    [Fact]
    public void 结束后阶段应为已完成且停在目标格心()
    {
        using var robot = CreateLRobot();

        for (var i = 0; i < 5000 && robot.Phase != CruisePhase.Finished; i++)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(CruisePhase.Finished, robot.Phase);

        // 终点 (3,27) 格心 = (1.925, 15.125)
        Assert.Equal(1.925d, robot.Snapshot.XMeters, 4);
        Assert.Equal(15.125d, robot.Snapshot.YMeters, 4);
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);
    }

    [Fact]
    public void 直线路径不应产生任何旋转阶段()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 29), GridDirection.East);
        robot.SetRoute(new[] { new GridPoint(1, 29), new GridPoint(2, 29), new GridPoint(3, 29) });

        var sawRotation = false;
        for (var i = 0; i < 3000 && robot.Phase != CruisePhase.Finished; i++)
        {
            if (robot.Phase == CruisePhase.Rotating)
            {
                sawRotation = true;
            }

            robot.Advance(Dt);
        }

        Assert.False(sawRotation, "纯直线路径不需要转弯，不应进入旋转阶段");
        Assert.Equal(CruisePhase.Finished, robot.Phase);
    }

    [Fact]
    public void 零长度路段应被去重而不能卡死机器人()
    {
        // 机器人正停在格心时，若路点首项与当前位置重合，会产生零长度路段。
        // 改造中出现过这个 bug：零长度路段让「段末 = 当前位置」恒成立，
        // 转弯判定反复触发，机器人永远走不动。这里用超时断言守住。
        using var robot = new Robot(1, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.SetRoute(new[] { new GridPoint(5, 5), new GridPoint(6, 5), new GridPoint(7, 5) });

        var ticks = 0;
        while (robot.Phase != CruisePhase.Finished && ticks < 5000)
        {
            robot.Advance(Dt);
            ticks++;
        }

        Assert.Equal(CruisePhase.Finished, robot.Phase);

        // 应当走到 (7,5) 格心 = (4.125, 3.025)
        Assert.Equal(4.125d, robot.Snapshot.XMeters, 4);
        Assert.Equal(3.025d, robot.Snapshot.YMeters, 4);
    }

    [Fact]
    public void 两次拐弯应产生两段独立的旋转()
    {
        // U 形：东 → 北 → 西，两次 90° 转弯。
        using var robot = new Robot(1, Grid, new GridPoint(0, 29), GridDirection.East);
        robot.SetRoute(new[]
        {
            new GridPoint(1, 29),
            new GridPoint(2, 29),
            new GridPoint(2, 28),
            new GridPoint(1, 28),
        });

        var rotationSegments = 0;
        var wasRotating = false;

        for (var i = 0; i < 10_000 && robot.Phase != CruisePhase.Finished; i++)
        {
            var rotating = robot.Phase == CruisePhase.Rotating;
            if (rotating && !wasRotating)
            {
                rotationSegments++;
            }

            wasRotating = rotating;
            robot.Advance(Dt);
        }

        Assert.Equal(CruisePhase.Finished, robot.Phase);
        Assert.Equal(2, rotationSegments);
    }

    [Fact]
    public void 总耗时必须显著长于纯行驶的理论值()
    {
        using var robot = CreateLRobot();

        var ticks = 0;
        while (robot.Phase != CruisePhase.Finished && ticks < 10_000)
        {
            robot.Advance(Dt);
            ticks++;
        }

        var total = ticks * Dt;

        // 【为何不再写死 4.5 / 8】那两个秒数是旧参数（v=1.5, ω=90°/s）下的实测值。
        // 参数调快后总耗时自然缩短，固定阈值只会变成“参数一动就红”。
        //
        // 改成按物理量推导下界：两次转弯的旋转时间 + 纯行驶时间。
        // 只要实耗明显超过它，就证明“转弯确实执行了”。
        var spec = robot.PhysicalSpec;
        var rotationTotal = 2d * spec.RotationTimeSeconds(Math.PI / 2);

        // 纯行驶耗时下界：路径总长 / v_max（不可能比全程满速更快）。
        var routeMeters = 5d * Grid.CellMeters;
        var pureDrivingLowerBound = routeMeters / robot.MaxSpeed;

        // 下界 = 纯行驶 + 两次旋转，再打 8 折容忍离散积分与提前到点的误差。
        var lowerBound = (pureDrivingLowerBound + rotationTotal) * 0.8d;

        Assert.True(total > lowerBound, $"总耗时 {total:F2}s 太短（下界 {lowerBound:F2}s），转弯可能没有真正执行");

        // 上限防死循环被误判为通过：给到下界的 4 倍足够宽松。
        var upperBound = Math.Max(lowerBound * 4d, 1d);
        Assert.True(total < upperBound, $"总耗时 {total:F2}s 过长（上限 {upperBound:F2}s），可能存在多余的动作");
    }

    // ─────────────────────── 旋转运动学的纯函数验证 ───────────────────────

    [Fact]
    public void 旋转推进的纯函数应在零角度时立即完成()
    {
        var step = RotationKinematics.Step(0d, 0d, Math.PI / 2, Math.PI, Dt);

        Assert.True(step.Done);
        Assert.Equal(0d, step.RotatedRadians);
    }

    [Fact]
    public void 旋转推进的纯函数单步角度不应超过角速度上限乘步长()
    {
        var maxAngular = Math.PI / 2;
        var step = RotationKinematics.Step(0d, Math.PI, maxAngular, Math.PI, Dt);

        // 从静止起步，单步最多转 α·dt² = π × 0.0001 ≈ 3.14e-4 rad
        Assert.True(Math.Abs(step.RotatedRadians) < maxAngular * Dt);
    }

    [Fact]
    public void 旋转推进的纯函数应精确停在目标角度而不超调()
    {
        var maxAngular = Math.PI / 2;
        var acceleration = Math.PI;
        var remaining = Math.PI / 2;
        var angularSpeed = 0d;
        var totalRotated = 0d;

        for (var i = 0; i < 1000 && Math.Abs(remaining) > 1e-12; i++)
        {
            var step = RotationKinematics.Step(angularSpeed, remaining, maxAngular, acceleration, Dt);
            angularSpeed = step.AngularSpeed;
            remaining -= step.RotatedRadians;
            totalRotated += step.RotatedRadians;
        }

        // 累计转过的角度必须恰好等于目标（允许极小的浮点误差），绝不能超调。
        Assert.Equal(Math.PI / 2d, totalRotated, 6);
        Assert.True(Math.Abs(remaining) < 1e-6);
    }

    [Fact]
    public void 静止时不应产生旋转()
    {
        using var robot = new Robot(1, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.SetRoute(new[] { new GridPoint(6, 5) });

        for (var i = 0; i < 2000 && robot.Phase != CruisePhase.Finished; i++)
        {
            robot.Advance(Dt);
        }

        // 目标是正东一格，朝向本来就对，不应跑出任何旋转。
        Assert.Equal(0d, robot.Snapshot.HeadingRadians, 12);
    }
}
