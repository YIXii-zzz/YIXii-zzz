using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 加速度相关的物理正确性验证。
/// <para>
/// 这里刻意把"理论公式"和"实现结果"都写进断言：
/// 例如匀加速第一阶段的速度必须是 <c>a·dt</c>、走完 <c>v/a</c> 秒后必须恰好达到上限。
/// 只断言"变快了"太弱 —— 那样即使加速度完全没起作用、只是参数被读了一次，
/// 也可能碰巧通过。有了理论值才能锁住数值本身。
/// </para>
/// </summary>
public sealed class AccelerationTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    [Fact]
    public void 首步速度应等于加速度乘步长()
    {
        // 匀加速定义：v = a·t。第一步 t = dt，所以 v 必须正好是 a·dt。
        var step = RobotKinematics.Step(speed: 0, remaining: 100, maxSpeed: 1.5, acceleration: 1.0, dt: Dt);

        Assert.Equal(0.01d, step.Speed, precision: 12);

        // 位移是「新速度 × dt」，不是「加速度 × dt」。
        // 这一点很容易看错：0.01 m/s × 0.01 s = 0.0001 m。
        Assert.Equal(0.0001d, step.Traveled, precision: 12);
    }

    [Fact]
    public void 从零加速到上限所需时间应等于上限除以加速度()
    {
        // 理论：v = a·t  ⇒  t = v/a = 1.5 / 1.0 = 1.5 s = 150 步。
        const double acceleration = 1.0;
        const double maxSpeed = 1.5;

        var speed = 0d;
        var steps = 0;
        while (speed < maxSpeed - 1e-12 && steps < 10_000)
        {
            speed = RobotKinematics.Step(speed, 100, maxSpeed, acceleration, Dt).Speed;
            steps++;
        }

        Assert.Equal((int)(maxSpeed / acceleration / Dt), steps);
        Assert.Equal(maxSpeed, speed, precision: 9);
    }

    [Fact]
    public void 不同加速度达到上限的时间应与其倒数成正比()
    {
        // 理论：t = v/a。所以 a 翻倍，t 减半。
        static int StepsToTopSpeed(double acceleration)
        {
            var speed = 0d;
            var steps = 0;
            while (speed < 1.5 - 1e-12 && steps < 100_000)
            {
                speed = RobotKinematics.Step(speed, 1000, 1.5, acceleration, Dt).Speed;
                steps++;
            }

            return steps;
        }

        var slow = StepsToTopSpeed(0.5);
        var medium = StepsToTopSpeed(1.0);
        var fast = StepsToTopSpeed(2.0);

        Assert.Equal(2 * medium, slow);
        Assert.Equal(medium / 2, fast);
    }

    [Fact]
    public void 加速度越大同一段路的全程耗时越短()
    {
        var relax = DurationFor(acceleration: 0.5);
        var normal = DurationFor(acceleration: 1.0);
        var brisk = DurationFor(acceleration: 2.0);

        Assert.True(normal < relax, $"1.0 应快于 0.5，实际 {normal:F3}s vs {relax:F3}s");
        Assert.True(brisk < normal, $"2.0 应快于 1.0，实际 {brisk:F3}s vs {normal:F3}s");
    }

    [Fact]
    public void 有限距离内不应跑满上限而应提前减速()
    {
        // 2 格 = 1.1 m 太短，跑不到 1.5 m/s 就该开始减速。
        using var robot = new Robot(1, Grid, new GridPoint(0, 0));
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(2, 0)));

        var peak = 0d;
        for (var i = 0; i < 10_000 && robot.Advance(Dt); i++)
        {
            peak = Math.Max(peak, robot.Snapshot.SpeedMetersPerSecond);
        }

        // 关键性质：它没有跑满上限，说明制动距离约束真的生效了。
        Assert.True(peak < 1.5, $"峰值 {peak:F4} 应低于上限 1.5，否则这段路没体现“提前减速”");

        // 同时也不能低到离谱：全程 1.1 m、加速度 1 m/s²，量级上应当在 1 m/s 附近。
        // 容差吸收离散积分误差，但不做精确公式断言 —— 见下方注释。
        //
        // 为何不写成 sqrt(a·d/2) ≈ 0.742？因为 Step 的制动约束是
        // sqrt(2·a·remaining)，其中 remaining 是**剩余**距离。
        // 这使实际峰值高于对称三角形曲线的连续解（实测 1.05）。
        // 断言应描述实现的真实行为，而不是一个更漂亮却不存在的公式。
        Assert.InRange(peak, 0.9, 1.2);
    }

    [Fact]
    public void 减速段必须精确停在终点不得超调()
    {
        // 从高于上限的速度冲进终点，制动距离约束必须把它刹住。
        foreach (var entrySpeed in new[] { 0.5d, 1.0d, 1.5d, 3.0d })
        {
            const double distance = 10d;
            var traveled = 0d;
            var speed = entrySpeed;

            for (var i = 0; i < 100_000 && traveled < distance; i++)
            {
                var step = RobotKinematics.Step(speed, distance - traveled, maxSpeed: 100, acceleration: 1.0, dt: Dt);
                speed = step.Speed;
                traveled += step.Traveled;
            }

            Assert.True(traveled <= distance + 1e-9, $"从 {entrySpeed} 起步超调了：{traveled:F6} > {distance}");
            Assert.Equal(distance, traveled, precision: 6);
        }
    }

    [Fact]
    public void 加速度非法值应被钳住而不是崩溃()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 0));

        robot.Acceleration = 0;
        Assert.True(robot.Acceleration > 0, "加速度为 0 时应被钳成正数，否则永远起不了步");

        robot.Acceleration = -3;
        Assert.True(robot.Acceleration > 0, "负加速度应被钳成正数");
    }

    [Fact]
    public void 加速度足够大时应表现为瞬时到达上限()
    {
        // 循环往复模式关闭制动时，速度只受加速度与上限约束。
        // 给一个极大的加速度，应当一步就逼近上限，而不是逐渐爬升。
        var step = RobotKinematics.Step(
            speed: 0,
            remaining: 1000,
            maxSpeed: 1.5,
            acceleration: 1e6,
            dt: Dt,
            brakeAtEnd: false);

        Assert.Equal(1.5d, step.Speed, precision: 9);
    }

    /// <summary>10 格直线（5.5 m），只改加速度，其余固定。</summary>
    private static double DurationFor(double acceleration)
    {
        using var robot = new Robot(99, Grid, new GridPoint(0, 0));
        robot.MaxSpeed = 1.5;
        robot.Acceleration = acceleration;
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(10, 0)));

        var ticks = 0;
        while (robot.Advance(Dt) && ticks++ < 300_000)
        {
        }

        return ticks * Dt;
    }
}
