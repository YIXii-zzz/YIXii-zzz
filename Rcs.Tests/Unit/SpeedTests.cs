using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 速度相关的行为验证。
/// <para>
/// 全部通过公开 API 驱动真实实现，不复制一份等价逻辑来"验证"。
/// 每个用例只推进固定 10 ms 步长，因此结果与机器快慢无关，可在任意机器上复现。
/// </para>
/// </summary>
public sealed class SpeedTests
{
    /// <summary>地图规格：30×30 格，每格 0.55 m。整个测试类共用。</summary>
    private static readonly GridDefinition Grid = GridDefinition.Default;

    /// <summary>仿真步长，与 <see cref="Robot.SimulationStepSeconds"/> 保持一致。</summary>
    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>
    /// 默认巡航速度应为 1.5 m/s（用户指定，回到课题参考值）。
    /// <para>
    /// <b>演进过程（每次都有理由，不是随手改）：</b>
    /// </para>
    /// <list type="number">
    ///   <item>1.5 m/s：课题参考值。</item>
    ///   <item>3.0 m/s（配加速度 6.0）：交互提速，但加速过程一闪而过。</item>
    ///   <item>5.0 m/s（配加速度 1.0/2.0）：拉长三段曲线便于演示。</item>
    ///   <item>1.5 m/s（配加速度 1.5）：用户指定回到参考值；起步 1 s、
    ///         制动距离 0.75 m，三段曲线仍肉眼可辨。</item>
    /// </list>
    /// <para>
    /// 断言保留硬编码的理由：默认值直接决定用户第一眼的观感，
    /// 改它应当是有意识的设计决定，而不是重构的副作用。
    /// </para>
    /// </summary>
    [Fact]
    public void 默认巡航速度应为1点5米每秒()
    {
        Assert.Equal(1.5d, Robot.DefaultMaxSpeed);
    }

    /// <summary>
    /// 默认加速度应为 1.5 m/s²（演进 1.0 → 2.0 → 1.5，用户指定）。
    /// <para>
    /// 与速度 1.5 配合：起步耗时 <c>v/a = 1 s</c>，制动距离 <c>v²/(2a) = 0.75 m</c>。
    /// 加速段、匀速段、减速段仍各占足够长的帧数，运动学过程可被观察。
    /// </para>
    /// </summary>
    [Fact]
    public void 默认加速度应为1点5米每二次方秒()
    {
        Assert.Equal(1.5d, Robot.DefaultAcceleration);
    }

    [Fact]
    public void 无阻力时应精确加速到设定上限而不会超速()
    {
        // 直线跑 20 格 = 11 m，足够长到能跑出匀速段。
        using var robot = new Robot(1, Grid, new GridPoint(0, 0));
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(20, 0)));

        var peak = 0d;
        for (var i = 0; i < 1200 && robot.Advance(Dt); i++)
        {
            peak = Math.Max(peak, robot.Snapshot.SpeedMetersPerSecond);
        }

        // 峰值必须正好等于上限：既不能超过（超速说明限速没生效），
        // 也不能明显低于（说明根本没跑到匀速段，用例本身失去意义）。
        Assert.Equal(1.5d, peak, precision: 9);
    }

    [Fact]
    public void 运行途中下调上限速度应立即生效()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 0));
        robot.MaxSpeed = 3.0;
        robot.Acceleration = 1.0;
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(28, 0)));

        // 先跑到 3 m/s。
        RunFor(robot, 400);
        Assert.Equal(3.0d, robot.Snapshot.SpeedMetersPerSecond, precision: 6);

        // 途中把上限压到 1.0，随后速度必须收敛到新上限。
        robot.MaxSpeed = 1.0;
        RunFor(robot, 400);

        Assert.Equal(1.0d, robot.Snapshot.SpeedMetersPerSecond, precision: 6);
    }

    [Fact]
    public void 运行途中上调上限速度也应生效()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 0));
        robot.MaxSpeed = 0.5;
        robot.Acceleration = 1.0;
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(28, 0)));

        RunFor(robot, 300);
        Assert.Equal(0.5d, robot.Snapshot.SpeedMetersPerSecond, precision: 6);

        robot.MaxSpeed = 2.5;
        RunFor(robot, 400);

        Assert.Equal(2.5d, robot.Snapshot.SpeedMetersPerSecond, precision: 6);
    }

    [Fact]
    public void 到达终点后速度必须归零()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 0));
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(5, 0)));

        RunUntilIdle(robot);

        Assert.True(robot.Arrived);
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond, precision: 9);
        Assert.False(robot.IsMoving);
    }

    [Fact]
    public void 上限速度越高全程耗时越短()
    {
        var slow = DurationFor(Grid, maxSpeed: 0.5, acceleration: 1.0, cells: 10);
        var medium = DurationFor(Grid, maxSpeed: 1.5, acceleration: 1.0, cells: 10);
        var fast = DurationFor(Grid, maxSpeed: 3.0, acceleration: 1.0, cells: 10);

        // 严格单调：这是"限速真的接进了积分"最直接的证据。
        Assert.True(medium < slow, $"1.5 m/s 应快于 0.5 m/s，实际 {medium:F3}s vs {slow:F3}s");
        Assert.True(fast < medium, $"3.0 m/s 应快于 1.5 m/s，实际 {fast:F3}s vs {medium:F3}s");
    }

    [Fact]
    public void 上限速度为0应允许原地不动而不是崩溃()
    {
        // 实现用 Math.Max(0d, value) 钳制，所以 0 是合法值（含义：禁止移动），
        // 而不是被抬成极小正数。这一点与 Acceleration 不同，后者才有 1e-4 的下限。
        using var robot = new Robot(1, Grid, new GridPoint(0, 0));

        robot.MaxSpeed = 0;
        Assert.Equal(0d, robot.MaxSpeed);

        robot.MaxSpeed = -5;
        Assert.Equal(0d, robot.MaxSpeed);
    }

    /// <summary>推进固定步数。</summary>
    private static void RunFor(Robot robot, int steps)
    {
        for (var i = 0; i < steps; i++)
        {
            robot.Advance(Dt);
        }
    }

    /// <summary>推进到运动结束，带步数上限防止死循环。</summary>
    private static void RunUntilIdle(Robot robot, int maxSteps = 100_000)
    {
        for (var i = 0; i < maxSteps && robot.Advance(Dt); i++)
        {
        }
    }

    /// <summary>测一条直线路径的全程耗时（秒）。</summary>
    private static double DurationFor(GridDefinition grid, double maxSpeed, double acceleration, int cells)
    {
        using var robot = new Robot(99, grid, new GridPoint(0, 0));
        robot.MaxSpeed = maxSpeed;
        robot.Acceleration = acceleration;
        robot.SetRoute(GridRoutePlanner.Plan(new GridPoint(0, 0), new GridPoint(cells, 0)));

        var ticks = 0;
        while (robot.Advance(Dt) && ticks++ < 300_000)
        {
        }

        return ticks * Dt;
    }
}
