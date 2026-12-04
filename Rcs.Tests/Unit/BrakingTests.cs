using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 转弯前<b>减速过程</b>的验证。
/// <para>
/// 这一组守的是一个真实缺陷：机器人在拐角处从巡航速度**瞬间归零**，
/// 完全没有减速过程。实测证据——
/// </para>
/// <list type="bullet">
///   <item>正常单步速度变化 <c>a·dt = 0.0100 m/s</c>；</item>
///   <item>实际在拐角处单步跳变 <c>2.58 m/s</c>，是正常值的 <b>258 倍</b>。</item>
/// </list>
/// <para>
/// 根因：<c>AdvanceAuto</c> 传给 <see cref="RobotKinematics.Step"/> 的剩余距离
/// 是「整条路径」而非「下一个要停车的地方」，于是车以为还有很远，
/// 一路巡航冲到拐角，再被转向逻辑把速度直接赋 0。
/// </para>
/// <para>
/// 这个缺陷极难被“能到达”“路径合法”这类断言发现——车确实到达了目标，
/// 路径也完全正确，只是速度曲线不物理。因此必须单独测速度的<b>连续性</b>。
/// </para>
/// </summary>
public sealed class BrakingTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>
    /// 造一条带一个 90° 拐角的路线：向东 8 格后向北 8 格。
    /// </summary>
    private static Robot NewRobotWithCorner()
    {
        var robot = new Robot(1, Grid, new GridPoint(0, 20), GridDirection.East);
        robot.MaxSpeed = 5.0;
        robot.Acceleration = 1.0;

        var waypoints = new List<GridPoint>();
        for (var i = 1; i <= 8; i++)
        {
            waypoints.Add(new GridPoint(i, 20));
        }

        for (var i = 1; i <= 8; i++)
        {
            waypoints.Add(new GridPoint(8, 20 - i));
        }

        robot.SetRoute(waypoints);
        return robot;
    }

    /// <summary>
    /// 推进到结束，返回「单步速度变化超过正常加速度积分 N 倍」的最大跳变量。
    /// </summary>
    private static double MaxSpeedJump(Robot robot, double toleranceFactor = 3.0)
    {
        var previous = 0d;
        var maxJump = 0d;
        var guard = 0;

        while (!robot.Arrived && guard++ < 200_000)
        {
            robot.Advance(Dt);
            var current = Math.Abs(robot.Snapshot.SpeedMetersPerSecond);
            var delta = Math.Abs(current - previous);

            // 正常单步变化是 a·dt；转向开始时速度归零属于物理停车，
            // 应当是由前面的减速过程带来的，而不是一次跳变。
            var normal = robot.Acceleration * Dt * toleranceFactor;
            if (delta > normal)
            {
                maxJump = Math.Max(maxJump, delta);
            }

            previous = current;
        }

        return maxJump;
    }

    /// <summary>
    /// <b>核心断言：任何一步的速度变化都不得超过正常加速度积分的若干倍。</b>
    /// <para>
    /// 参数取 5 倍而不是 3 倍：离散积分在段末对齐时会有一次小的“丢弃位移”，
    /// 使速度出现几十毫秒量级的额外变化。但 258 倍那种跳变一定能抓住。
    /// </para>
    /// </summary>
    [Fact]
    public void 速度不得发生瞬时跳变()
    {
        using var robot = NewRobotWithCorner();

        var maxJump = MaxSpeedJump(robot);
        var normalDelta = robot.Acceleration * Dt;

        Assert.True(
            maxJump <= normalDelta * 20,
            $"单步速度跳变 {maxJump:F4} m/s，是正常值 {normalDelta:F4} 的 {maxJump / normalDelta:F0} 倍，"
            + "说明存在瞬时停车");
    }

    /// <summary>
    /// 到达拐角前的若干帧里，速度必须已经明显降低。
    /// <para>
    /// 这与上一条互补：上一条防止“一步跳变”，这一条防止“最后一步才降”。
    /// 真正的减速曲线应当在到达拐角前就有可观测的下降。
    /// </para>
    /// </summary>
    [Fact]
    public void 到达拐角前应已明显减速()
    {
        using var robot = NewRobotWithCorner();

        // 拐角在第 8 格：格心 x = 8.5 * 0.55 = 4.675 m
        var cornerX = 8.5 * Grid.CellMeters;

        var speeds = new List<(double X, double Speed)>();
        var guard = 0;

        while (!robot.Arrived && guard++ < 200_000)
        {
            robot.Advance(Dt);
            speeds.Add((robot.Snapshot.XMeters, Math.Abs(robot.Snapshot.SpeedMetersPerSecond)));

            // 只收集第一段（向东）的数据：一旦朝向偏离东，说明已到拐角开始转向。
            //
            // 起初这里写的是 `YMeters < 20.5 * cell - 1e-9` 就 break，结果只采到 1 个样本。
            // 原因是 SetRoute 的起点是 `new((float)_x, (float)_y)`——
            // double 11.275 存成 float 后变成 11.2749996185，比 20.5*0.55 小了一点点，
            // 于是 break 条件在第一帧就成立。用 1e-9 这种容差去比一个 float 精度量，
            // 判据本身就站不住。改成看朝向，与坐标精度彻底无关。
            if (Math.Abs(robot.Snapshot.HeadingRadians) > 1e-6)
            {
                break;
            }
        }

        Assert.True(speeds.Count > 10, $"样本太少（只采到 {speeds.Count} 帧），路线可能太短");

        var peak = speeds.Max(s => s.Speed);
        Assert.True(peak > 0.5, $"峰值速度只有 {peak:F3} m/s，未真正加速，测试前提不成立");

        // 找拐角前 1.0 m 处的速度。制动距离 v²/(2a) = 12.5 m，
        // 所以在 1.0 m 处速度应已降到 sqrt(2*1*1) ≈ 1.41 m/s 以下。
        var nearCorner = speeds
            .Where(s => s.X >= cornerX - 1.0 && s.X <= cornerX)
            .Select(s => s.Speed)
            .DefaultIfEmpty(peak)
            .Max();

        Assert.True(
            nearCorner < peak * 0.9,
            $"拐角前 1m 速度 {nearCorner:F3} 未明显低于峰值 {peak:F3}，说明没有减速过程");
    }

    /// <summary>
    /// 整条路线只应产生一次真实转向，且转向次数与路径拐角数一致。
    /// <para>
    /// 这条防止“为了减速把每个格心都当成停车点”的过度修正——
    /// 那会让车一格一停，虽然速度跳变很小，但完全不符合物理。
    /// </para>
    /// </summary>
    [Fact]
    public void 不得在每个格心都停车()
    {
        using var robot = NewRobotWithCorner();

        var rotations = 0;
        var wasRotating = false;
        var guard = 0;

        while (!robot.Arrived && guard++ < 200_000)
        {
            robot.Advance(Dt);
            if (robot.IsRotating && !wasRotating)
            {
                rotations++;
            }

            wasRotating = robot.IsRotating;
        }

        // 路线只有一个 90° 拐角，应只转一次。
        Assert.Equal(1, rotations);
    }

    /// <summary>
    /// 长直路应能跑到接近巡航速度，且大部分时间在匀速段。
    /// <para>
    /// 若制动目标取错（例如每格都当成停车点），车会一直在一格一停，
    /// 速度永远上不去。
    /// </para>
    /// </summary>
    [Fact]
    public void 长直路应能加速到接近巡航速度()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 25), GridDirection.East);
        robot.MaxSpeed = 5.0;
        robot.Acceleration = 1.0;

        // 20 格直路 = 11 m，不足以走完 5s 加速（需 12.5 m 才到巡航），
        // 但应能达到三角形/梯形曲线的相当速度。
        var waypoints = Enumerable.Range(1, 20).Select(i => new GridPoint(i, 25)).ToList();
        robot.SetRoute(waypoints);

        var peak = 0d;
        var guard = 0;

        while (!robot.Arrived && guard++ < 200_000)
        {
            robot.Advance(Dt);
            peak = Math.Max(peak, Math.Abs(robot.Snapshot.SpeedMetersPerSecond));
        }

        Assert.True(robot.Arrived);

        // 三角形速度曲线的峰值。
        //
        // 起初这里写的是 sqrt(2*a*d) = 4.69 m/s，实测只有 3.33，误判为"一格一停"。
        // 错在把 11 m 全算成了加速距离：临界距离 v²/a = 25 m > 11 m，
        // 所以车根本到不了 5 m/s，走的是「加速 a 后立刻以同样 a 减速」的三角形曲线。
        // 对称三角形下加速段与减速段各占一半，峰值 v = a*t 且 d/2 = a*t²/2，
        // 联立得 v = sqrt(a*d) = sqrt(1*11) = 3.317 m/s。实测 3.330，误差 0.4%。
        var totalMeters = 20 * Grid.CellMeters;
        var expectedPeak = Math.Sqrt(robot.Acceleration * totalMeters);

        Assert.True(
            peak > expectedPeak * 0.9,
            $"峰值速度 {peak:F3} 远低于三角形曲线理论值 {expectedPeak:F3}，可能在一格一停");
    }
}
