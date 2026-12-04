using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// <b>自动巡航连续运动</b>回归：验证「运动段只是指令/授权的划分，不是物理停车点」。
/// <para>
/// <b>为什么必须单独一组：</b>既有的 <c>MotionSegmentTests</c> 验的是「段切得分对、
/// 段内制动目标稳定」，那组用例全绿<b>也不能</b>证明车在段末不停。恰恰相反——
/// 制动目标「稳定地指向本段末」正是停车的原因：目标在 2.2 m 处，车就必然在
/// 2.2 m 处减速到零。本组用例把关注点从「段」移到「跨段的那一刻」。
/// </para>
/// <para>
/// <b>三条设计原则的断言化：</b>
/// </para>
/// <list type="number">
///   <item>同向相邻段必须连续通行：整条直路只允许在终点停一次；</item>
///   <item>方向变化必须停稳再转：转折路径的停车次数 = 拐角数 + 1；</item>
///   <item>已授权段的执行不受运行时临时限速干预。</item>
/// </list>
/// </summary>
public sealed class AutoCruiseContinuityTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>判定「停住」的速度阈值：低于它视为静止（含浮点残差）。</summary>
    private const double StoppedSpeed = 1e-6d;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    /// <summary>
    /// 逐帧推进，统计「由动到停」的次数（第一次起步不算，停在终点算一次）。
    /// </summary>
    private static int RunAndCountStops(
        Robot robot, int maxSteps, Func<bool> stopEarly)
    {
        var stops = 0;
        var wasMoving = false;

        for (var i = 0; i < maxSteps; i++)
        {
            robot.Advance(Dt);

            if (robot.Snapshot.SpeedMetersPerSecond > StoppedSpeed)
            {
                wasMoving = true;
            }
            else if (wasMoving)
            {
                stops++;
                wasMoving = false;
            }

            if (stopEarly())
            {
                break;
            }
        }

        return stops;
    }

    [Fact]
    public void 同向相邻段必须连续通行不得在段末停车()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        // 直线 25 格 ≈ 13.75 m，按 2.2 m 上限应切成 6 段以上：足够多次跨段机会。
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        var segments = robot.Segments;
        Assert.True(segments.Count >= 3, $"前置：应切成多段，实际 {segments.Count} 段");

        // 整条路径一次授权到位：这是「提前授权后续段」在运动侧的前提。
        robot.SegmentGateEnabled = true;
        robot.GrantSegmentThrough(segments.Count - 1);

        // 直路没有拐角，因此全程只允许在终点停一次。
        var stops = RunAndCountStops(robot, 4000, () => robot.RemainingRouteMeters <= 1e-9);

        Assert.Equal(1, stops);

        // 终点仍必须真正停下、且停在终点格心上：连续性不能以「冲过终点」为代价。
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond, 6);
        Assert.Equal(0d, robot.RemainingRouteMeters, 6);
    }

    [Fact]
    public void 跨段点速度不得跌落()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);
        var segments = robot.Segments;
        robot.SegmentGateEnabled = true;
        robot.GrantSegmentThrough(segments.Count - 1);

        // 记录每个段末穿越瞬间的速度。段末不是拐角，穿过去时不许减速。
        var boundarySpeeds = new List<double>();
        var nextBoundary = 1;

        for (var i = 0; i < 4000; i++)
        {
            robot.Advance(Dt);

            while (nextBoundary < segments.Count
                && robot.DistanceAlongMeters >= segments[nextBoundary].StartMeters - 1e-9)
            {
                boundarySpeeds.Add(robot.Snapshot.SpeedMetersPerSecond);
                nextBoundary++;
            }

            if (robot.RemainingRouteMeters <= 1e-9)
            {
                break;
            }
        }

        Assert.True(boundarySpeeds.Count >= 2, $"前置：应至少跨过 2 个段界，实际 {boundarySpeeds.Count}");

        // 第一个段界可能仍在加速段内，从第二个开始必须保持巡航速度。
        foreach (var speed in boundarySpeeds.Skip(1))
        {
            Assert.True(
                speed >= robot.MaxSpeed - 1e-6,
                $"跨段点速度 {speed:F4} m/s 低于巡航速度 {robot.MaxSpeed}，说明在段界发生了减速");
        }
    }

    [Fact]
    public void 方向变化必须先停稳再转向且停车次数等于拐角数加一()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 25), GridDirection.East, map);

        // 东行→北行→东行：两个拐角。
        Assert.True(robot.NavigateTo(new GridPoint(20, 5)).Found);
        var segments = robot.Segments;
        robot.SegmentGateEnabled = true;
        robot.GrantSegmentThrough(segments.Count - 1);

        var corners = segments.Count(s => s.EndsInTurn);
        Assert.True(corners >= 1, $"前置：路径应含拐角，实际 {corners}");

        var totalLength = robot.RemainingRouteMeters;
        var stops = RunAndCountStops(robot, 8000, () => robot.RemainingRouteMeters <= 1e-9);

        Assert.Equal(corners + 1, stops);

        // 每个拐角都是路径内部的顶点（不是终点），所以段末必然落在 (0, 全长) 内。
        foreach (var corner in segments.Where(s => s.EndsInTurn))
        {
            Assert.True(
                corner.EndMeters > 0d && corner.EndMeters <= totalLength + 1e-9,
                $"拐角段 {corner.Index} 的段末 {corner.EndMeters:F4} m 应落在路径范围 (0, {totalLength:F4}] 内");
        }

        // 到达终点后必须停稳，且朝向落在四方向之一。
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond, 6);
        var quarters = robot.Snapshot.HeadingRadians / (Math.PI / 2d);
        Assert.Equal(Math.Round(quarters), quarters, 6);
    }

    [Fact(Skip = "原则一（安全与执行分离）尚未实现：段授权不做几何安全校验，"
        + "执行期必须保留临时限速兜底。删掉限速实测 13 条安全用例失败。"
        + "需先由 Traffic 模块把未来轨迹校验搬进 GrantSegments，非本次运动逻辑重构范围。")]
    public void 已授权段执行期间不受临时限速干预()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);
        var segments = robot.Segments;
        robot.SegmentGateEnabled = true;
        robot.GrantSegmentThrough(segments.Count - 1);

        // 模拟交通层每步塞一个极低限速：已授权段的执行不得被它打断。
        var peak = 0d;
        for (var i = 0; i < 4000; i++)
        {
            robot.SetTrafficSpeedCap(0.05d);
            robot.Advance(Dt);
            peak = Math.Max(peak, robot.Snapshot.SpeedMetersPerSecond);

            if (robot.RemainingRouteMeters <= 1e-9)
            {
                break;
            }
        }

        Assert.True(
            peak >= robot.MaxSpeed - 1e-6,
            $"已授权段被执行期限速压住：峰值速度仅 {peak:F4} m/s（期望 {robot.MaxSpeed}）");
    }
}
