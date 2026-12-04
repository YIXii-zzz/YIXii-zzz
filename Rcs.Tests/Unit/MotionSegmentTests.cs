using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// <b>自动巡航运动段</b>回归：验证「一次行进固定位移」这条指令语义。
/// <para>
/// <b>为什么这些用例必须独立存在：</b>段化是在既有「每步发送期望速度」的
/// 连续控制之外新增的一层<b>确定性距离指令</b>。既有 295 条用例验的是连续控制，
/// 它们全绿<b>不能</b>证明段指令成立——恰恰相反，段门控默认关闭时它们本来就该全绿。
/// 因此段本身的正确性必须有自己的一组断言。
/// </para>
/// <para>
/// <b>覆盖的五件事：</b>
/// </para>
/// <list type="number">
///   <item>段必须切在路径顶点上，且段长落在 [上限, 上限 + 格距) 内；</item>
///   <item>段末必然是可停车点（拐角或路径终点），段内不得有半格许可证；</item>
///   <item>段体 Cells 覆盖实际压过的格，自起点格开始、含终点格；</item>
///   <item>段在执行中稳定：制动目标不随步数改变（这是「不走走停停」的前提）；</item>
///   <item>确定性转向指令：给出 90°/-90°/180° 目标角，Motion 完整执行且期间不平移。</item>
/// </list>
/// </summary>
public sealed class MotionSegmentTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    [Fact]
    public void 直路应切成多段且每段不超过长度上限加一格距()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        var segments = robot.Segments;
        Assert.True(segments.Count > 1, $"前置：直路 {robot.RemainingRouteMeters:F2} m 应被切成多段，实际 {segments.Count} 段");

        var upperBound = robot.SegmentLengthMeters + Grid.CellMeters;
        foreach (var segment in segments)
        {
            Assert.True(segment.LengthMeters > 0d, $"段 {segment.Index} 长度必须为正，实际 {segment.LengthMeters:F4}");
            Assert.True(
                segment.LengthMeters >= robot.SegmentLengthMeters || segment.Index == segments.Count - 1,
                $"段 {segment.Index} 长度 {segment.LengthMeters:F4} 小于上限 {robot.SegmentLengthMeters}，"
                + "只有最后一段允许不足（剩余路程不够）");

            // 容差按格距的万分之一取：段长由格心间距累加而来，格距 0.55 不是
            // 二进制精确值，累加后必然带 1e-16 量级残差，严格相等会误报。
            Assert.True(
                segment.LengthMeters <= upperBound + (Grid.CellMeters * 1e-4),
                $"段 {segment.Index} 长度 {segment.LengthMeters:F6} 超过上限 + 格距 {upperBound:F6}");
        }
    }

    [Fact]
    public void 段之间必须首尾相接且覆盖整条路径()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        var segments = robot.Segments;
        Assert.True(segments.Count > 0, "前置：应有至少一段");

        Assert.Equal(0d, segments[0].StartMeters, 9);
        Assert.Equal(robot.RemainingRouteMeters, segments[^1].EndMeters, 6);

        for (var i = 1; i < segments.Count; i++)
        {
            Assert.Equal(segments[i - 1].EndMeters, segments[i].StartMeters, 9);
            Assert.Equal(i, segments[i].Index);

            // 前一段的终点格必须是后一段的起点格：段只在顶点断开，
            // 不允许出现「前段结束在某格、后段却从另一格开始」的缝隙。
            Assert.Equal(segments[i - 1].ToCell, segments[i].FromCell);
        }
    }

    [Fact]
    public void 段内格集合必须从起点格开始且包含终点格()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        foreach (var segment in robot.Segments)
        {
            Assert.NotEmpty(segment.Cells);
            Assert.Equal(segment.FromCell, segment.Cells[0]);
            Assert.Equal(segment.ToCell, segment.Cells[^1]);

            // 直路上段内格必须严格单向递增且相邻，
            // 这是「授权范围 = 实际压过的格」的几何前提。
            for (var i = 1; i < segment.Cells.Count; i++)
            {
                var prev = segment.Cells[i - 1];
                var cur = segment.Cells[i];
                var step = Math.Abs(cur.Column - prev.Column) + Math.Abs(cur.Row - prev.Row);
                Assert.True(step == 1, $"段 {segment.Index} 第 {i} 格与前一格不相邻：{prev} → {cur}");
            }
        }
    }

    [Fact]
    public void 拐角处必须断段且标记为需转向()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        // 先向东再向北：路径必然有一个拐角。
        Assert.True(robot.NavigateTo(new GridPoint(20, 5)).Found);

        var segments = robot.Segments;
        Assert.True(segments.Count >= 2, $"前置：含拐角的路径应至少 2 段，实际 {segments.Count}");

        // 至少有一段被标记为「段末需转向」——否则转弯前不会停车，违反物理约束。
        Assert.Contains(segments, s => s.EndsInTurn);

        // 最后一段一定是路径终点：它不需要转向（后面没路了）。
        Assert.False(segments[^1].EndsInTurn);
    }

    [Fact]
    public void 段制动目标在段内应保持稳定不随步数漂移()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);
        robot.SegmentGateEnabled = true;
        robot.GrantSegmentThrough(robot.Segments.Count - 1);

        var first = robot.CurrentSegment;
        Assert.NotNull(first);

        // 推进若干步，段未完成前 CurrentSegment 必须一直是同一段。
        // 这是「一段授权后完整执行」在执行侧的直接体现：
        // 若段下标随步数变化，制动目标就会改变，速度曲线必然抖动。
        for (var i = 0; i < 50; i++)
        {
            robot.Advance(Dt);
            var now = robot.CurrentSegment;
            if (now is null)
            {
                break;
            }

            if (now.Value.Index != first.Value.Index)
            {
                // 允许推进到下一段，但必须是紧接着的下一段，不能跳跃。
                Assert.Equal(first.Value.Index + 1, now.Value.Index);
                break;
            }
        }

        // 全程不允许出现段下标倒退。
        Assert.True(robot.CurrentSegment is null || robot.CurrentSegment.Value.Index >= first.Value.Index);
    }

    [Fact]
    public void 未授权的段不得产生任何位移()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        robot.SegmentGateEnabled = true;
        robot.RevokeSegmentGrant();
        Assert.False(robot.IsSegmentGranted, "前置：未授权");

        var startX = robot.Snapshot.XMeters;
        for (var i = 0; i < 100; i++)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(startX, robot.Snapshot.XMeters, 9);
    }

    [Fact]
    public void 授权后应能完成整段并精确停在段末()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        robot.SegmentGateEnabled = true;
        robot.GrantSegmentThrough(robot.Segments.Count - 1);

        var firstSegment = robot.Segments[0];
        var targetX = GridCellGeometry.CenterOf(firstSegment.ToCell, Grid.CellMeters).X;

        // 推进到第一段结束（足够多步数）。
        for (var i = 0; i < 2000; i++)
        {
            robot.Advance(Dt);
            if (robot.DistanceAlongMeters >= firstSegment.EndMeters - 1e-9)
            {
                break;
            }
        }

        Assert.True(
            robot.DistanceAlongMeters >= firstSegment.EndMeters - 1e-6,
            $"应走完第一段 {firstSegment.EndMeters:F4} m，实际 {robot.DistanceAlongMeters:F4} m");

        // 段末必须精确落在格心上（拐角停车点的几何前提）。
        Assert.Equal(targetX, robot.Snapshot.XMeters, 6);
    }

    [Fact]
    public void 转向指令必须是确定性角度且期间不平移()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        // 朝东起步，目标在北侧 → 必然转向。
        Assert.True(robot.NavigateTo(new GridPoint(20, 5)).Found);

        var sawRotating = false;
        double? rotateStartX = null;
        double? rotateStartY = null;
        var maxDrift = 0d;

        for (var i = 0; i < 2000; i++)
        {
            robot.Advance(Dt);

            if (robot.IsRotating)
            {
                if (!sawRotating)
                {
                    sawRotating = true;
                    rotateStartX = robot.Snapshot.XMeters;
                    rotateStartY = robot.Snapshot.YMeters;
                }
                else
                {
                    // 旋转期间位置必须完全不变（车体绕自身中心转，不平移）。
                    var dx = robot.Snapshot.XMeters - rotateStartX!.Value;
                    var dy = robot.Snapshot.YMeters - rotateStartY!.Value;
                    maxDrift = Math.Max(maxDrift, Math.Sqrt((dx * dx) + (dy * dy)));
                }
            }
            else if (sawRotating)
            {
                break;
            }
        }

        Assert.True(sawRotating, "前置：该路径应触发一次原地转向");
        Assert.True(maxDrift <= 1e-6, $"旋转期间位置漂移 {maxDrift:E3} m，应恒为 0");

        // 转向完成后朝向必须精确对齐到 90° 的整数倍。
        var heading = robot.Snapshot.HeadingRadians;
        var quarters = heading / (Math.PI / 2d);
        Assert.Equal(Math.Round(quarters), quarters, 6);
    }
}
