using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Navigation;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 行进中重规划的<b>正交性</b>回归：新路径首步垂直于当前行进轴时，
/// 存储路径与快照路线的每一段都必须轴对齐，机器人不得斜着开。
/// <para>
/// 历史缺陷：<c>BuildRoutePointsLocked</c> 的跳过判据只看「沿首段方向的投影」，
/// 垂直首步时横向偏移投影恒为 0，起点格心被误删，
/// 「实时位置 → 垂直邻格心」成为真实对角行驶段。
/// 修复双管齐下：跳过判据追加横向校验；UI 重规划起点改用前方格
/// （<see cref="IRobot.PlanningStartCell"/>），不回退已走过的格心。
/// </para>
/// </summary>
public sealed class ReplanOrthogonalityTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>容差：PointF 为 float，格心经两条计算路径会差 1 ulp（≈6e-8 m）。</summary>
    private const double AxisTolerance = 1e-4;

    private static Robot NewRobot(GridPoint start, GridDirection heading = GridDirection.East)
    {
        var robot = new Robot(1, Grid, start, heading);
        robot.SetObstacleMap(GridObstacleMap.From(Grid));
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    /// <summary>折线每一段都必须轴对齐（允许零长度退化段）。</summary>
    private static void AssertOrthogonal(System.Drawing.PointF[] route)
    {
        for (var i = 1; i < route.Length; i++)
        {
            var dx = Math.Abs(route[i].X - route[i - 1].X);
            var dy = Math.Abs(route[i].Y - route[i - 1].Y);
            Assert.True(
                dx <= AxisTolerance || dy <= AxisTolerance,
                $"路段 {i - 1}→{i} 为对角线：Δx={dx:F6}, Δy={dy:F6}");
        }
    }

    /// <summary>推进到巡航速度建立、车位于两格心之间（非格心）。</summary>
    private static void RunToMidCell(Robot robot, int steps)
    {
        for (var i = 0; i < steps; i++)
        {
            robot.Advance(Dt);
        }

        var s = robot.Snapshot;
        var center = GridCellGeometry.CenterOf(
            GridCellGeometry.CellAt(s.XMeters, s.YMeters, Grid.CellMeters), Grid.CellMeters);
        Assert.True(
            Math.Abs(s.XMeters - center.X) > 1e-3 || Math.Abs(s.YMeters - center.Y) > 1e-3,
            "前置条件：车必须位于两格心之间");
        Assert.True(s.SpeedMetersPerSecond > 0.1, "前置条件：车必须正在行进");
    }

    /// <summary>
    /// 缺陷复现口径（UI 旧入口）：以 Floor 当前格为起点规划、首步垂直。
    /// 横向校验必须保住起点格心，路径保持正交（此口径允许短暂回退格心再转）。
    /// </summary>
    [Fact]
    public void 当前格起点垂直首步_路径仍正交()
    {
        using var robot = NewRobot(new GridPoint(5, 15));
        robot.NavigateTo(new GridPoint(20, 15));
        RunToMidCell(robot, 60);

        // 旧 UI 口径：CurrentCell（格心可能已在身后）+ 首步向北。
        var from = robot.CurrentCell;
        var search = robot.Pathfinder.Search(
            GridObstacleMap.From(Grid), from, new GridPoint(from.Column, from.Row - 3));
        Assert.True(search.Found);
        Assert.Equal(0, search.Path[1].Column - search.Path[0].Column); // 首步确为垂直

        Assert.True(robot.NavigateAlong(search));
        AssertOrthogonal(robot.Snapshot.RouteWorld);

        // 全程每步位移单轴，且最终到达。
        var prev = robot.Snapshot;
        var steps = 0;
        while (!robot.Arrived && steps < 20000)
        {
            robot.Advance(Dt);
            var cur = robot.Snapshot;
            var dx = Math.Abs(cur.XMeters - prev.XMeters);
            var dy = Math.Abs(cur.YMeters - prev.YMeters);
            Assert.True(dx <= AxisTolerance || dy <= AxisTolerance, $"第 {steps} 步斜向位移");
            prev = cur;
            steps++;
        }

        Assert.True(robot.Arrived);
    }

    /// <summary>
    /// 新口径（UI 现入口）：前方格起点 + 首步垂直。
    /// 不回退：重规划后 Y 坐标单调不增（向北），X 保持当前列。
    /// </summary>
    [Fact]
    public void 前方格起点垂直首步_正交且不回退()
    {
        using var robot = NewRobot(new GridPoint(5, 15));
        robot.NavigateTo(new GridPoint(20, 15));
        RunToMidCell(robot, 60);

        var from = robot.PlanningStartCell;
        Assert.True(from.Column > robot.CurrentCell.Column, "前置条件：前方格在当前格之前");

        var search = robot.Pathfinder.Search(
            GridObstacleMap.From(Grid), from, new GridPoint(from.Column, from.Row - 3));
        Assert.True(search.Found);

        var yBefore = robot.Snapshot.YMeters;
        Assert.True(robot.NavigateAlong(search));
        AssertOrthogonal(robot.Snapshot.RouteWorld);

        var prev = robot.Snapshot;
        var steps = 0;
        while (!robot.Arrived && steps < 20000)
        {
            robot.Advance(Dt);
            var cur = robot.Snapshot;
            Assert.True(cur.YMeters <= prev.YMeters + AxisTolerance, "回退：Y 反向增大");
            Assert.True(cur.XMeters >= prev.XMeters - AxisTolerance, "回退：X 反向减小");
            var dx = Math.Abs(cur.XMeters - prev.XMeters);
            var dy = Math.Abs(cur.YMeters - prev.YMeters);
            Assert.True(dx <= AxisTolerance || dy <= AxisTolerance, $"第 {steps} 步斜向位移");
            prev = cur;
            steps++;
        }

        Assert.True(robot.Arrived);
        Assert.True(robot.Snapshot.YMeters <= yBefore + AxisTolerance);
    }

    /// <summary>NavigateTo 入口：行进中改道到垂直方向目的地，路径与逐步位移均正交。</summary>
    [Fact]
    public void 行进中NavigateTo垂直目的地_正交()
    {
        using var robot = NewRobot(new GridPoint(5, 15));
        robot.NavigateTo(new GridPoint(20, 15));
        RunToMidCell(robot, 60);

        var result = robot.NavigateTo(new GridPoint(robot.PlanningStartCell.Column, 10));
        Assert.True(result.Found);
        AssertOrthogonal(robot.Snapshot.RouteWorld);

        var prev = robot.Snapshot;
        var steps = 0;
        while (!robot.Arrived && steps < 20000)
        {
            robot.Advance(Dt);
            var cur = robot.Snapshot;
            var dx = Math.Abs(cur.XMeters - prev.XMeters);
            var dy = Math.Abs(cur.YMeters - prev.YMeters);
            Assert.True(dx <= AxisTolerance || dy <= AxisTolerance, $"第 {steps} 步斜向位移");
            prev = cur;
            steps++;
        }

        Assert.True(robot.Arrived);
    }

    /// <summary>同向改道：跳过判据仍生效（共线格心被跳过），不产生多余转向、不倒退。</summary>
    [Fact]
    public void 行进中同向改道_仍跳过共线格心()
    {
        using var robot = NewRobot(new GridPoint(5, 15));
        robot.NavigateTo(new GridPoint(20, 15));
        RunToMidCell(robot, 60);

        var xBefore = robot.Snapshot.XMeters;
        var result = robot.NavigateTo(new GridPoint(25, 15));
        Assert.True(result.Found);
        AssertOrthogonal(robot.Snapshot.RouteWorld);

        // 同向：第一段方向必须仍向东（首点→第二点 Δx>0），即共线格心被跳过或共线保留。
        var route = robot.Snapshot.RouteWorld;
        Assert.True(route[1].X > route[0].X, "同向改道首段不应朝西");

        var prev = robot.Snapshot;
        var steps = 0;
        while (!robot.Arrived && steps < 20000)
        {
            robot.Advance(Dt);
            var cur = robot.Snapshot;
            Assert.True(cur.XMeters >= prev.XMeters - AxisTolerance, "同向改道出现倒退");
            prev = cur;
            steps++;
        }

        Assert.True(robot.Arrived);
        Assert.True(robot.Snapshot.XMeters > xBefore);
    }

    /// <summary>掉头改道：投影为负、格心保留，路径正交且最终到达身后目标。</summary>
    [Fact]
    public void 行进中掉头改道_正交且到达()
    {
        using var robot = NewRobot(new GridPoint(10, 15));
        robot.NavigateTo(new GridPoint(20, 15));
        RunToMidCell(robot, 60);

        var result = robot.NavigateTo(new GridPoint(3, 15));
        Assert.True(result.Found);
        AssertOrthogonal(robot.Snapshot.RouteWorld);

        var steps = 0;
        while (!robot.Arrived && steps < 30000)
        {
            robot.Advance(Dt);
            steps++;
        }

        Assert.True(robot.Arrived);
        Assert.Equal(new GridPoint(3, 15), robot.CurrentCell);
    }

    /// <summary>
    /// 高速垂直改道的<b>制动物理</b>回归：行驶中不得瞬停（单步速度降 ≤ 5·a·dt），
    /// 且转向必须发生在停稳之后。钉住「保留近距拐点导致刹不住→夹断瞬停」这类回归。
    /// 拐角停车步的离散残余归零（≤ √(2·a·格宽)）与全系统正常拐角同口径，不算瞬停。
    /// </summary>
    [Fact]
    public void 高速垂直改道不得瞬停()
    {
        using var robot = new Robot(14, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 3.0;
        robot.Acceleration = 1.0;
        robot.NavigateTo(new GridPoint(25, 15));
        for (var i = 0; i < 250; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 1.5, "前置：应已在巡航");

        robot.NavigateTo(new GridPoint(robot.CurrentCell.Column, 2));
        var prevV = robot.Snapshot.SpeedMetersPerSecond;
        Assert.True(prevV > 0.5, "改道瞬间速度被清零");

        var cornerStopAllowance = Math.Sqrt(2d * robot.Acceleration * Grid.CellMeters);
        var maxDrivingDrop = 0d;
        var guard = 0;
        while (!robot.IsRotating && guard++ < 30_000)
        {
            robot.Advance(Dt);
            var v = robot.Snapshot.SpeedMetersPerSecond;

            if (robot.IsRotating)
            {
                Assert.True(
                    prevV <= cornerStopAllowance + 1e-6,
                    $"未停稳就旋转：进入旋转前一步速度 {prevV:F3} m/s");
            }
            else
            {
                maxDrivingDrop = Math.Max(maxDrivingDrop, prevV - v);
            }

            prevV = v;
        }

        Assert.True(robot.IsRotating, "改道后应真的发生转向");
        Assert.True(
            maxDrivingDrop <= 5d * robot.Acceleration * Dt,
            $"改道后瞬停：行驶中单步速度降 {maxDrivingDrop:F3} m/s 远超 a·dt={robot.Acceleration * Dt:F3}");
    }

    /// <summary>静止在格心重规划：首点重合去重，路径正交（旧行为不变）。</summary>
    [Fact]
    public void 静止格心重规划_正交()
    {
        using var robot = NewRobot(new GridPoint(5, 15));
        robot.NavigateTo(new GridPoint(5, 10));
        AssertOrthogonal(robot.Snapshot.RouteWorld);

        var steps = 0;
        while (!robot.Arrived && steps < 20000)
        {
            robot.Advance(Dt);
            steps++;
        }

        Assert.True(robot.Arrived);
    }

    /// <summary>
    /// UI 点击全链路（DestinationPlanner + NavigateAlong）：行进中点垂直方向新目标，
    /// 快照路线正交、逐步位移单轴、最终到达。
    /// </summary>
    [Fact]
    public void UI点击链路行进中重规划_正交()
    {
        var map = GridObstacleMap.From(Grid);
        var planner = new DestinationPlanner(map, new AStarPathfinder());
        using var robot = NewRobot(new GridPoint(5, 15));
        robot.NavigateTo(new GridPoint(20, 15));
        RunToMidCell(robot, 60);

        var from = robot.PlanningStartCell;
        var target = new GridPoint(from.Column, from.Row - 4);
        var request = planner.PlanToCell(target, from);
        Assert.True(request.Accepted);

        Assert.True(robot.NavigateAlong(request.Path!));
        AssertOrthogonal(robot.Snapshot.RouteWorld);

        var prev = robot.Snapshot;
        var steps = 0;
        while (!robot.Arrived && steps < 20000)
        {
            robot.Advance(Dt);
            var cur = robot.Snapshot;
            var dx = Math.Abs(cur.XMeters - prev.XMeters);
            var dy = Math.Abs(cur.YMeters - prev.YMeters);
            Assert.True(dx <= AxisTolerance || dy <= AxisTolerance, $"第 {steps} 步斜向位移");
            prev = cur;
            steps++;
        }

        Assert.True(robot.Arrived);
        Assert.Equal(target, robot.CurrentCell);
    }
}
