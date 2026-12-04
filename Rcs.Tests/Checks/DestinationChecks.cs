using System.Drawing;
using Rcs.Checks;
using Rcs.Core.Grid;
using Rcs.Core.Navigation;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Checks;

/// <summary>
/// 「手动指定目的地」全流程验证，逐条对应课题的七个步骤。
/// <para>
/// 这里刻意不启动窗口：从屏幕点击到路径生成的所有逻辑都在 Core 层，
/// 因此可以把每种输入（含各种非法点击）都断言到，而不是靠手点碰运气。
/// </para>
/// </summary>
internal static class DestinationChecks
{
    public static void Run()
    {
        CheckScreenToCell();
        CheckRejectOutsideMap();
        CheckRejectBlocked();
        CheckRejectSameCell();
        CheckRejectUnreachable();
        CheckPlanProducesValidPath();
        CheckRobotFollowsPathToDestination();
        CheckArrivedFlag();
        CheckReplanWhileMoving();
        CheckManualOverrideClearsDestination();
    }

    /// <summary>第 2 步：屏幕坐标 → 网格坐标。重点是「区间归属」不能算错列。</summary>
    private static void CheckScreenToCell()
    {
        var grid = GridDefinition.Default;
        var viewport = new GridViewport(grid);
        viewport.FitTo(900, 760);

        // 取格 (5,7) 的格心，反算回去必须还是 (5,7)。
        var center = viewport.WorldToScreen(new PointF(
            (float)((5 + 0.5) * grid.CellMeters),
            (float)((7 + 0.5) * grid.CellMeters)));

        var roundTrip = viewport.ScreenToCell(center);
        Check.Equal("格心反算回原格（列）", 5, roundTrip.Column);
        Check.Equal("格心反算回原格（行）", 7, roundTrip.Row);

        // 关键边界：格子左上角往内一点点，必须仍算作本格（不能用四舍五入）。
        var nearLeftEdge = viewport.WorldToScreen(new PointF(
            (float)((5 + 0.02) * grid.CellMeters),
            (float)((7 + 0.02) * grid.CellMeters)));

        var edgeCell = viewport.ScreenToCell(nearLeftEdge);
        Check.Equal("格左上角内侧仍属于本格（列）", 5, edgeCell.Column);
        Check.Equal("格左上角内侧仍属于本格（行）", 7, edgeCell.Row);

        // 格右下角外侧也必须归属本格（0.98 < 1.0）。
        var nearRightEdge = viewport.WorldToScreen(new PointF(
            (float)((5 + 0.98) * grid.CellMeters),
            (float)((7 + 0.98) * grid.CellMeters)));

        var rightCell = viewport.ScreenToCell(nearRightEdge);
        Check.Equal("格右下角内侧仍属于本格（列）", 5, rightCell.Column);
        Check.Equal("格右下角内侧仍属于本格（行）", 7, rightCell.Row);

        // 缩放平移后换算必须依然正确 —— 这是「高级人机交互」里最容易漏的一环。
        viewport.ZoomAt(new PointF(400f, 300f), 2.3d);
        viewport.Pan(-120f, 65f);

        var afterZoom = viewport.ScreenToCell(
            viewport.WorldToScreen(new PointF(
                (float)((12 + 0.5) * grid.CellMeters),
                (float)((3 + 0.5) * grid.CellMeters))));

        Check.Equal("缩放平移后换算仍正确（列）", 12, afterZoom.Column);
        Check.Equal("缩放平移后换算仍正确（行）", 3, afterZoom.Row);
    }

    /// <summary>第 3 步之一：点到地图外面必须被拒绝。</summary>
    private static void CheckRejectOutsideMap()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var planner = new DestinationPlanner(map, new AStarPathfinder());

        foreach (var (name, cell) in new[]
        {
            ("左边界外", new GridPoint(-1, 5)),
            ("上边界外", new GridPoint(5, -1)),
            ("右边界外", new GridPoint(grid.Columns, 5)),
            ("下边界外", new GridPoint(5, grid.Rows)),
        })
        {
            var result = planner.PlanToCell(cell, new GridPoint(0, grid.Rows - 1));

            Check.Equal($"{name} 被拒绝并给出原因", DestinationStatus.OutsideMap, result.Status);
            Check.True($"{name} 不算接受", !result.Accepted);
            Check.True($"{name} 不产生路径", result.Path is null);
            Check.True($"{name} 提示文案非空", result.Message.Length > 0);
        }
    }

    /// <summary>第 3 步之二：点到货架上必须被拒绝，且不能穿墙过去。</summary>
    private static void CheckRejectBlocked()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var planner = new DestinationPlanner(map, new AStarPathfinder());

        // (8,5) 是演示地图里第一排货架上的格子。
        var blocked = new GridPoint(8, 5);
        Check.True("选用的格子确实是障碍", map.IsBlocked(blocked));

        var result = planner.PlanToCell(blocked, new GridPoint(0, grid.Rows - 1));
        Check.Equal("点到障碍上被拒绝", DestinationStatus.Blocked, result.Status);
        Check.True("障碍目标不产生路径", result.Path is null);
    }

    /// <summary>第 3 步之三：点击自己脚下那格不该触发寻路。</summary>
    private static void CheckRejectSameCell()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var planner = new DestinationPlanner(map, new AStarPathfinder());

        var here = new GridPoint(3, 20);
        var result = planner.PlanToCell(here, here);

        Check.Equal("原地点击被识别", DestinationStatus.AlreadyThere, result.Status);
        Check.True("原地点击不算接受", !result.Accepted);
    }

    /// <summary>第 3 步之四：目标被四邻障碍围死时必须报不可达，而不是给一条穿墙路径。</summary>
    private static void CheckRejectUnreachable()
    {
        var grid = GridDefinition.Default;
        var map = new GridObstacleMap(grid.Columns, grid.Rows);

        // 用障碍把 (20,10) 完全围住。
        var target = new GridPoint(20, 10);
        foreach (var neighbor in new[]
        {
            new GridPoint(20, 9), new GridPoint(20, 11),
            new GridPoint(19, 10), new GridPoint(21, 10),
        })
        {
            map.SetBlocked(neighbor);
        }

        var planner = new DestinationPlanner(map, new AStarPathfinder());
        var result = planner.PlanToCell(target, new GridPoint(0, 29));

        Check.Equal("被围死的目标报不可达", DestinationStatus.Unreachable, result.Status);
        Check.True("不可达不算接受", !result.Accepted);
        Check.True("不可达时仍带回算法结果便于诊断", result.Search is not null);
    }

    /// <summary>第 4~5 步：合法点击必须算出路径，且路径本身满足所有约束。</summary>
    private static void CheckPlanProducesValidPath()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var start = new GridPoint(0, grid.Rows - 1);

        // 两个算法都要能完成同一个点击任务。
        foreach (var finder in new IPathfinder[] { new AStarPathfinder(), new DijkstraPathfinder() })
        {
            var planner = new DestinationPlanner(map, finder);
            var target = new GridPoint(grid.Columns - 1, 0);
            var result = planner.PlanToCell(target, start);

            Check.Equal($"{finder.Name} 合法目标被接受", DestinationStatus.Accepted, result.Status);
            Check.True($"{finder.Name} 返回了路径", result.Path is { Found: true });

            var path = result.Path!.Path;

            Check.Equal($"{finder.Name} 路径首点是起点", start, path[0]);
            Check.Equal($"{finder.Name} 路径末点是目标", target, path[^1]);
            Check.Equal($"{finder.Name} 路径不穿障碍", 0, path.Count(map.IsBlocked));

            // 相邻两点必须恰好相差一格，否则机器人沿路径走会瞬移。
            var broken = 0;
            for (var i = 1; i < path.Length; i++)
            {
                var delta = Math.Abs(path[i].Column - path[i - 1].Column)
                    + Math.Abs(path[i].Row - path[i - 1].Row);

                if (delta != 1)
                {
                    broken++;
                }
            }

            Check.Equal($"{finder.Name} 路径逐步相邻", 0, broken);
        }
    }

    /// <summary>第 6~7 步：机器人必须真的沿着路径走到目标并停下。</summary>
    private static void CheckRobotFollowsPathToDestination()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var planner = new DestinationPlanner(map, new AStarPathfinder());

        var start = new GridPoint(0, grid.Rows - 1);
        using var robot = new Robot(1, grid, start, GridDirection.East);
        robot.SetObstacleMap(map);

        var target = new GridPoint(12, 8);
        var request = planner.PlanToCell(target, start);
        Check.True("规划成功", request.Accepted);

        var accepted = robot.NavigateAlong(request.Path!);
        Check.True("机器人接受了该路径", accepted);

        // 推进仿真，直到到达或超时。10 ms 一步，最多 60 秒虚拟时间。
        var steps = 0;
        while (steps < 6000 && !robot.Arrived)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            steps++;
        }

        Check.True($"机器人在超时前到达（{steps} 步）", robot.Arrived);
        Check.Equal("最终所在格就是目标", target, robot.CurrentCell);

        // 到达后速度必须归零，否则会显示"已到达但还在动"。
        Check.Near("到达后速度归零", 0, robot.Snapshot.SpeedMetersPerSecond, 1e-6);
    }

    /// <summary>
    /// 「到达」标志的边界行为：没设目标、走了一半、已到达，三种情况必须区分。
    /// <para>
    /// 这个断言盯的是"任务完成"提示不能乱闪：复位后静止不能显示完成，
    /// 途中更不能显示完成。
    /// </para>
    /// </summary>
    private static void CheckArrivedFlag()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(1, grid, new GridPoint(0, 29), GridDirection.East);
        robot.Pathfinder = new AStarPathfinder();

        Check.True("刚创建、无路径时不算到达", !robot.Arrived);

        robot.NavigateTo(new GridPoint(6, 20));
        Check.True("刚设定目标时还不算到达", !robot.Arrived);

        // 走几步后仍在途中。
        for (var i = 0; i < 50; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
        }

        Check.True("途中不算到达", !robot.Arrived);

        // 一直走到结束。
        for (var i = 0; i < 6000 && !robot.Arrived; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
        }

        Check.True("走完后算到达", robot.Arrived);
        Check.Equal("到达格与目标一致", new GridPoint(6, 20), robot.CurrentCell);

        // 再给一个新目标，到达标志必须立刻清除。
        robot.NavigateTo(new GridPoint(9, 25));
        Check.True("设定新目标后不再算到达", !robot.Arrived);
    }

    /// <summary>
    /// 运行途中重新点击新目的地：必须从当前位置改道，而不是回到起点重新出发。
    /// <para>
    /// 这条与算法切换的改道共享同一套起点逻辑，所以一并验证。
    /// </para>
    /// </summary>
    private static void CheckReplanWhileMoving()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var planner = new DestinationPlanner(map, new AStarPathfinder());

        var start = new GridPoint(0, grid.Rows - 1);
        using var robot = new Robot(1, grid, start, GridDirection.East);
        robot.SetObstacleMap(map);

        var first = planner.PlanToCell(new GridPoint(grid.Columns - 1, 0), start);
        robot.NavigateAlong(first.Path!);

        // 走一段。
        for (var i = 0; i < 400; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
        }

        var midway = robot.CurrentCell;
        Check.True($"已走到中途（{midway.Column},{midway.Row}）", midway != start);

        // 点一个新目的地，换到地图左下方向。
        var newTarget = new GridPoint(20, 26);
        var second = planner.PlanToCell(newTarget, robot.CurrentCell);

        Check.True("途中新目标被接受", second.Accepted);

        var positionBeforeReroute = robot.Snapshot;
        var accepted = robot.NavigateAlong(second.Path!);
        Check.True("途中改道被机器人接受", accepted);

        // 改道不能瞬移：坐标必须原地不动，只有路径改变。
        var positionAfterReroute = robot.Snapshot;
        Check.Near("改道后坐标 X 不瞬移", positionBeforeReroute.XMeters, positionAfterReroute.XMeters, 1e-9);
        Check.Near("改道后坐标 Y 不瞬移", positionBeforeReroute.YMeters, positionAfterReroute.YMeters, 1e-9);

        // 真正的判据是路径第二点（寻路给出的第一个格心）不能回到出发地。
        var secondPoint = positionAfterReroute.RouteWorld[1];
        var secondCell = new GridPoint(
            (int)Math.Round(secondPoint.X / grid.CellMeters, MidpointRounding.AwayFromZero),
            (int)Math.Round(secondPoint.Y / grid.CellMeters, MidpointRounding.AwayFromZero));

        Check.True(
            $"改道后路径从当前位置接上（第二点 {secondCell.Column},{secondCell.Row} 非出发地）",
            secondCell != start);

        // 未走完之前不能误报到达。
        Check.True("改道后立刻不算到达", !robot.Arrived);

        // 走到新目标。
        var steps = 0;
        while (steps < 8000 && !robot.Arrived)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            steps++;
        }

        Check.True($"改道后最终到达新目标（{steps} 步）", robot.Arrived);
        Check.Equal("最终所在格是新目标", newTarget, robot.CurrentCell);
    }

    /// <summary>键盘接管后应当脱离自动导航，自动目的地随之失效。</summary>
    private static void CheckManualOverrideClearsDestination()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(1, grid, new GridPoint(0, 29), GridDirection.East);
        robot.Pathfinder = new AStarPathfinder();
        robot.NavigateTo(new GridPoint(10, 20));

        Check.Equal("导航中模式为自动", RobotMode.Auto, robot.Mode);

        // 按一下方向键即应接管手动。
        robot.Press(Core.Input.DriveCommand.Forward);
        robot.Advance(Robot.SimulationStepSeconds);

        Check.Equal("键盘接管后切到手动", RobotMode.Manual, robot.Mode);
        Check.True("手动模式下不算已到达目标", !robot.Arrived);
    }
}
