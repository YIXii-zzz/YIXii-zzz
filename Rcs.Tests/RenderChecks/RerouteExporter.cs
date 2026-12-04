using System.Drawing;
using System.Drawing.Imaging;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.UI.Rendering;

namespace Rcs.Render.Checks;

/// <summary>
/// 导出「运行途中切换算法」前后的两张画面，用于人工确认改道是否真的从当前位置接上。
/// <para>
/// 断言能证明坐标数字是对的，但看不出"画面上那条线是不是从机器人身上长出来的"。
/// 导图是这个改道功能最直观的验收材料。
/// </para>
/// </summary>
internal static class RerouteExporter
{
    private const int Width = 900;
    private const int Height = 760;

    public static void Export(string directory)
    {
        Directory.CreateDirectory(directory);

        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var goal = new GridPoint(grid.Columns - 1, 0);

        using var robot = new Robot(1, grid, new GridPoint(0, grid.Rows - 1), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        robot.NavigateTo(goal);

        // 推进到中途（约走十几格）。
        for (var i = 0; i < 500; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
        }

        var before = robot.Snapshot;
        Save(directory, "reroute-before.png", grid, map, goal, before, "A*");

        // 切换算法并改道。
        robot.Pathfinder = new DijkstraPathfinder();
        robot.NavigateTo(goal);
        var after = robot.Snapshot;
        Save(directory, "reroute-after.png", grid, map, goal, after, "Dijkstra");

        // 关键数据打到控制台，便于和断言数字对照。
        var origin = new GridPoint(0, grid.Rows - 1);
        Console.WriteLine(
            $"  改道前位置 ({before.XMeters:F2}, {before.YMeters:F2}) m，"
            + $"路径 {before.RouteWorld.Length} 点");
        Console.WriteLine(
            $"  改道后位置 ({after.XMeters:F2}, {after.YMeters:F2}) m，"
            + $"路径 {after.RouteWorld.Length} 点");

        if (after.RouteWorld.Length >= 2)
        {
            var second = after.RouteWorld[1];
            var secondCell = new GridPoint(
                (int)Math.Round(second.X / grid.CellMeters, MidpointRounding.AwayFromZero),
                (int)Math.Round(second.Y / grid.CellMeters, MidpointRounding.AwayFromZero));

            Console.WriteLine(
                $"  改道后路径第二点 = ({secondCell.Column},{secondCell.Row})，"
                + $"出发地 = ({origin.Column},{origin.Row})，"
                + $"{(secondCell == origin ? "错误：回到了出发地" : "正确：从当前位置接上")}");
        }
    }

    private static void Save(
        string directory,
        string fileName,
        GridDefinition grid,
        GridObstacleMap map,
        GridPoint goal,
        RobotSnapshot robot,
        string algorithmName)
    {
        var viewport = new GridViewport(grid);
        viewport.FitTo(Width, Height);

        var context = new SceneContext(viewport, new[] { robot }, robot.Id, map, goal, algorithmName);

        using var bitmap = new Bitmap(Width, Height, PixelFormat.Format32bppPArgb);
        using var scene = new SceneRenderer();
        SkiaBitmapSurface.DrawOn(bitmap, canvas => scene.Draw(canvas, context));

        bitmap.Save(Path.Combine(directory, fileName), ImageFormat.Png);
    }
}
