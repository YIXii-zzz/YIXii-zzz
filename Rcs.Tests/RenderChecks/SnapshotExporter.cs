using System.Drawing;
using System.Drawing.Imaging;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.UI.Rendering;

namespace Rcs.Render.Checks;

/// <summary>
/// 把「真实寻路结果 + 真实渲染管线」导出成 PNG，供人工确认。
/// <para>
/// 这一步不是像素断言能替代的：像素断言只能证明「某个点是什么颜色」，
/// 无法告诉你「这条路径看起来是否真的绕开了货架」。
/// 两者互补：断言防回归，导图看整体。
/// </para>
/// </summary>
internal static class SnapshotExporter
{
    private const int Width = 900;
    private const int Height = 760;

    /// <summary>导出两种算法的寻路结果对比图、货架与工作台场景图以及完整 UI 界面预览。</summary>
    public static void Export(string directory)
    {
        Directory.CreateDirectory(directory);

        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var start = new GridPoint(0, grid.Rows - 1);
        var goal = new GridPoint(grid.Columns - 1, 0);

        ExportOne(directory, "path-astar.png", grid, map, start, goal, new AStarPathfinder(), "A*");
        ExportOne(directory, "path-dijkstra.png", grid, map, start, goal, new DijkstraPathfinder(), "Dijkstra");
        ExportOverlay(directory, "path-overlay.png", grid, map, start, goal);
        ExportShelfWarehouse(directory);
        ExportUiWindow(directory);
    }

    /// <summary>导出包含最左侧工作台与立体货架的真实仓储地图高清渲染图。</summary>
    private static void ExportShelfWarehouse(string directory)
    {
        var mapPath = Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "../../../../../maps/shelf-warehouse.json"));
        if (!File.Exists(mapPath))
        {
            return;
        }

        var doc = Rcs.Core.Persistence.MapFile.Load(mapPath);
        var grid = doc.ToGrid();
        var map = doc.ToObstacleMap();

        var viewport = new GridViewport(grid);
        viewport.FitTo(Width, Height);

        var start = new GridPoint(2, 6);
        var goal = new GridPoint(32, 4);
        var pathResult = new AStarPathfinder().Search(map, start, goal);
        var robot = MakeRouteSnapshot(1, grid, pathResult.Path.Length > 0 ? pathResult.Path : new[] { start });

        using var bitmap = new Bitmap(Width, Height, PixelFormat.Format32bppPArgb);
        using var gridRenderer = new GridRenderer();
        using var obstacles = new ObstacleLayer();
        using var goalLayer = new GoalLayer();
        using var robots = new RobotRenderer();

        SkiaBitmapSurface.DrawOn(bitmap, canvas =>
        {
            var baseContext = new SceneContext(viewport, Array.Empty<RobotSnapshot>(), null, map, goal, null);
            gridRenderer.Draw(canvas, baseContext);
            obstacles.Draw(canvas, baseContext);
            goalLayer.Draw(canvas, baseContext);
            robots.Draw(canvas, new SceneContext(viewport, new[] { robot }, null, map, goal, "A*"));
        });

        var outPath = Path.Combine(directory, "shelf-warehouse-map.png");
        bitmap.Save(outPath, ImageFormat.Png);
        Console.WriteLine($"  已导出工作台与货架地图场景：{outPath}");
    }

    /// <summary>导出包含顶栏、右侧控制台和画布的整窗 UI 界面真实渲染图。</summary>
    private static void ExportUiWindow(string directory)
    {
        try
        {
            using var form = new Rcs.UI.Forms.MainForm();
            form.Width = 1500;
            form.Height = 920;

            form.Show();
            Application.DoEvents();
            System.Threading.Thread.Sleep(100);
            Application.DoEvents();

            using var bmp = new Bitmap(form.Width, form.Height, PixelFormat.Format32bppPArgb);
            form.DrawToBitmap(bmp, new Rectangle(0, 0, form.Width, form.Height));
            var outPath = Path.Combine(directory, "ui-preview.png");
            bmp.Save(outPath, ImageFormat.Png);
            Console.WriteLine($"  已导出整窗 UI 预览截图（默认地图）：{outPath} ({bmp.Width}x{bmp.Height})");
            form.Close();
        }
        catch (Exception ex)
        {
            Console.WriteLine($"  导出 UI 窗口截图异常：{ex.Message}");
        }
    }

    /// <summary>
    /// 把两条路径叠在同一张图上，直接看出走法差异。
    /// <para>
    /// 两条路径长度相同但走法不同时，叠图比看两张图来回切换更有效：
    /// 青色是 A*，橙色是 Dijkstra，重合段看起来会变成混色，分歧段一眼就能找到。
    /// </para>
    /// </summary>
    private static void ExportOverlay(
        string directory,
        string fileName,
        GridDefinition grid,
        GridObstacleMap map,
        GridPoint start,
        GridPoint goal)
    {
        var aStar = new AStarPathfinder().Search(map, start, goal);
        var dijkstra = new DijkstraPathfinder().Search(map, start, goal);

        if (!aStar.Found || !dijkstra.Found)
        {
            Console.WriteLine("  导出跳过：叠加图需要两条路径都存在");
            return;
        }

        var viewport = new GridViewport(grid);
        viewport.FitTo(Width, Height);

        var cellMeters = grid.CellMeters;

        // 两台"虚拟机器人"分别承载两条路径。用不同的 Id 便于在图例上区分。
        var aStarRobot = MakeRouteSnapshot(1, grid, aStar.Path);
        var dijkstraRobot = MakeRouteSnapshot(2, grid, dijkstra.Path);

        using var bitmap = new Bitmap(Width, Height, PixelFormat.Format32bppPArgb);

        // 必须在**一次** DrawOn 里画完两条路径。
        // 原因：SkiaBitmapSurface.DrawOn 每次调用都会先 canvas.Clear，
        // 分两次调用的话第二遍会把第一遍的结果整体擦掉（第一版就是这么写错的，
        // 导出的叠加图几乎全黑，文件只有 6.9KB）。
        using var gridRenderer = new GridRenderer();
        using var obstacles = new ObstacleLayer();
        using var goalLayer = new GoalLayer();
        using var robots = new RobotRenderer();

        SkiaBitmapSurface.DrawOn(bitmap, canvas =>
        {
            // 底层：网格 → 障碍 → 目标。
            var baseContext = new SceneContext(
                viewport, Array.Empty<RobotSnapshot>(), null, map, goal, null);

            gridRenderer.Draw(canvas, baseContext);
            obstacles.Draw(canvas, baseContext);
            goalLayer.Draw(canvas, baseContext);

            // 顶层：先画 A* 路径，再画 Dijkstra 路径，两者用不同颜色。
            robots.Draw(canvas, new SceneContext(
                viewport, new[] { aStarRobot }, null, map, goal, "A*"));

            robots.Draw(canvas, new SceneContext(
                viewport, new[] { dijkstraRobot }, null, map, goal, "Dijkstra"));
        });

        var path = Path.Combine(directory, fileName);
        bitmap.Save(path, ImageFormat.Png);

        Console.WriteLine(
            $"  已导出 {fileName}：A* 与 Dijkstra 叠加"
            + $"（代价均 {aStar.Cost:F0} 格，A* 扩展 {aStar.VisitedCount}，Dijkstra 扩展 {dijkstra.VisitedCount}）");
    }

    /// <summary>用一条格点路径构造机器人快照，坐标系仍是世界米。</summary>
    private static RobotSnapshot MakeRouteSnapshot(int id, GridDefinition grid, GridPoint[] path)
    {
        var route = path
            .Select(p => new PointF((float)(p.Column * grid.CellMeters), (float)(p.Row * grid.CellMeters)))
            .ToArray();

        return new RobotSnapshot(
            Id: id,
            XMeters: route[0].X,
            YMeters: route[0].Y,
            SpeedMetersPerSecond: 1.5,
            HeadingRadians: 0,
            IsMoving: true,
            RouteWorld: route);
    }

    private static void ExportOne(
        string directory,
        string fileName,
        GridDefinition grid,
        GridObstacleMap map,
        GridPoint start,
        GridPoint goal,
        IPathfinder finder,
        string algorithmName)
    {
        var result = finder.Search(map, start, goal);
        if (!result.Found)
        {
            Console.WriteLine($"  导出跳过：{finder.Name} 未找到路径");
            return;
        }

        var viewport = new GridViewport(grid);
        viewport.FitTo(Width, Height);

        // 用真实的 RobotSnapshot 承载路径，这样渲染走的是与程序内完全一样的代码路径。
        // 路径点取【格心】坐标，与 Robot 的行进基准一致；用格角会让每台车都画在网格线上。
        var route = result.Path
            .Select(p => new System.Drawing.PointF(
                (float)((p.Column + 0.5) * grid.CellMeters),
                (float)((p.Row + 0.5) * grid.CellMeters)))
            .ToArray();

        var robot = new RobotSnapshot(
            Id: 1,
            XMeters: route[0].X,
            YMeters: route[0].Y,
            SpeedMetersPerSecond: 1.5,
            HeadingRadians: 0,
            IsMoving: true,
            RouteWorld: route);

        var context = new SceneContext(
            viewport,
            new[] { robot },
            1,
            map,
            goal,
            algorithmName,
            RobotPhysicalSpec.ForGrid(grid),
            ShowClearance: true);

        using var bitmap = new Bitmap(Width, Height, PixelFormat.Format32bppPArgb);
        using var scene = new SceneRenderer();
        SkiaBitmapSurface.DrawOn(bitmap, canvas => scene.Draw(canvas, context));

        var path = Path.Combine(directory, fileName);
        bitmap.Save(path, ImageFormat.Png);

        Console.WriteLine(
            $"  已导出 {fileName}：{finder.Name} 代价 {result.Cost:F0} 格，"
            + $"扩展 {result.VisitedCount} 节点，{result.ElapsedMilliseconds:F2} ms");
    }
}
