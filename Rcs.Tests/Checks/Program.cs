using System.Drawing;
using Rcs.Checks;
using Rcs.Core.Checks;
using Rcs.Core.Grid;

// 直接调用 Rcs.Core 里真实使用的换算代码做断言，不复制一套等价逻辑。
var grid = GridDefinition.Default;

// 1) 课题硬指标：30×30 格，每格 0.55 m，整幅 16.5 m × 16.5 m。
Check.Equal("列数", 30, grid.Columns);
Check.Equal("行数", 30, grid.Rows);
Check.Equal("格边长(m)", 0.55, grid.CellMeters);
Check.Near("总宽度(m)", 16.5, grid.WidthMeters);
Check.Near("总高度(m)", 16.5, grid.HeightMeters);

// 2) 世界坐标 <-> 屏幕坐标必须可逆（任意缩放/平移后依然可逆）。
var viewport = new GridViewport(grid);
viewport.FitTo(1100, 780);
viewport.Pan(-137.5, 42.25);
viewport.ZoomAt(new PointF(600f, 400f), 1.15);

foreach (var (wx, wy) in new[] { (0d, 0d), (0.55, 0.55), (8.25, 3.3), (16.5, 16.5) })
{
    var screen = viewport.WorldToScreen(new PointF((float)wx, (float)wy));
    var back = viewport.ScreenToWorld(screen);
    Check.Near($"世界→屏幕→世界 X @({wx},{wy})", wx, back.X, 1e-3);
    Check.Near($"世界→屏幕→世界 Y @({wx},{wy})", wy, back.Y, 1e-3);
}

// 3) 屏幕上的格间距必须等于 PixelsPerCell，保证任何缩放下比例尺一致。
var cellTopLeft = viewport.WorldToScreen(new PointF(0f, 0f));
var cellStep = viewport.WorldToScreen(new PointF(0.55f, 0.55f));
Check.Near("X 方向单格像素", viewport.PixelsPerCell, cellStep.X - cellTopLeft.X, 1e-2);
Check.Near("Y 方向单格像素", viewport.PixelsPerCell, cellStep.Y - cellTopLeft.Y, 1e-2);
Check.Near("单格像素 = 缩放 × 格边长", viewport.PixelsPerMeter * 0.55, viewport.PixelsPerCell, 1e-6);

// 4) 以光标为锚点缩放：锚点下的世界坐标必须不动。
var anchor = new PointF(640f, 360f);
var worldBefore = viewport.ScreenToWorld(anchor);
viewport.ZoomAt(anchor, 1.15);
var worldAfter = viewport.ScreenToWorld(anchor);
Check.Near("缩放锚点 X 不漂移", worldBefore.X, worldAfter.X, 1e-3);
Check.Near("缩放锚点 Y 不漂移", worldBefore.Y, worldAfter.Y, 1e-3);

// 5) 缩放上下限必须生效，避免画布被滚成无穷大或缩到看不见。
for (var i = 0; i < 200; i++)
{
    viewport.ZoomAt(anchor, 1.15);
}

Check.Near("放大上限(px/m)", GridViewport.MaxPixelsPerMeter, viewport.PixelsPerMeter, 1e-6);

for (var i = 0; i < 400; i++)
{
    viewport.ZoomAt(anchor, 1d / 1.15);
}

Check.Near("缩小下限(px/m)", GridViewport.MinPixelsPerMeter, viewport.PixelsPerMeter, 1e-6);

// 6) 拖拽平移必须是 1:1 跟手。
viewport.FitTo(1100, 780);
var originBefore = viewport.Origin;
viewport.Pan(30.5, -12.25);
Check.Near("平移 X 跟手", originBefore.X + 30.5, viewport.Origin.X, 1e-3);
Check.Near("平移 Y 跟手", originBefore.Y - 12.25, viewport.Origin.Y, 1e-3);

// 7) 复位后整幅地图必须完整落在视口内且居中（16.5m 正方形，1100×780 下按高度受限）。
viewport.FitTo(1100, 780);
var topLeft = viewport.WorldToScreen(new PointF(0f, 0f));
var bottomRight = viewport.WorldToScreen(new PointF((float)grid.WidthMeters, (float)grid.HeightMeters));
Check.True("复位后左上角在视口内", topLeft.X >= 0 && topLeft.Y >= 0);
Check.True("复位后右下角在视口内", bottomRight.X <= 1100 && bottomRight.Y <= 780);
Check.True("水平居中", Math.Abs(topLeft.X - (1100 - bottomRight.X)) < 0.01);
Check.True("垂直居中", Math.Abs(topLeft.Y - (780 - bottomRight.Y)) < 0.01);
Check.Near("预留边距 36px（受限于高度方向）", 36d, topLeft.Y, 0.01);
Check.Near("正方形地图：受限方向决定边长", 780d - 72d, bottomRight.Y - topLeft.Y, 0.01);
Check.Near("不受限方向留白相等", Math.Abs(topLeft.X - (1100 - bottomRight.X)), 0d, 0.01);
Check.True("不受限方向留白更大", topLeft.X > 36d);

Console.WriteLine();
Console.WriteLine("=== 机器人运动学与多线程 ===");
RobotChecks.Run();

Console.WriteLine();
Console.WriteLine("=== 键盘驾驶 ===");
DriveChecks.Run();

Console.WriteLine();
Console.WriteLine("=== 寻路算法（Dijkstra / A*） ===");
PathfindingChecks.Run();

Console.WriteLine();
Console.WriteLine("=== 手动指定目的地 ===");
DestinationChecks.Run();

Console.WriteLine();
Console.WriteLine(Check.Failures == 0 ? "ALL CHECKS PASSED" : $"{Check.Failures} CHECK(S) FAILED");
return Check.Failures == 0 ? 0 : 1;
