using Rcs.Core.Grid;
using SkiaSharp;

namespace Rcs.UI.Rendering;

// ═══════════════════════════════════════════════════════════════════
// MarkLayers.cs —— 两个「标记类」图层：障碍块 + 目的地准星
// ═══════════════════════════════════════════════════════════════════
// 合并自 ObstacleLayer.cs 与 GoalLayer.cs：两者都是「把地图上的静态标记
// 画出来」的轻量 ILayer 实现，结构同形（持画笔 → 按格绘制 → 释放），
// 放一起便于对照。类型名保持不变，SceneRenderer 的装配零改动。
// ═══════════════════════════════════════════════════════════════════

/// <summary>
/// 障碍物图层：把 <see cref="Pathfinding.GridObstacleMap"/> 里被占用的格子画成深灰实心块。
/// <para>
/// <b>它是怎么接进渲染管线的？</b>只需实现 <see cref="ILayer"/> 并在
/// <see cref="SceneRenderer"/> 的默认构造里排到网格之后、机器人之前，
/// <b>不需要改动 <see cref="View.GridViewControl"/> 的任何一行代码</b>。
/// 这正是图层接口抽象的直接回报，也是本项目「模块解耦」的可验证证据。
/// </para>
/// </summary>
public sealed class ObstacleLayer : ILayer, IDisposable
{
    /// <summary>通用障碍底色与边框。</summary>
    private readonly SKPaint _fill = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.Obstacle,
        IsAntialias = false,
    };

    private readonly SKPaint _edge = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1f,
        Color = Palette.ObstacleEdge,
        IsAntialias = false,
    };

    /// <summary>最左侧工作台工位专用填充色（工位青蓝）。</summary>
    private readonly SKPaint _wsFill = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.Workstation,
        IsAntialias = false,
    };

    /// <summary>最左侧工作台外边框（深海蓝）。</summary>
    private readonly SKPaint _wsEdge = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1.5f,
        Color = Palette.WorkstationEdge,
        IsAntialias = false,
    };

    /// <summary>工作台内凹操作台面填充色（天蓝）。</summary>
    private readonly SKPaint _wsTop = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.WorkstationTop,
        IsAntialias = false,
    };

    /// <summary>休息区/等待泊位填充画笔（森林绿半透明）。</summary>
    private readonly SKPaint _parkingFill = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.ParkingFill,
        IsAntialias = false,
    };

    /// <summary>休息区/等待泊位边框画笔（祖母绿）。</summary>
    private readonly SKPaint _parkingEdge = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1.2f,
        Color = Palette.ParkingEdge,
        IsAntialias = false,
    };

    /// <summary>立体货架区填充色（深蓝灰工业钢构色）。</summary>
    private readonly SKPaint _shelfFill = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.Shelf,
        IsAntialias = false,
    };

    /// <summary>立体货架外边框（深黑蓝）。</summary>
    private readonly SKPaint _shelfEdge = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1f,
        Color = Palette.ShelfEdge,
        IsAntialias = false,
    };

    /// <summary>立体货架横梁层板线（中冷灰）。</summary>
    private readonly SKPaint _shelfBeam = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1f,
        Color = Palette.ShelfBeam,
        IsAntialias = false,
    };

    /// <summary>立体货架安全警示斜纹（黄色）。</summary>
    private readonly SKPaint _shelfStripe = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 1.5f,
        Color = Palette.ShelfStripe,
        IsAntialias = false,
    };

    public string Name => "obstacles";

    public void Draw(SKCanvas canvas, SceneContext context)
    {
        ArgumentNullException.ThrowIfNull(canvas);

        if (context.ObstacleMap is not { } map)
        {
            return;
        }

        var viewport = context.Viewport;
        var cell = viewport.PixelsPerCell;

        // 1) 绘制工作台区域（工作台不作为物理障碍，高透明度呈现可通行区域）
        foreach (var ws in WarehouseLayout.Workstations)
        {
            for (var r = ws.StartRow; r <= ws.EndRow; r++)
            {
                for (var c = ws.StartColumn; c <= ws.EndColumn; c++)
                {
                    var corner = viewport.ToScreen(
                        (float)(c * viewport.Grid.CellMeters),
                        (float)(r * viewport.Grid.CellMeters));

                    var left = MathF.Round((float)corner.X);
                    var top = MathF.Round((float)corner.Y);
                    var size = MathF.Round((float)cell);

                    canvas.DrawRect(left, top, size, size, _wsFill);
                    canvas.DrawRect(left, top, size, size, _wsEdge);

                    if (size >= 10f)
                    {
                        var inset = MathF.Max(2f, size * 0.18f);
                        canvas.DrawRect(left + inset, top + inset, size - (inset * 2f), size - (inset * 2f), _wsTop);
                    }
                }
            }
        }

        // 1.5) 绘制上下休息区/等待泊位（ParkingSlots）
        foreach (var slot in ParkingLayout.AllSlots)
        {
            var corner = viewport.ToScreen(
                (float)(slot.Column * viewport.Grid.CellMeters),
                (float)(slot.Row * viewport.Grid.CellMeters));

            var left = MathF.Round((float)corner.X);
            var top = MathF.Round((float)corner.Y);
            var size = MathF.Round((float)cell);

            canvas.DrawRect(left + 1f, top + 1f, size - 2f, size - 2f, _parkingFill);
            canvas.DrawRect(left + 1f, top + 1f, size - 2f, size - 2f, _parkingEdge);
        }

        // 2) 绘制物理障碍物（长条立体货架与立柱）
        for (var row = 0; row < map.Rows; row++)
        {
            for (var column = 0; column < map.Columns; column++)
            {
                if (!map.IsBlocked(new GridPoint(column, row)))
                {
                    continue;
                }

                // 用格子的左上角换算成屏幕坐标；宽高直接取一格像素数。
                var corner = viewport.ToScreen(
                    (float)(column * viewport.Grid.CellMeters),
                    (float)(row * viewport.Grid.CellMeters));

                var left = MathF.Round((float)corner.X);
                var top = MathF.Round((float)corner.Y);
                var size = MathF.Round((float)cell);

                // 核心区分：最左侧 (列 0~2) 为工作台，右侧/中间为货架
                if (column <= 2)
                {
                    // 1) 绘制工作台：工位青蓝底 + 深蓝边框
                    canvas.DrawRect(left, top, size, size, _wsFill);
                    canvas.DrawRect(left, top, size, size, _wsEdge);

                    // 内部工作台操作台细节（内缩台面与操作区标记）
                    if (size >= 10f)
                    {
                        var inset = MathF.Max(2f, size * 0.18f);
                        canvas.DrawRect(left + inset, top + inset, size - (inset * 2f), size - (inset * 2f), _wsTop);
                    }
                }
                else
                {
                    // 2) 绘制立体长条货架：深蓝灰钢构底 + 货架横梁层板与斜警示纹
                    canvas.DrawRect(left, top, size, size, _shelfFill);
                    canvas.DrawRect(left, top, size, size, _shelfEdge);

                    if (size >= 10f)
                    {
                        // 绘制两道水平货架层板线
                        var y1 = MathF.Round(top + (size * 0.35f));
                        var y2 = MathF.Round(top + (size * 0.70f));
                        canvas.DrawLine(left + 2f, y1, left + size - 2f, y1, _shelfBeam);
                        canvas.DrawLine(left + 2f, y2, left + size - 2f, y2, _shelfBeam);

                        // 当缩放足够大时在左上角绘制警示斜纹
                        if (size >= 18f)
                        {
                            canvas.DrawLine(left + 3f, top + 7f, left + 7f, top + 3f, _shelfStripe);
                        }
                    }
                }
            }
        }
    }

    public void Dispose()
    {
        _fill.Dispose();
        _edge.Dispose();
        _wsFill.Dispose();
        _wsEdge.Dispose();
        _wsTop.Dispose();
        _shelfFill.Dispose();
        _shelfEdge.Dispose();
        _shelfBeam.Dispose();
        _shelfStripe.Dispose();
    }
}

/// <summary>
/// 目的地图层：在目标格画一个「准星」标记，让用户一眼看到机器人正往哪里走。
/// <para>
/// 也是纯 <see cref="ILayer"/> 实现，与 <see cref="ObstacleLayer"/> 一起
/// 验证了「加图层不动控件」这一架构性质。
/// </para>
/// </summary>
public sealed class GoalLayer : ILayer, IDisposable
{
    /// <summary>准星外圈与十字线的主色。</summary>
    private readonly SKPaint _ring = new()
    {
        Style = SKPaintStyle.Stroke,
        StrokeWidth = 2f,
        Color = Palette.Goal,
        IsAntialias = true,
    };

    /// <summary>目标格的淡色底，用来标示「这一整格是目的地」而不是只有一个点。</summary>
    private readonly SKPaint _fill = new()
    {
        Style = SKPaintStyle.Fill,
        Color = Palette.GoalFill,
        IsAntialias = false,
    };

    public string Name => "goal";

    public void Draw(SKCanvas canvas, SceneContext context)
    {
        ArgumentNullException.ThrowIfNull(canvas);

        if (context.GoalCell is not { } goal)
        {
            return;
        }

        var viewport = context.Viewport;
        var cellMeters = viewport.Grid.CellMeters;

        var topLeft = viewport.ToScreen(
            (float)(goal.Column * cellMeters),
            (float)(goal.Row * cellMeters));

        var size = MathF.Round((float)viewport.PixelsPerCell);
        var left = MathF.Round((float)topLeft.X);
        var top = MathF.Round((float)topLeft.Y);

        // 1) 整格淡底。
        canvas.DrawRect(left, top, size, size, _fill);

        // 2) 格心准星：一个圆 + 四条短线，即使格子很小也能看出这是「目的地」。
        var cx = left + (size / 2f);
        var cy = top + (size / 2f);
        var radius = MathF.Max(6f, size * 0.28f);
        var tick = MathF.Max(3f, radius * 0.45f);

        canvas.DrawCircle(cx, cy, radius, _ring);
        canvas.DrawLine(cx - radius - tick, cy, cx - radius + tick, cy, _ring);
        canvas.DrawLine(cx + radius - tick, cy, cx + radius + tick, cy, _ring);
        canvas.DrawLine(cx, cy - radius - tick, cx, cy - radius + tick, _ring);
        canvas.DrawLine(cx, cy + radius - tick, cx, cy + radius + tick, _ring);
    }

    public void Dispose()
    {
        _ring.Dispose();
        _fill.Dispose();
    }
}
