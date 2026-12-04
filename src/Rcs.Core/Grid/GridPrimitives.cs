namespace Rcs.Core.Grid;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Grid（栅格与坐标）
// ═══════════════════════════════════════════════════════════════════
// 全项目的「空间语言」：格子编号、朝向、物理定义与坐标换算都在这里定义。
//   · GridPrimitives.cs（本文件）—— GridPoint / GridDefinition / GridDirection
//     三个基础类型：地图由什么构成、朝向如何运算；
//   · GridCellGeometry.cs —— 格 ↔ 米 的唯一换算实现（格心基准、Floor 取整）；
//   · GridViewport.cs     —— 米 ↔ 屏幕像素 的换算与缩放/平移状态（纯数学，无 UI 依赖）；
//   · GridObstacleMap.cs  —— 障碍地图（唯一输入，一维 bool[] 缓存友好）；
//   · DriveTrain.cs       —— 逐格底盘的派生视图（当前格/朝向，已退化为纯派生量）。
// 约定：世界原点左上角，X 向右、Y 向下，单位米；格 (c,r) 的中心 = ((c+0.5)·边长, (r+0.5)·边长)。
// 依赖方向：Grid 只依赖 Geometry（RectF），被所有上层模块使用。
// ═══════════════════════════════════════════════════════════════════

/// <summary>栅格节点坐标（列、行）。节点(0,0) 位于地图左上角。</summary>
public readonly record struct GridPoint(int Column, int Row)
{
    public GridPoint Clamp(int columns, int rows) => new(
        Math.Clamp(Column, 0, columns - 1),
        Math.Clamp(Row, 0, rows - 1));
}

/// <summary>
/// 栅格地图的物理定义：列数 × 行数，每格的边长为真实物理尺寸（米）。
/// 世界坐标原点位于栅格左上角，X 向右、Y 向下，单位米。
/// </summary>
public sealed record GridDefinition(int Columns, int Rows, double CellMeters)
{
    /// <summary>课题要求：30×30 网格，每格 0.55 米。</summary>
    public static GridDefinition Default { get; } = new(30, 30, 0.55);

    /// <summary>地图总宽度（米）。</summary>
    public double WidthMeters => Columns * CellMeters;

    /// <summary>地图总高度（米）。</summary>
    public double HeightMeters => Rows * CellMeters;
}

/// <summary>
/// 栅格朝向。数值顺序按顺时针排列（North→East→South→West），
/// 因此左转 = 减 1、右转 = 加 1，取模即可。
/// </summary>
public enum GridDirection
{
    North = 0,
    East = 1,
    South = 2,
    West = 3,
}

public static class GridDirectionExtensions
{
    /// <summary>左转 90°（屏幕上逆时针）。</summary>
    public static GridDirection TurnLeft(this GridDirection direction)
        => (GridDirection)((((int)direction - 1) % 4 + 4) % 4);

    /// <summary>右转 90°（屏幕上顺时针）。</summary>
    public static GridDirection TurnRight(this GridDirection direction)
        => (GridDirection)(((int)direction + 1) % 4);

    /// <summary>该朝向前进一格对应的列、行增量。行号向下为正，所以 North 是 -1。</summary>
    public static (int DeltaColumn, int DeltaRow) Delta(this GridDirection direction) => direction switch
    {
        GridDirection.North => (0, -1),
        GridDirection.East => (1, 0),
        GridDirection.South => (0, 1),
        GridDirection.West => (-1, 0),
        _ => (0, 0),
    };

    /// <summary>绘制用弧度：0 为 +X 方向（东）。</summary>
    public static double HeadingRadians(this GridDirection direction) => direction switch
    {
        GridDirection.North => -Math.PI / 2,
        GridDirection.East => 0,
        GridDirection.South => Math.PI / 2,
        GridDirection.West => Math.PI,
        _ => 0,
    };

    public static string DisplayName(this GridDirection direction) => direction switch
    {
        GridDirection.North => "北",
        GridDirection.East => "东",
        GridDirection.South => "南",
        GridDirection.West => "西",
        _ => "?",
    };
}
