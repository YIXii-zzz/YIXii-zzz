using System.Text.Json;
using System.Text.Json.Serialization;
using Rcs.Core.Grid;

namespace Rcs.Core.Persistence;

// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Persistence（数据持久化）
// ═══════════════════════════════════════════════════════════════════
// 把地图的「场地结构」存成文件、从文件还原，并在还原前校验数据合法。
//   · MapDocument.cs（本文件）—— 磁盘格式的唯一契约（DTO）+ 与领域类型的转换；
//   · MapFile.cs             —— 文件读写与校验，失败抛 MapLoadException。
//
// 边界（刻意划定）：本模块<b>只认识 Grid 与 RobotPhysicalSpec 的常量</b>，
// 不认识 Robot、SimulationEngine、TrafficCoordinator，更不认识任何 UI 类型。
// 「把新地图装进正在运行的系统」是调用方（UI）的职责——见 MainForm.ReloadMap。
// 这样持久化可以脱离窗体与仿真线程单独测试。
//
// 依赖方向：Persistence → Grid / Robots（只取常量），不被 Grid 依赖。
// ═══════════════════════════════════════════════════════════════════

/// <summary>
/// 地图文件的内存表示，同时也是 JSON 的序列化契约。
/// <para>
/// <b>为什么不直接把 <see cref="GridDefinition"/> 与 <see cref="GridObstacleMap"/> 序列化？</b>
/// 那两个类型是运行期模型：<c>GridObstacleMap</c> 内部是一维 <c>bool[]</c>，
/// 直接序列化会得到 <c>[false,false,true,...]</c> 这样既不可读、也无法手工编辑的数组，
/// 而且 30×30 就有 900 个布尔字面量。DTO 把障碍写成坐标对，文件可读、可 diff。
/// 更重要的是：文件格式一旦发布就是<b>对外契约</b>，不该随内部字段重构而漂移。
/// </para>
/// <para>
/// <b>为什么不含起点/终点？</b>地图只描述场地结构（尺寸 + 货架布局）。
/// 车从哪出发、去哪，是任务数据而不是地图数据——把两者混在一起会导致
/// 「换个任务就要另存一份地图」。
/// </para>
/// </summary>
public sealed class MapDocument
{
    /// <summary>当前支持的文件格式版本。读取到其它版本一律拒绝，避免静默读错字段。</summary>
    public const int CurrentFormatVersion = 1;

    /// <summary>地图名称，用于界面显示与「另存为」的默认文件名。</summary>
    public string Name { get; set; } = "未命名地图";

    /// <summary>文件格式版本。</summary>
    public int FormatVersion { get; set; } = CurrentFormatVersion;

    /// <summary>列数（横向格子数）。</summary>
    public int Columns { get; set; }

    /// <summary>行数（纵向格子数）。</summary>
    public int Rows { get; set; }

    /// <summary>每格的物理边长（米）。</summary>
    public double CellMeters { get; set; }

    /// <summary>障碍格坐标（列, 行）。</summary>
    public List<MapCell> Obstacles { get; set; } = new();

    /// <summary>
    /// 序列化设置：camelCase + 缩进 + 忽略 null + 中文原生输出（不转义为 \uXXXX）。
    /// <para>
    /// 单独暴露成静态属性而不是在每个调用点 new，是为了让「保存出来的文件」
    /// 与「测试断言的文件」用同一套策略——否则很容易出现「读得回来但格式对不上断言」。
    /// </para>
    /// </summary>
    public static JsonSerializerOptions SerializerOptions { get; } = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        WriteIndented = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
    };

    /// <summary>由运行期地图与物理定义构造文档（保存路径）。</summary>
    public static MapDocument From(string name, GridDefinition grid, GridObstacleMap map)
    {
        ArgumentNullException.ThrowIfNull(grid);
        ArgumentNullException.ThrowIfNull(map);

        if (map.Columns != grid.Columns || map.Rows != grid.Rows)
        {
            // 不变量：障碍地图与物理定义必须同尺寸，否则保存出的文件自相矛盾。
            throw new ArgumentException(
                $"障碍地图尺寸 {map.Columns}×{map.Rows} 与格定义 {grid.Columns}×{grid.Rows} 不一致。",
                nameof(map));
        }

        var document = new MapDocument
        {
            Name = name,
            FormatVersion = CurrentFormatVersion,
            Columns = grid.Columns,
            Rows = grid.Rows,
            CellMeters = grid.CellMeters,
        };

        foreach (var cell in map.BlockedCells())
        {
            document.Obstacles.Add(new MapCell { Column = cell.Column, Row = cell.Row });
        }

        return document;
    }

    /// <summary>由文档还原物理定义（载入路径）。调用方须先通过校验。</summary>
    public GridDefinition ToGrid() => new(Columns, Rows, CellMeters);

    /// <summary>由文档还原障碍地图（载入路径）。调用方须先通过校验。</summary>
    public GridObstacleMap ToObstacleMap()
    {
        var map = new GridObstacleMap(Columns, Rows);
        foreach (var cell in Obstacles)
        {
            map.SetBlocked(new GridPoint(cell.Column, cell.Row));
        }

        return map;
    }
}

/// <summary>一个格子坐标，用于 JSON 中表示障碍位置。</summary>
public sealed class MapCell
{
    public int Column { get; set; }

    public int Row { get; set; }
}
