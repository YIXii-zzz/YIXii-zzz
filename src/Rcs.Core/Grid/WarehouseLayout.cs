using Rcs.Core.Grid;

namespace Rcs.Core.Grid;

/// <summary>
/// 工作台（作业台）定义与拓扑模型。
/// 默认地图左侧靠墙与右侧靠墙各布置 4 个独立工作台（每个仅占靠墙 1 格），
/// 机器人可自由驶入工作台，其所在格即放货作业与停驻点。
/// </summary>
public sealed record WorkstationZone(
    int Id,
    int StartColumn,
    int StartRow,
    int EndColumn,
    int EndRow)
{
    /// <summary>是否为右侧靠墙工位（列号靠右，出入动线呈镜像）。</summary>
    public bool IsRightSide => StartColumn > 0;

    /// <summary>
    /// 工作台作业与停驻格（靠墙那一列、上下覆盖范围的正中一行）。
    /// <para>
    /// 用区间中点求行号而不是 <c>StartRow + 1</c>：工作台可配置成单格
    /// （<see cref="StartRow"/> == <see cref="EndRow"/>），此时 <c>+1</c>
    /// 会落到工作台区域之外，车会派到墙外去。
    /// </para>
    /// </summary>
    public GridPoint CenterCell => new(StartColumn, (StartRow + EndRow) / 2);

    /// <summary>
    /// 工位正前方的驶出格（与中心同一行、紧贴工作台开阔侧的通道格）。
    /// <para>
    /// 出生与放货完成后必须先到这个格，车才是「直着开出工位」而不是
    /// 原地转向去挤货架通道；随后的随机派题从这里开始。
    /// 左侧工位向东直出（Column + 1），右侧工位向西直出（Column - 1）。
    /// </para>
    /// </summary>
    public GridPoint ExitCell => IsRightSide
        ? new(StartColumn - 1, CenterCell.Row)
        : new(EndColumn + 1, CenterCell.Row);

    /// <summary>
    /// 工作台正下方格（返程放货直达格）：小车从货架直接前往此格，随后向北走一格回到工作台中心。
    /// 左右工作台均统一为正下方一格：左侧为 (0, EndRow + 1)，右侧为 (35, EndRow + 1)。
    /// </summary>
    public GridPoint BelowCell => new(StartColumn, EndRow + 1);

    /// <summary>工作台正下方格别名。</summary>
    public GridPoint BelowCenterCell => BelowCell;

    /// <summary>工作台回程入口格别名（直接指向工作台正下方格）。</summary>
    public GridPoint BelowEntranceCell => BelowCell;

    /// <summary>该工作台覆盖的所有物理网格单元集合。</summary>
    public bool Contains(GridPoint pt)
        => pt.Column >= StartColumn && pt.Column <= EndColumn
        && pt.Row >= StartRow && pt.Row <= EndRow;

    /// <summary>
    /// 该格是否落在「本工作台的作业范围」内——工位自身，或它的驶出/下方缓冲格。
    /// </summary>
    public bool OwnsTargetCell(GridPoint pt)
        => Contains(pt) || pt == ExitCell || pt == BelowCell;
}

/// <summary>
/// 默认工作台仓库布局管理中心。
/// </summary>
public static class WarehouseLayout
{
    /// <summary>
    /// 默认地图配置的 8 个工作台工位：
    /// <list type="bullet">
    ///   <item>左侧 WS 1: 中心 (0,3)，驶出格 (1,3)，下方入口格 (1,4)</item>
    ///   <item>左侧 WS 2: 中心 (0,9)，驶出格 (1,9)，下方入口格 (1,10)</item>
    ///   <item>左侧 WS 3: 中心 (0,15)，驶出格 (1,15)，下方入口格 (1,16)</item>
    ///   <item>左侧 WS 4: 中心 (0,21)，驶出格 (1,21)，下方入口格 (1,22)</item>
    ///   <item>右侧 WS 5: 中心 (35,3)，驶出格 (34,3)，下方入口格 (34,4)</item>
    ///   <item>右侧 WS 6: 中心 (35,9)，驶出格 (34,9)，下方入口格 (34,10)</item>
    ///   <item>右侧 WS 7: 中心 (35,15)，驶出格 (34,15)，下方入口格 (34,16)</item>
    ///   <item>右侧 WS 8: 中心 (35,21)，驶出格 (34,21)，下方入口格 (34,22)</item>
    /// </list>
    /// </summary>
    public static readonly WorkstationZone[] Workstations = new[]
    {
        new WorkstationZone(1, 0, 3, 0, 3),
        new WorkstationZone(2, 0, 9, 0, 9),
        new WorkstationZone(3, 0, 15, 0, 15),
        new WorkstationZone(4, 0, 21, 0, 21),
        new WorkstationZone(5, 35, 3, 35, 3),
        new WorkstationZone(6, 35, 9, 35, 9),
        new WorkstationZone(7, 35, 15, 35, 15),
        new WorkstationZone(8, 35, 21, 35, 21),
    };

    /// <summary>
    /// 该布局适用的地图尺寸：36×24 的默认仓储地图。
    /// <para>
    /// <b>为什么必须按尺寸限定：</b>工作台坐标是绝对格号 (0,3)/(0,9)/(0,15)/(0,21)。
    /// 若不判尺寸，30×30 等通用测试地图上的同一批格也会被当成工位——
    /// 于是普通寻路被「不得穿越工作台」挡住，出现本该直行的路口测试被迫绕路、
    /// 多机漫游瞬时归零等一连串与仓储毫无关系的失败。
    /// </para>
    /// </summary>
    public const int WarehouseColumns = 36;

    /// <summary>该布局适用的地图行数：24。</summary>
    public const int WarehouseRows = 24;

    /// <summary>
    /// 给定网格是否就是默认仓储地图（尺寸匹配才启用工作台语义）。
    /// </summary>
    public static bool AppliesTo(GridDefinition grid)
    {
        ArgumentNullException.ThrowIfNull(grid);
        return grid.Columns == WarehouseColumns && grid.Rows == WarehouseRows;
    }

    /// <summary>
    /// 判定某个格点是否属于工作台工位区域。
    /// </summary>
    public static bool IsWorkstationCell(GridPoint pt)
    {
        for (var i = 0; i < Workstations.Length; i++)
        {
            if (Workstations[i].Contains(pt))
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>
    /// 查找指定格点所在的工作台，不存在返回 null。
    /// </summary>
    public static WorkstationZone? FindWorkstation(GridPoint pt)
    {
        for (var i = 0; i < Workstations.Length; i++)
        {
            if (Workstations[i].Contains(pt))
            {
                return Workstations[i];
            }
        }
        return null;
    }
}
