using Rcs.Core.Grid;

namespace Rcs.Core.Grid;

/// <summary>
/// 工作台（作业台）定义与拓扑模型。
/// 默认地图左侧靠墙布置 4 个独立工作台（每个仅占靠墙 1 格），
/// 机器人可自由驶入工作台，其所在格即放货作业与停驻点。
/// </summary>
public sealed record WorkstationZone(
    int Id,
    int StartColumn,
    int StartRow,
    int EndColumn,
    int EndRow)
{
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
    /// 工位正前方的驶出格（与中心同一行、紧贴工作台右侧的通道格）。
    /// <para>
    /// 出生与放货完成后必须先到这个格，车才是「直着开出工位」而不是
    /// 原地转向去挤货架通道；随后的随机派题从这里开始。
    /// </para>
    /// </summary>
    public GridPoint ExitCell => new(EndColumn + 1, CenterCell.Row);

    /// <summary>工作台下方入口缓冲格（位于工作台下方一格的走廊位置，供返程回车）。</summary>
    public GridPoint BelowEntranceCell => new(EndColumn + 1, EndRow + 1);

    /// <summary>
    /// 工作台<b>正下方</b>贴墙格：返程放货的进口。
    /// <para>
    /// <b>为什么回程不能走 <see cref="ExitCell"/>：</b>那一格是「完成任务、准备重新出站」
    /// 的起点，出站车流与回程车流在同一点交汇必然互相顶住——一台等进、一台等出，
    /// 单格通道无法错车。
    /// </para>
    /// <para>
    /// 实测（<c>return-diag</c>，四个工作台全部命中）：从 <see cref="BelowEntranceCell"/>
    /// 直接去中心格的 A* 会选择 <c>(1,4) → (1,3) → (0,3)</c>，恰好穿过驶出格 (1,3)。
    /// 改从本格进入后路径变成 <c>(1,4) → (0,4) → (0,3)</c>，沿墙纵向进站，
    /// 与出站车流彻底分离——这就是「回程走外侧、出程走内侧」的双通道动线。
    /// </para>
    /// </summary>
    public GridPoint BelowCenterCell => new(StartColumn, EndRow + 1);

    /// <summary>该工作台覆盖的所有物理网格单元集合。</summary>
    public bool Contains(GridPoint pt)
        => pt.Column >= StartColumn && pt.Column <= EndColumn
        && pt.Row >= StartRow && pt.Row <= EndRow;

    /// <summary>
    /// 该格是否落在「本工作台的作业范围」内——工位自身，或它的驶出/入口缓冲格。
    /// <para>
    /// <b>为什么入口缓冲格也要算：</b>回车放货是两段式（先到下方入口格，再拐进中心格）。
    /// 车停在入口格那一段时车体还没压到工位内部，但下一步就是中心格；
    /// 此刻若在中心生成新车，两车立刻迎面贴死。
    /// </para>
    /// </summary>
    public bool OwnsTargetCell(GridPoint pt)
        => Contains(pt) || pt == ExitCell || pt == BelowEntranceCell;
}

/// <summary>
/// 默认工作台仓库布局管理中心。
/// </summary>
public static class WarehouseLayout
{
    /// <summary>
    /// 默认地图配置的 4 个工作台工位：每个仅保留靠墙（列 0）中间的那一格。
    /// <list type="bullet">
    ///   <item>WS 1: 中心 (0,3)，驶出格 (1,3)，下方入口格 (1,4)</item>
    ///   <item>WS 2: 中心 (0,9)，驶出格 (1,9)，下方入口格 (1,10)</item>
    ///   <item>WS 3: 中心 (0,15)，驶出格 (1,15)，下方入口格 (1,16)</item>
    ///   <item>WS 4: 中心 (0,21)，驶出格 (1,21)，下方入口格 (1,22)</item>
    /// </list>
    /// <para>
    /// <b>为什么缩成单格：</b>工作台本身不承担通行功能，占 2×3 格只是在
    /// 最左侧白白吃掉可用面积——那里本该是「工作台到货架之间」的活动空间。
    /// 缩成靠墙一格后，工位到货架的可通行通道从 5 列扩到 9 列。
    /// </para>
    /// </summary>
    public static readonly WorkstationZone[] Workstations = new[]
    {
        new WorkstationZone(1, 0, 3, 0, 3),
        new WorkstationZone(2, 0, 9, 0, 9),
        new WorkstationZone(3, 0, 15, 0, 15),
        new WorkstationZone(4, 0, 21, 0, 21),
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
