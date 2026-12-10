using Rcs.Core.Grid;

namespace Rcs.Core.Tasks;

/// <summary>
/// 货架拓扑判据：把「贴着他车/货架」这类几何事实集中成一处可复用的判定。
/// <para>
/// 当前系统里「货架」并不是一门类型，而是 <see cref="GridObstacleMap"/> 中被标记为
/// 障碍的一片格（见该类型的模块注释）。因此「贴着货架的作业格」只能靠四邻域判定，
/// 这正是取货派题的候选集来源。分拣、回流、补货若需要复用同一口径，
/// 应调用本类而不是各自重写一遍邻域判断。
/// </para>
/// </summary>
public static class ShelfTopology
{
    /// <summary>
    /// 该格是否紧贴至少一个<b>地图内</b>的障碍格（即货架旁的可通行作业格）。
    /// <para>
    /// <b>为什么必须显式判断 <see cref="GridObstacleMap.Contains"/>：</b>
    /// <see cref="GridObstacleMap.IsBlocked"/> 把越界格也当成障碍返回 true。
    /// 若不排除越界，地图最右列 / 最下行的普通通道格会被误判成「贴着货架」，
    /// 派题候选集凭空多出一整圈假作业格。
    /// </para>
    /// </summary>
    public static bool IsShelfAdjacent(GridObstacleMap map, GridPoint cell)
    {
        ArgumentNullException.ThrowIfNull(map);

        return IsBlockedInside(map, cell.Column, cell.Row - 1)
            || IsBlockedInside(map, cell.Column + 1, cell.Row)
            || IsBlockedInside(map, cell.Column, cell.Row + 1)
            || IsBlockedInside(map, cell.Column - 1, cell.Row);
    }

    private static bool IsBlockedInside(GridObstacleMap map, int column, int row)
    {
        var neighbor = new GridPoint(column, row);
        return map.Contains(neighbor) && map.IsBlocked(neighbor);
    }
}
