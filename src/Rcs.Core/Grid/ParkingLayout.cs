using Rcs.Core.Grid;

namespace Rcs.Core.Grid;

/// <summary>
/// 仓储休息区/等待区（Parking / Rest Area）停靠位定义与管理
/// <para>
/// <b>防死锁设计（单进深并排泊位）：</b>
/// 1. 泊位位于地图顶部（Row 0）与底部（Row 23），全部为单格深度（1×1），且其正前方（Row 1 / Row 22）是全贯通的主干主干道；
/// 2. 每台车直接垂直驶入泊位停泊，出站时直接垂直驶入主干道，绝无“里外双层嵌套、外车堵死内车”的拓扑可能；
/// 3. 分配器记录各泊位占用状态，空闲车优先分配距离自己最近且无意向占用的独立泊位；
/// 4. 派发新任务时，无论哪台小车被唤醒，其正前方通道永远通畅，直接驶出执行任务。
/// </para>
/// </summary>
public static class ParkingLayout
{
    /// <summary>
    /// 顶部待命泊位集合 (Row 0，居中对称横向分布，避开左右两侧工作台进出区)
    /// </summary>
    public static readonly GridPoint[] TopParkingSlots = new[]
    {
        new GridPoint(7, 0),
        new GridPoint(10, 0),
        new GridPoint(13, 0),
        new GridPoint(16, 0),
        new GridPoint(19, 0),
        new GridPoint(22, 0),
        new GridPoint(25, 0),
        new GridPoint(28, 0),
    };

    /// <summary>
    /// 底部待命泊位集合 (Row 23，居中对称横向分布，避开左右两侧工作台进出区)
    /// </summary>
    public static readonly GridPoint[] BottomParkingSlots = new[]
    {
        new GridPoint(7, 23),
        new GridPoint(10, 23),
        new GridPoint(13, 23),
        new GridPoint(16, 23),
        new GridPoint(19, 23),
        new GridPoint(22, 23),
        new GridPoint(25, 23),
        new GridPoint(28, 23),
    };

    /// <summary>全部可用泊位清单</summary>
    public static readonly GridPoint[] AllSlots = TopParkingSlots.Concat(BottomParkingSlots).ToArray();

    /// <summary>
    /// 判定指定点位是否为等待区泊位
    /// </summary>
    public static bool IsParkingSlot(GridPoint pt)
    {
        for (int i = 0; i < AllSlots.Length; i++)
        {
            if (AllSlots[i] == pt) return true;
        }
        return false;
    }

    /// <summary>
    /// 为小车选择最合适的可用等待泊位（就近原则 + 避开已占用或被预订的泊位）
    /// </summary>
    /// <param name="currentCell">小车当前所在格</param>
    /// <param name="claimedSlots">已被其他小车停泊或预订的泊位集合</param>
    /// <returns>最佳空闲泊位；若全满则返回 null</returns>
    public static GridPoint? PickAvailableSlot(GridPoint currentCell, IReadOnlySet<GridPoint> claimedSlots)
    {
        GridPoint? best = null;
        double minDistanceSq = double.MaxValue;

        foreach (var slot in AllSlots)
        {
            if (claimedSlots.Contains(slot))
            {
                continue;
            }

            int dx = slot.Column - currentCell.Column;
            int dy = slot.Row - currentCell.Row;
            double distSq = (dx * dx) + (dy * dy);

            if (distSq < minDistanceSq)
            {
                minDistanceSq = distSq;
                best = slot;
            }
        }

        return best;
    }
}
