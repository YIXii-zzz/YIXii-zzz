using Rcs.Core.Grid;

namespace Rcs.Core.Traffic;

/// <summary>
/// 多资源组合原子申请请求包：
/// 包含申请机器人编号、按拓扑顺序排列的一组连续交通资源、
/// 整体预计时间窗与各资源局部位姿轨迹。
/// </summary>
public sealed record AtomicReservationRequest(
    int RobotId,
    double RequestTimeSeconds,
    double EstimatedArrivalSeconds,
    double EstimatedTotalTransitSeconds,
    double PriorityScore,
    GridDirection TravelDirection,
    IReadOnlyList<TrafficResource> TargetResources,
    IReadOnlyList<GridPoint> TrajectoryCells);

/// <summary>
/// 原子资源申请结果：要么全部成功签发（全有），要么全部回滚拒绝（全无）。
/// </summary>
public sealed record AtomicReservationResult(
    bool Succeeded,
    int BlockingResourceId = 0,
    string? FailureReason = null);

/// <summary>
/// 事务式资源管理中心接口（方案 §5.2）：
/// 彻底根除多资源分散独立仲裁导致的部分持有等待环。
/// </summary>
public interface IReservationManager
{
    /// <summary>
    /// 尝试原子化申请一组资源：
    /// 遍历所有目标资源，必须全部满足容量与时空兼容要求，
    /// 才一次性完成提交登记；任一资源不满足则原样回滚，不留下任何半持有状态。
    /// </summary>
    AtomicReservationResult TryAcquireAtomically(AtomicReservationRequest request);

    /// <summary>
    /// 释放机器人持有的某项资源。
    /// </summary>
    bool TryRelease(int robotId, int resourceId);

    /// <summary>
    /// 查询某机器人当前持有的所有资源编号集合。
    /// </summary>
    IReadOnlyCollection<int> GetHeldResourceIds(int robotId);
}
