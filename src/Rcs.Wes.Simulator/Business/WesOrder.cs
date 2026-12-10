using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;

namespace Rcs.Wes.Simulator.Business;

/// <summary>
/// WES 内部订单生命周期状态
/// </summary>
public enum WesOrderStatus
{
    Created,
    Dispatched,
    Executing,
    Completed,
    Failed
}

/// <summary>
/// WES 仓储工单实体（业务视角）
/// </summary>
public class WesOrder
{
    public required string OrderId { get; init; }
    public required string Sku { get; init; }
    public required TaskType TaskType { get; init; }
    public required GridPointDto TargetCell { get; init; }
    public int WorkstationId { get; init; }
    public int Priority { get; init; } = 1;
    public WesOrderStatus Status { get; set; } = WesOrderStatus.Created;
    public DateTime CreatedAtUtc { get; init; } = DateTime.UtcNow;
    public DateTime? CompletedAtUtc { get; set; }
    public string? AssignedRobotId { get; set; }
    public long DurationMs => CompletedAtUtc.HasValue 
        ? (long)(CompletedAtUtc.Value - CreatedAtUtc).TotalMilliseconds 
        : 0;
}
