using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;

namespace Rcs.Contracts.Responses;

/// <summary>
/// 任务状态查询响应
/// </summary>
public record TaskStatusResponse
{
    public string TaskId { get; init; } = string.Empty;
    public TaskExecutionStatus Status { get; init; }
    public string? AssignedRobotId { get; init; }
    public GridPointDto? CurrentRobotPos { get; init; }
    public double DistanceRemaining { get; init; }
}
