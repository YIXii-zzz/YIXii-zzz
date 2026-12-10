using Rcs.Contracts.Enums;

namespace Rcs.Contracts.Callbacks;

/// <summary>
/// RCS 异步报工回调负载
/// </summary>
public record TaskCompletedReport
{
    public string TaskId { get; init; } = string.Empty;
    public TaskExecutionStatus Status { get; init; } = TaskExecutionStatus.Completed;
    public string? RobotId { get; init; }
    public DateTime CompletedTimeUtc { get; init; } = DateTime.UtcNow;
    public long ExecutionDurationMs { get; init; }
    public string? ErrorMessage { get; init; }
}
