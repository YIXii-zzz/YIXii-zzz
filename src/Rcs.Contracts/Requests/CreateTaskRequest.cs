using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;

namespace Rcs.Contracts.Requests;

/// <summary>
/// WES 向 RCS 发送的任务创建请求
/// </summary>
public record CreateTaskRequest
{
    /// <summary>WES 系统全局唯一工单号</summary>
    public string TaskId { get; init; } = string.Empty;

    /// <summary>工单优先级 (数值越大优先级越高)</summary>
    public int Priority { get; init; } = 1;

    /// <summary>任务类型</summary>
    public TaskType TaskType { get; init; } = TaskType.Move;

    /// <summary>目标栅格坐标</summary>
    public GridPointDto TargetCell { get; init; }

    /// <summary>关联的工位编号 (若有)</summary>
    public int WorkstationId { get; init; } = 0;

    /// <summary>RCS 完成后执行报工的回调 Webhook 地址</summary>
    public string? CallbackUrl { get; init; }
}
