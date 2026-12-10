namespace Rcs.Contracts.Enums;

/// <summary>
/// 任务执行生命周期状态
/// </summary>
public enum TaskExecutionStatus
{
    /// <summary>已入队，待分配小车</summary>
    Pending = 0,

    /// <summary>已分配小车，正在导航执行</summary>
    Executing = 1,

    /// <summary>已到达目标点，执行成功</summary>
    Completed = 2,

    /// <summary>执行失败/超时/被取消</summary>
    Failed = 3
}
