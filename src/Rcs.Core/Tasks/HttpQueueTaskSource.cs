using System.Collections.Concurrent;
using Rcs.Core.Grid;

namespace Rcs.Core.Tasks;

/// <summary>
/// HTTP 任务执行记录
/// </summary>
public sealed class HttpTaskRecord
{
    public required string TaskId { get; init; }
    public required GridPoint TargetCell { get; init; }
    public int WorkstationId { get; init; }
    public TaskKind Kind { get; init; }
    public int Priority { get; init; }
    public string? CallbackUrl { get; init; }

    public int? AssignedRobotId { get; set; }
    public DateTime QueuedAtUtc { get; init; } = DateTime.UtcNow;
    public DateTime? StartedAtUtc { get; set; }

    /// <summary>
    /// 任务开始执行时的仿真时间（秒）；用于计算可复现的执行耗时。
    /// <para>与 <see cref="StartedAtUtc"/> 并存：前者用于产能统计，后者用于对外报工。</para>
    /// </summary>
    public double? StartedAtSimSeconds { get; set; }

    public DateTime? CompletedAtUtc { get; set; }
    public bool IsCompleted => CompletedAtUtc.HasValue;
}

public sealed class HttpTaskCompletedArgs : EventArgs
{
    public required HttpTaskRecord Task { get; init; }
    public int RobotId { get; init; }

    /// <summary>是否执行成功；false 表示因不可作业/被拒等原因失败完结</summary>
    public bool IsSuccess { get; init; } = true;

    /// <summary>失败原因描述（成功时为 null）</summary>
    public string? ErrorMessage { get; init; }

    /// <summary>墙钟执行时长（毫秒），用于对外报工。</summary>
    public long DurationMs { get; init; }

    /// <summary>
    /// 仿真执行时长（秒），用于产能统计。
    /// <para>线程安全要求：产能分母必须是仿真时间，否则同一份代码在不同负载的机器上会给出不同产能。</para>
    /// </summary>
    public double DurationSimSeconds { get; init; }

    /// <summary>完成时刻的仿真时间（秒）。</summary>
    public double CompletedAtSimSeconds { get; init; }
}

/// <summary>
/// 面向外部 HTTP 接口的任务派发源。
/// <para>
/// 实现了 <see cref="ITaskSource"/> 契约，支持线程安全的任务入队、
/// 自动匹配空闲 AGV 派发，并在到达目标点时触发完成报工事件。
/// </para>
/// </summary>
public sealed class HttpQueueTaskSource : ITaskSource, IFailedTaskReclaimer
{
    private readonly ConcurrentQueue<HttpTaskRecord> _pendingQueue = new();
    private readonly ConcurrentDictionary<string, HttpTaskRecord> _allTasks = new();
    private readonly ConcurrentDictionary<int, HttpTaskRecord> _activeTasks = new();

    /// <summary>
    /// 无外部任务时的兜底派题策略（若为 null 则空闲车原地待命）。
    /// </summary>
    public ITaskSource? FallbackSource { get; set; }

    /// <summary>任务完成时触发的事件</summary>
    public event Action<HttpTaskCompletedArgs>? TaskCompleted;

    /// <summary>
    /// 将来自 HTTP 的任务入队
    /// </summary>
    public bool EnqueueTask(
        string taskId,
        GridPoint targetCell,
        int workstationId = 0,
        TaskKind kind = TaskKind.ShelfPick,
        int priority = 1,
        string? callbackUrl = null)
    {
        var record = new HttpTaskRecord
        {
            TaskId = taskId,
            TargetCell = targetCell,
            WorkstationId = workstationId,
            Kind = kind,
            Priority = priority,
            CallbackUrl = callbackUrl
        };

        if (!_allTasks.TryAdd(taskId, record))
        {
            return false; // 重复 TaskId
        }

        _pendingQueue.Enqueue(record);
        return true;
    }

    public TaskDispatchResult TryAssign(in TaskDispatchContext context)
    {
        // 1. 检查上一条任务是否到达完成
        if (_activeTasks.TryGetValue(context.RobotId, out var active))
        {
            if (context.CurrentCell == active.TargetCell)
            {
                // 到达目标，判定完成
                _activeTasks.TryRemove(context.RobotId, out _);
                active.CompletedAtUtc = DateTime.UtcNow;

                long durationMs = active.StartedAtUtc.HasValue
                    ? (long)(active.CompletedAtUtc.Value - active.StartedAtUtc.Value).TotalMilliseconds
                    : 0;

                // 仿真耗时：只能用派题上下文带来的仿真时间，拿不到起点时记 0。
                var durationSim = active.StartedAtSimSeconds is { } simStart
                    ? Math.Max(0d, context.SimSeconds - simStart)
                    : 0d;

                TaskCompleted?.Invoke(new HttpTaskCompletedArgs
                {
                    Task = active,
                    RobotId = context.RobotId,
                    DurationMs = durationMs,
                    DurationSimSeconds = durationSim,
                    CompletedAtSimSeconds = context.SimSeconds
                });
            }
            else
            {
                // 尚未到达终点，继续执行当前任务（带上单据号，供上层区分「同一任务的重复问询」）。
                return new TaskDispatchResult(active.TargetCell, active.WorkstationId, active.Kind, active.TaskId);
            }
        }

        // 2. 尝试从待办队列出队新任务
        if (_pendingQueue.TryDequeue(out var nextTask))
        {
            nextTask.AssignedRobotId = context.RobotId;
            nextTask.StartedAtUtc = DateTime.UtcNow;
            nextTask.StartedAtSimSeconds = context.SimSeconds;
            _activeTasks[context.RobotId] = nextTask;

            return new TaskDispatchResult(nextTask.TargetCell, nextTask.WorkstationId, nextTask.Kind, nextTask.TaskId);
        }

        // 3. 队列无任务，委托给兜底策略或原地待命
        if (FallbackSource is not null)
        {
            return FallbackSource.TryAssign(in context);
        }

        return new TaskDispatchResult(null, context.AssignedWorkstationId, TaskKind.Roam);
    }

    /// <summary>
    /// 协调器确认该任务无法落地（寻路失败）时回调：把任务放回待办队列，
    /// 而不是让它从台账上凭空消失。
    /// <para>
    /// <b>修的是既有缺陷：</b>任务出队后若 <c>NavigateTo</c> 失败，原实现既不回队
    ///也不标记失败——该任务在 <see cref="PendingCount"/>、<see cref="ActiveCount"/>、
    /// <see cref="CompletedCount"/> 三处均不可见，等于永久丢失，产能统计会系统性偏低。
    /// </para>
    /// <para>
    /// 回队而不是直接失败：寻路失败往往是暂时性的（目标被临停车占住、地图正被重载），
    /// 下一轮换个时机可能就成功了。真正无解的任务由等待超时机制处理（尚未实现）。
    /// </para>
    /// </summary>
    public void RequeueFailedTask(int robotId)
    {
        if (!_activeTasks.TryRemove(robotId, out var failed))
        {
            return;
        }

        // 清掉本次分配痕迹，让下一台车重新接手。
        failed.AssignedRobotId = null;
        failed.StartedAtUtc = null;
        failed.StartedAtSimSeconds = null;
        _pendingQueue.Enqueue(failed);
    }

    public bool TryGetTask(string taskId, out HttpTaskRecord? record) =>
        _allTasks.TryGetValue(taskId, out record);

    public IEnumerable<HttpTaskRecord> GetAllTasks() => _allTasks.Values;

    public int PendingCount => _pendingQueue.Count;
    public int ActiveCount => _activeTasks.Count;
    public int CompletedCount => _allTasks.Values.Count(t => t.IsCompleted);
}
