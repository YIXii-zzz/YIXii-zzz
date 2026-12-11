using System.Collections.Concurrent;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Production;

namespace Rcs.Core.Tasks;

/// <summary>
/// 结合 WES 订单输入与 RCS 经典五阶段仓储动线的综合任务源。
/// <para>
/// <b>核心流程契约（全套沿用 RCS 原生五阶段）：</b>
/// 1. <b>Phase 0 (ExitWorkstation)</b>: 若小车在工位中心，先直行驶出到工位出口 ExitCell；
/// 2. <b>Phase 1 (ShelfPick)</b>: 优先从待办队列出队 WES 下发的外部货架目标（TargetCell）；若无 WES 任务且漫游关闭则返回 null 原地待命（或分配单进深休息泊位）；
/// 3. <b>Phase 2 (ReturnEntrance)</b>: 货架取货到达后，系统自动就近匹配最佳空闲工作台，导航至其下方走廊入口 BelowEntranceCell；
/// 3. <b>Phase 2 (ReturnBelow)</b>: 货架取货到达后，系统自动就近匹配最佳空闲工作台，直接导航至其正下方走廊入口 BelowCell；
/// 4. <b>Phase 3 (ReturnCenter)</b>: 向北走一格驶入工位中心 CenterCell 交付放货！到达此处才算完成一次搬运闭环，向 WES 异步报工。
/// </para>
/// </summary>
public sealed class WesWorkflowTaskSource : ITaskSource, IFailedTaskReclaimer, IProductionSource
{
    private const int PhaseExitOrPick = 0;
    private const int PhaseShelfPick = 1;
    private const int PhaseReturnBelow = 2;
    private const int PhaseReturnCenter = 3;

    private readonly GridDefinition _grid;
    private readonly GridObstacleMap? _map;
    private readonly ConcurrentQueue<HttpTaskRecord> _pendingQueue = new();
    private readonly ConcurrentDictionary<string, HttpTaskRecord> _allTasks = new();
    private readonly ConcurrentDictionary<int, HttpTaskRecord> _activeTasks = new();
    private readonly ConcurrentDictionary<int, double> _simulatedCycleStarts = new();
    private readonly ConcurrentDictionary<int, int> _workstationCompletedCounts = new();

    /// <summary>是否允许空闲时自主漫游跑（由 UI 上【多机随机跑】开关驱动）</summary>
    public bool RoamAllowed { get; set; } = false;

    /// <inheritdoc />
    public IProductionSink? ProductionSink { get; set; }

    /// <summary>工单在工位中心完整交付闭环时触发的报工事件</summary>
    public event Action<HttpTaskCompletedArgs>? TaskCompleted;

    public WesWorkflowTaskSource(GridDefinition grid, GridObstacleMap? map)
    {
        _grid = grid;
        _map = map;
    }

    /// <summary>
    /// 将 WES 任务入队。
    /// <para>
    /// <b>非法目标在入口就被拒：</b>目标落在障碍格（货架内部 / 越界）或不是货架作业格时
    /// 直接返回 false，不进入队列。这类单一旦入队就只会在派题时反复寻路失败，
    /// 把整台车拖进「只重试同一张死单」的活锁，且从队列长度上完全看不出来。
    /// </para>
    /// </summary>
    public bool EnqueueTask(
        string taskId,
        GridPoint targetCell,
        int workstationId = 0,
        TaskKind kind = TaskKind.ShelfPick,
        int priority = 1,
        string? callbackUrl = null)
    {
        if (!IsAssignable(targetCell))
        {
            return false;
        }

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
            return false;
        }

        _pendingQueue.Enqueue(record);
        return true;
    }

    public TaskDispatchResult TryAssign(in TaskDispatchContext context)
    {
        // 0. 在途单据的目标格必须在图上真实可作业；否则立即回收，绝不原样重发。
        //    只靠协调器的寻路失败分支兜底不够稳：那条分支在「单据已 active、车没动」
        //    的每一帧都会重来一次，回收晚一步就是一台车永久罢工（见 RequeueFailedTask）。
        if (_activeTasks.TryGetValue(context.RobotId, out var inFlight) && !IsAssignable(inFlight.TargetCell))
        {
            RequeueFailedTask(context.RobotId);
        }

        // 1. 如果小车身上已经有在途任务，且还没完成整个五阶段工作流，必须沿用状态机推进！
        // 只有在 Phase 4 到达工位中心交付完成后，才做工单结算报工！
        var currentWs = WarehouseLayout.FindWorkstation(context.CurrentCell);
        bool isAtCenter = currentWs is not null && currentWs.CenterCell == context.CurrentCell;

        if (context.Phase == PhaseExitOrPick && isAtCenter)
        {
            if (currentWs is not null)
            {
                _workstationCompletedCounts.AddOrUpdate(currentWs.Id, 1, (_, count) => count + 1);
            }

            if (_activeTasks.TryRemove(context.RobotId, out var active))
            {
                // 已经回到工作台中心，外部业务工单完整闭环！向产能与 WES 报工
                active.CompletedAtUtc = DateTime.UtcNow;

                long durationMs = active.StartedAtUtc.HasValue
                    ? (long)(active.CompletedAtUtc.Value - active.StartedAtUtc.Value).TotalMilliseconds
                    : 0;
                double durationSim = active.StartedAtSimSeconds is { } simStart
                    ? Math.Max(0d, context.SimSeconds - simStart)
                    : 0d;

                // 架构解耦：由任务源直接向产能接收端报告业务产出，绝不经由交通协调器中转
                ProductionSink?.OnCycleCompleted(new ProductionEvent(
                    SimSeconds: context.SimSeconds,
                    WallSeconds: context.SimSeconds,
                    RobotId: context.RobotId,
                    Source: ProductionCycleSource.Business,
                    Kind: active.Kind,
                    DurationSeconds: durationSim,
                    ExternalTaskId: active.TaskId));

                TaskCompleted?.Invoke(new HttpTaskCompletedArgs
                {
                    Task = active,
                    RobotId = context.RobotId,
                    DurationMs = durationMs,
                    DurationSimSeconds = durationSim,
                    CompletedAtSimSeconds = context.SimSeconds
                });
            }
            else if (_simulatedCycleStarts.TryRemove(context.RobotId, out var simStart))
            {
                // 已经回到工作台中心，内部自主漫游五阶段取送一趟闭环！报告仿真产出
                double durationSim = Math.Max(0d, context.SimSeconds - simStart);

                ProductionSink?.OnCycleCompleted(new ProductionEvent(
                    SimSeconds: context.SimSeconds,
                    WallSeconds: context.SimSeconds,
                    RobotId: context.RobotId,
                    Source: ProductionCycleSource.Simulated,
                    Kind: TaskKind.ReturnDelivery,
                    DurationSeconds: durationSim,
                    ExternalTaskId: null));
            }
        }

        // 2. 状态机驱动（若身上有在途任务，且任务指定了工位，回程严格去任务指定的工位放货）
        var workstation = ResolveWorkstation(context);
        if (_activeTasks.TryGetValue(context.RobotId, out var currentTask) && currentTask.WorkstationId > 0)
        {
            var taskWs = WarehouseLayout.Workstations.FirstOrDefault(w => w.Id == currentTask.WorkstationId);
            if (taskWs is not null)
            {
                workstation = taskWs;
            }
        }

        switch (context.Phase)
        {
            case PhaseShelfPick:
                // 阶段 1：前往货架取货（优先从 WES 队列取，若没有且不允许漫游则原地待命）
                return Sanitize(AssignShelfPickGoal(context, workstation), context);

            case PhaseReturnBelow:
                // 阶段 2：取货完毕，直接前往回程工位正下方格 (BelowCell)
                return Sanitize(new TaskDispatchResult(workstation.BelowCell, workstation.Id, TaskKind.ReturnDelivery, GetActiveTaskId(context.RobotId)), context);

            case PhaseReturnCenter:
                // 阶段 3：向北走一格驶入工位正中心放货 (CenterCell)
                return Sanitize(new TaskDispatchResult(workstation.CenterCell, workstation.Id, TaskKind.ReturnDelivery, GetActiveTaskId(context.RobotId)), context);

            default:
                // 阶段 0：在工位内部先直行驶出到出口格 (ExitCell)；若已经在外面则去接单
                return Sanitize(AssignExitOrNextTask(context, workstation), context);
        }
    }

    /// <summary>
    /// 派题结果兜底校验：<b>目标格等于本车当前所在格时一律视为「无题可派」。</b>
    /// <para>
    /// 为什么必须在这里拦：把自身所在格当目标会产生零长度路径，机器人 <c>Arrived</c>
    /// 永远为 false，协调器的显式任务同步分支因此每帧跳过派题，本车从此再也接不到
    /// 任何任务（队列堆积、个别车长期原地不动）。从任务源源头杜绝该状态最可靠。
    /// </para>
    /// </summary>
    private static TaskDispatchResult Sanitize(TaskDispatchResult result, in TaskDispatchContext context)
        => result.Goal is { } goal && goal == context.CurrentCell
            ? new TaskDispatchResult(null, result.WorkstationId, result.Kind, result.ExternalTaskId)
            : result;

    private TaskDispatchResult AssignExitOrNextTask(in TaskDispatchContext context, WorkstationZone workstation)
    {
        // 如果小车身上已经有在途外部任务，绝不能随便退回休息区
        bool hasActiveTask = _activeTasks.ContainsKey(context.RobotId);

        if (WarehouseLayout.IsWorkstationCell(context.CurrentCell))
        {
            // 在工位内部出生或放完货后：
            // 关键策略：如果无在途任务、队列也没有新任务，且不允许漫游，绝对不要往前开到门口堵路！
            // 直接在工位中心 (0, row) 原地待命（Goal=null），保证出口格 100% 净空！
            if (!hasActiveTask && _pendingQueue.IsEmpty && !RoamAllowed)
            {
                return new TaskDispatchResult(null, workstation.Id, TaskKind.Roam, null);
            }

            // 只有当有活干（或开启漫游）时，才直行驶出到工位出口 (ExitCell) 出发干活
            if (!hasActiveTask && RoamAllowed)
            {
                _simulatedCycleStarts[context.RobotId] = context.SimSeconds;
            }

            return new TaskDispatchResult(workstation.ExitCell, workstation.Id, TaskKind.ExitWorkstation, GetActiveTaskId(context.RobotId));
        }

        // 已经在工位外（例如在出口格或休息区），直接接单去货架取货
        return AssignShelfPickGoal(context, workstation);
    }

    private TaskDispatchResult AssignShelfPickGoal(in TaskDispatchContext context, WorkstationZone workstation)
    {
        // 核心约束：如果小车身上已经绑定了正在执行的外部任务（还在前往货架路上），绝不可改变目的地！
        if (_activeTasks.TryGetValue(context.RobotId, out var ongoing))
        {
            int targetWs = ongoing.WorkstationId > 0 ? ongoing.WorkstationId : workstation.Id;
            return new TaskDispatchResult(ongoing.TargetCell, targetWs, TaskKind.ShelfPick, ongoing.TaskId);
        }

        // 尝试从 WES 待办队列中出队新任务
        //
        // 【为什么是循环而不是单次出队】单次出队遇到目标不可作业的单（入队后地图被改、
        // 或外部系统按旧图下发）时，本帧就只能返回 null 原地等；下一帧再出队还是它，
        // 队列里后面那些能跑的单全被这张死单堵住——这就是「队列单调增长、车却不动」。
        // 这里逐张跳过无效单并丢弃：目标在当前地图上永远不可作业，放回队列只会死循环。
        while (_pendingQueue.TryDequeue(out var nextTask))
        {
            if (!IsAssignable(nextTask.TargetCell))
            {
                // 记为已完结，使其从待办口径里彻底消失（active/pending 都不再计入）。
                nextTask.CompletedAtUtc = DateTime.UtcNow;

                // 核心闭环：绝不静默丢弃！必须向外部系统回调报告该工单因不可作业而失败/拒绝，
                // 杜绝外部监控控制台永远停留在无车辆、无耗时的虚假 Pending 状态！
                TaskCompleted?.Invoke(new HttpTaskCompletedArgs
                {
                    Task = nextTask,
                    RobotId = 0,
                    DurationMs = 0,
                    DurationSimSeconds = 0,
                    CompletedAtSimSeconds = context.SimSeconds,
                    IsSuccess = false,
                    ErrorMessage = $"目标格 ({nextTask.TargetCell.Column},{nextTask.TargetCell.Row}) 在当前地图不可作业或不是合法货架格"
                });

                continue;
            }

            nextTask.AssignedRobotId = context.RobotId;
            nextTask.StartedAtUtc = DateTime.UtcNow;
            nextTask.StartedAtSimSeconds = context.SimSeconds;
            _activeTasks[context.RobotId] = nextTask;

            int targetWs = nextTask.WorkstationId > 0 ? nextTask.WorkstationId : workstation.Id;
            return new TaskDispatchResult(nextTask.TargetCell, targetWs, TaskKind.ShelfPick, nextTask.TaskId);
        }

        // 队列无 WES 任务：
        if (RoamAllowed)
        {
            // 允许自由随机漫游
            _simulatedCycleStarts.TryAdd(context.RobotId, context.SimSeconds);
            var shelfGoal = PickRandomShelfNeighbor(context.CurrentCell, context.LastGoal);
            return new TaskDispatchResult(shelfGoal, workstation.Id, TaskKind.ShelfPick, null);
        }

        // 无任务且不漫游：
        // 如果小车在工位中心或者休息泊位上，直接原地待命
        if (WarehouseLayout.IsWorkstationCell(context.CurrentCell) || ParkingLayout.IsParkingSlot(context.CurrentCell))
        {
            return new TaskDispatchResult(null, workstation.Id, TaskKind.Roam, null);
        }

        // 如果小车停在工位出口格 (ExitCell) 或通道上，绝不可驻留在出口堵死后车！
        // 立即就近滑入上/下休息泊位待命，让出口通道彻底畅通
        var claimedSlots = new HashSet<GridPoint>();
        for (int i = 0; i < context.Peers.Count; i++)
        {
            var p = context.Peers[i];
            if (p.RobotId != context.RobotId)
            {
                // 将其他车占用或正开往的位置登记为已占用
                claimedSlots.Add(context.CurrentCell);
            }
        }

        var parkingSlot = ParkingLayout.PickAvailableSlot(context.CurrentCell, claimedSlots);
        return new TaskDispatchResult(parkingSlot, workstation.Id, TaskKind.Roam, null);
    }

    /// <summary>
    /// 该格是否真的可以让车开过去作业：在图内、不是障碍，且贴着货架（真作业格）。
    /// <para>
    /// <b>为什么要连「贴货架」一起判：</b>WES 侧生成候选格时用的是一份硬编码的货架矩阵，
    /// 与运行中实际装载的地图各写一份，改地图时极易漏改其中一边。一旦两份错位，派来的
    /// 目标就会落进货架内部——<c>IsBlocked</c> 为 true，<c>NavigateTo</c> 必然返回
    /// Found=false。只挡「障碍格」已经能拦住这种单；再加「贴货架」是为了顺带拒掉
    /// 「空地中央」「越界」这类业务上不成立的目标，避免车跑一趟却无货可取。
    /// </para>
    /// <para>无地图信息时一律放行：非仓储地图上本类不做几何校验。</para>
    /// </summary>
    private bool IsAssignable(GridPoint cell)
    {
        if (_map is null)
        {
            return true;
        }

        if (!_map.Contains(cell) || _map.IsBlocked(cell))
        {
            return false;
        }

        return ShelfTopology.IsShelfAdjacent(_map, cell);
    }

    /// <summary>
    /// 把本车当前在途的外部单据放回待办队列，并解除本车绑定。
    /// <para>
    /// <b>为什么必须有这个入口：</b>单据在 <see cref="AssignShelfPickGoal"/> 里出队并写入
    /// <c>_activeTasks</c> 的那一刻就已经「离开队列」；若随后 <c>NavigateTo</c> 判定目标
    /// 不可达（目标格在地图上其实是货架障碍、或被完全封死），协调器会走到寻路失败分支。
    /// 该分支此前只认得 <see cref="HttpQueueTaskSource"/>，对本任务源什么都做不了——单据
    /// 于是悬在 active 里，而 <see cref="TryAssign"/> 每帧都把它当作「在途任务」原样返回，
    /// 形成「同一张不可达单被无限重试、该车从此再不接新单」的活锁。
    /// </para>
    /// <para>
    /// <b>为什么放回队列而不是直接丢弃：</b>目标不可达是本车当前处境的问题（也许被堵在
    /// 死角），换一台车、换一个时机可能就能走到。丢掉单据会让 WES 侧永远收不到报工。
    /// </para>
    /// </summary>
    public void RequeueFailedTask(int robotId)
    {
        if (!_activeTasks.TryRemove(robotId, out var failed))
        {
            return;
        }

        // 清掉本次分配痕迹，让下一台车重新接手；否则 WES 会以为它仍归原车所有。
        failed.AssignedRobotId = null;
        failed.StartedAtUtc = null;
        failed.StartedAtSimSeconds = null;
        _pendingQueue.Enqueue(failed);
    }

    private string? GetActiveTaskId(int robotId)
    {
        return _activeTasks.TryGetValue(robotId, out var task) ? task.TaskId : null;
    }

    private WorkstationZone ResolveWorkstation(in TaskDispatchContext context)
    {
        if (WarehouseLayout.FindWorkstation(context.CurrentCell) is { } current)
        {
            return current;
        }

        if (context.Phase == PhaseReturnBelow)
        {
            return PickBestReturnWorkstation(context.CurrentCell, context.RobotId, context.Peers);
        }

        var assignedId = context.AssignedWorkstationId;
        return WarehouseLayout.Workstations.FirstOrDefault(w => w.Id == assignedId)
            ?? PickBestReturnWorkstation(context.CurrentCell, context.RobotId, context.Peers);
    }

    private WorkstationZone PickBestReturnWorkstation(
        GridPoint current,
        int robotId,
        IReadOnlyList<TaskPeerState> peers)
    {
        var workstations = WarehouseLayout.Workstations;
        if (workstations.Length <= 1)
        {
            return workstations.Length == 1 ? workstations[0] : WarehouseLayout.Workstations[0];
        }

        var minHist = workstations.Min(w => _workstationCompletedCounts.GetValueOrDefault(w.Id, 0));

        var bestWs = workstations[0];
        var minTimeSeconds = double.MaxValue;

        foreach (var ws in workstations)
        {
            var target = ws.BelowCell;
            var dx = Math.Abs(target.Column - current.Column);
            var dy = Math.Abs(target.Row - current.Row);

            // 1. 直线匀速巡航时间预估（以实车 1.5m/s、每格 0.55m 换算）：
            //    每格物理行进耗时约 0.55 / 1.5 = 0.367 秒
            var travelSeconds = (dx + dy) * 0.367d;

            // 2. 拓扑转弯时间消耗：
            //    若需要横竖转弯（dx > 0 且 dy > 0），至少需要 1~2 次 90° 原地转向（实测每次转向耗时约 1.2 秒）
            var turnSeconds = (dx > 0 && dy > 0) ? 1.2d : 0.0d;

            // 3. 统计正开往该工位或在门前排队的同伴车数
            var queueCount = 0;
            for (var i = 0; i < peers.Count; i++)
            {
                var peer = peers[i];
                if (peer.RobotId == robotId)
                {
                    continue;
                }

                if (peer.AssignedWorkstationId == ws.Id)
                {
                    // 回程放货阶段（Phase 2/3）或刚放完货出站（Phase 0）全额计入排队车数
                    if (peer.WorkflowPhase is PhaseReturnBelow or PhaseReturnCenter or PhaseExitOrPick)
                    {
                        queueCount++;
                    }
                }
            }

            // 4. 排队等待时间消耗预估：
            //    每个排队放货周期（进站→放货→出站）至少耗时 6~8 秒，因此每多 1 辆排队车等效等待增加 8 秒！
            var queueWaitSeconds = queueCount * 8.0d;

            // 5. 历史吞吐负荷均衡偏置（每多一单平抑 0.8 秒）
            var histDelta = _workstationCompletedCounts.GetValueOrDefault(ws.Id, 0) - minHist;
            var balanceSeconds = histDelta * 0.8d;

            // 6. 动态破平散列（扰动打破对称 ID 偏向）
            var tieBreaker = (((ws.Id * 7) + (robotId * 13)) % 100) * 0.001d;

            // 综合时间代价函数（秒）
            var totalEstimatedSeconds = travelSeconds + turnSeconds + queueWaitSeconds + balanceSeconds + tieBreaker;

            if (totalEstimatedSeconds < minTimeSeconds)
            {
                minTimeSeconds = totalEstimatedSeconds;
                bestWs = ws;
            }
        }

        return bestWs;
    }

    private static int IsWorkstationClaimedByOther(WorkstationZone workstation, IReadOnlyList<TaskPeerState> peers)
    {
        for (var i = 0; i < peers.Count; i++)
        {
            var peer = peers[i];
            // 只要有同伴小车绑定了该工位，且处于返程交付阶段 (2/3/4) 或正在出口/工位等待 (0/1)，都视为占用！
            if (peer.AssignedWorkstationId == workstation.Id)
            {
                return 1;
            }
        }
        return 0;
    }

    private GridPoint? PickRandomShelfNeighbor(GridPoint current, GridPoint? lastGoal)
    {
        if (_map is null) return null;
        var candidates = new List<GridPoint>();
        for (var col = 6; col < _grid.Columns; col++)
        {
            for (var row = 1; row < _grid.Rows - 1; row++)
            {
                var cell = new GridPoint(col, row);
                if (_map.IsBlocked(cell) || cell == current || cell == lastGoal) continue;
                if (ShelfTopology.IsShelfAdjacent(_map, cell)) candidates.Add(cell);
            }
        }
        if (candidates.Count == 0) return null;
        return candidates[Random.Shared.Next(candidates.Count)];
    }

    public bool TryGetTask(string taskId, out HttpTaskRecord? record) => _allTasks.TryGetValue(taskId, out record);
    public int PendingCount => _pendingQueue.Count;
    public int ActiveCount => _activeTasks.Count;
    public int CompletedCount => _allTasks.Values.Count(t => t.IsCompleted);
    public IReadOnlyDictionary<int, int> WorkstationCompletedCounts => _workstationCompletedCounts;
}
