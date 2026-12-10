using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Production;

namespace Rcs.Core.Tasks;

/// <summary>
/// 当前默认的派题策略：36×24 仓储地图上执行「驶出工位 → 取货 → 回程交付」五阶段动线，
/// 其他地图上退化为纯随机可达目标。
/// <para>
/// <b>本类是从 <c>TrafficCoordinator</c> 原样搬移的逻辑</b>，算法、随机数调用顺序、
/// 兜底分支都与抽取前逐位一致——<c>TaskModuleTests</c> 用固定种子的派题序列钉住这一点。
/// 搬移的目的只是让「去哪」与「怎么走、谁先走」分家。
/// </para>
/// </summary>
public sealed class WarehouseRoamTaskSource : ITaskSource, IProductionSource
{
    /// <summary>随机候选的重试上限：随机撒点 + A* 可达性验证的尝试次数。</summary>
    private const int RandomAttempts = 32;

    /// <summary>货架候选的重试上限：从候选集随机抽 + A* 验证的次数。</summary>
    private const int ShelfAttempts = 32;

    /// <summary>
    /// 货架区扫描的起始列。
    /// <para>
    /// 列 0 是工位列、列 1~9 是「工作台 ↔ 货架」的活动通道，不作货架作业格候选。
    /// </para>
    /// </summary>
    private const int ShelfScanStartColumn = 4;

    /// <summary>
    /// 工作流阶段常量（与 <c>TrafficAgent.WorkflowPhase</c> 的取值域一致）。
    /// <para>
    /// 之所以在 Tasks 里再定义一遍，是为了让本模块不引用 Traffic 模块的运行时类型；
    /// 两边取值必须同步，<c>TaskModuleTests</c> 覆盖了全部五个阶段的派题结果。
    /// </para>
    /// </summary>
    private const int PhaseExitOrPick = 0;
    private const int PhaseShelfPick = 1;
    private const int PhaseReturnBelow = 2;
    private const int PhaseReturnCenter = 3;

    private readonly GridDefinition _grid;
    private readonly GridObstacleMap? _map;
    private readonly Random _random;
    private readonly Dictionary<int, double> _cycleStarts = new();

    /// <inheritdoc />
    public IProductionSink? ProductionSink { get; set; }

    /// <summary>
    /// 创建派题策略。
    /// </summary>
    /// <param name="grid">栅格定义（提供尺寸与可通行判定的边界）。</param>
    /// <param name="map">障碍地图；null 表示无货架语义，全部走随机目标。</param>
    /// <param name="seed">随机种子；null 表示用系统默认种子。固定种子可复现派题序列。</param>
    public WarehouseRoamTaskSource(GridDefinition grid, GridObstacleMap? map, int? seed = null)
        : this(grid, map, seed is { } value ? new Random(value) : new Random())
    {
    }

    /// <summary>
    /// 用既有随机源创建派题策略。
    /// <para>
    /// <b>为什么允许外部注入：</b>派题与协调器共用同一个随机序列时，把派题逻辑搬走后
    /// 在固定种子下仍能得到逐位相同的派题结果——这是「搬移不改行为」的唯一可证明方式。
    /// </para>
    /// </summary>
    /// <param name="grid">栅格定义。</param>
    /// <param name="map">障碍地图；null 表示全部走随机目标。</param>
    /// <param name="random">随机源；null 表示新建一个系统默认种子的随机源。</param>
    public WarehouseRoamTaskSource(GridDefinition grid, GridObstacleMap? map, Random? random)
    {
        ArgumentNullException.ThrowIfNull(grid);
        _grid = grid;
        _map = map;
        _random = random ?? new Random();
    }

    /// <summary>
    /// 本策略是否为 36×24 仓储地图（只有这种地图才启用工作台动线）。
    /// <para>
    /// <b>为什么必须按尺寸限定：</b>工作台坐标是绝对格号 (0,3)/(0,9)/(0,15)/(0,21)。
    /// 30×30 等通用地图上同一批格会误判为工位，导致普通寻路被迫绕路。
    /// </para>
    /// </summary>
    private bool IsWarehouseShelfMap
        => _grid.Columns == WarehouseLayout.WarehouseColumns
        && _grid.Rows == WarehouseLayout.WarehouseRows
        && WarehouseLayout.Workstations.Length > 0;

    /// <inheritdoc />
    public TaskDispatchResult TryAssign(in TaskDispatchContext context)
    {
        if (!IsWarehouseShelfMap)
        {
            // 非仓储地图：原样回传工位绑定，只派随机目标。
            return new TaskDispatchResult(
                PickRandomGoal(context.CurrentCell, context.LastGoal, context.PrevGoal),
                context.AssignedWorkstationId,
                TaskKind.Roam);
        }

        var workstation = ResolveWorkstation(context);

        // 判定小车是否刚好在工位中心放货（Phase 4 结束进入 PhaseExitOrPick，且身处 CenterCell）
        var isAtCenter = WarehouseLayout.FindWorkstation(context.CurrentCell) is { } currentWs
            && currentWs.CenterCell == context.CurrentCell;

        if (context.Phase == PhaseExitOrPick && isAtCenter)
        {
            if (_cycleStarts.Remove(context.RobotId, out var startSim))
            {
                var durationSim = Math.Max(0d, context.SimSeconds - startSim);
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

        return context.Phase switch
        {
            PhaseShelfPick => AssignShelfPick(context, workstation),
            PhaseReturnBelow => new TaskDispatchResult(workstation.BelowCell, workstation.Id, TaskKind.ReturnDelivery),
            PhaseReturnCenter => new TaskDispatchResult(workstation.CenterCell, workstation.Id, TaskKind.ReturnDelivery),
            _ => AssignExitOrFirstPick(context, workstation),
        };
    }

    /// <summary>
    /// 确定本轮作业的工作台：
    /// <list type="number">
    ///   <item>当前身处某个工作台范围（如刚在工位出生、或刚进站放货）→ 严格以实际身处的工作台为准；</item>
    ///   <item>阶段 2（刚在货架完成作业）→ 就近挑选回程工位；</item>
    ///   <item>阶段 3 及阶段 0/1 → 沿用本轮已绑定的工位；绑定失效时就近挑选。</item>
    /// </list>
    /// </summary>
    private WorkstationZone ResolveWorkstation(in TaskDispatchContext context)
    {
        if (WarehouseLayout.FindWorkstation(context.CurrentCell) is { } current)
        {
            return current;
        }

        if (context.Phase == PhaseReturnBelow)
        {
            return PickBestReturnWorkstation(context.CurrentCell, context.Peers);
        }

        var assignedId = context.AssignedWorkstationId;
        return WarehouseLayout.Workstations.FirstOrDefault(w => w.Id == assignedId)
            ?? PickBestReturnWorkstation(context.CurrentCell, context.Peers);
    }

    /// <summary>阶段 0：在工位内先直行驶出；已在工位外则直接去货架。</summary>
    private TaskDispatchResult AssignExitOrFirstPick(in TaskDispatchContext context, WorkstationZone workstation)
    {
        if (WarehouseLayout.IsWorkstationCell(context.CurrentCell))
        {
            _cycleStarts[context.RobotId] = context.SimSeconds;
            return new TaskDispatchResult(workstation.ExitCell, workstation.Id, TaskKind.ExitWorkstation);
        }

        var shelfGoal = PickShelfNeighbor(context.CurrentCell, context.LastGoal);
        if (shelfGoal is not null)
        {
            _cycleStarts.TryAdd(context.RobotId, context.SimSeconds);
            return new TaskDispatchResult(shelfGoal, workstation.Id, TaskKind.ShelfPick);
        }

        return new TaskDispatchResult(
            PickRandomGoal(context.CurrentCell, context.LastGoal, context.PrevGoal),
            workstation.Id,
            TaskKind.Roam);
    }

    /// <summary>阶段 1：前往随机货架旁作业格取货。</summary>
    private TaskDispatchResult AssignShelfPick(in TaskDispatchContext context, WorkstationZone workstation)
    {
        var shelfGoal = PickShelfNeighbor(context.CurrentCell, context.LastGoal);
        return shelfGoal is not null
            ? new TaskDispatchResult(shelfGoal, workstation.Id, TaskKind.ShelfPick)
            : new TaskDispatchResult(
                PickRandomGoal(context.CurrentCell, context.LastGoal, context.PrevGoal),
                workstation.Id,
                TaskKind.Roam);
    }

    /// <summary>
    /// 随机挑选一个紧邻货架且可达的作业格（模拟去货架取货），
    /// 排除当前格与上一次去的货架位置。
    /// </summary>
    private GridPoint? PickShelfNeighbor(GridPoint current, GridPoint? lastGoal)
    {
        if (_map is null)
        {
            return PickRandomGoal(current, lastGoal, null);
        }

        var candidates = new List<GridPoint>();
        for (var col = ShelfScanStartColumn; col < _grid.Columns; col++)
        {
            for (var row = 1; row < _grid.Rows - 1; row++)
            {
                var cell = new GridPoint(col, row);
                if (_map.IsBlocked(cell) || cell == current || cell == lastGoal)
                {
                    continue;
                }

                if (ShelfTopology.IsShelfAdjacent(_map, cell))
                {
                    candidates.Add(cell);
                }
            }
        }

        if (candidates.Count > 0)
        {
            for (var attempt = 0; attempt < ShelfAttempts; attempt++)
            {
                var chosen = candidates[_random.Next(candidates.Count)];
                var probe = new AStarPathfinder().Search(_map, current, chosen);
                if (probe.Found && probe.Path.Length > 1)
                {
                    return chosen;
                }
            }
        }

        return PickRandomGoal(current, lastGoal, null);
    }

    /// <summary>
    /// 完成货架任务后，挑选离当前作业位置最近且负载均衡的工位交付。
    /// </summary>
    private static WorkstationZone PickBestReturnWorkstation(GridPoint current, IReadOnlyList<TaskPeerState> peers)
    {
        return WarehouseLayout.Workstations
            .OrderBy(ws => (Math.Abs(ws.BelowCell.Column - current.Column)
                    + Math.Abs(ws.BelowCell.Row - current.Row))
                + (GetWorkstationQueueCount(ws, peers) * 15))
            .ThenBy(ws => ws.Id)
            .First();
    }

    private static int GetWorkstationQueueCount(WorkstationZone workstation, IReadOnlyList<TaskPeerState> peers)
    {
        var count = 0;
        for (var i = 0; i < peers.Count; i++)
        {
            var peer = peers[i];
            if (peer.AssignedWorkstationId == workstation.Id
                && peer.WorkflowPhase is PhaseReturnBelow or PhaseReturnCenter or PhaseExitOrPick)
            {
                count++;
            }
        }

        return count;
    }

    /// <summary>在可通行格里随机选一个可达目标：排除当前/上次/上上次，重试上限 32 次。</summary>
    private GridPoint? PickRandomGoal(GridPoint current, GridPoint? last, GridPoint? prev)
    {
        for (var attempt = 0; attempt < RandomAttempts; attempt++)
        {
            var candidate = new GridPoint(_random.Next(_grid.Columns), _random.Next(_grid.Rows));
            if (candidate == current || candidate == last || candidate == prev)
            {
                continue;
            }

            if (_map is not null && _map.IsBlocked(candidate))
            {
                continue;
            }

            // 可达性验证：用几何 A* 快速确认（时间版代价高，随机派题不需要最优）。
            var probe = new AStarPathfinder().Search(
                _map ?? new GridObstacleMap(_grid.Columns, _grid.Rows), current, candidate);
            if (probe.Found && probe.Path.Length > 1)
            {
                return candidate;
            }
        }

        return null;
    }
}
