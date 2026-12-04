using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

/// <summary>契约申请被拒绝的原因。</summary>
public enum RejectReason
{
    /// <summary>未被拒绝。</summary>
    None = 0,

    /// <summary>该契约的资源格被他车物理占用（车体真的在那里）。</summary>
    PhysicallyOccupied = 1,

    /// <summary>该契约的资源时间窗与已签发契约重叠。</summary>
    TimeWindowConflict = 2,

    /// <summary>契约会阻断他车已承诺的唯一通路（导致无法完成）。</summary>
    BlocksCommittedRoute = 3,

    /// <summary>契约本身不合法（长度为零、路径为空等）。</summary>
    InvalidContract = 4,
}

/// <summary>签发决策。</summary>
/// <param name="Granted">是否签发。</param>
/// <param name="Reason">拒绝原因（签发时恒为 <see cref="RejectReason.None"/>）。</param>
/// <param name="ConflictCell">冲突格（诊断用，无冲突为 null）。</param>
/// <param name="BlockingRobotId">导致拒绝的他车编号（0 表示无）。</param>
public readonly record struct ContractDecision(
    bool Granted,
    RejectReason Reason,
    GridPoint? ConflictCell = null,
    int BlockingRobotId = 0);

/// <summary>
/// <b>交通授权机构</b>：唯一的正常通行权签发者。
/// <para>
/// <b>本类的存在意义（设计文档 §4.1）：</b>把「安全」从执行期的逐帧几何判定，
/// 前移到签发前的一次性完整验证。一旦签发，调用方（执行侧）就<b>不需要</b>
/// 再做碰撞检测、限速或停车判断——那正是本架构要消灭的范式。
/// </para>
/// <para>
/// <b>签发条件（4 项，全部必须通过）：</b>
/// </para>
/// <list type="number">
///   <item>契约合法（长度 &gt; 0、路径非空）；</item>
///   <item>资源格无他车<b>物理占用</b>（车体真的在那里）；</item>
///   <item>资源时间窗不与任何已签发契约重叠；</item>
///   <item>不阻断他车已承诺的唯一通路。</item>
/// </list>
/// <para>
/// <b>关于第 4 项的能力边界（必须明确）：</b>本检查基于图连通性 BFS，
/// 能识别「唯一通路被堵」这一主要死锁成因，<b>不能</b>识别多资源交织的复杂循环。
/// 后者由显式的异常状态兜底，不得因此恢复逐帧停车机制。
/// </para>
/// </summary>
public sealed class TrafficAuthority
{
    private readonly GridDefinition _grid;
    private readonly GridObstacleMap? _map;
    private readonly ContractRegistry _registry;
    private readonly PhysicalOccupancy _occupancy;
    private readonly ContractTimingOptions _options;
    private readonly AStarPathfinder _pathfinder = new();

    public TrafficAuthority(
        GridDefinition grid,
        GridObstacleMap? map,
        ContractRegistry registry,
        PhysicalOccupancy occupancy,
        ContractTimingOptions? options = null)
    {
        _grid = grid;
        _map = map;
        _registry = registry;
        _occupancy = occupancy;
        _options = options ?? ContractTimingOptions.Default;
    }

    /// <summary>
    /// 尝试为某台车签发一份契约。
    /// <para>
    /// 通过时契约立即登记到 <see cref="ContractRegistry"/>，此后该资源段在时间窗内
    /// 归该车所有；拒绝时不产生任何副作用。
    /// </para>
    /// </summary>
    /// <param name="robot">申请者。</param>
    /// <param name="contract">候选契约（由 <see cref="MotionContractBuilder"/> 生成）。</param>
    /// <param name="nowSeconds">当前仿真时刻（秒），用于计算时间窗的绝对基准。</param>
    /// <param name="committedGoals">
    /// 其他车的已承诺终点（机器人编号 → 目标格），用于「不阻断已承诺通路」检查。
    /// 传 null 跳过该项检查（纯性能场景）。
    /// </param>
    public ContractDecision TryIssue(
        IRobotPoseSource robot,
        MotionContract contract,
        double nowSeconds,
        IReadOnlyDictionary<int, GridPoint>? committedGoals = null)
    {
        ArgumentNullException.ThrowIfNull(robot);
        return TryIssue(robot, robot.Id, contract, nowSeconds, committedGoals);
    }

    /// <summary>
    /// 按<b>显式机器人编号</b>判定签发。
    /// <para>
    /// <b>为什么需要这个重载：</b>离线重放用录制的轨迹帧参与判定，帧本身没有编号语义
    /// （同一帧数组里不同车共用一种记录类型）。把编号与位姿分离，重放侧就能复用
    /// <b>同一套</b>判定逻辑，而不必实现整个 <see cref="IRobot"/> 接口。
    /// </para>
    /// </summary>
    public ContractDecision TryIssue(
        IRobotPoseSource poseSource,
        int robotId,
        MotionContract contract,
        double nowSeconds,
        IReadOnlyDictionary<int, GridPoint>? committedGoals = null)
    {
        ArgumentNullException.ThrowIfNull(poseSource);
        ArgumentNullException.ThrowIfNull(contract);

        // ① 契约合法。
        if (contract.LengthMeters <= 1e-9d || contract.Cells.Count == 0)
        {
            _registry.NoteRejected();
            return new ContractDecision(false, RejectReason.InvalidContract);
        }

        var candidateWindows = PrimeWindows(contract, nowSeconds);

        // ② 物理占用：他车车体此刻真的压在该格上。
        //
        // 【必须区分「现在在那里」与「我到的时候还在那里」（实测修正）】
        //
        // 早期实现：只要契约的任一格此刻被他车物理占用就拒绝。实测这条造成了
        // 88% 的拒绝率——其中 5632/6401 次来自本判据，远超时间窗冲突的 769 次。
        // 原因是它把两个不同时刻混为一谈：契约覆盖的是「未来 3 秒内我要经过的格」,
        // ② 物理占用：他车车体此刻真的压在该格上。
        for (var i = 0; i < contract.Footprints.Count; i++)                     // 遍历小车申请通过这段路要踩过的每一个格子
        {
            var cell = contract.Footprints[i].Cell;                              // 拿到要经过的第 i 个栅格坐标
            var occupant = _occupancy.OccupantOf(cell, robotId);                 // 去全局物理地图查此刻有没有别的车正压在这个格子上
            if (occupant == 0)                                                  // 如果这个格子空空如也，没有车停在这里
            {
                continue;                                                       // 说明物理安全，继续查下一个格
            }

            if (WillVacateBefore(occupant, cell, candidateWindows[i].WindowStart)) // 如果真有车，查对方是否有契约承诺在我开到前让开
            {
                continue;                                                       // 对方承诺会提前离开，不会撞上，允许放行
            }

            _registry.NoteRejected();                                           // 对方是静止车/坏车/赶不及让开，记录一次拒绝
            return new ContractDecision(                                        // 【硬防线拦截】：物理占用阻挡，坚决不发指令！
                false, RejectReason.PhysicallyOccupied, cell, occupant);
        }

        // ③ 时间窗冲突：与所有已签发且未终结的契约比对。
        foreach (var active in _registry.Active)                                // 遍历全场所有其他小车目前持有的所有有效契约
        {
            if (active.RobotId == robotId)                                      // 跳过自己之前拿到的旧契约
            {
                continue;
            }

            var conflict = ContractConflict.FindConflict(candidateWindows, active.Windows); // 对比双方进入和离开格子的时间段是否交叉
            if (conflict is { } cell)                                           // 如果发现有重叠（在相同时间要抢同一个格子）
            {
                _registry.NoteRejected();                                       // 记录一次时间窗冲突拒绝
                return new ContractDecision(                                    // 【时空防线拦截】：绝不冒险放行，小车原地等待！
                    false, RejectReason.TimeWindowConflict, cell, active.RobotId);
            }
        }

        // ④ 不阻断他车已承诺的唯一通路。
        if (committedGoals is not null
            && BlocksAnyCommittedRoute(robotId, contract, committedGoals) is { } blocked) // 模拟我占用后别人会不会被卡死没路走
        {
            _registry.NoteRejected();                                           // 发现会造成全场死锁
            return new ContractDecision(                                        // 【死锁防线拦截】：拒绝签发！
                false, RejectReason.BlocksCommittedRoute, blocked.Cell, blocked.RobotId);
        }

        _registry.Register(robotId, contract, nowSeconds);                      // 全部安全核验通过，盖章登记入库
        return new ContractDecision(true, RejectReason.None);                   // 签发成功，该段指令正式安全放行！
    }

    /// <summary>
    /// 该占用者是否会在我进入之前让开这个格。
    /// <para>
    /// <b>判据：它是否有一份契约承诺「该格在我要进入之前就已离开」。</b>
    /// 满足即视为它会按时让开；不满足（含完全没有契约）则必须拦截。
    /// </para>
    /// <para>
    /// <b>为什么「有契约但未覆盖该格」也要拦（实测数据支撑）：</b>
    /// 实测拒绝原因细分显示，物理占用拒绝中 4330/4981 是「对方有契约但未覆盖我申请的格」。
    /// 这种情形不能放行——对方车体此刻正压在该格上，而它的契约并不涵盖该格，
    /// 说明它对这一格的离开时刻<b>没有任何承诺</b>（可能是路径刚变、也可能是异常状态）。
    /// 只有「有契约 + 承诺在我进入前离开」才是可信的让开保证。
    /// </para>
    /// </summary>
    private bool WillVacateBefore(int occupantId, GridPoint cell, double beforeSeconds)
    {
        foreach (var active in _registry.OfRobot(occupantId))
        {
            foreach (var window in active.Windows)
            {
                if (window.Cell == cell && window.WindowEnd <= beforeSeconds + 1e-9d)
                {
                    return true;
                }
            }
        }

        return false;
    }

    /// <summary>把契约的相对时间窗平移到绝对时刻。</summary>
    private List<ResourceWindow> PrimeWindows(MotionContract contract, double nowSeconds)
    {
        var windows = new List<ResourceWindow>(contract.Footprints.Count);
        foreach (var footprint in contract.Footprints)
        {
            windows.Add(new ResourceWindow(
                footprint.Cell,
                nowSeconds + Math.Max(0d, footprint.EnterAt - _options.EarlyMarginSeconds),
                nowSeconds + footprint.LeaveAt + _options.LateMarginSeconds));
        }

        return windows;
    }

    /// <summary>
    /// 检查契约是否会切断他车的已承诺通路。
    /// <para>
    /// <b>判据：</b>把契约的资源格视为障碍后，他车是否仍能从其当前位置到达其承诺终点。
    /// 若不能，则本契约会使其无法完成，拒绝签发。
    /// </para>
    /// <para>
    /// <b>性能实测：</b>单次 BFS 0.035 ms（30×30 最坏规模），
    /// 80 台推算 2.83 ms/步，可接受（见 <c>artifacts/phase-a-feasibility.txt</c>）。
    /// </para>
    /// </summary>
    /// <returns>被阻断的 (机器人编号, 格)；无阻断返回 null。</returns>
    private (int RobotId, GridPoint Cell)? BlocksAnyCommittedRoute(
        int applicantId,
        MotionContract contract,
        IReadOnlyDictionary<int, GridPoint> committedGoals)
    {
        if (_map is null || committedGoals.Count == 0)
        {
            return null;
        }

        // 只有契约恰好覆盖「他车唯一通路的割点」才会阻断。
        // 先做廉价预筛：他车终点必须在本契约格集合之外（否则它本就在目标附近）。
        var occupied = new HashSet<GridPoint>(contract.Cells);

        foreach (var (otherId, goal) in committedGoals)
        {
            if (otherId == applicantId || occupied.Contains(goal))
            {
                continue;
            }

            // 该车当前位置（从物理占用反查代价高，这里用契约格之外的保守判断）：
            // 只在「我占用的格数 >= 2」时做完整检查，单格契约不可能成为割点。
            if (occupied.Count < 2)
            {
                continue;
            }

            if (IsDisconnectedBy(occupied, otherId, goal))
            {
                // 返回任一占用格作为诊断信息。
                return (otherId, contract.Cells[0]);
            }
        }

        return null;
    }

    /// <summary>
    /// 把 <paramref name="blocked"/> 视为障碍后，<paramref name="robotId"/> 是否仍能
    /// 从当前位置到达 <paramref name="goal"/>。
    /// </summary>
    private bool IsDisconnectedBy(HashSet<GridPoint> blocked, int robotId, GridPoint goal)
    {
        if (_map is null)
        {
            return false;
        }

        var start = StartCellOf(robotId);
        if (start is null || start.Value == goal)
        {
            return false;
        }

        var scratch = new GridObstacleMap(_map.Columns, _map.Rows);
        for (var row = 0; row < _map.Rows; row++)
        {
            for (var col = 0; col < _map.Columns; col++)
            {
                var p = new GridPoint(col, row);
                if (_map.IsBlocked(p) || blocked.Contains(p))
                {
                    scratch.SetBlocked(p);
                }
            }
        }

        // 起点与终点本身不可被自己的占用阻挡。
        if (scratch.IsBlocked(start.Value) || scratch.IsBlocked(goal))
        {
            return false;
        }

        return !_pathfinder.Search(scratch, start.Value, goal).Found;
    }

    /// <summary>按物理占用反查某车当前所在格（取其占用的中心格）。</summary>
    private GridPoint? StartCellOf(int robotId)
    {
        var cells = _occupancy.Of(robotId);
        if (cells.Count == 0)
        {
            return null;
        }

        // 取平均位置所在的格，容忍跨格占用。
        var avgCol = (int)Math.Round(cells.Average(c => (double)c.Column));
        var avgRow = (int)Math.Round(cells.Average(c => (double)c.Row));
        return new GridPoint(avgCol, avgRow);
    }
}
