using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

/// <summary>
/// <b>物理占用</b>：机器人此刻实际压住的格。
/// <para>
/// <b>为什么必须与通行权（契约）分开：</b>这是设计文档 §1.4 记录的已知缺陷的修复。
/// 旧实现按 <c>CompletedSegmentCount</c>（弧长越过段末）释放资源，但此时车体矩形
/// （0.55 m 见方）可能仍压在旧段最后一格上——资源已被他人申请，真的会撞。
/// </para>
/// <para>
/// <b>物理占用不参与「预测」，只反映事实。</b>它由车体矩形与格的实际相交决定，
/// 不接受任何估算。任何资源在其物理占用清除前，<b>不得</b>被签发新契约。
/// </para>
/// </summary>
public sealed class PhysicalOccupancy
{
    private readonly GridDefinition _grid;
    private readonly Dictionary<int, HashSet<GridPoint>> _byRobot = new();

    public PhysicalOccupancy(GridDefinition grid)
    {
        _grid = grid;
    }

    /// <summary>
    /// 用机器人的<b>当前真实位姿</b>重算其物理占用。
    /// <para>
    /// 用位姿而非格号：车体跨格时同时压两格，只看中心格会漏判。
    /// </para>
    /// </summary>
    public void Update(IRobotPoseSource robot)
    {
        ArgumentNullException.ThrowIfNull(robot);

        var snapshot = robot.Snapshot;
        var spec = robot.PhysicalSpec;

        // 车体矩形的包围盒（按当前朝向展开），再取覆盖到的所有格。
        var halfL = spec.HalfLengthMeters + spec.SafetyMarginMeters;
        var halfW = spec.HalfWidthMeters + spec.SafetyMarginMeters;
        var cos = Math.Abs(Math.Cos(snapshot.HeadingRadians));
        var sin = Math.Abs(Math.Sin(snapshot.HeadingRadians));

        // 有向矩形在轴上的半投影长度。
        var extentX = (halfL * cos) + (halfW * sin);
        var extentY = (halfL * sin) + (halfW * cos);

        var minCol = (int)Math.Floor((snapshot.XMeters - extentX) / _grid.CellMeters);
        var maxCol = (int)Math.Floor((snapshot.XMeters + extentX) / _grid.CellMeters);
        var minRow = (int)Math.Floor((snapshot.YMeters - extentY) / _grid.CellMeters);
        var maxRow = (int)Math.Floor((snapshot.YMeters + extentY) / _grid.CellMeters);

        var cells = new HashSet<GridPoint>();
        for (var row = minRow; row <= maxRow; row++)
        {
            for (var col = minCol; col <= maxCol; col++)
            {
                var cell = new GridPoint(col, row);
                if (InBounds(cell))
                {
                    cells.Add(cell);
                }
            }
        }

        _byRobot[robot.Id] = cells;
    }

    /// <summary>移除该机器人的物理占用（注销时调用）。</summary>
    public void Remove(int robotId) => _byRobot.Remove(robotId);

    /// <summary>清空全部（仿真重置时调用）。</summary>
    public void Clear() => _byRobot.Clear();

    /// <summary>某车当前物理占用的格集合。</summary>
    public IReadOnlyCollection<GridPoint> Of(int robotId)
        => _byRobot.TryGetValue(robotId, out var cells) ? cells : Array.Empty<GridPoint>();

    /// <summary>
    /// 指定格是否被他车<b>物理占用</b>。返回占用者编号，无占用返回 0。
    /// <para>这是契约签发的硬门槛：物理占用期内不允许再分配。</para>
    /// </summary>
    public int OccupantOf(GridPoint cell, int excludeRobotId)
    {
        foreach (var (robotId, cells) in _byRobot)
        {
            if (robotId != excludeRobotId && cells.Contains(cell))
            {
                return robotId;
            }
        }

        return 0;
    }

    private bool InBounds(GridPoint cell)
        => cell.Column >= 0 && cell.Column < _grid.Columns
            && cell.Row >= 0 && cell.Row < _grid.Rows;
}

/// <summary>
/// <b>契约注册表</b>：管理已签发契约的生命周期与资源承诺。
/// <para>
/// <b>与旧 <see cref="SpaceTimeTable"/> 的根本差别：</b>后者每步重建全部条目
/// （预测），只有 Held 条目跨步存活；本类是<b>纯事件驱动</b>——契约签发时加入、
/// 终结时移除，期间不重建。这保证了「已签发契约不被每步的重新计算推翻」，
/// 即设计文档 INV-2。
/// </para>
/// <para>
/// <b>与 <see cref="PhysicalOccupancy"/> 的分工：</b>
/// </para>
/// <list type="bullet">
///   <item><see cref="PhysicalOccupancy"/> 回答「现在谁实际在这里」（事实）；</item>
///   <item>本类回答「未来这段时间这里承诺给谁」（契约）。</item>
/// </list>
/// <para>两者都必须为空，资源才算可用。这一条直接修复了「弧长已过但车体仍压格」的缺陷。</para>
/// </summary>
public sealed class ContractRegistry
{
    private readonly GridDefinition _grid;
    private readonly ContractTimingOptions _options;
    private readonly List<ActiveContract> _active = new();
    private int _nextId = 1;

    public ContractRegistry(GridDefinition grid, ContractTimingOptions? options = null)
    {
        _grid = grid;
        _options = options ?? ContractTimingOptions.Default;
    }

    /// <summary>当前活跃契约快照（诊断与测试用）。</summary>
    public IReadOnlyList<ActiveContract> Active => _active;

    /// <summary>已签发契约总数（诊断用）。</summary>
    public int IssuedCount { get; private set; }

    /// <summary>被拒绝的申请数（诊断用）。</summary>
    public int RejectedCount { get; private set; }

    /// <summary>
    /// 登记一份已签发的契约。调用方必须已通过 <see cref="TrafficAuthority"/> 的验证。
    /// <para>
    /// <b>时间窗必须平移到绝对时刻</b>：<see cref="MotionContract.CommitmentWindows"/>
    /// 返回的是<b>相对签发时刻</b>的时间窗（footprint 的 EnterAt/LeaveAt 本身就是相对量），
    /// 而 <see cref="TrafficAuthority"/> 用于比对的候选窗口是<b>绝对时刻</b>
    /// （<c>nowSeconds + EnterAt</c>）。若此处直接存相对窗口，两组窗口永远错位——
    /// 早期契约的窗口看起来全在 t≈0 附近，与新申请的窗口几乎从不重叠，
    /// 时间窗判据形同失效（实测漏拒 156 次）。
    /// </para>
    /// </summary>
    public ActiveContract Register(int robotId, MotionContract contract, double startSeconds)
    {
        ArgumentNullException.ThrowIfNull(contract);

        // 相对窗口 + 签发时刻 = 绝对窗口，与 TryIssue 的候选窗口同一坐标系。
        var relative = contract.CommitmentWindows(_options);
        var absolute = new ResourceWindow[relative.Count];
        for (var i = 0; i < relative.Count; i++)
        {
            absolute[i] = new ResourceWindow(
                relative[i].Cell,
                startSeconds + relative[i].WindowStart,
                startSeconds + relative[i].WindowEnd);
        }

        var active = new ActiveContract(
            ContractId: _nextId++,
            RobotId: robotId,
            Contract: contract,
            Windows: absolute,
            StartSeconds: startSeconds,
            Status: ContractStatus.Granted);

        _active.Add(active);
        IssuedCount++;
        return active;
    }

    /// <summary>记录一次拒绝（诊断用）。</summary>
    public void NoteRejected() => RejectedCount++;

    /// <summary>
    /// 按「弧长已到终点」推进契约状态。
    /// <para>
    /// <b>释放条件的正确语义（实测修正）：</b>设计初期要求「弧长到达 <b>且</b> 全部资源格
    /// 物理占用清除」。实测证明这个条件永远不成立——车走到契约终点时，车体尾部仍可能
    /// 压在契约的首格上（车体 0.34 m 长、跨格时同时占两格）。这不是缺陷，是物理事实。
    /// </para>
    /// <para>
    /// <b>正确的释放依据是「车已完整走过契约覆盖的弧长区间」。</b>此后车体对契约内格子的
    /// 残留压占，由 <see cref="PhysicalOccupancy"/> 独立保护——它每步重算，任何残留占用都会
    /// 阻止他人签发覆盖该格的契约。两者分工明确：
    /// </para>
    /// <list type="bullet">
    ///   <item>契约（通行权）：弧长到达即完成，允许续签下一份；</item>
    ///   <item>物理占用（事实）：独立保护残留压占，与契约生命周期无关。</item>
    /// </list>
    /// <para>
    /// 这正是设计文档 §11.3「释放须同时确认运动完成与物理离开」的正确拆解：
    /// <b>契约释放看运动完成，资源可用性看物理占用</b>，而不是把两者揉成一个条件。
    /// </para>
    /// </summary>
    /// <returns>本次终结的契约数量。</returns>
    public int SettleCompleted(IRobotPoseSource robot)
    {
        ArgumentNullException.ThrowIfNull(robot);

        var removed = 0;
        var distanceAlong = robot.DistanceAlongMeters;

        for (var i = _active.Count - 1; i >= 0; i--)
        {
            var active = _active[i];
            if (active.RobotId != robot.Id)
            {
                continue;
            }

            // 契约完成 = 已走完其覆盖的弧长区间。
            // 残留的车体压占由 PhysicalOccupancy 独立保护，不在此判定。
            if (distanceAlong >= active.Contract.EndMeters - 1e-6d)
            {
                _active.RemoveAt(i);
                removed++;
            }
        }

        return removed;
    }

    /// <summary>
    /// 按当前时刻标记超期契约（仅诊断与资源保护，<b>不释放资源</b>）。
    /// <para>
    /// 设计文档 §11.2：<c>Overdue</c> 只表示「时间承诺未兑现」，不代表车已离开。
    /// 资源仍被占用，后续契约仍不能使用它。
    /// </para>
    /// </summary>
    /// <returns>超期的契约数量。</returns>
    public int MarkOverdue(double nowSeconds)
    {
        var count = 0;
        for (var i = 0; i < _active.Count; i++)
        {
            var active = _active[i];
            var deadline = active.StartSeconds
                + active.Windows.Max(w => w.WindowEnd);

            if (nowSeconds > deadline && active.Status != ContractStatus.Overdue)
            {
                _active[i] = active with { Status = ContractStatus.Overdue };
                count++;
            }
        }

        return count;
    }

    /// <summary>该车的全部活跃契约（按签发顺序）。</summary>
    public IReadOnlyList<ActiveContract> OfRobot(int robotId)
        => _active.Where(a => a.RobotId == robotId).ToList();

    /// <summary>
    /// <b>该车已授权的弧长上界</b>（米）；无任何契约时返回 <see cref="double.NegativeInfinity"/>。
    /// <para>
    /// <b>这是契约与运动执行的唯一接缝。</b>运动侧只需要这一个标量：允许走到哪里。
    /// 它把「哪几份契约、各自覆盖哪段」这些资源协调细节完全挡在运动模块之外，
    /// 运动执行<b>不可能</b>绕过授权边界——因为它只认这个上界，别的什么都不看。
    /// </para>
    /// <para>
    /// <b>为什么必须有空洞检查：</b>若契约链中间断开（比如第 2 份被拒、第 3 份拿到），
    /// 简单取「最大终点」会把中间未授权的区间也算成可用，等于放行碰撞。
    /// 因此必须<b>从当前弧长起连续推进</b>：遇到第一份不覆盖当前指针的契约就停，
    /// 返回的永远是连续可达的上界。
    /// </para>
    /// </summary>
    /// <param name="robotId">机器人编号。</param>
    /// <param name="alongMeters">当前弧长（米），从它开始检查连续性。</param>
    public double GrantedThroughMeters(int robotId, double alongMeters)
    {
        var windows = _active
            .Where(a => a.RobotId == robotId)
            .Select(a => a.Contract)
            .OrderBy(c => c.StartMeters)
            .ToList();

        if (windows.Count == 0)
        {
            return double.NegativeInfinity;
        }

        // 从当前弧长起，只要下一份契约的起点没有超过「已连续授权到的终点」，就向前推进。
        var limit = alongMeters;
        var advanced = false;

        foreach (var contract in windows)
        {
            // 该契约完全在当前指针之后（留下空洞）→ 链在此断开，停止推进。
            if (contract.StartMeters > limit + 1e-6d)
            {
                break;
            }

            if (contract.EndMeters > limit)
            {
                limit = contract.EndMeters;
                advanced = true;
            }
        }

        // 没有任何契约覆盖当前弧长 → 视为完全未授权（而不是返回 0 或当前值）。
        return advanced ? limit : double.NegativeInfinity;
    }

    /// <summary>
    /// 把已授权的契约链换算成「可通行的最后一段下标」。
    /// <para>
    /// <b>判定用「格覆盖」，不用「弧长比较」——这是本方法唯一正确的粒度。</b>
    /// </para>
    /// <para>
    /// <b>为什么不能用弧长上下界比较（实测缺陷）：</b>契约的 <c>EndMeters</c> 记的是
    /// 末格的<b>入口</b>弧长，而运动段的 <c>EndMeters</c>（路径顶点）落在格<b>心</b>，
    /// 两者恒定相差<b>半格</b>（0.275 m）。实测证据：授权上界 6.880 m、seg2 终点 7.150 m，
    /// 差值正是 0.275 m。于是「段终点 ≤ 授权上界」对<b>每一段</b>都不可能成立，
    /// 车永远拿不到通行权——停车步占比 70.3%。
    /// 反向放宽成「段起点 ≤ 授权上界」也不行：那会放行格未被覆盖的段，
    /// 实测车越过契约上界 1.79 m（授权 2.613 m、走到 4.400 m）。
    /// </para>
    /// <para>
    /// <b>正确判据：</b>段的资源是它经过的<b>格集合</b>（见 <see cref="MotionSegment.Cells"/>），
    /// 契约承诺的资源也是格。因此「段可通行 ⟺ 段内每一格都被已授权契约覆盖」。
    /// 这个判定没有半格错位、不依赖任何弧长容差，并且按资源说话：
    /// 段内每一格都有契约，车走完该段必然不会压到未授权的格——安全性由资源保证，
    /// 而不是靠弧长边界去「猜」。
    /// </para>
    /// <para>
    /// <b>链的连续性仍须先保证：</b>只取从当前弧长起<b>连续可达</b>的契约
    /// （沿用 <see cref="GrantedThroughMeters"/> 的空洞检查），
    /// 否则「中间断开但后面的契约覆盖了同一格」会被误当成授权。
    /// </para>
    /// </summary>
    /// <param name="robotId">机器人编号。</param>
    /// <param name="alongMeters">当前弧长（米）。</param>
    /// <param name="segments">该车当前路径的运动段序列。</param>
    /// <returns>已授权最后一段下标；-1 表示一段都不授权。</returns>
    public int GrantedThroughSegment(int robotId, double alongMeters, IReadOnlyList<MotionSegment> segments)
    {
        ArgumentNullException.ThrowIfNull(segments);

        if (segments.Count == 0)
        {
            return -1;
        }

        var limit = GrantedThroughMeters(robotId, alongMeters);
        if (double.IsNegativeInfinity(limit))
        {
            return -1;
        }

        // 连续链内契约覆盖的格集合。只统计「终点不越过 limit」的契约——
        // 它们构成从当前位置起无空洞的授权区间。
        var grantedCells = new HashSet<GridPoint>();
        foreach (var active in _active)
        {
            if (active.RobotId != robotId)
            {
                continue;
            }

            if (active.Contract.EndMeters > limit + 1e-6d)
            {
                continue;
            }

            foreach (var cell in active.Contract.Cells)
            {
                grantedCells.Add(cell);
            }
        }

        if (grantedCells.Count == 0)
        {
            return -1;
        }

        var granted = -1;
        for (var i = 0; i < segments.Count; i++)
        {
            var segment = segments[i];

            // 已完全走过的段不构成「需要授权」的对象。
            if (segment.EndMeters <= alongMeters + 1e-6d)
            {
                continue;
            }

            // 段内必须每一格都已授权，整段才可通行。
            // 「要么整段走完、要么一步不走」是段的语义：放行就必须能走完，
            // 不能走到一半因为某格没授权而停在段中（会挡死走廊）。
            foreach (var cell in segment.Cells)
            {
                if (!grantedCells.Contains(cell))
                {
                    return granted;
                }
            }

            granted = i;
        }

        return granted;
    }

    /// <summary>撤销某车的全部契约（执行前合法取消 / 异常中止）。</summary>
    public int CancelOfRobot(int robotId)
    {
        var removed = _active.RemoveAll(a => a.RobotId == robotId);
        return removed;
    }

    /// <summary>清空（仿真重置）。</summary>
    public void Clear()
    {
        _active.Clear();
        IssuedCount = 0;
        RejectedCount = 0;
    }

    /// <summary>
    /// 全表快照，供离线诊断（不修改状态）。
    /// </summary>
    public IReadOnlyList<(int RobotId, int ContractId, ContractStatus Status, IReadOnlyList<ResourceWindow> Windows)>
        Snapshot()
        => _active.Select(a => (a.RobotId, a.ContractId, a.Status, a.Windows)).ToList();
}

/// <summary>契约生命周期状态（设计文档 §11.1）。</summary>
public enum ContractStatus
{
    /// <summary>已签发，运动尚未开始。</summary>
    Granted = 0,

    /// <summary>执行中。</summary>
    Executing = 1,

    /// <summary>超出预测时间窗。仅诊断，<b>不代表可释放资源</b>。</summary>
    Overdue = 2,
}

/// <summary>一份活跃契约的注册记录。</summary>
/// <param name="ContractId">全局唯一契约编号。</param>
/// <param name="RobotId">持有者。</param>
/// <param name="Contract">契约内容。</param>
/// <param name="Windows">对外承诺的资源时间窗（已含裕量）。</param>
/// <param name="StartSeconds">签发时刻（相对仿真起点）。</param>
/// <param name="Status">生命周期状态。</param>
public sealed record ActiveContract(
    int ContractId,
    int RobotId,
    MotionContract Contract,
    IReadOnlyList<ResourceWindow> Windows,
    double StartSeconds,
    ContractStatus Status);

/// <summary>资源冲突判定的单一入口。</summary>
public static class ContractConflict
{
    /// <summary>
    /// 两组资源时间窗是否冲突：存在同格且时间窗重叠。
    /// <para>
    /// <b>这是「最小必要预约」的实现核心：</b>同格不同时段不算冲突，
    /// 因此窄通道自然退化为错时独占（时间窗必然重叠），
    /// 开阔区域自动并行（时间窗不重叠）。无需任何场景类型判断。
    /// </para>
    /// </summary>
    /// <returns>第一个冲突的格；无冲突返回 null。</returns>
    public static GridPoint? FindConflict(
        IReadOnlyList<ResourceWindow> candidate,
        IReadOnlyList<ResourceWindow> existing)
    {
        // 按格索引已有的时间窗，避免 O(n²) 全比较。
        var byCell = new Dictionary<GridPoint, List<ResourceWindow>>();
        foreach (var window in existing)
        {
            if (!byCell.TryGetValue(window.Cell, out var list))
            {
                list = new List<ResourceWindow>(2);
                byCell[window.Cell] = list;
            }

            list.Add(window);
        }

        foreach (var window in candidate)
        {
            if (!byCell.TryGetValue(window.Cell, out var list))
            {
                continue;
            }

            foreach (var other in list)
            {
                if (window.Overlaps(other))
                {
                    return window.Cell;
                }
            }
        }

        return null;
    }
}
