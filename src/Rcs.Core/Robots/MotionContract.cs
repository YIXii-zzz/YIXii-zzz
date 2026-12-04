using Rcs.Core.Grid;

namespace Rcs.Core.Robots;

/// <summary>
/// <b>运动契约</b>：自动巡航可完整执行的确定性运动承诺。
/// <para>
/// <b>与 <see cref="MotionSegment"/> 的区别（架构核心差别）：</b>
/// </para>
/// <list type="bullet">
///   <item><see cref="MotionSegment"/> 是<b>几何切片</b>，只描述「弧长 A → B」，
///         按固定距离 2.2 m 与拐角切分，是内部记账单位。</item>
///   <item><see cref="MotionContract"/> 是<b>可授权单位</b>，带资源集合与时间窗，
///         按<b>运动时长 3 s</b> 与拐角切分，是交通协调的对象。</item>
/// </list>
/// <para>
/// <b>为什么必须分开：</b>实测证明「契约终点必须能停稳」在仿真中恒成立
/// （车体外接圆 0.213 ≤ 半格 0.275，100% 可通行格都能停车），该条件无区分度。
/// 真正决定并发度的是<b>资源占用时长</b>，故授权单位必须按时间切分；
/// 几何记账按距离切分更自然。职责不同，不能合并。
/// </para>
/// <para>
/// <b>完整执行保证：</b>契约一旦签发，其覆盖的弧长区间不允许被撤销或缩短。
/// 机器人执行到 <see cref="EndMeters"/> 即为完成，中途不停车。
/// </para>
/// </summary>
/// <param name="Index">契约序号，同一路径内从 0 单调递增。</param>
/// <param name="StartMeters">契约起点的累计弧长（米），与 <c>IRobot.DistanceAlongMeters</c> 同一坐标系。</param>
/// <param name="EndMeters">契约终点的累计弧长（米）。</param>
/// <param name="EndsInTurn">契约终点是否为转向点（true 表示到达后必须停稳再转）。</param>
/// <param name="Footprints">契约经过的资源格及各自的时间窗。</param>
/// <param name="EstimatedSeconds">契约的预计运动时长（秒），不含裕量。</param>
/// <param name="FromCell">起点格。</param>
/// <param name="ToCell">终点格。</param>
public sealed record MotionContract(
    int Index,
    double StartMeters,
    double EndMeters,
    bool EndsInTurn,
    IReadOnlyList<ContractFootprint> Footprints,
    double EstimatedSeconds,
    GridPoint FromCell,
    GridPoint ToCell)
{
    /// <summary>契约覆盖的弧长（米）。</summary>
    public double LengthMeters => EndMeters - StartMeters;

    /// <summary>契约经过的全部格（去重、按行进顺序）。</summary>
    public IReadOnlyList<GridPoint> Cells { get; } =
        Footprints.Select(f => f.Cell).Distinct().ToList();

    /// <summary>
    /// 该契约对外承诺的资源时间窗（已叠加裕量）。
    /// <para>
    /// <b>为什么不直接用 Footprints：</b>后者是契约内部定义的真实占用，
    /// 对外承诺必须含裕量。其他契约的冲突判定只读本方法的结果。
    /// </para>
    /// </summary>
    public IReadOnlyList<ResourceWindow> CommitmentWindows(ContractTimingOptions options)
    {
        var windows = new List<ResourceWindow>(Footprints.Count);
        foreach (var footprint in Footprints)
        {
            windows.Add(new ResourceWindow(
                footprint.Cell,
                Math.Max(0d, footprint.EnterAt - options.EarlyMarginSeconds),
                footprint.LeaveAt + options.LateMarginSeconds));
        }

        return windows;
    }
}

/// <summary>
/// <b>运动契约构建器</b>：把一条剩余路径按「拐角 + 时长达上限 + 终点」切成契约序列。
/// <para>
/// <b>切分规则（按优先级）：</b>
/// </para>
/// <list type="number">
///   <item><b>拐角必然断开</b>：转向必须先停稳，是运动学强制点，无法跨越。</item>
///   <item><b>时长达上限断开</b>：累计时长达到
///         <see cref="ContractTimingOptions.MaxContractSeconds"/> 就断，
///         保证单个契约不会长时间独占资源。</item>
///   <item><b>路径终点必然断开</b>。</item>
/// </list>
/// <para>
/// <b>为什么规则 2 用时间而非距离（实测依据）：</b>契约长度决定资源独占时长，
/// 独占时长直接压低并发。距离口径无法自适应速度——同样 2.2 m，直路约 1.5 s、
/// 窄通道可能 4 s。时间口径下慢速区契约自动缩短、快速区自动延长。
/// </para>
/// </summary>
public sealed class MotionContractBuilder
{
    private readonly GridDefinition _grid;
    private readonly ContractTimingOptions _options;

    public MotionContractBuilder(GridDefinition grid, ContractTimingOptions? options = null)
    {
        _grid = grid;
        _options = options ?? ContractTimingOptions.Default;
    }

    /// <summary>
    /// 把一个机器人当前的剩余路径切成契约序列。
    /// <para>返回的契约按顺序首尾相接，第 0 个从当前弧长开始。</para>
    /// </summary>
    public IReadOnlyList<MotionContract> Build(IRobot robot)
    {
        ArgumentNullException.ThrowIfNull(robot);

        var timed = robot.PredictTimedPoses(_grid.CellMeters * 0.25d, TimeHorizonSeconds);
        if (timed.Count == 0)
        {
            return Array.Empty<MotionContract>();
        }

        // 【坐标系换算：相对 → 绝对】
        // PredictTimedPoses 返回的 TimedPose.DistanceAlong 是「相对当前位置的弧长」
        // （TimedPose.cs 已明确），而 IRobot.DistanceAlongMeters 是「从路径建立时算起的
        // 绝对弧长」。契约的 StartMeters/EndMeters 必须与后者同一坐标系，否则：
        //   ① StartMeters 恒为 0，每份契约重新从 0 起算；
        //   ② 影子授权用 DistanceAlongMeters 比对 EndMeters 时永远认为「未覆盖」，
        //      去重失效，每个仿真步都重复申请同一段（实测签发量达 1.5 万次/6000 步）；
        //   ③ SettleCompleted 的完成判定也无法与真实运动对齐。
        var baseArc = robot.DistanceAlongMeters;

        // 抽出「经过的格 + 进入时刻 + 进入时的绝对弧长」。
        var visited = new List<CellVisit>
        {
            new(robot.CurrentCell, 0d, baseArc),
        };

        var lastCell = robot.CurrentCell;
        foreach (var pose in timed)
        {
            var cell = GridCellGeometry.CellAt(pose.XMeters, pose.YMeters, _grid.CellMeters);
            if (cell == lastCell)
            {
                continue;
            }

            visited.Add(new CellVisit(cell, pose.TimeSeconds, baseArc + pose.DistanceAlong));
            lastCell = cell;
        }

        if (visited.Count < 2)
        {
            return Array.Empty<MotionContract>();
        }

        return Split(robot, visited);
    }

    /// <summary>
    /// 只取当前路径的<b>第一份</b>可行契约，用于高频调用场景（影子授权、离线重放）。
    /// <para>
    /// <b>为什么需要它：</b><see cref="Build"/> 用 8 倍上限（24 s）的预测时域来铺满
    /// 「够用好几份契约」的路径，这在每步调用时会白白预测很远。生产侧每步只需要下一份，
    /// 因此把时域收到 2 倍上限即可稳定拿到第一份，代价降到约 1/4。
    /// </para>
    /// <para>
    /// 返回 <c>null</c> 表示当前没有可签发的契约（无路径、已到终点、正在原地旋转等）。
    /// </para>
    /// </summary>
    public MotionContract? BuildFirst(IRobot robot)
    {
        ArgumentNullException.ThrowIfNull(robot);

        var timed = robot.PredictTimedPoses(_grid.CellMeters * 0.25d, _options.MaxContractSeconds * 2d);
        if (timed.Count == 0)
        {
            return null;
        }

        var baseArc = robot.DistanceAlongMeters;

        var visited = new List<CellVisit>
        {
            new(robot.CurrentCell, 0d, baseArc),
        };

        var lastCell = robot.CurrentCell;
        foreach (var pose in timed)
        {
            var cell = GridCellGeometry.CellAt(pose.XMeters, pose.YMeters, _grid.CellMeters);
            if (cell == lastCell)
            {
                continue;
            }

            visited.Add(new CellVisit(cell, pose.TimeSeconds, baseArc + pose.DistanceAlong));
            lastCell = cell;
        }

        if (visited.Count < 2)
        {
            return null;
        }

        var contracts = Split(robot, visited);
        return contracts.Count == 0 ? null : contracts[0];
    }

    /// <summary>
    /// <b>契约链续签（阶段 C 核心原语）：</b>构建从 <paramref name="spanStartMeters"/>
    /// 开始、至少向前覆盖 <paramref name="spanLengthMeters"/> 的连续契约序列。
    /// <para>
    /// <b>与 <see cref="BuildFirst"/> 的根本区别：</b>后者总是从<b>当前位置</b>起算，
    /// 只能回答「现在该申请哪一份」。续签必须回答「当前契约之后接着是哪几份」——
    /// 起点在当前契约终点或更远处，因此需要独立的起点参数。
    /// </para>
    /// <para>
    /// <b>为什么用「弧长区间」而不是「第几份」：</b>契约切分会随速度、路径变化而移动，
    /// 用序号索引会在两次构建之间错位。弧长是运动的物理量，跨构建稳定。
    /// </para>
    /// </summary>
    /// <param name="robot">机器人（只读，用于预测轨迹）。</param>
    /// <param name="spanStartMeters">序列起点（绝对弧长，米）。</param>
    /// <param name="spanLengthMeters">需要向前覆盖的弧长（米）。</param>
    /// <returns>与 [spanStart, spanStart+spanLength] 相交的契约序列，按弧长升序。</returns>
    public IReadOnlyList<MotionContract> BuildSpan(
        IRobot robot, double spanStartMeters, double spanLengthMeters)
    {
        ArgumentNullException.ThrowIfNull(robot);

        if (spanLengthMeters <= 1e-9d)
        {
            return Array.Empty<MotionContract>();
        }

        // 预测时域必须同时覆盖「起点偏移」与「区间长度」，否则会拿不到足够远的契约。
        //
        // 【单位必须统一为秒】早先直接写 offset + spanLengthMeters + MaxContractSeconds，
        // 把「米」和「秒」直接相加——时域严重偏小（想覆盖 4.4 m 却只预测约 3 s），
        // 于是 BuildSpan 返回的契约在目标之前就断掉，续签永远铺不到段末，
        // 车停在段起点（实测授权上界 2.61 m、车停在 2.20 m）。
        // 正确做法：弧长除以速度上界换算成时间，再叠加一个契约的余量。
        var baseArc = robot.DistanceAlongMeters;
        var offset = Math.Max(0d, spanStartMeters - baseArc);
        var speedForHorizon = Math.Max(robot.MaxSpeed, 0.1d);
        var horizon = ((offset + spanLengthMeters) / speedForHorizon)
            + (_options.MaxContractSeconds * 2d);

        var timed = robot.PredictTimedPoses(_grid.CellMeters * 0.25d, horizon);
        if (timed.Count == 0)
        {
            return Array.Empty<MotionContract>();
        }

        var visited = new List<CellVisit>
        {
            new(robot.CurrentCell, 0d, baseArc),
        };

        var lastCell = robot.CurrentCell;
        foreach (var pose in timed)
        {
            var cell = GridCellGeometry.CellAt(pose.XMeters, pose.YMeters, _grid.CellMeters);
            if (cell == lastCell)
            {
                continue;
            }

            visited.Add(new CellVisit(cell, pose.TimeSeconds, baseArc + pose.DistanceAlong));
            lastCell = cell;
        }

        if (visited.Count < 2)
        {
            return Array.Empty<MotionContract>();
        }

        var all = Split(robot, visited);

        // 只看与目标区间相交的契约。用严格相交：恰好首尾相接的契约也算进来，
        // 因为它正是「边界之后的第一份」，续签必须能拿到它。
        var spanEnd = spanStartMeters + spanLengthMeters;
        var picked = new List<MotionContract>();
        foreach (var contract in all)
        {
            if (contract.EndMeters <= spanStartMeters + 1e-6d)
            {
                continue;
            }

            if (contract.StartMeters >= spanEnd - 1e-6d)
            {
                continue;
            }

            picked.Add(contract);
        }

        // 重新编号，使调用方看到的序号从 0 连续——序号只在本次返回内有意义。
        for (var i = 0; i < picked.Count; i++)
        {
            picked[i] = picked[i] with { Index = i };
        }

        return picked;
    }

    /// <summary>预测时域：需覆盖多个契约。</summary>
    private double TimeHorizonSeconds => _options.MaxContractSeconds * 8d;

    /// <summary>一次格访问记录。</summary>
    private readonly record struct CellVisit(GridPoint Cell, double EnterTime, double EnterDistance);

    /// <summary>按三条规则把格序列切成契约。</summary>
    private List<MotionContract> Split(IRobot robot, List<CellVisit> visited)
    {
        var contracts = new List<MotionContract>();
        var first = 0;

        for (var i = 1; i < visited.Count; i++)
        {
            var isLast = i == visited.Count - 1;

            // 规则 1：拐角。用「进入方向 vs 离开方向」判定，与 Robot.IsCornerLocked
            // 同一判据，否则契约边界会与运动学的实际转向点错位。
            var isCorner = !isLast
                && IsCorner(visited[i - 1].Cell, visited[i].Cell, visited[i + 1].Cell);

            // 规则 2：累计时长达到上限。
            var elapsed = visited[i].EnterTime - visited[first].EnterTime;
            var overTime = elapsed >= _options.MaxContractSeconds;

            if (!isCorner && !overTime && !isLast)
            {
                continue;
            }

            var contract = CreateContract(robot, visited, first, i, isLast, isCorner);
            if (contract is not null)
            {
                contracts.Add(contract with { Index = contracts.Count });
            }

            first = i;
        }

        return contracts;
    }

    /// <summary>进入方向与离开方向不同即为拐角。四方向运动下用增量符号比较即可。</summary>
    private static bool IsCorner(GridPoint previous, GridPoint current, GridPoint next)
    {
        var inX = current.Column - previous.Column;
        var inY = current.Row - previous.Row;
        var outX = next.Column - current.Column;
        var outY = next.Row - current.Row;

        // 零位移不构成拐角。
        if ((inX == 0 && inY == 0) || (outX == 0 && outY == 0))
        {
            return false;
        }

        return inX != outX || inY != outY;
    }

    /// <summary>用 <paramref name="first"/>..<paramref name="last"/> 的格序列构造契约。</summary>
    private MotionContract? CreateContract(
        IRobot robot,
        List<CellVisit> visited,
        int first,
        int last,
        bool isLast,
        bool isCorner)
    {
        if (last <= first)
        {
            return null;
        }

        var lastCellIsTurn = isCorner && !isLast;
        var footprints = new List<ContractFootprint>(last - first + 1);

        for (var i = first; i <= last; i++)
        {
            var visit = visited[i];

            // 离开时刻 = 进入下一格的时刻；最后一格按「格距 / 巡航速度」估算。
            var leaveTime = i + 1 < visited.Count
                ? visited[i + 1].EnterTime
                : visit.EnterTime + (_grid.CellMeters / Math.Max(robot.MaxSpeed, 0.1d));

            // 占用形状：转向格用扫掠圆，其余用矩形。
            // 转向只发生在契约最后一格（规则 1 保证），因此判定是局部的。
            var kind = i == last && lastCellIsTurn ? FootprintKind.Sweep : FootprintKind.Rect;

            footprints.Add(new ContractFootprint(
                visit.Cell, kind, visit.EnterTime, leaveTime, visit.EnterDistance));
        }

        var startMeters = visited[first].EnterDistance;
        var endMeters = visited[last].EnterDistance;
        if (endMeters - startMeters <= 1e-9d)
        {
            return null;
        }

        return new MotionContract(
            Index: -1,
            StartMeters: startMeters,
            EndMeters: endMeters,
            EndsInTurn: lastCellIsTurn,
            Footprints: footprints,
            EstimatedSeconds: visited[last].EnterTime - visited[first].EnterTime,
            FromCell: visited[first].Cell,
            ToCell: visited[last].Cell);
    }
}
