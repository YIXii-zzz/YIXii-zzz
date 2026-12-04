using Rcs.Core.Grid;

namespace Rcs.Core.Traffic;

/// <summary>
/// 一条时空预约：某台机器人在某段时间内占用某个资源（格）。
/// <para>
/// <b>为什么需要时间维度：</b>旧预约表是 <c>Dictionary&lt;GridPoint,int&gt;</c>，
/// 一粒格被一台车占用后<b>永久</b>排他，直到那台车自己走开。于是「对方两秒后才经过这里」
/// 与「对方现在就卡在这里」得到完全相同的处理——一律不许进。
/// 这正是车队在开阔地图上频繁互锁的根本原因：不是路不够宽，是不肯错时使用。
/// </para>
/// <para>
/// <b>时间窗为什么要两端都留余量：</b>预测时间是理想最早到达时间（不含交通限速、
/// 不含他车阻挡），偏早。若按预测值紧贴排他，两车可能在格心精确相遇。
/// 因此 <see cref="Start"/> 提前、<see cref="End"/> 推后，让两段预约之间留出间隔。
/// </para>
/// </summary>
/// <param name="Cell">被预约的格。</param>
/// <param name="RobotId">预约者编号。</param>
/// <param name="StartSeconds">进入该格的时刻（已含提前余量），相对当前仿真步。</param>
/// <param name="EndSeconds">离开该格的时刻（已含推后余量），相对当前仿真步。</param>
/// <param name="Priority">授予时的优先级快照（等待资历），诊断用；不参与后续比较。</param>
/// <param name="HeldSegment">
/// 该预约来自哪个已授权的运动段（-1 表示普通预测预约，不是持有）。
/// <para>
/// <b>Held 与普通预约的区别：</b>普通预约是「我预计会经过这里」，每步按预测重建，
/// 优先级一变就可能改判给别人；Held 是「这段路已经划给我了」，
/// 在车辆<b>实际离开</b>该段之前不会被重建清掉，其他车也拿不到。
/// </para>
/// <para>
/// <b>为什么把它放进同一张表而不是另建一张：</b>两张表意味着两套冲突判定、
/// 两套释放时机、两套优先级，实测会让协调器在三套裁决之间打转
/// （时空表每步重建 / 持有表事件驱动 / Evaluate 每步算 cap），
/// 失败数在 2~65 之间反复摆动，无法归因。合一张表后只有一个真源。
/// </para>
/// </param>
public readonly record struct Reservation(
    GridPoint Cell,
    int RobotId,
    double StartSeconds,
    double EndSeconds,
    int Priority,
    int HeldSegment = -1)
{
    /// <summary>本预约是否属于某个已授权的运动段（持有型）。</summary>
    public bool IsHeld => HeldSegment >= 0;

    /// <summary>本预约是否与另一段「不同车」的预约在时间上重叠。</summary>
    public bool Overlaps(in Reservation other)
        => RobotId != other.RobotId
            && StartSeconds < other.EndSeconds
            && other.StartSeconds < EndSeconds;
}

/// <summary>
/// 时空预约表：把「格是否被占」升级为「格在这段时间是否被占」。
/// <para>
/// <b>每步重建，不做增量维护。</b>增量维护看似更快，但车队状态每步都在变
/// （车动了、目标变了、被让行了），增量失效的判定比重建本身更复杂、更容易错。
/// 重建是确定性且可验证的：同一时刻的车队状态永远得到同一张表。
/// </para>
/// <para>
/// <b>唯一的例外是 Held 条目：</b>它们代表「已授权段的资源」，按定义<b>不能</b>
/// 被重建清掉——否则授权在下一步就被自己的重建推翻了。
/// 因此重建分两步：<see cref="ClearTransient"/> 只清非 Held，
/// <see cref="Add"/> 再写入新预测。这仍是重建（数据源是机器人当前状态），
/// 只是把「已承诺」的那部分数据保留下来。
/// </para>
/// <para>
/// <b>只回答一个问题：</b>「编号 <c>robotId</c> 的车，若按此刻的预测走，
/// 会不会在它经过资源 <c>cell</c> 的那段时间里，与别人撞车？」。
/// 不负责裁决谁优先——那是协调器的职责，这里只提供事实。
/// </para>
/// </summary>
public sealed class SpaceTimeTable
{
    private readonly Dictionary<GridPoint, List<Reservation>> _byCell = new();

    /// <summary>当前条目总数（诊断用）。</summary>
    public int Count { get; private set; }

    public void Clear()
    {
        _byCell.Clear();
        Count = 0;
    }

    /// <summary>
    /// 清空<b>非持有</b>的预约，保留 Held 条目。每步重建预约表时用它代替 <see cref="Clear"/>。
    /// <para>
    /// <b>为什么持有条目必须留：</b>它记录的是「这段路已经承诺给某台车」。
    /// 若每步清掉再按优先级重发，A 车刚拿到格、下一步 B 车资历涨了就可能改判给 B，
    /// 而 A 已经开进去了——这正是走停走停的根因。
    /// </para>
    /// </summary>
    public void ClearTransient()
    {
        var emptied = new List<GridPoint>();
        foreach (var (cell, list) in _byCell)
        {
            Count -= list.RemoveAll(r => !r.IsHeld);
            if (list.Count == 0)
            {
                emptied.Add(cell);
            }
        }

        foreach (var cell in emptied)
        {
            _byCell.Remove(cell);
        }
    }

    /// <summary>移除某台车全部持有型预约（该车的段被撤销/路径重置时调用）。</summary>
    public int RemoveHeldOf(int robotId)
    {
        var emptied = new List<GridPoint>();
        var removed = 0;
        foreach (var (cell, list) in _byCell)
        {
            removed += list.RemoveAll(r => r.RobotId == robotId && r.IsHeld);
            if (list.Count == 0)
            {
                emptied.Add(cell);
            }
        }

        foreach (var cell in emptied)
        {
            _byCell.Remove(cell);
        }

        Count -= removed;
        return removed;
    }

    /// <summary>
    /// 移除某台车<b>指定段号之前</b>的持有型预约（该车实际离开那些段时调用）。
    /// <summary>
    /// 移除指定机器人低于 <paramref name="segmentIndex"/> 的 Held 条目。
    /// 若提供了该车的当前实际物理占用格集合 <paramref name="occupiedCells"/>，
    /// 则即使段号已小于当前段，只要车身物理上仍压在某格上，该格的持有权就保留，绝不提前释放。
    /// 返回移除条数。
    /// </summary>
    public int RemoveHeldBelowSegment(int robotId, int segmentIndex, IReadOnlyCollection<GridPoint>? occupiedCells = null)
    {
        var emptied = new List<GridPoint>();
        var removed = 0;
        foreach (var (cell, list) in _byCell)
        {
            // 如果车身物理上依然压在该格上，哪怕逻辑弧长已越过段末，也必须保留物理占用保护！
            if (occupiedCells is { Count: > 0 } && occupiedCells.Contains(cell))
            {
                continue;
            }

            removed += list.RemoveAll(r => r.RobotId == robotId && r.IsHeld && r.HeldSegment < segmentIndex);
            if (list.Count == 0)
            {
                emptied.Add(cell);
            }
        }

        foreach (var cell in emptied)
        {
            _byCell.Remove(cell);
        }

        Count -= removed;
        return removed;
    }

    /// <summary>
    /// 查询某段是否可被 <paramref name="robotId"/> 持有：段内每格都不能有
    /// <b>他车</b>的 Held 条目。返回第一个冲突的格，全部可用时返回 null。
    /// <para>
    /// <b>只看 Held 不看普通预约：</b>普通预约是预测，本来就会随优先级重排；
    /// 用它做持有判定等于把「预测」当成「承诺」，永远授不出权。
    /// 他车当前真实占用由协调器另查（车体是物理存在，不是预测）。
    /// </para>
    /// </summary>
    public GridPoint? FindHeldConflict(IReadOnlyList<GridPoint> cells, int robotId)
    {
        foreach (var cell in cells)
        {
            if (!_byCell.TryGetValue(cell, out var list))
            {
                continue;
            }

            foreach (var entry in list)
            {
                if (entry.IsHeld && entry.RobotId != robotId)
                {
                    return cell;
                }
            }
        }

        return null;
    }

    /// <summary>
    /// 与 <see cref="FindHeldConflict"/> 相同，但同时给出<b>持有该冲突格的车</b>编号。
    /// <para>
    /// 专供只读诊断归因（「等谁」）使用，不参与任何裁决判定。
    /// </para>
    /// </summary>
    public GridPoint? FindHeldConflictOwner(IReadOnlyList<GridPoint> cells, int robotId, out int ownerRobotId)
    {
        foreach (var cell in cells)
        {
            if (!_byCell.TryGetValue(cell, out var list))
            {
                continue;
            }

            foreach (var entry in list)
            {
                if (entry.IsHeld && entry.RobotId != robotId)
                {
                    ownerRobotId = entry.RobotId;
                    return cell;
                }
            }
        }

        ownerRobotId = 0;
        return null;
    }

    /// <summary>
    /// 只保留该车在 <paramref name="minInclusive"/>..<paramref name="maxInclusive"/> 段号区间内的
    /// Held 条目，区间外的全部移除。返回移除条数。
    /// <para>
    /// <b>为什么需要它：</b>路径重建（<c>SetPathLocked</c>）会把授权上界重置为 -1，
    /// 但 Held 条目还留在表里——于是出现「资源被该车持有、它自己却没授权」的状态，
    /// 其他车也拿不到这段路，形成双向死锁。实测表现：窄通道相向时
    /// R01 <c>held=[2]</c> 却 <c>v=0</c> 且无被压原因（说明它卡在门控里）。
    /// </para>
    /// <para>
    /// <b>为什么按段号而不是按格：</b>段号是该车路径上的单调量，
    /// 与「实际走到哪」直接对应；按格比对在跨段连续通行时会误判
    /// （车刚进新段，脚下那格还标着旧段号）。
    /// </para>
    /// </summary>
    public int RetainHeldSegments(int robotId, int minInclusive, int maxInclusive)
    {
        var emptied = new List<GridPoint>();
        var removed = 0;
        foreach (var (cell, list) in _byCell)
        {
            removed += list.RemoveAll(r => r.RobotId == robotId && r.IsHeld
                && (r.HeldSegment < minInclusive || r.HeldSegment > maxInclusive));
            if (list.Count == 0)
            {
                emptied.Add(cell);
            }
        }

        foreach (var cell in emptied)
        {
            _byCell.Remove(cell);
        }

        Count -= removed;
        return removed;
    }

    /// <summary>该车当前持有哪些段号（诊断与回归断言用）。</summary>
    public IReadOnlyCollection<int> HeldSegmentsOf(int robotId)
    {
        var result = new HashSet<int>();
        foreach (var list in _byCell.Values)
        {
            foreach (var entry in list)
            {
                if (entry.RobotId == robotId && entry.IsHeld)
                {
                    result.Add(entry.HeldSegment);
                }
            }
        }

        return result;
    }

    /// <summary>持有型预约条数（诊断用）。</summary>
    public int HeldCount
    {
        get
        {
            var count = 0;
            foreach (var list in _byCell.Values)
            {
                foreach (var entry in list)
                {
                    if (entry.IsHeld)
                    {
                        count++;
                    }
                }
            }

            return count;
        }
    }

    /// <summary>授予一段预约。调用方负责先确认无冲突。</summary>
    public void Add(in Reservation reservation)
    {
        if (!_byCell.TryGetValue(reservation.Cell, out var list))
        {
            list = new List<Reservation>(4);
            _byCell[reservation.Cell] = list;
        }

        list.Add(reservation);
        Count++;
    }

    /// <summary>
    /// 查询某个时间窗是否已被<b>其他车</b>占用。返回冲突方编号，无冲突返回 0。
    /// <para>
    /// 只查同格：跨格冲突（两车在相邻格同时压线）由几何层（<see cref="FootprintGeometry"/>）
    /// 负责，时空表不重复它。两层各管一件事，避免同一问题两套判据互相打架。
    /// </para>
    /// </summary>
    public int FindConflict(GridPoint cell, int robotId, double startSeconds, double endSeconds)
    {
        if (!_byCell.TryGetValue(cell, out var list))
        {
            return 0;
        }

        foreach (var existing in list)
        {
            if (existing.RobotId == robotId)
            {
                continue;
            }

            if (startSeconds < existing.EndSeconds && existing.StartSeconds < endSeconds)
            {
                return existing.RobotId;
            }
        }

        return 0;
    }

    /// <summary>该格当前被哪些车预约（诊断/回归断言用）。</summary>
    public IReadOnlyList<Reservation> Of(GridPoint cell)
        => _byCell.TryGetValue(cell, out var list) ? list : Array.Empty<Reservation>();

    /// <summary>整表快照，用于诊断与测试（返回副本，调用方改写不影响内部状态）。</summary>
    public IReadOnlyList<Reservation> Snapshot()
    {
        var all = new List<Reservation>(Count);
        foreach (var list in _byCell.Values)
        {
            all.AddRange(list);
        }

        return all;
    }

    /// <summary>
    /// 格 → 预约者编号（取最早开始的那条）。保留旧 <c>SnapshotReservations</c> 的
    /// 单值语义，供既有诊断与回归断言继续使用。
    /// </summary>
    public IReadOnlyDictionary<GridPoint, int> OwnerByCell()
    {
        var result = new Dictionary<GridPoint, int>(_byCell.Count);
        foreach (var (cell, list) in _byCell)
        {
            if (list.Count == 0)
            {
                continue;
            }

            var earliest = list[0];
            foreach (var entry in list)
            {
                if (entry.StartSeconds < earliest.StartSeconds)
                {
                    earliest = entry;
                }
            }

            result[cell] = earliest.RobotId;
        }

        return result;
    }

    /// <summary>该车在本表中共有多少条预约（诊断用）。</summary>
    public int CountOf(int robotId)
    {
        var count = 0;
        foreach (var list in _byCell.Values)
        {
            foreach (var entry in list)
            {
                if (entry.RobotId == robotId)
                {
                    count++;
                }
            }
        }

        return count;
    }

    /// <summary>移除某台车的全部预约（注销机器人时调用）。</summary>
    public void RemoveAllOf(int robotId)
    {
        foreach (var cell in _byCell.Keys.ToArray())
        {
            var list = _byCell[cell];
            var removed = list.RemoveAll(r => r.RobotId == robotId);
            Count -= removed;
            if (list.Count == 0)
            {
                _byCell.Remove(cell);
            }
        }
    }
}
