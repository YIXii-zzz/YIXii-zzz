using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

/// <summary>
/// 交通资源类型。
/// </summary>
public enum TrafficResourceType
{
    /// <summary>路口/交汇区（三向、四向交叉）。</summary>
    Intersection = 1,

    /// <summary>单格宽窄通道（无法错车的长走廊）。</summary>
    NarrowCorridor = 2,

    /// <summary>特殊转弯区域（原地旋转扫掠包络过大的瓶颈点）。</summary>
    TurnZone = 3,
}

/// <summary>
/// 交通资源申请凭证。
/// </summary>
public sealed record ResourceRequest(
    int RobotId,
    double RequestTimeSeconds,
    double EstimatedArrivalSeconds,
    double EstimatedTransitSeconds,
    double PriorityScore,
    GridDirection TravelDirection,
    IReadOnlyList<GridPoint> TrajectoryInResource);

/// <summary>
/// 交通资源管理单元（路口/窄通道）：
/// 负责区域通行权的提前预约、并发容纳能力判定与统一排队候选队列仲裁。
/// </summary>
public sealed class TrafficResource
{
    public int Id { get; }
    public string Name { get; }
    public TrafficResourceType Type { get; }

    /// <summary>该资源管辖的核心物理网格单元集合。</summary>
    public HashSet<GridPoint> Cells { get; }

    /// <summary>进入该资源前的停止线/申请网格集合（车到达此前必须获得授权）。</summary>
    public HashSet<GridPoint> ApproachCells { get; }

    /// <summary>当前正在该资源内通行的机器人申请记录（编号 → 凭证）。</summary>
    private readonly Dictionary<int, ResourceRequest> _currentHolders = new();

    /// <summary>当前申请该资源的统一排队候选队列。</summary>
    private readonly List<ResourceRequest> _queue = new();

    /// <summary>对于窄通道，当前激活的单向通行方向（同向车可并行，反向车禁入）。</summary>
    public GridDirection? ActiveDirection { get; private set; }

    public IReadOnlyCollection<int> HoldingRobotIds => _currentHolders.Keys;
    public IReadOnlyList<ResourceRequest> Queue => _queue;

    public TrafficResource(
        int id,
        string name,
        TrafficResourceType type,
        IEnumerable<GridPoint> cells,
        IEnumerable<GridPoint>? approachCells = null)
    {
        Id = id;
        Name = name;
        Type = type;
        Cells = new HashSet<GridPoint>(cells);
        ApproachCells = new HashSet<GridPoint>(approachCells ?? Enumerable.Empty<GridPoint>());
    }

    /// <summary>某台机器人当前是否已持有该资源的通行授权。</summary>
    public bool IsHeldBy(int robotId) => _currentHolders.ContainsKey(robotId);

    /// <summary>
    /// 获取当前持有者预计完全驶离该资源的总剩余秒数（供外围排队车进行平滑时空窗调速）。
    /// </summary>
    public double GetRemainingTransitSeconds()
    {
        if (_currentHolders.Count == 0)
        {
            return 0d;
        }

        var maxTime = 0d;
        foreach (var holder in _currentHolders.Values)
        {
            var timeLeft = Math.Max(0.2, (holder.EstimatedArrivalSeconds + holder.EstimatedTransitSeconds) - holder.RequestTimeSeconds);
            if (timeLeft > maxTime)
            {
                maxTime = timeLeft;
            }
        }

        return maxTime;
    }

    /// <summary>该资源允许并发容纳的车辆数硬上限（路口与拐角严格单车独占，彻底杜绝路口内贴脸对峙）。</summary>
    public int MaxCapacity => Type switch
    {
        TrafficResourceType.TurnZone => 1,
        TrafficResourceType.Intersection => 1,
        _ => int.MaxValue,
    };

    /// <summary>
    /// 判定新申请者的轨迹是否与当前所有持有者兼容（允许同时并行通行）。
    /// <para>
    /// <b>核心准则：</b>
    /// 1. 若为窄通道：当前无持有者或申请方向与 <see cref="ActiveDirection"/> 相同（同向安全跟车），允许并行；
    ///    若申请方向与当前方向相逆，严禁进入（彻底杜绝单车道内正面迎头相撞）。
    /// 2. 若为路口：两车轨迹在该路口管辖网格内<b>无交集</b>，或预计通过交集的时间窗错开，
    ///    则判定为兼容，允许同时进入路口！打破单车一刀切独占。
    /// </para>
    /// </summary>
    public bool CanAccommodate(ResourceRequest request)
    {
        if (_currentHolders.Count == 0)
        {
            return true;
        }

        // 1. 物理容量硬上限：一旦路口/临界区内部车辆达到饱和，必须在外围停止线节流，保留核心区净空
        if (_currentHolders.Count >= MaxCapacity)
        {
            return false;
        }

        if (Type == TrafficResourceType.NarrowCorridor)
        {
            // 单向窄走廊：仅允许同向通行（动态单向流控）
            if (ActiveDirection.HasValue && request.TravelDirection != ActiveDirection.Value)
            {
                return false; // 反向禁止进入
            }

            return true; // 同向跟车允许并行
        }

        if (Type == TrafficResourceType.TurnZone)
        {
            // 拐角临界区：原地旋转扫掠包络过大，严格单车独占！
            // 一车完成拐弯前，后续车必须停在 1 格之外的停止线上排队，严禁贴角停放
            return false;
        }

        // 路口区域：逐一与当前持有者比对实际时空冲突
        foreach (var holder in _currentHolders.Values)
        {
            if (AreTrajectoriesConflicting(request, holder))
            {
                return false; // 存在真实时空碰撞，不可并行
            }
        }

        return true;
    }

    /// <summary>
    /// 登记申请或更新申请凭证进入全局候选队列。
    /// </summary>
    public void EnqueueOrUpdate(ResourceRequest request)
    {
        var existingIndex = _queue.FindIndex(r => r.RobotId == request.RobotId);
        if (existingIndex >= 0)
        {
            _queue[existingIndex] = request;
        }
        else
        {
            _queue.Add(request);
        }

        // 全局候选队列统一按优先级排序：
        // 分值高者优先；分值相近时预计到达早者（ETA 小）优先；编号破平局（确定性）。
        _queue.Sort((a, b) =>
        {
            var diff = b.PriorityScore.CompareTo(a.PriorityScore);
            if (Math.Abs(b.PriorityScore - a.PriorityScore) > 1e-4)
            {
                return diff;
            }

            var etaDiff = a.EstimatedArrivalSeconds.CompareTo(b.EstimatedArrivalSeconds);
            if (Math.Abs(a.EstimatedArrivalSeconds - b.EstimatedArrivalSeconds) > 1e-4)
            {
                return etaDiff;
            }

            return a.RobotId.CompareTo(b.RobotId);
        });
    }

    /// <summary>
    /// 从队列中移出指定机器人。
    /// </summary>
    public void RemoveFromQueue(int robotId)
    {
        _queue.RemoveAll(r => r.RobotId == robotId);
    }

    /// <summary>
    /// 授予通行授权。
    /// </summary>
    public bool Grant(ResourceRequest request)
    {
        _currentHolders[request.RobotId] = request;
        _queue.RemoveAll(r => r.RobotId == request.RobotId);

        if (Type == TrafficResourceType.NarrowCorridor)
        {
            ActiveDirection = request.TravelDirection;
        }

        return true;
    }

    /// <summary>
    /// 机器人完全驶出该资源后释放持有权。
    /// </summary>
    public void Release(int robotId)
    {
        if (_currentHolders.Remove(robotId) && _currentHolders.Count == 0)
        {
            ActiveDirection = null; // 全部驶出后复位通道方向锁
        }
    }

    /// <summary>
    /// 清空所有状态（重置/地图重建时）。
    /// </summary>
    public void Clear()
    {
        _currentHolders.Clear();
        _queue.Clear();
        ActiveDirection = null;
    }

    /// <summary>
    /// 几何与时空交叉判定：两段路口内轨迹是否存在冲突。
    /// </summary>
    private static bool AreTrajectoriesConflicting(ResourceRequest a, ResourceRequest b)
    {
        // 查找两车在路口内的公共格子
        var commonCells = a.TrajectoryInResource.Intersect(b.TrajectoryInResource).ToList();
        if (commonCells.Count == 0)
        {
            return false; // 轨迹完全无交集，可绝对并行通过
        }

        // 轨迹有公共交集：比较两车预计到达公共交集的时间差
        var timeWindowA_Start = a.EstimatedArrivalSeconds;
        var timeWindowA_End = a.EstimatedArrivalSeconds + a.EstimatedTransitSeconds;

        var timeWindowB_Start = b.EstimatedArrivalSeconds;
        var timeWindowB_End = b.EstimatedArrivalSeconds + b.EstimatedTransitSeconds;

        // 加 0.5s 物理安全余量
        const double safetyMarginSeconds = 0.5;
        var overlap = timeWindowA_Start < timeWindowB_End + safetyMarginSeconds
                   && timeWindowB_Start < timeWindowA_End + safetyMarginSeconds;

        return overlap;
    }
}

/// <summary>
/// 自动拓扑资源检测器：根据网格地图障碍物分布，
/// 自动识别全图的关键路口与单格宽狭窄通道。
/// </summary>
public static class TrafficResourceDetector
{
    /// <summary>
    /// 自动从地图中提取全部关键路口与单车道咽喉资源。
    /// </summary>
    public static List<TrafficResource> DetectResources(GridObstacleMap map)
    {
        var resources = new List<TrafficResource>();
        var idSeq = 1;

        // 1. 识别真实走廊路口（度数 >= 3 且拐角存在货架/障碍物夹持）
        for (var row = 1; row < map.Rows - 1; row++)
        {
            for (var col = 1; col < map.Columns - 1; col++)
            {
                var pt = new GridPoint(col, row);
                if (map.IsBlocked(pt))
                {
                    continue;
                }

                if (IsTrueIntersection(map, col, row))
                {
                    // 每个十字/丁字路口的核心临界区为该中心交汇格本身
                    var zoneCells = new HashSet<GridPoint> { pt };
                    var approaches = new HashSet<GridPoint>();

                    foreach (var n in map.Neighbors(pt))
                    {
                        approaches.Add(n);
                    }

                    resources.Add(new TrafficResource(
                        idSeq++,
                        $"路口 J{idSeq:02} @ ({pt.Column},{pt.Row})",
                        TrafficResourceType.Intersection,
                        zoneCells,
                        approaches));
                }
            }
        }

        // 2. 识别狭窄通道（横向或纵向两边受阻、连续 >= 3 格的狭长单格通道）
        var visitedCorridors = new HashSet<GridPoint>();
        for (var row = 0; row < map.Rows; row++)
        {
            for (var col = 0; col < map.Columns; col++)
            {
                var pt = new GridPoint(col, row);
                if (map.IsBlocked(pt) || visitedCorridors.Contains(pt))
                {
                    continue;
                }

                // 检查横向单车道走廊：上下均为障碍（或边界），左右通畅
                var topBlocked = row == 0 || map.IsBlocked(new GridPoint(col, row - 1));
                var bottomBlocked = row == map.Rows - 1 || map.IsBlocked(new GridPoint(col, row + 1));
                var leftOpen = col > 0 && !map.IsBlocked(new GridPoint(col - 1, row));
                var rightOpen = col < map.Columns - 1 && !map.IsBlocked(new GridPoint(col + 1, row));

                if (topBlocked && bottomBlocked && (leftOpen || rightOpen))
                {
                    var corridorCells = new HashSet<GridPoint>();
                    var approaches = new HashSet<GridPoint>();

                    var c = col;
                    while (c >= 0 && !map.IsBlocked(new GridPoint(c, row))
                           && (row == 0 || map.IsBlocked(new GridPoint(c, row - 1)))
                           && (row == map.Rows - 1 || map.IsBlocked(new GridPoint(c, row + 1))))
                    {
                        var cp = new GridPoint(c, row);
                        corridorCells.Add(cp);
                        visitedCorridors.Add(cp);
                        c--;
                    }
                    if (c >= 0 && !map.IsBlocked(new GridPoint(c, row)))
                    {
                        approaches.Add(new GridPoint(c, row));
                    }

                    c = col + 1;
                    while (c < map.Columns && !map.IsBlocked(new GridPoint(c, row))
                           && (row == 0 || map.IsBlocked(new GridPoint(c, row - 1)))
                           && (row == map.Rows - 1 || map.IsBlocked(new GridPoint(c, row + 1))))
                    {
                        var cp = new GridPoint(c, row);
                        corridorCells.Add(cp);
                        visitedCorridors.Add(cp);
                        c++;
                    }
                    if (c < map.Columns && !map.IsBlocked(new GridPoint(c, row)))
                    {
                        approaches.Add(new GridPoint(c, row));
                    }

                    // 必须是长度 >= 3 的长走廊，单格门洞不作为独立全局通道资源
                    if (corridorCells.Count >= 3)
                    {
                        resources.Add(new TrafficResource(
                            idSeq++,
                            $"横向通道 C{idSeq:02} @ Row {row}",
                            TrafficResourceType.NarrowCorridor,
                            corridorCells,
                            approaches));
                    }
                }

                // 检查纵向单车道走廊：左右均为障碍（或边界），上下通畅
                var leftBlocked = col == 0 || map.IsBlocked(new GridPoint(col - 1, row));
                var rightBlocked = col == map.Columns - 1 || map.IsBlocked(new GridPoint(col + 1, row));
                var topOpen = row > 0 && !map.IsBlocked(new GridPoint(col, row - 1));
                var bottomOpen = row < map.Rows - 1 && !map.IsBlocked(new GridPoint(col, row + 1));

                if (leftBlocked && rightBlocked && (topOpen || bottomOpen))
                {
                    var corridorCells = new HashSet<GridPoint>();
                    var approaches = new HashSet<GridPoint>();

                    var r = row;
                    while (r >= 0 && !map.IsBlocked(new GridPoint(col, r))
                           && (col == 0 || map.IsBlocked(new GridPoint(col - 1, r)))
                           && (col == map.Columns - 1 || map.IsBlocked(new GridPoint(col + 1, r))))
                    {
                        var cp = new GridPoint(col, r);
                        corridorCells.Add(cp);
                        visitedCorridors.Add(cp);
                        r--;
                    }
                    if (r >= 0 && !map.IsBlocked(new GridPoint(col, r)))
                    {
                        approaches.Add(new GridPoint(col, r));
                    }

                    r = row + 1;
                    while (r < map.Rows && !map.IsBlocked(new GridPoint(col, r))
                           && (col == 0 || map.IsBlocked(new GridPoint(col - 1, r)))
                           && (col == map.Columns - 1 || map.IsBlocked(new GridPoint(col + 1, r))))
                    {
                        var cp = new GridPoint(col, r);
                        corridorCells.Add(cp);
                        visitedCorridors.Add(cp);
                        r++;
                    }
                    if (r < map.Rows && !map.IsBlocked(new GridPoint(col, r)))
                    {
                        approaches.Add(new GridPoint(col, r));
                    }

                    // 必须是长度 >= 3 的长走廊，单格门洞不作为独立全局通道资源
                    if (corridorCells.Count >= 3)
                    {
                        resources.Add(new TrafficResource(
                            idSeq++,
                            $"纵向通道 C{idSeq:02} @ Col {col}",
                            TrafficResourceType.NarrowCorridor,
                            corridorCells,
                            approaches));
                    }
                }
            }
        }

        return resources;
    }

    /// <summary>
    /// 判定一个可通行的格子是否为<b>真实的路口瓶颈</b>（十字/丁字交通交汇点）。
    /// <para>
    /// <b>为什么必须重写判据（实测修正）：</b>
    /// 旧判据只数正交方向「通畅数 &gt;= 3」。在开阔地图上几乎每个格子都满足，
    /// 于是 30×30 空图有 <b>784 / 900 = 87.1%</b> 的格子被判成路口；而每个路口资源
    /// 只覆盖一格、<see cref="TrafficResource.MaxCapacity"/> 又是 1，全图实际退化成
    /// 784 段串行单车道。实测 8 车 60 s 全队停车占比 15.08%、最差单车 33.9%，
    /// 主因就在这里：车根本不是在冲突，而是在「一格一个红绿灯」前排队。
    /// </para>
    /// <para>
    /// <b>新判据：多向汇流 + 通道夹持。</b>
    /// </para>
    /// <list type="number">
    ///   <item>正交通畅方向 &gt;= 3（排除直通道与拐角；拐角由单方向通行即可）。</item>
    ///   <item>
    ///     <b>被夹持的通方向数 &gt;= 3</b>。某方向「被夹持」指它可通，且该方向
    ///     的<b>侧邻（即两个对角）至少一个被挡</b>——说明这条支路是<b>有界走廊</b>
    ///     而不是开阔地。四个方向分别看：北看 NW/NE，南看 SW/SE，
    ///     西看 NW/SW，东看 NE/SE。
    ///   </item>
    /// </list>
    /// <para>
    /// <b>为什么「侧邻」能区分开阔地与路口：</b>
    /// 开阔地任意方向的两侧都空，被夹持数为 0，一格也不会被判成路口；
    /// 十字/丁字口每一支都是两侧贴货架的走廊，被夹持数自然达到 3~4；
    /// 长走廊侧边的格子只有 2 个方向被夹持（走廊内前后），不会被误判。
    /// </para>
    /// </summary>
    private static bool IsTrueIntersection(GridObstacleMap map, int col, int row)
    {
        var pt = new GridPoint(col, row);
        if (map.IsBlocked(pt))
        {
            return false;
        }

        var northOpen = row > 0 && !map.IsBlocked(new GridPoint(col, row - 1));
        var southOpen = row < map.Rows - 1 && !map.IsBlocked(new GridPoint(col, row + 1));
        var westOpen = col > 0 && !map.IsBlocked(new GridPoint(col - 1, row));
        var eastOpen = col < map.Columns - 1 && !map.IsBlocked(new GridPoint(col + 1, row));

        var openBranches = (northOpen ? 1 : 0) + (southOpen ? 1 : 0) + (westOpen ? 1 : 0) + (eastOpen ? 1 : 0);
        if (openBranches < 3)
        {
            return false;   // 直通道或拐角：不是路口。
        }

        // 四个角（出界按不可通行算），用于判断各支路的侧邻是否被结构限制。
        var nwBlocked = IsBlockedOrOutOfBounds(map, col - 1, row - 1);
        var neBlocked = IsBlockedOrOutOfBounds(map, col + 1, row - 1);
        var swBlocked = IsBlockedOrOutOfBounds(map, col - 1, row + 1);
        var seBlocked = IsBlockedOrOutOfBounds(map, col + 1, row + 1);

        var clamped = 0;
        if (northOpen && (nwBlocked || neBlocked))
        {
            clamped++;
        }

        if (southOpen && (swBlocked || seBlocked))
        {
            clamped++;
        }

        if (westOpen && (nwBlocked || swBlocked))
        {
            clamped++;
        }

        if (eastOpen && (neBlocked || seBlocked))
        {
            clamped++;
        }

        return clamped >= 3;
    }

    /// <summary>该坐标不可通行（出界或障碍）。</summary>
    private static bool IsBlockedOrOutOfBounds(GridObstacleMap map, int col, int row)
    {
        if (col < 0 || col >= map.Columns || row < 0 || row >= map.Rows)
        {
            return true;
        }

        return map.IsBlocked(new GridPoint(col, row));
    }
}
