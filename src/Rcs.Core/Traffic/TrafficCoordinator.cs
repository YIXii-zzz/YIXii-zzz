using System.Drawing;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Production;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;

namespace Rcs.Core.Traffic;

/// <summary>
/// <b>多机交通协调器：批准运动之前先查占用、预测、冲突、时间窗与预约。</b>
/// <para>
/// 由 <c>Simulation.SimulationEngine</c> 在每个仿真步开头调用一次
/// （收集 → 裁决 → 提交），所有机器人在同一条仿真时间轴上被统一协调。
/// 它<b>不</b>替代机器人自身的安全控制器：车 × 货架/墙体仍由
/// <c>SafetyController</c> 裁决，这里只追加「车 × 车」这一层，且只收紧不放宽。
/// </para>
/// <para><b>每步裁决的五项检查（对应需求清单）：</b></para>
/// <list type="number">
///   <item><b>当前占用</b>：两车车体矩形（含安全边距）此刻的真实几何距离；</item>
///   <item><b>预测占用</b>：沿各自剩余路径采样未来位姿（矩形，不是格心）；</item>
///   <item><b>目标冲突</b>：下一格心是否落在对方当前/预测占用的矩形内；</item>
///   <item><b>时间窗重叠</b>：双方到达冲突点的时间区间是否相交（按当前速度估算）；</item>
///   <item><b>预约</b>：格级预约表先到先得，未预约到的格不得进入。</item>
/// </list>
/// <para>
/// <b>死锁与饥饿：</b>两车互等超过阈值时按编号仲裁——编号大者让行
/// （停让一段冷却步数并触发重规划绕路），编号小者获得路权通过；
/// 等待过久（饥饿阈值）同样强制仲裁，不允许漫无目的长等。
/// </para>
/// <para>
/// <b>矩形边界而非格心：</b>所有车×车判定走 <see cref="FootprintGeometry"/>
/// （有向矩形×有向矩形精确距离），与车×货架共用同一套几何数学。
/// </para>
/// </summary>
public sealed class TrafficCoordinator
{
    private readonly GridDefinition _grid;
    private readonly GridObstacleMap? _map;
    private readonly List<TrafficAgent> _agents = new();
    private readonly SpaceTimeTable _spaceTime = new();
    private readonly object _sync = new();
    private readonly Random _random;

    /// <summary>
    /// 派题策略（「下一步去哪」）。默认是有货架语义时走五阶段动线、否则纯随机的实现。
    /// <para>
    /// <b>为什么可替换：</b>任务派发与交通裁决是两件事。抽成接口后，接入分拣格口投递
    /// 或订单驱动派题只需换一个 <see cref="ITaskSource"/>，不必再改这个五千行的协调器。
    /// </para>
    /// </summary>
    public ITaskSource TaskSource
    {
        get => _taskSource;
        set
        {
            ArgumentNullException.ThrowIfNull(value);
            lock (_sync)
            {
                _taskSource = value;
                AttachProductionSink(_taskSource);
            }
        }
    }

    private ITaskSource _taskSource;

    private void AttachProductionSink(ITaskSource source)
    {
        if (source is IProductionSource ps)
        {
            ps.ProductionSink = new CompositeProductionSink(_productionTracker, () => _productionSink);
        }
    }

    private sealed class CompositeProductionSink(ProductionTracker internalTracker, Func<IProductionSink?> getExternalSink) : IProductionSink
    {
        public void OnCycleCompleted(in ProductionEvent @event)
        {
            internalTracker.OnCycleCompleted(@event);
            getExternalSink()?.OnCycleCompleted(@event);
        }
    }

    /// <summary>
    /// 产能统计接收端（可选）。为 null 时不统计，行为与不带产能时完全一致。
    /// <para>
    /// 只在「回程交付到工位中心格」这一处埋点，且每次埋点只做一次数组自增，
    /// 不参与任何调度决策，因此不会影响派题与限速结果。
    /// </para>
    /// </summary>
    private IProductionSink? _productionSink;

    /// <summary>产能统计接收端；设置后开始接收仿真口径的周期完成事件。</summary>
    public IProductionSink? ProductionSink
    {
        get => _productionSink;
        set
        {
            lock (_sync)
            {
                _productionSink = value;
            }
        }
    }

    /// <summary>内部产能统计器：UI 与 Server 都可直接读它的快照。</summary>
    private readonly ProductionTracker _productionTracker = new();

    /// <summary>
    /// 产能统计器（只读入口）。埋点由 <see cref="ProductionSink"/> 决定；
    /// 若未设置外部接收端，这里仍会累计仿真口径事件（供 UI 直接读取）。
    /// </summary>
    public ProductionTracker Production => _productionTracker;

    /// <summary>
    /// 拥堵记忆：格 → 近期被争抢次数（指数衰减）。反复拥堵的格在绕路重规划
    /// 与随机派题时被提高回避权重，避免整个车队反复涌入同一瓶颈。
    /// </summary>
    private readonly Dictionary<GridPoint, double> _congestion = new();


    /// <summary>每步拥堵记忆衰减量：约每 20 步减半（2^-0.05 ≈ 0.966）。</summary>
    private const double CongestionDecayFactor = 0.966;

    /// <summary>拥堵记忆权重上限：封顶防止一次事故永久标记一个格。</summary>
    private const double CongestionWeightMax = 8.0;

    /// <summary>绕路时拥堵权重超过该值的格按概率强化绕开（权重 8 → 几乎必绕）。</summary>
    private const double CongestionDetourThreshold = 3.0;

    /// <summary>拥堵格强化绕行的样本次数：按权重截断采样，命中即视为障碍。</summary>
    private const int CongestionDetourSamples = 8;

    /// <summary>
    /// 预测采样间距（米）：四分之一格。
    /// <para>
    /// 曾取半格（0.275 m）。但 <see cref="SafeSpeedForDistance"/> 是按「首个冲突位姿的
    /// 距离」反解制动曲线的，采样间距决定了这条曲线的<b>离散台阶高度</b>：
    /// 半格时相邻台阶的限速相差 0.29 m/s，而车速只能按 <c>a·dt</c> 追降，
    /// 追不上就退化成一步硬停（实测 1.5→0）。四分之一格把台阶降到 0.15 m/s，
    /// 相邻台阶间走完一格只需 (0.627)/1.5 = 0.42 s ≈ 0.13 m &lt; 0.1375 m，能追上。
    /// </para>
    /// <para>
    /// 代价是位姿点数翻倍（时域内 9 → 18），实测每步仍远低于预算。
    /// </para>
    /// </summary>
    private double SampleSpacingMeters => _grid.CellMeters * 0.25;

    /// <summary>预测时域（秒）：只检查未来这段时间内的占用，远处冲突交给后续步。</summary>
    private const double HorizonSeconds = 3.0;
    /// <summary>
    /// 粗筛半径（米）：两车中心距超过它时，未来 3 秒内必然不会相互影响。
    /// 取 3 秒时域内两车各能走的最远距离之和 + 两个外接圆直径与边距的余量。
    /// <para>
    /// 为什么可以安全跳过：两车最快各走 MaxSpeed×Horizon，矩形最大触及距离为
    /// 外接圆半径；只要中心距大于「各自可走距离 + 各自外接圆 + 各自边距」之和，
    /// 无论两者怎么走，3 秒内车体都不可能相碰。
    /// </para>
    /// </summary>
    private const double BroadPhaseSlackMeters = 0.5;

    /// <summary>互等死锁判定阈值（步）：双方都被对方压住超过这么久即仲裁。实测最优黄金分割点 50 步 = 0.5 秒（既无原地发呆卡滞，又杜绝频繁误触发）</summary>
    private const int DeadlockSteps = 50;

    /// <summary>饥饿阈值（步）：单车连续等待超过这么久强制仲裁让路。300 步 = 3.0 秒</summary>
    private const int StarvationSteps = 300;

    /// <summary>让行冷却（步）：仲裁失败者停让这么久，把路权交给对方。60 步 = 0.6 秒，给避让车充分解散窗口</summary>
    private const int YieldSteps = 60;

    /// <summary>
    /// 对向错车让行的<b>安全上限</b>（步）：让行方每步重新判定「对车是否还在我车头前方」，
    /// 只要还在就让。这个常量只是防止对车彻底卡死时我也无限期停住的兵底。
    /// <para>
    /// <b>为什么不把它当作让行时长：</b>对向顶牛期间几何条件每步都成立，
    /// 固定步数的终止与「对方是否真的走开」无关。实测固定 320 步的结果是
    /// 触发率 96.1%、双方 60 s 内都没到达——每轮判定都把窗口续上，「让」永远结束不了。
    /// 真正的终止判据是 <c>IsStillBlockingOncoming</c>。
    /// </para>
    /// </summary>
    private const int OncomingYieldMaxSteps = 600;

    /// <summary>同向跟车的起步延迟（步）：前车走开后后车再等这么久才同向出发。45 步 = 0.45 s。</summary>
    private const int FollowLaunchDelaySteps = 45;

    /// <summary>同向跟车的最小车距（格）：前车已拉开到此距离即可出发，不必等满延迟。</summary>
    private const double FollowMinGapCells = 1.5d;

    /// <summary>
    /// 动态冲突点的时间窗（秒）：两车到达同一格的时刻差不超过它，才视为「争用同一路口」。
    /// <para>
    /// 取 1.2 s ≈ 走过两格的时间。太小会把真实冲突漏判成「流水」；
    /// 太大会把正常跟车也当成路口争用，白白制造停车。
    /// </para>
    /// </summary>
    private const double ConflictWindowSeconds = 1.2;

    /// <summary>预约前瞻格数：只预约眼前这几格，远处随走随约。</summary>
    private const int ReservationLookaheadCells = 3;

    /// <summary>
    /// 路口扫描格数：判断「两车是否真会在同一个路口相遇」时，各取前 N 格求交。
    /// <para>
    /// 取 8 格（4.4 m）覆盖常见路口尺度；太小会漏判（交汇点在视野外），
    /// 太大会把「先后经过同一格」误判成同时争用。与预约视野（3 格）刻意分开：
    /// 预约是「我马上要用」，路权识别是「我们迟早会在那儿碰上」。
    /// </para>
    /// </summary>
    private const int CrossingScanCells = 8;

    /// <summary>
    /// 预约时间窗的提前量（秒）：把「进入时刻」往前拉一点，覆盖预测偏早。
    /// <para>
    /// 预测函数给的是<b>理想最早到达时间</b>（不受交通限速与他车阻挡），
    /// 因此真实到达只会更晚。提前量让两段预约在交接处留出缓冲，
    /// 避免「我算我 3.00 秒到、他算他 3.02 秒走」这种毫厘之差的擦碰。
    /// </para>
    /// </summary>
    private const double ReservationLeadSeconds = 0.25;

    /// <summary>
    /// 预约时间窗的推后量（秒）：把「离开时刻」往后延一点，覆盖离开判定的时滞。
    /// 车体有长度，格心离开不等于车体完全离开；这段余量就是给车尾留的空间。
    /// </summary>
    private const double ReservationTrailSeconds = 0.35;

    /// <summary>
    /// 当前格占用的额外余量（秒）：在「走过一格所需时间」之上再加这么多。
    /// </summary>
    private const double OccupancyMarginSeconds = 0.4;

    /// <summary>资历优先仲裁（两遍解析）：冲突格不再「编号小者永得」，而是按
    /// 「等待资历降序、编号升序」裁决——同一格被多车争抢时，等得最久的车获得
    /// 通行权，编号只做平局破例。等了 450 步以上的车强制授予下一格（饥饿保障），
    /// 保证任何车都不会被后来者的持续车流饿死。
    /// </summary>
    private const int TenureGrantSteps = 450;

    /// <summary>
    /// 路口持有者的滞留阈值（步）：持有路权连续这么久<b>没往前走出一格</b>，即判为失能。
    /// <para>
    /// <b>为什么必须有这条：</b>持有者按「最早到达」拿到路权，但它可能因为更前面的
    /// 拥堵、压障解卡、旋转受阻而自己走不动。此时其余所有车都在等它，
    /// 而它一步也挪不了——这就是「持有者自己被卡住 → 全体死等」。
    /// 超过阈值即撤销其路权并让它主动退位（停让/绕行/后退），把路口让出来。
    /// </para>
    /// <para>取 120 步（1.2 s）：正常穿一个路口只需 2~3 格 ≈ 0.7 s，翻倍余量后才判失能。</para>
    /// </summary>
    private const int ConflictOwnerStallSteps = 120;

    /// <summary>
    /// 路口「同时到达」的并列窗（秒）：两车到达冲突格的时刻差落在此窗内，即视为并列，
    /// 改由 <see cref="PriorityCalculator"/> 的动态优先级裁决，而不是硬比时刻大小。
    /// <para>
    /// <b>为什么必须引入并列窗：</b>等速行驶时两车的「到达时刻」在相邻步之间只相差
    /// 千分之几秒，直接比大小会让持有者在两步之间来回翻转，双方各在不同步当持有者，
    /// 结果一起减速一起停。取 0.3 s ≈ 走过大半格的时间，正好覆盖「真的会撞上」的尺度。
    /// </para>
    /// </summary>
    private const double ConflictTieSeconds = 0.30;

    private readonly TrafficResourceManager _resourceManager;
    private readonly PhysicalOccupancy _occupancy;

    /// <summary>
    /// <b>动态冲突点</b>：本步「有两台及以上车都想在相近时刻进入」的格 → 该格的通行权持有者编号。
    /// <para>
    /// <b>为什么路口不能从地图静态检测：</b>路口不是地图的固有属性，而是<b>当下的交通事实</b>——
    /// 同一格在车少时是普通通道，在两车都要同时压过时才是路口。静态检测器要求「四角有障碍夹持」，
    /// 于是空旷十字路（实测 <c>cross-junction.json</c>）一个路口都识别不出来，
    /// 整套路口预约链路（<c>TrafficResource</c> / <c>ArbitrateAll</c>）从未被任何地图触发过。
    /// </para>
    /// <para>
    /// <b>定义：</b>把每台车的预测轨迹落到格上并记录「预计到达时刻」，某格被 ≥2 台车在
    /// 时间窗内覆盖即为冲突点。持有者按<b>先到先得</b>（到达时刻早者优先，平局比编号）产生。
    /// 持有者之外的车辆在该格之前必须停等——这就是「后一车在路口外停车等待」。
    /// </para>
    /// <para>
    /// <b>只统计、不影响授权：</b>本表每步重建，仅用于本步限速判定，不参与
    /// <see cref="_spaceTime"/> 的预约承诺（那套用于跨步持有）。
    /// </para>
    /// </summary>
    private readonly Dictionary<GridPoint, int> _dynamicConflictOwner = new();

    /// <summary>
    /// <b>路口租约</b>：冲突格的持有者及其滞留状态，<b>跨步保留</b>。
    /// <para>
    /// <b>为什么要跨步保留（粘滞性）：</b><see cref="_dynamicConflictOwner"/> 每步清零重算，
    /// 而「最早到达」这个量在两车等速时相邻步只差千分之几秒，持有者会在两步之间换人，
    /// 双方各在不同步里拿到路权、又各在不同步里被要求停——结果一起减速一起停。
    /// 把租约跨步留住后，只要原持有者仍在候选集里且没失能，就一直是它。
    /// </para>
    /// </summary>
    private readonly Dictionary<GridPoint, ConflictLease> _conflictLeases = new();

    /// <summary>本步因滞留被撤销路权的持有者（格，车号），交给 <see cref="ArbitrateConflictHolders"/> 主动退位。</summary>
    private readonly List<(GridPoint Cell, int OwnerId)> _conflictStalledOwners = new();

    /// <summary>本步各车的优先级分值缓存：路口裁定与失能仲裁共用，避免同一车重复组装输入。</summary>
    private readonly Dictionary<int, double> _stepScores = new();

    /// <summary>
    /// 本步「正在等某持有者让路口」的车：持有者编号 → 等待者编号集合。
    /// <para>
    /// <b>用途：精准豁免。</b>持有者应当在<b>它的路口</b>上不受限速，但不该对与路口无关的
    /// 其他冲突也一并免疫——那样会撤掉全部物理判据（实测 80 车相撞）。有了这张表，
    /// 持有者只对「正在等它过路口的那些车」跳过协商，其余车对它的限速照常生效。
    /// </para>
    /// </summary>
    private readonly Dictionary<int, HashSet<int>> _conflictWaitersByOwner = new();

    /// <summary>一条路口租约：谁持有、它上一次被看到在哪个格、连续滞留了多少步。</summary>
    private readonly record struct ConflictLease(int OwnerId, GridPoint OwnerCell, int StallSteps);

    /// <summary>本步检测到的动态冲突点数（诊断用）。</summary>
    public int DynamicConflictCount => _dynamicConflictOwner.Count;

    /// <summary>
    /// 动态冲突点裁决是否参与限速（默认 <c>false</c>）。
    /// <para>
    /// 默认关闭的理由见 <c>Evaluate</c> 里的实测记录：直接启用会让互等类场景
    /// 失去「累积 WaitSteps → 升级让行/后退」的通路，实测 stopped 13.2% → 34.1%。
    /// 检测本身每步照常运行（<see cref="DynamicConflictCount"/> 可用于诊断），
    /// 只有「据此限速」这一步默认不生效。
    /// </para>
    /// </summary>
    public bool DynamicConflictEnabled { get; set; } = false;

    public TrafficCoordinator(GridDefinition grid, GridObstacleMap? map = null, int? seed = null)
    {
        ArgumentNullException.ThrowIfNull(grid);
        _grid = grid;
        _map = map;
        _random = seed is { } s ? new Random(s) : new Random();
        // 派题策略复用同一随机源：这样即使派题逻辑搬进 Tasks 模块，
        // 固定种子下的派题序列仍与重构前逐位一致（TaskModuleTests 钉住该不变量）。
        _taskSource = new WarehouseRoamTaskSource(grid, map, _random);
        AttachProductionSink(_taskSource);
        _taskPeerView = new TaskPeerView(_agents);
        _occupancy = new PhysicalOccupancy(grid);
        _resourceManager = new TrafficResourceManager(grid);
        if (map is not null)
        {
            _resourceManager.InitializeFromMap(map);
        }
    }

    /// <summary>全局物理占用管理中心（维护全场车体矩形真实占地网格，不以中心点为唯一依据）。</summary>
    public PhysicalOccupancy Occupancy => _occupancy;

    /// <summary>全局交通资源管理器（管辖路口与窄通道预约）。</summary>
    public TrafficResourceManager ResourceManager => _resourceManager;

    /// <summary>参与协调的机器人（含未启用漫游者：它们仍受保护）。</summary>
    public IReadOnlyList<TrafficAgent> Agents => _agents;

    /// <summary>随机漫游总开关。关闭后协调器仍做车×车保护，但不派随机任务。</summary>
    public bool RoamEnabled { get; set; }

    /// <summary>
    /// 全局单向行驶流网开关（Phase 2）。
    /// 启用后所有多机任务寻路与绕路规划强制遵循有向交通流，从源头消灭单车道正面对顶死锁。
    /// </summary>
    public bool OneWayFlowEnabled { get; set; } = false;

    /// <summary>最近一次仲裁事件描述（供 UI/诊断）；无事件为 null。</summary>
    public string? LastArbitration { get; private set; }

    /// <summary>拥堵记忆快照（格 → 近期争抢权重，指数衰减）；供 UI/诊断。</summary>
    public IReadOnlyDictionary<GridPoint, double> Congestion => _congestion;

    /// <summary>
    /// 仿真累加时间（秒）。由 <see cref="Step"/> 每步累加，<b>不受</b>
    /// <see cref="MetricsEnabled"/> 影响。
    /// <para>
    /// <b>为什么单独维护：</b>产能的分母必须是仿真时间而非墙钟——同一份代码在
    /// 不同负载的机器上跑，墙钟产能会差好几倍，而仿真产能可复现。
    /// <see cref="TrafficMetrics.SimSeconds"/> 由 <c>EndStep</c> 累加，
    /// 而 EndStep 被度量开关括住，关掉度量后时间就停止增长，不能作分母。
    /// </para>
    /// </summary>
    public double SimSeconds { get; private set; }

    /// <summary>墙钟基准（首次调用时建立），用于产能加速比诊断。</summary>
    private readonly System.Diagnostics.Stopwatch _wallClock = System.Diagnostics.Stopwatch.StartNew();

    /// <summary>当前墙钟秒数（自协调器创建起单调递增）。</summary>
    private double NowWallSeconds() => _wallClock.Elapsed.TotalSeconds;

    /// <summary>
    /// 效率度量（只读统计，不参与任何决策）。
    /// <para>
    /// 重构期间用它做前后对比；开启与否不改变仿真结果，
    /// 只在协调器的各个决策点累加计数与时长。
    /// </para>
    /// </summary>
    public TrafficMetrics Metrics { get; } = new();

    /// <summary>是否启用度量统计（默认开启，开销极小；正式性能测量时可关闭）。</summary>
    public bool MetricsEnabled { get; set; } = true;

    /// <summary>当前有效等待/让行中的活跃机器人数量（已单机停止的不计入）。</summary>
    public int WaitingCount
    {
        get
        {
            lock (_sync)
            {
                var count = 0;
                foreach (var agent in _agents)
                {
                    if (!agent.Robot.IsStopped
                        && (agent.WaitSteps > 0 || agent.YieldCooldownSteps > 0 || agent.LastReason is not null))
                    {
                        count++;
                    }
                }

                return count;
            }
        }
    }

    /// <summary>当前预约表只读快照（格 → 占用机器人 Id），用于诊断与回归断言。</summary>
    public IReadOnlyDictionary<GridPoint, int> SnapshotReservations()
    {
        lock (_sync)
        {
            return new Dictionary<GridPoint, int>(_spaceTime.OwnerByCell());
        }
    }

    /// <summary>当前时空预约表（诊断与回归断言用；内部状态每步重建，勿缓存）。</summary>
    public SpaceTimeTable SpaceTime => _spaceTime;

    /// <summary>注册一台机器人参与协调。</summary>
    public TrafficAgent Register(IRobot robot)
    {
        ArgumentNullException.ThrowIfNull(robot);

        lock (_sync)
        {
            if (_agents.Any(a => a.Robot.Id == robot.Id))
            {
                throw new ArgumentException($"编号 {robot.Id} 已注册。", nameof(robot));
            }

            var agent = new TrafficAgent(robot);
            _agents.Add(agent);
            _agents.Sort((a, b) => a.Robot.Id.CompareTo(b.Robot.Id));
            return agent;
        }
    }

    /// <summary>注销机器人，并立即清理其在预约表中的全部预约记录及关联状态。</summary>
    public bool Unregister(int id)
    {
        lock (_sync)
        {
            var removed = _agents.RemoveAll(a => a.Robot.Id == id) > 0;
            _spaceTime.RemoveAllOf(id);
            return removed;
        }
    }

    /// <summary>
    /// 清空全部协调现场：预约表、拥堵记忆、每台车的任务与仲裁计数全部归零。
    /// <para>
    /// <b>供「停止」使用。</b>停止的语义是「结束本次运行、丢掉当前任务」，
    /// 与暂停（冻结现场原样续跑）必须明确区分。若停止后仍残留 Goal/预约/拥堵记忆，
    /// 再按启动时车队会沿着旧任务继续跑——用户看不出两个按钮有任何差别。
    /// </para>
    /// <para>
    /// 只清协调层状态，不动机器人本体（位置/路径/目的地由调用方按需复位）。
    /// </para>
    /// </summary>
    public void ResetState()
    {
        lock (_sync)
        {
            _spaceTime.Clear();
            _occupancy.Clear();
            _congestion.Clear();
            LastArbitration = null;

            _conflictLeases.Clear();
            _conflictStalledOwners.Clear();
            _conflictWaitersByOwner.Clear();
            _dynamicConflictOwner.Clear();
            _stepScores.Clear();

            _resourceManager.Clear();
            if (_map is not null)
            {
                _resourceManager.InitializeFromMap(_map);
            }

            // 度量同步归零：停止的语义是「结束本次运行」，统计不应跨运行累加，
            // 否则下次启动的指标会被上一轮的残留污染，前后对比失去意义。
            Metrics.Reset(Robot.SimulationStepSeconds);

            // 复位时把本协调器的单向流开关回归默认，并同步到当前线程，
            // 避免上一个用例留下的有向约束继续作用于后续的单车寻路。
            OneWayFlowEnabled = false;
            TrafficFlowRules.GlobalOneWayEnabled = false;

            foreach (var agent in _agents)
            {
                agent.Goal = null;
                agent.LastGoal = null;
                agent.PrevGoal = null;
                agent.WaitSteps = 0;
                agent.WaitTenureSteps = 0;
                agent.StuckSteps = 0;
                agent.ConflictWaitSteps = 0;
                agent.ConflictWaitOwnerId = 0;
                agent.ConflictYieldCooldownSteps = 0;
                agent.YieldCooldownSteps = 0;
                agent.OncomingYieldSteps = 0;
                agent.OncomingOpponentId = 0;
                agent.FollowLaunchDelaySteps = 0;
                agent.FollowLeaderId = 0;
                agent.RetreatPending = false;
                agent.WaitRetreatOpponentId = 0;
                agent.AssignedWorkstationId = 0;
                agent.ConsecutiveReplans = 0;
                agent.ReplanCooldownSteps = int.MaxValue;
                agent.LastReason = null;

                // 任务现场一并丢弃：停止 = 结束本次运行，回购任务不该跨运行残留。
                agent.CurrentTask = null;
                agent.TaskSerial = 0;
                agent.TaskAssignRetries = 0;
                agent.CycleStartedAtSimSeconds = null;
            }

            // 产能统计同步归零。
            // 注意不能把 SimSeconds 归零：那是引擎时间轴，与协调器复位无关；
            // 让统计器重新开始计时即可（它会以复位后的第一次 Tick 为起点）。
            _productionTracker.Reset();
        }
    }

    /// <summary>
    /// 一个仿真步的协调入口：先派随机任务，再重建预约表，最后逐台裁决限速。
    /// 必须在任何 <c>IRobot.Advance</c> 之前调用（引擎保证）。
    /// <para>
    /// <b>本步的位姿采样只做一次</b>（<see cref="_stepPoses"/>）：冲突检查是
    /// 「每台 × 每台」的，若在内层循环里反复调 <c>SampleFuturePoses</c>，
    /// 同一台车每步会被重采 N-1 次——实测 80 台时这一项就占 10 ms。
    /// </para>
    /// </summary>
    public void Step(double dt)
    {
        lock (_sync)
        {
            // 仿真时间累加必须在任何提前返回之前：即使空车队，时钟也要走。
            // 为什么不能用 TrafficMetrics.SimSeconds：它由 EndStep 累加，而 EndStep
            // 被 MetricsEnabled 开关括住——关掉度量后时间会停止增长，产能分母会变成 0。
            if (dt > 0)
            {
                SimSeconds += dt;

                var activeCount = 0;
                for (var i = 0; i < _agents.Count; i++)
                {
                    if (!_agents[i].Robot.IsStopped)
                    {
                        activeCount++;
                    }
                }

                var stoppedSeconds = Metrics.TrafficStoppedSecondsTotal;
                var conflictWaits = Metrics.ConflictWaitEpisodesTotal;
                var arbitrations = Metrics.ArbitrationCount;

                _productionTracker.Tick(
                    SimSeconds,
                    NowWallSeconds(),
                    activeRobots: activeCount,
                    registeredRobots: _agents.Count,
                    trafficStoppedSeconds: stoppedSeconds,
                    conflictWaitCount: conflictWaits,
                    arbitrationCount: arbitrations);
            }

            if (_agents.Count == 0)
            {
                return;
            }

            // 单向流规则是按线程隔离的（见 TrafficFlowRules.GlobalOneWayEnabled 注释），
            // 因此协调器必须在<b>自己推进的线程上</b>显式同步开关状态：
            // 否则在别的线程打开本协调器的 OneWayFlowEnabled 后，
            // 真正寻路的这个线程读到的仍是默认 false，单向流形同虚设。
            TrafficFlowRules.GlobalOneWayEnabled = OneWayFlowEnabled;

            // 拥堵记忆每步指数衰减：旧拥堵逐渐淡忘，新拥堵快速抬头。
            if (_congestion.Count > 0)
            {
                var decayed = new List<GridPoint>();
                foreach (var key in _congestion.Keys)
                {
                    _congestion[key] *= CongestionDecayFactor;
                    if (_congestion[key] < 0.05)
                    {
                        decayed.Add(key);
                    }
                }

                foreach (var key in decayed)
                {
                    _congestion.Remove(key);
                }
            }

            var snapshot = _agents.ToArray();

            // 0. 更新全场真实物理占用事实（PhysicalOccupancy）：
            // 基于当前瞬时真实位姿与车体规格严格反解覆盖网格集合
            foreach (var agent in snapshot)
            {
                if (agent.Robot is IRobotPoseSource poseSource)
                {
                    _occupancy.Update(poseSource);
                }
            }

            // 退让/解卡的车×车判据先于一切写入：本步的仲裁/解卡选落点就要用它。
            foreach (var agent in snapshot)
            {
                if (!agent.Robot.IsStopped)
                {
                    agent.Robot.SetTrafficBodyClearance(BuildRetreatClearance(agent, snapshot));
                }
            }

            if (RoamEnabled)
            {
                DispatchRandomGoals();
            }

            RebuildReservations();

            // 交通资源（路口/通道）提前预约申请与释放检查
            if (_resourceManager.HasResources)
            {
                foreach (var agent in snapshot)
                {
                    if (!agent.Robot.IsStopped)
                    {
                        _resourceManager.CheckAndRelease(agent, _occupancy);
                        SubmitResourceRequestsAhead(agent);
                    }
                }

                // 全局统一候选队列仲裁：按全局优先级签发路口与通道通行授权
                _resourceManager.ArbitrateAll();
            }

            ArbitrateDeadlocks();
            RescueStuckRobots();

            // 段授权必须在拥堵/冲突裁决之后：它是一次性把整段格划给某台车，
            // 先授权会让仲裁结果推翻刚发出的授权。
            GrantSegments();

            // ── 性能：本步位姿只采一次，冲突检查前先做格级粗筛 ──
            // 采样与粗筛都必须在「所有裁决之前」完成：Evaluate 内部不再重采样，
            // 也不再对明显无关的远距离车对做几何判定。
            BuildStepPoses(snapshot);
            BuildNeighborSets(snapshot);

            // 动态冲突点检测：必须在位姿采样之后、逐车裁决之前。
            // 它把「本步有多车争用的格」算出来，让每个 Evaluate 都能知道
            // 自己是不是该格的持有者，从而作出「直接通过 / 在格前停等」的确定裁决。
            _stepScores.Clear();
            RebuildDynamicConflicts(snapshot);

            // 持有者失能退位：必须紧跟在冲突点重建之后、逐车裁决之前。
            // 撤销的路权在这一步就已生效，等待者不会再多等一个滞留周期。
            ArbitrateConflictHolders();

            foreach (var agent in snapshot)
            {
                var decision = Evaluate(agent, dt);
                agent.LastReason = decision.Reason;
                agent.Robot.SetTrafficSpeedCap(decision.SpeedCapMetersPerSecond);
                agent.Robot.SetTrafficStopNow(decision.MustStopNow);
                agent.Robot.SetTrafficRotationAllowed(decision.RotationAllowed);

                // 度量：本步是否被压住。判据与 UI 一致——有速度上限（含 0）或必须停。
                // 已经到达终点停驻的车辆不计入拥堵被压住。
                if (MetricsEnabled)
                {
                    var blocked = !agent.Robot.Arrived && (decision.MustStopNow
                        || decision.MustReplan
                        || decision.SpeedCapMetersPerSecond < double.PositiveInfinity);
                    Metrics.RecordStep(agent, blocked);
                }

                if (decision.MustReplan && !agent.Robot.IsStopped)
                {
                    agent.Robot.SetTrafficReplanRequested(true);
                }
            }

            // 段授权的深层归因必须在<b>全部 Evaluate 之后</b>：
            // 要不就查不到阻挡者本步的 LastReason / 授权状态（此时还没算出来）。
            if (MetricsEnabled)
            {
                foreach (var agent in snapshot)
                {
                    if (agent.LastReason != "等待段授权")
                    {
                        continue;
                    }

                    var blockerId = FindGrantBlocker(agent);
                    if (blockerId == 0)
                    {
                        continue;
                    }

                    var blocker = FindAgent(blockerId);
                    if (blocker is null)
                    {
                        continue;
                    }

                    // 循环等待：对方自己也没拿到段。
                    var blockerWaiting = blocker.Robot.SegmentGateEnabled && !blocker.Robot.IsSegmentGranted;

                    // 白占路：对方既不走、也不被任何东西压住——路权空转。
                    var blockerIdle = blocker.Robot.CurrentSpeed <= 1e-6
                        && !blocker.Robot.IsRotatingNow;

                    Metrics.OnGrantWaitBlockerState(blockerWaiting, blockerIdle);
                }
            }

            // 提交重规划：在限速写入之后、Advance 之前执行，新路径下一步生效。
            // 【双方冲突单方重规划】两车路径冲突时，仅需一方（低优先级让步方）换路绕行，
            // 胜出方保持原计划路径，杜绝双方同时重规划导致路径在别处再次冲突。
            // 【自转原子性保护】正在原地自转中的车辆（IsRotatingNow）绝对禁止重规划打断，
            // 必须保证其车头在格心处完整对齐正交方向，从源头上阻断半吊子斜角产生。
            var replanCandidates = new List<TrafficAgent>();
            foreach (var agent in snapshot)
            {
                if (!agent.Robot.IsStopped && !agent.Robot.IsRotatingNow && agent.Robot.TrafficReplanRequested)
                {
                    replanCandidates.Add(agent);
                }
            }

            if (replanCandidates.Count > 1)
            {
                // 构建冲突连通图：对相互冲突的多车进行簇划分
                var clusters = new List<List<TrafficAgent>>();
                foreach (var candidate in replanCandidates)
                {
                    var matchedClusters = new List<List<TrafficAgent>>();
                    foreach (var cluster in clusters)
                    {
                        if (cluster.Any(member => AreInConflict(candidate, member)))
                        {
                            matchedClusters.Add(cluster);
                        }
                    }

                    if (matchedClusters.Count == 0)
                    {
                        clusters.Add(new List<TrafficAgent> { candidate });
                    }
                    else
                    {
                        var merged = matchedClusters[0];
                        merged.Add(candidate);
                        for (var k = 1; k < matchedClusters.Count; k++)
                        {
                            merged.AddRange(matchedClusters[k]);
                            clusters.Remove(matchedClusters[k]);
                        }
                    }
                }

                // 【多车冲突严格仅一车重规划】：每个冲突簇内，严格只保留 1 台优先级最低的让步方重规划
                // 簇内其余所有车辆强制取消重规划，保持原计划路径在原地停让等待
                foreach (var cluster in clusters)
                {
                    if (cluster.Count <= 1)
                    {
                        continue;
                    }

                    var soleReplaner = cluster
                        .OrderBy(a => PriorityCalculator.Score(PriorityInputOf(a)))
                        .ThenByDescending(a => a.Robot.Id)
                        .First();

                    foreach (var agent in cluster)
                    {
                        if (!ReferenceEquals(agent, soleReplaner))
                        {
                            agent.Robot.SetTrafficReplanRequested(false);
                        }
                    }
                }
            }

            // 【全局单帧重规划限流配额：单步严格最多允许 1 台车重规划，彻底终结全员并发闪烁风暴】
            // 无论全场有多少台车同时申请重规划，单帧内严格只放行 1 台优先级最低（最急需让步）且等待最久的车。
            // 其余车辆保持原计划原地停等，下一帧再行评估。
            // 这一限制从物理上杜绝了多车并发换道引发的全局路径同时闪烁，也消除了时空预测相互踩踏的动态震荡。
            var pendingReplaners = snapshot
                .Where(a => !a.Robot.IsStopped && !a.Robot.IsRotatingNow && a.Robot.TrafficReplanRequested)
                .OrderBy(a => PriorityCalculator.Score(PriorityInputOf(a)))
                .ThenByDescending(a => a.WaitSteps)
                .ToList();

            if (pendingReplaners.Count > 0)
            {
                var primaryReplaner = pendingReplaners[0];
                primaryReplaner.Robot.SetTrafficReplanRequested(false);
                ReplanAround(primaryReplaner);

                for (var k = 1; k < pendingReplaners.Count; k++)
                {
                    pendingReplaners[k].Robot.SetTrafficReplanRequested(false);
                }
            }

            if (MetricsEnabled)
            {
                var blockedNow = 0;
                foreach (var agent in snapshot)
                {
                    if (agent.LastReason is not null && !agent.Robot.IsStopped)
                    {
                        blockedNow++;
                    }
                }

                Metrics.EndStep(blockedNow);
            }

            // 步末清空缓存：下一位调用方拿到的一定是全新快照，不会读到上一步的位姿。
            _stepPoses.Clear();
            _stepTimedPoses.Clear();
            _neighborIds.Clear();
        }
    }

    /// <summary>本步每台车的未来位姿（按编号索引），Evaluate 内复用，避免 N-1 次重复采样。</summary>
    private readonly Dictionary<int, IReadOnlyList<(double X, double Y, double Heading, double DistanceAlong)>>
        _stepPoses = new();

    /// <summary>角度归一到 (-π, π]，供插值使用。</summary>
    private static double NormalizeAngle(double radians)
    {
        while (radians > Math.PI)
        {
            radians -= 2d * Math.PI;
        }

        while (radians <= -Math.PI)
        {
            radians += 2d * Math.PI;
        }

        return radians;
    }

    /// <summary>本步每台车的粗筛邻居集合（编号），只有集合内的车对才做精确几何判定。</summary>
    private readonly Dictionary<int, HashSet<int>> _neighborIds = new();

    /// <summary>
    /// 本步每台车的<b>时间参数化</b>预测（编号索引）。冲突判定要问「同一时刻你在哪」，
    /// 而不是「你现在在哪」——后者等价于把对方当前位置当成永久障碍。
    /// </summary>
    private readonly Dictionary<int, IReadOnlyList<TimedPose>> _stepTimedPoses = new();

    /// <summary>
    /// 为本步的每台车采样一次未来位姿。距离上限取「时域内可走的最远距离」，
    /// 而不是整条剩余路径——超时域的位姿冲突检查根本不会读。
    /// </summary>
    private void BuildStepPoses(TrafficAgent[] snapshot)
    {
        foreach (var agent in snapshot)
        {
            var robot = agent.Robot;
            var speed = Math.Max(robot.CurrentSpeed, 0.3);

            // 时域 × 速度 = 这段时间最多能走的距离；再加一格余量覆盖「本步刚开始加速」的情形。
            var maxDistance = (HorizonSeconds * speed) + _grid.CellMeters;

            _stepPoses[robot.Id] = robot.SampleFuturePoses(SampleSpacingMeters, maxDistance);

            // 时间维度同源采样：冲突判定要问「同一时刻你在哪」，几何采样只有位置没有时刻。
            _stepTimedPoses[robot.Id] = robot.PredictTimedPoses(SampleSpacingMeters, HorizonSeconds);
        }
    }

    /// <summary>
    /// 取他车在时刻 <paramref name="timeSeconds"/> 的位姿（线性插值）。
    /// <para>
    /// <b>为什么必须按时刻取，而不是用它的当前位置：</b>用当前位置比我的未来位姿，
    /// 等价于宣称「对方会永远停在原地」——它明明正在开走，我也被判定为必然冲突而停死。
    /// 实测这正是拥堵的主因：80~100% 的停车来自这条判据，而时空预约本身只占 4.3%。
    /// </para>
    /// <para>
    /// 时刻超出预测时域时返回 false，表示「此刻它的位置未知（已走到更远处）」，
    /// 调用方应按「无冲突」处理——那时它早已离开我这段路径了。
    /// </para>
    /// </summary>
    private bool TryPoseAtTime(int robotId, double timeSeconds, out TimedPose pose)
    {
        pose = default;
        if (!_stepTimedPoses.TryGetValue(robotId, out var timed) || timed.Count == 0)
        {
            return false;
        }

        if (timeSeconds > timed[^1].TimeSeconds)
        {
            return false;
        }

        // 线性扫描：采样点通常十几个，二分收益低于分支预测开销，不值得。
        for (var i = 0; i < timed.Count; i++)
        {
            if (timed[i].TimeSeconds < timeSeconds)
            {
                continue;
            }

            if (i == 0)
            {
                pose = timed[0];
                return true;
            }

            var prev = timed[i - 1];
            var span = timed[i].TimeSeconds - prev.TimeSeconds;
            var t = span <= 1e-9d ? 1d : (timeSeconds - prev.TimeSeconds) / span;
            pose = new TimedPose(
                prev.XMeters + ((timed[i].XMeters - prev.XMeters) * t),
                prev.YMeters + ((timed[i].YMeters - prev.YMeters) * t),
                prev.HeadingRadians + (NormalizeAngle(timed[i].HeadingRadians - prev.HeadingRadians) * t),
                prev.DistanceAlong + ((timed[i].DistanceAlong - prev.DistanceAlong) * t),
                timeSeconds);
            return true;
        }

        pose = timed[^1];
        return true;
    }

    /// <summary>
    /// 取该车沿路径到达弧长 <paramref name="distanceAlong"/> 处的<b>真实时刻</b>
    /// （从 <see cref="IRobot.PredictTimedPoses"/> 的加速/减速曲线插值）。
    /// <para>
    /// <b>为什么不能用 <c>弧长 / 速度</c>：</b>那等于假设车从此刻到那一刻一直匀速，
    /// 而起步要加速、到拐角要减速停稳、转弯要原地旋转。用它去查对方在同一时刻的位置，
    /// 查到的是「对方更早时刻」的位置——两套时间口径错位，冲突判定既漏判也误判。
    /// 实测：改用同一份预测曲线后，「预测占用」类停车从 51% 降到 8.5%。
    /// </para>
    /// <para>预测未覆盖该弧长（时域已到尽头）时返回 false。</para>
    /// </summary>
    private bool TryTimeAtDistance(int robotId, double distanceAlong, out double timeSeconds)
    {
        timeSeconds = 0d;
        if (!_stepTimedPoses.TryGetValue(robotId, out var timed) || timed.Count == 0)
        {
            return false;
        }

        if (distanceAlong > timed[^1].DistanceAlong)
        {
            return false;
        }

        for (var i = 0; i < timed.Count; i++)
        {
            if (timed[i].DistanceAlong < distanceAlong)
            {
                continue;
            }

            if (i == 0)
            {
                timeSeconds = timed[0].TimeSeconds;
                return true;
            }

            var prev = timed[i - 1];
            var span = timed[i].DistanceAlong - prev.DistanceAlong;
            var t = span <= 1e-9d ? 1d : (distanceAlong - prev.DistanceAlong) / span;
            timeSeconds = prev.TimeSeconds + ((timed[i].TimeSeconds - prev.TimeSeconds) * t);
            return true;
        }

        timeSeconds = timed[^1].TimeSeconds;
        return true;
    }

    /// <summary>
    /// 格级粗筛：只有「当前中心距小于两者时域可达距离之和 + 外接圆 + 边距」的车对，
    /// 才需要做精确矩形判定。80 台时绝大多数车相距很远，这一步把 N² 降到 N×邻居数。
    /// <para>
    /// <b>不漏判的依据：</b>两车在 <see cref="HorizonSeconds"/> 内各自最多走
    /// <c>speed × Horizon</c>，车体最远触及外接圆半径。若当前中心距大于这些量之和，
    /// 则未来 3 秒内两者车体不可能相交，跳过是安全的。
    /// </para>
    /// </summary>
    private void BuildNeighborSets(TrafficAgent[] snapshot)
    {
        foreach (var agent in snapshot)
        {
            _neighborIds[agent.Robot.Id] = new HashSet<int>();
        }

        for (var i = 0; i < snapshot.Length; i++)
        {
            for (var j = i + 1; j < snapshot.Length; j++)
            {
                var a = snapshot[i];
                var b = snapshot[j];
                if (NearEnoughToInteract(a.Robot, b.Robot))
                {
                    _neighborIds[a.Robot.Id].Add(b.Robot.Id);
                    _neighborIds[b.Robot.Id].Add(a.Robot.Id);
                }
            }
        }
    }

    /// <summary>两车在时域内是否可能相互影响（粗筛判据，宁可多判不可漏判）。</summary>
    private bool NearEnoughToInteract(IRobot a, IRobot b)
    {
        // 取两车本步采样位姿（已按时域截断）的时空包围盒：
        // 只要「A 能到达的区域」与「B 能到达的区域」不相交，3 秒内就不可能相碰。
        var boxA = BoundingBox(PosesOf(a), a.Snapshot.XMeters, a.Snapshot.YMeters);
        var boxB = BoundingBox(PosesOf(b), b.Snapshot.XMeters, b.Snapshot.YMeters);

        var pad = BroadPhaseSlackMeters
            + a.PhysicalSpec.CircumscribedRadiusMeters + a.PhysicalSpec.SafetyMarginMeters
            + b.PhysicalSpec.CircumscribedRadiusMeters + b.PhysicalSpec.SafetyMarginMeters;

        return boxA.MinX - pad <= boxB.MaxX && boxB.MinX - pad <= boxA.MaxX
            && boxA.MinY - pad <= boxB.MaxY && boxB.MinY - pad <= boxA.MaxY;
    }

    /// <summary>位姿集合（含当前位置）的轴对齐包围盒。</summary>
    private static (double MinX, double MinY, double MaxX, double MaxY) BoundingBox(
        IReadOnlyList<(double X, double Y, double Heading, double DistanceAlong)> poses,
        double centerX,
        double centerY)
    {
        var minX = centerX;
        var maxX = centerX;
        var minY = centerY;
        var maxY = centerY;

        foreach (var p in poses)
        {
            if (p.X < minX) { minX = p.X; }
            if (p.X > maxX) { maxX = p.X; }
            if (p.Y < minY) { minY = p.Y; }
            if (p.Y > maxY) { maxY = p.Y; }
        }

        return (minX, minY, maxX, maxY);
    }

    /// <summary>取本步缓存的位姿；缺失时回退到现场采样（仅在异常路径下发生）。</summary>
    private IReadOnlyList<(double X, double Y, double Heading, double DistanceAlong)> PosesOf(IRobot robot)
    {
        if (_stepPoses.TryGetValue(robot.Id, out var poses))
        {
            return poses;
        }

        var maxDistance = (HorizonSeconds * Math.Max(robot.CurrentSpeed, 0.3)) + _grid.CellMeters;
        return robot.SampleFuturePoses(SampleSpacingMeters, maxDistance);
    }

    /// <summary>该车与本步是否可能受对方影响（粗筛）。缓存缺失时保守返回 true。</summary>
    private bool IsNeighbor(IRobot self, IRobot other)
        => !_neighborIds.TryGetValue(self.Id, out var set) || set.Contains(other.Id);

    /// <summary>
    /// 随机任务分发：到达/无任务时选新目标。避开当前格、上一目标、上上目标
    /// （防 A→B→A 往返），且必须可达（寻路验证）。
    /// <para>
    /// <b>目的地不变量：到达之前 Goal 绝不更换。</b>让行/解卡会丢弃路径
    /// （切手动），退完后这里对「有目标但未到达」的车只做<b>同目标重导航</b>
    /// ——换的是路径（允许次优绕路），不是目的地。
    /// </para>
    /// <para>
    /// <b>显式任务保护：</b>派题前先把机器人自身登记的导航目的地
    /// （<see cref="IRobot.NavigationDestination"/>，NavigateTo/NavigateAlong 写入）
    /// 同步进 <see cref="TrafficAgent.Goal"/>。否则外部显式指派的任务在协调器
    /// 眼里是「无任务」，第一步就会被随机题覆盖——两车从未按指派相遇，
    /// 让行/仲裁路径永远测不到。任务完成（Arrived）、被复位/退让取消
    /// （目的地清空）后保护自动解除，机器人恢复参与漫游。
    /// </para>
    /// <para>
    /// <b>用户接管例外：</b>手动接管分两种——协调器让行/解卡触发的临时切手动
    /// （<see cref="IRobot.HasSuspendedNavigation"/> 为 false，目的地已被清空）
    /// 退完照常恢复；<b>用户键盘接管</b>（HasSuspendedNavigation 为 true，目的地
    /// 挂起）期间机器人正被人开车，随机派题与自动重导航都不得打扰，挂起任务
    /// 由机器人停稳后自行恢复。
    /// </para>
    /// </summary>
    private void DispatchRandomGoals()
    {
        foreach (var agent in _agents)
        {
            if (!agent.RoamEnabled || agent.Robot.IsStopped)
            {
                continue;
            }

            // 让行后退/冷却期间不派题；退完且冷却结束才恢复导航。
            if (agent.RetreatPending || agent.YieldCooldownSteps > 0)
            {
                continue;
            }

            // 用户键盘接管中：人在开车，随机派题与自动重导航都不介入。
            // 判据用 IsUnderManualControl 而不是 HasSuspendedNavigation：后者只表示
            // 「有挂起的目的地」，而用户完全可能接管一台刚到达、还没有新任务的车
            // ——那种情况没有目的地可挂起，但人确实在开，协调器一旦派题就会把车
            // 抢回自动，按键看起来毫无反应。
            if (agent.Robot.IsUnderManualControl)
            {
                continue;
            }

            // 用户手动控制已结束，但任务仍处于「挂起等按钮」状态：
            // 协调器同样不得替用户自动恢复——否则「手动结束后不立刻自动恢复」
            // 这条语义在多机随机跑下会被这里悄悄推翻。等用户点「恢复导航」，
            // 或用户重新点地图下发新任务后，这个标记自然清除。
            if (agent.Robot.HasSuspendedNavigation)
            {
                continue;
            }

            // 让行后退或避让后断掉路径的车：若 Goal 存在且尚未 Arrived，必须同目标重导航恢复行进！
            // 否则车停在原地因为 NavigationDestination 为 null 导致永远无法到达 Goal。
            // <b>排除「目标即脚下格」</b>：那种目标没有任何可走的路，重导航只会造出
            // 零长度路径并让本车卡在下面的 continue 里无法接新题；交给正常派题流程处理。
            if (agent.Goal is { } pendingGoal
                && !agent.Robot.Arrived
                && agent.Robot.NavigationDestination is null
                && pendingGoal != agent.Robot.CurrentCell)
            {
                var resumeResult = agent.Robot.NavigateTo(pendingGoal);
                if (resumeResult.Found)
                {
                    agent.WaitSteps = 0;
                    continue;
                }
            }

            // 显式任务同步：机器人有未完成的导航目的地而 Goal 未登记（或与登记
            // 不一致，如运行途中改道）时，以机器人真源为准。只登记不导航——
            // 路径已由 NavigateTo/NavigateAlong 建立，这里再导航一次会重置弧长。
            // <b>排除「目的地即脚下格」</b>：该目的地已达成，不得在此 continue 掉派题机会。
            if (agent.Robot.NavigationDestination is { } explicitGoal
                && !agent.Robot.Arrived
                && explicitGoal != agent.Robot.CurrentCell)
            {
                if (agent.Goal != explicitGoal)
                {
                    agent.Goal = explicitGoal;
                    agent.WaitSteps = 0;

                    // 显式任务（用户点地图/按钮）不是派题策略产生的，清掉任务实体，
                    // 避免界面把上一条随机任务当成当前任务展示。
                    agent.CurrentTask = null;
                }

                continue;
            }

            var needsGoal = agent.Goal is null || agent.Robot.Arrived;
            if (!needsGoal)
            {
                continue;
            }

            // 度量：走到这里说明「上一题已结束（到达或从未有题）」，此刻结算最准确。
            // 不能靠读 Arrived 上升沿——它只在一帧内为 true，下一次派题当帧就被覆盖。
            if (MetricsEnabled && agent.Goal is not null)
            {
                Metrics.OnTaskCompleted(agent.Robot.Id);
            }

            if (agent.Goal is { } finished)
            {
                agent.PrevGoal = agent.LastGoal;
                agent.LastGoal = finished;
            }

            var current = agent.Robot.CurrentCell;

            // 派题交给策略（Tasks 模块）。同伴状态是活视图而非快照：
            // 同一轮循环里先派题的车已更新工位绑定，后派题的车必须立刻看得到——
            // 这与抽取前直接遍历 _agents 的语义完全一致。
            var dispatch = _taskSource.TryAssign(BuildTaskContext(agent, current));

            // 工位绑定的写回是<b>无条件</b>的：抽取前即使派不出目标（goal 为 null），
            // 也已经把本轮工位写进了车状态。少写这一笔会让状态机与旧实现分岔。
            agent.AssignedWorkstationId = dispatch.WorkstationId;

            if (dispatch.Goal is not { } goal)
            {
                // 回流：派不出可达目标时任务不丢失，本车原地等待，下一步重试。
                agent.TaskAssignRetries++;
                continue;
            }

            var result = agent.Robot.NavigateTo(goal);
            if (result.Found)
            {
                agent.Goal = goal;
                agent.WaitSteps = 0;

                agent.CurrentTask = new WarehouseTask(
                    ++agent.TaskSerial,
                    dispatch.Kind,
                    goal,
                    dispatch.WorkstationId,
                    current,
                    // 回流痕迹：本条任务尝试了几次（含此前派不出的次数）才落地。
                    Attempt: agent.TaskAssignRetries,
                    // 业务单据号：有值说明是外部系统下发的真活，无值说明是仿真循环。
                    ExternalTaskId: dispatch.ExternalTaskId);
                agent.TaskAssignRetries = 0;

                // 推进工作流阶段（0 驶出工位 → 1 去货架 → 2 直达工位正下方格 → 3 向北驶入中心放货）。
                agent.WorkflowPhase = (agent.WorkflowPhase + 1) % 4;

                if (MetricsEnabled)
                {
                    Metrics.OnTaskDispatched(agent.Robot.Id);
                }
            }
            else
            {
                // 寻路失败：若这条题携带业务单据号，必须让任务源把单据放回队列。
                // 否则单据已出队、又没进入执行，在 pending/active/completed 三处都查不到——
                // 等于凭空消失，产能统计会系统性偏低（既有缺陷，此处修正）。
                //
                // 【为什么按能力而不是按具体类型判断】此前这里写死 HttpQueueTaskSource，
                // 换用 WesWorkflowTaskSource（含五阶段动线 + WES 工单）后该分支不再生效：
                // 单据悬在 active 里，任务源每帧原样返回同一个不可达目标，寻路每帧再失败一次，
                // 这台车从此永远接不到新单——界面表现就是「某台车一直停在原地、队列越堆越长」。
                // 改成「谁声明自己能回收就交给谁」，新增任务源只要实现该接口即自动生效。
                if (dispatch.ExternalTaskId is not null && _taskSource is IFailedTaskReclaimer reclaimer)
                {
                    reclaimer.RequeueFailedTask(agent.Robot.Id);
                }
            }
        }
    }

    /// <summary>
    /// 组装派题上下文。
    /// <para>
    /// <b>同伴状态是活视图，不是快照。</b>抽取前 <c>IsWorkstationClaimedByOther</c>
    /// 直接遍历 <c>_agents</c>，因此同一轮派题里「先派的车已更新工位绑定、后派的车立刻看得到」
    /// 这个语义必须原样保留：如果退化成循环开始时的一次性快照，派题序列就会分岔。
    /// 用活视图也避免了每次派题都复制一遍车队状态（80 台时是 O(N²) 次无谓写入）。
    /// </para>
    /// </summary>
    private TaskDispatchContext BuildTaskContext(TrafficAgent agent, GridPoint current)
    {
        return new TaskDispatchContext(
            agent.Robot.Id,
            current,
            agent.WorkflowPhase,
            agent.LastGoal,
            agent.PrevGoal,
            agent.AssignedWorkstationId,
            _taskPeerView,
            SimSeconds);
    }

    /// <summary>车队状态的只读活视图（协调器构造时创建一次，随 <see cref="_agents"/> 实时变化）。</summary>
    private readonly TaskPeerView _taskPeerView;

    /// <summary>
    /// 把 <c>List&lt;TrafficAgent&gt;</c> 投影成 <see cref="TaskPeerState"/> 只读序列。
    /// <para>
    /// 有意做成「按索引即时投影」而不是复制：派题是每步一次的热路径，
    /// 复制车队状态会把单步成本从 O(车数) 抬到 O(车数²)，而这正是要让位给交通裁决的开销。
    /// </para>
    /// </summary>
    private sealed class TaskPeerView : IReadOnlyList<TaskPeerState>
    {
        private readonly List<TrafficAgent> _agents;

        public TaskPeerView(List<TrafficAgent> agents) => _agents = agents;

        public int Count => _agents.Count;

        public TaskPeerState this[int index]
        {
            get
            {
                var agent = _agents[index];
                return new TaskPeerState(agent.Robot.Id, agent.WorkflowPhase, agent.AssignedWorkstationId);
            }
        }

        public IEnumerator<TaskPeerState> GetEnumerator()
        {
            for (var i = 0; i < _agents.Count; i++)
            {
                yield return this[i];
            }
        }

        System.Collections.IEnumerator System.Collections.IEnumerable.GetEnumerator() => GetEnumerator();
    }


    /// <summary>
    /// 重建时空预约表：每台车按<b>预测到达时刻</b>把未来若干格预约到自己名下。
    /// <para>
    /// <b>与旧的「格级独占」差在哪：</b>旧表是 <c>Dictionary&lt;GridPoint,int&gt;</c>，
    /// 一格被占即永久排他，直到车主自己走开。「对方两秒后才经过」与「对方现在就卡着」
    /// 处理完全相同——这是车队在开阔地图上反复互锁、频繁让行后退的主因：
    /// 不是路不够宽，是不肯错时使用同一资源。
    /// </para>
    /// <para>
    /// <b>授予顺序仍按资历：</b>预约表本身只记录事实，谁先拿到冲突格的窗口由协调器决定。
    /// 顺序取「等待资历降序 → 编号升序」——等得最久的车先挑时间窗，
    /// 编号只做平局破例，保证任何车都不会被后来者的持续车流饿死。
    /// </para>
    /// <para>
    /// <b>停止的车优先占位：</b>单机停止的机器人物理不动，其当前矩形与所在格是真实占用，
    /// 必须最先入表，否则活动车会把它的格当成「未来可用的时间窗」开进去。
    /// </para>
    /// <para>
    /// <b>重建只清非持有条目：</b>已授权段的 Held 条目必须跨步存活，
    /// 否则授权在下一步就被自己的重建推翻——那等于没有授权。
    /// 见 <see cref="SpaceTimeTable.ClearTransient"/>。
    /// </para>
    /// </summary>
    private void RebuildReservations()
    {
        // 保留 Held：已承诺的资源不能每步重掷。
        _spaceTime.ClearTransient();

        // 已单机停止的机器人：位置固定，独占当前格（时间窗为整条时域）。
        foreach (var agent in _agents)
        {
            var robot = agent.Robot;
            if (robot.IsStopped)
            {
                _spaceTime.Add(new Reservation(
                    robot.CurrentCell, robot.Id, 0d, HorizonSeconds + OccupancyMarginSeconds, agent.WaitTenureSteps));
            }
        }

        // 授予顺序：动态优先级降序（分值高者先挑时间窗）→ 编号升序破平局。
        // 旧实现按「资历降序 → 编号升序」：只看饥饿，不看运动状态与停车成本，
        // 于是已加速到巡航、马上能穿过路口的车会被判为「资历浅」而被迫让行，
        // 白烧一次刹车—停车—重新加速。
        var grantOrder = Enumerable.Range(0, _agents.Count)
            .OrderByDescending(i => PriorityCalculator.Score(PriorityInputOf(_agents[i])))
            .ThenBy(i => _agents[i].Robot.Id)
            .ToArray();

        foreach (var i in grantOrder)
        {
            var agent = _agents[i];
            var robot = agent.Robot;
            if (robot.IsStopped)
            {
                continue;
            }

            // 当前格：车已经在那里，无条件归车主。
            //
            // 【时间窗长度的两种情形必须分开】
            // ① 车实际不会很快离开（停着 / 无路径 / 还在等）：整条时域独占。
            //    否则「走过一格的时间 + 余量」只盖住两秒多，之后别的车就以为这格空了，
            //    而车主其实还停在那里——这是直接开进别人车体的缺陷。
            // ② 车正在正常行驶：只占「走过此格所需时间 + 余量」，把窗口让给后来者是
            //    时空预约的全部意义所在。
            var movingOut = !robot.Arrived && robot.CurrentSpeed > 0.05d && robot.RemainingRouteMeters > _grid.CellMeters * 0.5d;
            var exitSeconds = movingOut
                ? CellTransitSeconds(robot) + OccupancyMarginSeconds
                : HorizonSeconds + OccupancyMarginSeconds;
            var currentCell = robot.CurrentCell;
            GrantOrReplace(currentCell, robot.Id, 0d, exitSeconds, agent.WaitTenureSteps);

            // 前瞻格：按预测到达时刻逐个登记时间窗。
            var timed = robot.PredictTimedPoses(SampleSpacingMeters, HorizonSeconds);
            if (timed.Count == 0)
            {
                continue;
            }

            // 先把「第几次进入哪个新格、几点到」抽成序列，再统一算窗口。
            //
            // 【为什么必须两遍】某格的占用窗口是「进入时刻 → 离开时刻」，
            // 而离开时刻等于「到达下一格」的时刻。逐点单遍处理时拿不到下一格的时间，
            // 只能拿上一格的时间当起点，窗口会整体提前一格通过时间——
            // 结果是车真正到达时预约已经过期，预约协议静默失效：
            // 表面看停车变少（没人被预约拦住），实际冲突检测变弱、堵得更死。
            var cells = new List<GridPoint>(timed.Count);
            var arrivals = new List<double>(timed.Count);
            var lastCell = currentCell;
            foreach (var pose in timed)
            {
                var cell = GridCellGeometry.CellAt(pose.XMeters, pose.YMeters, _grid.CellMeters);
                if (cell == lastCell)
                {
                    continue;
                }

                // 【前向预约必须在他车处截断】——修复「后车把前车的下一格预约走、导致双双卡死」
                //
                // 预约只做时间窗判断，看不见「中间隔着另一台车」。跟车时后车的前瞻曲线
                // 会自然延伸到前车正在使用（甚至即将进入）的格，于是后车把那些格登记成
                // 「我以后会占用」。前车接着申请自己的下一格，被判「时段被 R后车 预约」而停；
                // 后车又被前车的车体挡住而停——双方各自看到的是自己的合法理由，形成互锁。
                //
                // 物理事实是：车不可能穿过另一台车。因此预测只能延伸到「第一台他车实际压住的格」为止，
                // 更远的格无论时间窗怎么算都到不了，不该被预约。
                //
                // 【只对同向截断，相向绝不能截断】相向错车的破局依赖「我的预约伸进对方车体」这一事实：
                // 双方预约互相冲突 → WaitSteps 累积到阈值 → 升级为后退让行。
                // 若相向也截断，双方只会停在自己车尾、谁都不记账，永远等不到后退（实测 3 条窄通道用例失败）。
                var blockerId = _occupancy.OccupantOf(cell, robot.Id);
                if (blockerId != 0 && IsSameDirectionOccupant(robot, blockerId))
                {
                    break;
                }

                if (blockerId != 0)
                {
                    // 相向：登记到对方车体所在格为止（含该格），保留冲突记账但不再延伸。
                    cells.Add(cell);
                    arrivals.Add(pose.TimeSeconds);
                    lastCell = cell;
                    break;
                }

                cells.Add(cell);
                arrivals.Add(pose.TimeSeconds);
                lastCell = cell;
            }

            var transit = CellTransitSeconds(robot);
            for (var k = 0; k < cells.Count; k++)
            {
                var start = Math.Max(0d, arrivals[k] - ReservationLeadSeconds);
                var leave = k + 1 < cells.Count ? arrivals[k + 1] : arrivals[k] + transit;
                var end = leave + ReservationTrailSeconds;
                _spaceTime.Add(new Reservation(cells[k], robot.Id, start, end, agent.WaitTenureSteps));
            }
        }
    }

    /// <summary>
    /// 登记当前格：同车已有记录就延长，没有就新增；他车已占则跳过（当前格优先给已在场的车）。
    /// </summary>
    private void GrantOrReplace(GridPoint cell, int robotId, double start, double end, int priority)
    {
        var existing = _spaceTime.Of(cell);
        foreach (var entry in existing)
        {
            if (entry.RobotId != robotId)
            {
                return; // 他车已在场：当前格归它（它已经在那里），本车不做前瞻抢占。
            }
        }

        _spaceTime.Add(new Reservation(cell, robotId, start, end, priority));
    }


    /// <summary>
    /// 走过一格所需时间（按当前速度估算，下限防止除零）。
    /// </summary>
    private double CellTransitSeconds(IRobot robot)
        => _grid.CellMeters / Math.Max(robot.CurrentSpeed, 0.3d);

    /// <summary>
    /// 组装一台车的优先级输入。<b>冲突区判定用「下一格是否已被他车预约」</b>——
    /// 车体已探进别人预约的格，就是已经在冲突区里，此时让它倒出来比等几秒更贵。
    /// </summary>
    private PriorityInput PriorityInputOf(TrafficAgent agent)
    {
        var robot = agent.Robot;
        var inRegion = false;
        if (robot.CurrentSpeed > 0.05d)
        {
            var poses = robot.SampleFuturePoses(_grid.CellMeters, _grid.CellMeters);
            if (poses.Count > 0)
            {
                var nextCell = GridCellGeometry.CellAt(poses[0].X, poses[0].Y, _grid.CellMeters);
                inRegion = nextCell != robot.CurrentCell
                    && _spaceTime.FindConflict(nextCell, robot.Id, 0d, CellTransitSeconds(robot)) != 0;
            }
        }

        return PriorityCalculator.BuildInput(
            agent,
            inRegion ? 1 : 0,
            cell => _congestion.TryGetValue(cell, out var weight) ? weight : 0d,
            _grid.CellMeters);
    }

    /// <summary>
    /// 重建时空预约表（旧入口的兼容名）。
    /// </summary>

    /// <summary>
    /// 死锁/饥饿仲裁：互等或长等超阈值时，编号大者让行。
    /// <para>
    /// 让行不只是「停一会儿」：单格宽通道里停下仍堵着路，对方永远过不去。
    /// 因此让行 = 冷却停让 + <b>退回身后最近的可旋转格心</b>（把通道让出来）
    /// + 冷却结束后对原目标重导航（换路径不换题）。退回走机器人既有的
    /// 手动后退物理（速度积分，不瞬移）。
    /// </para>
    /// </summary>
    private void ArbitrateDeadlocks()
    {
        foreach (var agent in _agents)
        {
            if (agent.YieldCooldownSteps > 0)
            {
                agent.YieldCooldownSteps--;
            }

            if (agent.ConflictYieldCooldownSteps > 0)
            {
                agent.ConflictYieldCooldownSteps--;
            }

            // 重规划冷却计时：到达 int.MaxValue 后停在原地（未重规划过的哨兵值）。
            if (agent.ReplanCooldownSteps < int.MaxValue)
            {
                agent.ReplanCooldownSteps++;
            }

            // 跟车起步延迟计时：这是正常排队前进，不是阻塞，因此只递减不记账。
            if (agent.FollowLaunchDelaySteps > 0)
            {
                agent.FollowLaunchDelaySteps--;
            }
        }

        for (var i = 0; i < _agents.Count; i++)
        {
            for (var j = i + 1; j < _agents.Count; j++)
            {
                var a = _agents[i];
                var b = _agents[j];
                if (a.Robot.IsStopped || b.Robot.IsStopped)
                {
                    continue;
                }

                // 用户键盘接管中的车不参与死锁仲裁：人在开车就是最高优先意图，
                // 既不该被选为让步方（被压成 0 速度 = 按键没反应），
                // 也不该被别人让行——它下一秒开去哪只有人知道，
                // 按交通推断它「会通过」纯属猜测，让出的格大概率白让。
                if (a.Robot.IsUnderManualControl || b.Robot.IsUnderManualControl)
                {
                    continue;
                }

                // 【互等判据：必须把「段持有」与「路口租约」都算进来】
                //
                // 旧判据要求<b>双方</b> WaitSteps 都超阈值。段化后这条失效：
                // 获得段授权的一方在协调器眼里「有路权在身」，不进入等待分支，
                // WaitSteps 永远是 0（实测 R02 wait=0/ten=12 冻结不动），
                // 于是互等永远凑不齐，让行分级与后退都触发不了——窄通道相向互锁。
                //
                // 【为什么还要加 ConflictWaitSteps】路口等待的持有者停在路口<b>对面</b>，
                // 并不占我的 NextCell，HeldBlocksMotionOf 恒返回 false。
                // 只靠段持有判据时，路口互等永远不会成立——等待者累积到 150、600 步
                // 也没有任何机制被触发，这就是「升级通路被切断」的真实原因。
                var aBlockedByB = a.WaitSteps >= DeadlockSteps
                    && (HeldBlocksMotionOf(a, b) || a.ConflictWaitOwnerId == b.Robot.Id && a.ConflictWaitSteps >= DeadlockSteps);
                var bBlockedByA = b.WaitSteps >= DeadlockSteps
                    && (HeldBlocksMotionOf(b, a) || b.ConflictWaitOwnerId == a.Robot.Id && b.ConflictWaitSteps >= DeadlockSteps);

                // 正交路口/巷口交汇互锁感知：两车朝向正交且剩余路径在前瞻范围内相交，
                // 且双方（或一侧严重停滞）停速受阻时，视同互等死锁，及时介入仲裁打破僵局
                var isOrthogonalMeeting = IsOrthogonalCrossing(a.Robot, b.Robot) && WillMeetAtCrossing(a.Robot, b.Robot)
                    && (a.WaitSteps >= DeadlockSteps || b.WaitSteps >= DeadlockSteps)
                    && a.Robot.CurrentSpeed <= EffectiveStallSpeedMetersPerSecond
                    && b.Robot.CurrentSpeed <= EffectiveStallSpeedMetersPerSecond;

                // 单车道相向对顶死锁识别：两车在同一垂直或水平通道内迎面相向（夹角接近 180 度），
                // 且相距在 3 格之内并均处于停顿受阻状态（例如绿车南行 vs 紫车北行），立即视同互等死锁！
                var headDiff = Math.Cos(a.Robot.Snapshot.HeadingRadians - b.Robot.Snapshot.HeadingRadians);
                var isOncomingStandoff = headDiff < -0.8d
                    && (Math.Abs(a.Robot.CurrentCell.Column - b.Robot.CurrentCell.Column) + Math.Abs(a.Robot.CurrentCell.Row - b.Robot.CurrentCell.Row) <= 3)
                    && (a.Robot.CurrentCell.Column == b.Robot.CurrentCell.Column || a.Robot.CurrentCell.Row == b.Robot.CurrentCell.Row)
                    && (a.WaitSteps >= DeadlockSteps || b.WaitSteps >= DeadlockSteps)
                    && a.Robot.CurrentSpeed <= EffectiveStallSpeedMetersPerSecond
                    && b.Robot.CurrentSpeed <= EffectiveStallSpeedMetersPerSecond;

                var mutualWait = aBlockedByB || bBlockedByA || isOrthogonalMeeting || isOncomingStandoff;

                // 饥饿仲裁必须严格限定在两车存在真实空间关联（相距 <= 3 格）或存在占路/等路口依赖的前提下！
                // 严禁单车饥饿导致全场远端毫无关系的正常巡航车辆被无差别拉入仲裁甚至重规划。
                var distCells = Math.Abs(a.Robot.CurrentCell.Column - b.Robot.CurrentCell.Column)
                    + Math.Abs(a.Robot.CurrentCell.Row - b.Robot.CurrentCell.Row);
                var hasInteraction = distCells <= 3
                    || HeldBlocksMotionOf(a, b)
                    || HeldBlocksMotionOf(b, a)
                    || a.ConflictWaitOwnerId == b.Robot.Id
                    || b.ConflictWaitOwnerId == a.Robot.Id;

                var starving = hasInteraction && (
                    (a.WaitSteps >= StarvationSteps || a.WaitTenureSteps >= StarvationSteps)
                    || (b.WaitSteps >= StarvationSteps || b.WaitTenureSteps >= StarvationSteps));

                // 【确定性互等：A 的下一格被 B 占着，且 B 的下一格被 A 占着 —— 立即仲裁】
                //
                // 这是最顽固、也最容易识别的一类死锁：两台车各自被对方挡住，
                // 物理上谁也无法靠「再等一会儿」解开——因为对方<b>同样在等自己</b>。
                //
                // 旧判据要求单侧 WaitSteps ≥150 才进入仲裁，而等待计数会在
                // 「本步未被压住」时被清零。实测 R02/R08 互等期间，
                // R02 的 WaitSteps 反复从 0 涨到 8 又被清（彼此交替判定），
                // 永远攒不到 150 → 仲裁从不触发 → 双双卡死 56 秒。
                //
                // 【判据必须是「方向配对」而不是「reason 里提到对方」】
                // 曾用 LastReason 包含对方编号做单侧判据，结果上游被挡的车
                // 其 reason 里同样带着我方编号，双方互相判成「在等我」，
                // 对称误报把仲裁打成风暴：停车占比 30.9% → 59.7%，仲裁 70 → 225。
                // 方向配对（我下一格是它 且 它下一格是我）天然反对称，不会误报。
                //
                // 【还要加「双方都停着」】方向配对在正常流水里也会成立（两车在同一条
                // 走廊上接近、各持对方的下一格），若不加闸，仲裁会在车还在正常行进时
                // 就把 WaitSteps 清零，等待资历永远累计不起来——实测「预约冲突按等待
                // 资历授权」直接失败（应观察到争抢期的等待资历累计）。
                // 互锁的定义本来就是「谁都动不了」，双方静止是它的一部分，不是额外条件。
                var deadlockPair = IsNextCellHeldBy(a, b) && IsNextCellHeldBy(b, a)
                    && a.Robot.CurrentSpeed <= EffectiveStallSpeedMetersPerSecond
                    && b.Robot.CurrentSpeed <= EffectiveStallSpeedMetersPerSecond;

                if (!mutualWait && !starving && !deadlockPair)
                {
                    continue;
                }

                // 已到达终点的车辆已完成任务退出冲突，不参与死锁倒车
                if (a.Robot.Arrived || b.Robot.Arrived)
                {
                    continue;
                }

                // 动态优先级裁决：等待时长、运动状态、停车成本、是否已进冲突区、
                // 拥堵影响与公平性共同决定谁让。编号只在分值完全相等时破例。
                //
                // 【工位出口离场绝对优先原则】
                // 解决后车在工位中心出生后因等待 150 步、凭借高饥饿分把正在 ExitCell 转弯离场的前车逆向逼停的死锁：
                // 前车已经在出口格面向主路离场，工位是单向死胡同，前车倒无可退；
                // 无论工位内的后车等了多久，都必须让工位门口的前车先走，后车绝对不能作为 winner 逼停前车！
                TrafficAgent yielder;
                TrafficAgent winner;

                if (IsWorkstationExitPair(a, b, out var exitingLeader, out var waitingInStation))
                {
                    yielder = waitingInStation;
                    winner = exitingLeader;
                }
                else
                {
                    // 优先让步判据：后方具备退让空间的车辆优先让步，身后被他车顶死的绝对不当让步方！
                    // 彻底解决「绿车身后被蓝车顶死却被迫当让步方、紫车身后空旷却因赢家从不倒车」的死穴
                    var rearA = HasRearRetreatRoom(a);
                    var rearB = HasRearRetreatRoom(b);

                    if (rearA != rearB)
                    {
                        yielder = rearA ? a : b;
                        winner = rearA ? b : a;
                    }
                    else
                    {
                        var roomA = HasLateralBypassRoom(a);
                        var roomB = HasLateralBypassRoom(b);

                        if (roomA != roomB)
                        {
                            yielder = roomA ? a : b;
                            winner = roomA ? b : a;
                        }
                        else
                        {
                            yielder = PriorityCalculator.DecideYielder(
                                a, PriorityInputOf(a), b, PriorityInputOf(b));
                            winner = ReferenceEquals(yielder, a) ? b : a;
                        }
                    }
                }

                if (yielder.YieldCooldownSteps > 0)
                {
                    continue;
                }

                // 【对向错车：一方绕开、一方让到对方走完】
                //
                // 与分级让行（停让→绕路→后退）的分工：对向分支<b>只接力不抢管</b>。
                // 仅当 yielder 确实有横向空地可绕时，才开启对向让行；
                // 若双方均无横向空地（单格长廊深处），交还分级让行快速升级为后退。
                yielder.YieldCooldownSteps = YieldSteps;
                yielder.WaitSteps = 0;
                yielder.WaitTenureSteps = 0;

                // 胜出方即时唤醒：彻底清空胜出方的残留冷却、等待锁与计数，确保对方让出道路后胜出方能立即起步驶离！
                winner.WaitSteps = 0;
                winner.WaitTenureSteps = 0;
                winner.YieldCooldownSteps = 0;
                winner.ConflictYieldCooldownSteps = 0;
                winner.WaitRetreatOpponentId = 0;

                // 让行分级：对于确定性死锁（如相向对顶、下一格互占互锁），物理上绝不可能靠“原地等对方先走”解开，
                // 此时直接跳过一级纯停让，立即进入第 2 级换道重规划或第 3 级倒车，彻底消除原地发呆延迟！
                var isDeterministicDeadlock = deadlockPair || isOncomingStandoff;
                ApplyGradedYield(yielder, winner.Robot.Id, "互等/饥饿仲裁", skipInitialPause: isDeterministicDeadlock);

                if (MetricsEnabled)
                {
                    Metrics.OnArbitration();
                }
            }
        }

        ArbitrateWaitCycles();
    }

    /// <summary>
    /// <paramref name="waiter"/> 的<b>下一格</b>此刻是否被 <paramref name="other"/> 占着。
    /// <para>
    /// 这是死锁的方向配对判据：<c>IsNextCellHeldBy(a,b) &amp;&amp; IsNextCellHeldBy(b,a)</c>
    /// 即为「我过不去是因为你、你过不去是因为我」。它天然反对称，
    /// 不会像 reason 匹配那样双方同时误报。
    /// </para>
    /// <para>
    /// 两种占法都算：对方<b>车体物理占着</b>那一格，或对方<b>持有</b>那一格的段授权。
    /// 只看物理占用会漏掉「双方都等在段门口、谁都没进去」这一种——
    /// 那正是段化之后最典型的互锁形态。
    /// </para>
    /// </summary>
    private bool IsNextCellHeldBy(TrafficAgent waiter, TrafficAgent other)
    {
        if (NextCellOf(waiter.Robot) is not { } nextCell)
        {
            return false;
        }

        if (IsCellOccupiedBy(nextCell, other.Robot))
        {
            return true;
        }

        foreach (var entry in _spaceTime.Of(nextCell))
        {
            if (entry.IsHeld && entry.RobotId == other.Robot.Id)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// 车<b>下一步要进的格</b>：优先取当前段内「当前格之后的第一格」，
    /// 没有段或已到段尾时退回本步前瞻位姿的第一格。
    /// <para>
    /// <b>为什么不能只看段：</b>段可能恰好结束在当前格（<c>Cells</c> 里当前格就是最后一格），
    /// 此时「段内下一格」并不存在，但车确实要往某个方向走。
    /// 只用段判据会把这类车一律当作「没有下一格」，方向配对恒不成立。
    /// </para>
    /// </summary>
    private GridPoint? NextCellOf(IRobot robot)
    {
        var current = robot.CurrentCell;

        if (robot.CurrentSegment is { Cells.Count: > 0 } segment)
        {
            for (var i = 0; i < segment.Cells.Count - 1; i++)
            {
                if (segment.Cells[i] == current)
                {
                    return segment.Cells[i + 1];
                }
            }

            // 当前格不在段内（或已是段尾）：段首在车前方时就用它。
            if (segment.Cells[0] != current)
            {
                return segment.Cells[0];
            }
        }

        foreach (var pose in PosesOf(robot))
        {
            var cell = GridCellGeometry.CellAt(pose.X, pose.Y, _grid.CellMeters);
            if (cell != current)
            {
                return cell;
            }
        }

        return null;
    }

    /// <summary>
    /// <paramref name="cell"/> 此刻是否被 <paramref name="robot"/> 的车体压着。
    /// <para>
    /// 用车体采样点判而不是只比 <c>CurrentCell</c>：车身跨两格时，
    /// 「当前格」只是车心所在的那一格，车头已经压进下一格了。
    /// 只比格号会把这种真实占用判成没占用。
    /// </para>
    /// </summary>
    private bool IsCellOccupiedBy(GridPoint cell, IRobot robot)
    {
        if (robot.CurrentCell == cell)
        {
            return true;
        }

        var body = _occupancy.OccupantOf(cell, robot.Id);
        return body == robot.Id;
    }

    /// <summary>
    /// <paramref name="waiter"/> 的前进方向是否被 <paramref name="other"/> 挡住。
    /// <para>
    /// <b>判据取「下一格」而不是整段：</b>仲裁关心的是「这一步过不去是因为谁」。
    /// 段是授权单位，但判定互等时用整段会过度敏感——对方的段覆盖很长的走廊，
    /// 只要我的段和它有任意交集就算被挡，会把大量并非真互等的情况误判。
    /// </para>
    /// <para>
    /// 两种挡法都算：对方<b>物理占着</b>我下一格（车体在那里），
    /// 或对方<b>持有</b>我下一格（段授权承诺）。后者是段化后新增的情形。
    /// </para>
    /// </summary>
    private bool HeldBlocksMotionOf(TrafficAgent waiter, TrafficAgent other)
    {
        var robot = waiter.Robot;
        if (robot.CurrentSegment is not { } segment || segment.Cells.Count == 0)
        {
            return false;
        }

        // 下一格 = 段内「当前所在格之后的第一格」。
        //
        // 【不能固定取 Cells[0] 或 Cells[1]】车通常停在段中间，
        // 此时 Cells[0] 是段起点（在车身后方），拿它判「被谁挡住」永远判不到。
        // 实测：R01 在 seg=2 中途等 476 步，互等却一次都没触发，正是这个原因。
        var current = robot.CurrentCell;
        var nextCell = segment.Cells[^1];
        for (var i = 0; i < segment.Cells.Count - 1; i++)
        {
            if (segment.Cells[i] == current)
            {
                nextCell = segment.Cells[i + 1];
                break;
            }
        }

        if (nextCell == current)
        {
            return false;
        }

        if (other.Robot.CurrentCell == nextCell)
        {
            return true;
        }

        if (_occupancy.OccupantOf(nextCell, robot.Id) == other.Robot.Id)
        {
            return true;
        }

        foreach (var entry in _spaceTime.Of(nextCell))
        {
            if (entry.IsHeld && entry.RobotId == other.Robot.Id)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// 两车是否<b>对向顶在同一条路上</b>：朝向相反、各在对方车头前方，
    /// 且前进路线确实重叠（任一方要去对方当前格，或双方要去同一格）。
    /// <para>
    /// <b>为什么「路线重叠」这一条不能省（实测踩过）：</b>只看朝向相反 + 各在对方车前，
    /// 会把开阔地图上「各自擦身而过」的普通对向行驶也算进来，于是给其中一方挂上
    /// 320 步长停让——两台车在空地上互相干等，谁都走不动。
    /// 这类误判的影响是全域性的，不是偶发：整库用例里专跑开阔地图的那几条
    /// 会直接超时（「60 秒内 R01 应完成过任务」）。
    /// </para>
    /// <para>
    /// 真正需要对向错车的情形是：双方的前进路线指向同一格/彼此的下一格，
    /// 谁先动都会撞。这才值得付出长停让的代价。
    /// </para>
    /// </summary>
    private bool IsOncomingStandoff(TrafficAgent a, TrafficAgent b)
    {
        var headingA = a.Robot.Snapshot.HeadingRadians;
        var headingB = b.Robot.Snapshot.HeadingRadians;

        // 朝向必须明显相反（夹角 > 120°）
        if (Math.Cos(headingA - headingB) > -0.5d)
        {
            return false;
        }

        // 各自在对方车头前方
        var aToBx = b.Robot.Snapshot.XMeters - a.Robot.Snapshot.XMeters;
        var aToBy = b.Robot.Snapshot.YMeters - a.Robot.Snapshot.YMeters;
        var forwardA = (aToBx * Math.Cos(headingA)) + (aToBy * Math.Sin(headingA));
        var forwardB = (-aToBx * Math.Cos(headingB)) + (-aToBy * Math.Sin(headingB));

        if (forwardA <= 0d || forwardB <= 0d)
        {
            return false;
        }

        // 【前进路线必须真的冲突，且已经贴近】
        //
        // 相向车对「下一格」永远不会相等（各走各的方向），所以判据不能是格号相等。
        // 真正的冲突形态是：它就在我正前方的行车线上、而且<b>已经近到无法靠正常限速化解</b>。
        // 用「沿车头方向的投影距离」+「横向偏移」两个量表达：
        //   · 纵向 0.5~2 格：真的顶住了（两车车身加边距约 1.3 格，2 格留半格余量）；
        //   · 横向同车道以内：对向错车正是这种共线情形。
        //
        // 【范围必须紧（实测踩过）】曾放宽到 3 格，正常流水里大量「即将交错」的车对
        // 被判成对向顶牛，于是各自挂上让行——8 车 120 s 的 stopped 从 12.7% 抬到 23.7%，
        // retreat 4→8、replan 18→25。收到 1.5 格又太窄，真实顶牛（车心距约 1.33 格）
        // 触不到，相向场景 60 s 不通过。2 格是两者之间的实测折中。
        var dx = b.Robot.Snapshot.XMeters - a.Robot.Snapshot.XMeters;
        var dy = b.Robot.Snapshot.YMeters - a.Robot.Snapshot.YMeters;
        var alongA = (dx * Math.Cos(headingA)) + (dy * Math.Sin(headingA));
        var lateralA = Math.Abs((-dx * Math.Sin(headingA)) + (dy * Math.Cos(headingA)));

        var laneLimit = a.Robot.PhysicalSpec.HalfWidthMeters
            + b.Robot.PhysicalSpec.HalfWidthMeters
            + a.Robot.PhysicalSpec.SafetyMarginMeters
            + b.Robot.PhysicalSpec.SafetyMarginMeters;

        return lateralA <= laneLimit
            && alongA >= _grid.CellMeters * 0.5d
            && alongA <= _grid.CellMeters * 2d;
    }

    /// <summary>
    /// 车当前格的两侧（垂直车头方向）是否存在可通行的横向空地，即用户所说的「左右空地」。
    /// <para>
    /// 这是死锁仲裁避让优先级的核心物理依据：一车无横向空地就判断另外车。
    /// 有横向空地的车优先承担避让绕行；全无空地时才触发后退。
    /// </para>
    /// </summary>
    private bool HasLateralBypassRoom(TrafficAgent agent)
    {
        var cell = agent.Robot.CurrentCell;
        var dir = Robot.DirectionFromRadians(agent.Robot.Snapshot.HeadingRadians);

        // 前进方向向量 (dx, dy)
        var (dx, dy) = dir switch
        {
            GridDirection.East => (1, 0),
            GridDirection.West => (-1, 0),
            GridDirection.North => (0, -1),
            _ => (0, 1),
        };

        // 垂直侧向向量 (-dy, dx) 与 (dy, -dx)
        Span<GridPoint> sides = stackalloc GridPoint[2];
        sides[0] = new GridPoint(cell.Column - dy, cell.Row + dx);
        sides[1] = new GridPoint(cell.Column + dy, cell.Row - dx);

        foreach (var side in sides)
        {
            if (side.Column < 0 || side.Column >= _grid.Columns || side.Row < 0 || side.Row >= _grid.Rows)
            {
                continue;
            }

            if (_map is not null && _map.IsBlocked(side))
            {
                continue;
            }

            if (_occupancy.OccupantOf(side, agent.Robot.Id) != 0)
            {
                continue;
            }

            return true;
        }

        return false;
    }

    /// <summary>
    /// 车当前格的身后一格是否存在可供让行后退的物理空间。
    /// 若身后为地图边界、静态障碍物或被他车物理占据，则该车无法执行后退让行。
    /// </summary>
    private bool HasRearRetreatRoom(TrafficAgent agent)
    {
        var cell = agent.Robot.CurrentCell;
        var dir = Robot.DirectionFromRadians(agent.Robot.Snapshot.HeadingRadians);

        // 前进方向的反方向向量
        var (dx, dy) = dir switch
        {
            GridDirection.East => (-1, 0),
            GridDirection.West => (1, 0),
            GridDirection.North => (0, 1),
            _ => (0, -1),
        };

        var rearCell = new GridPoint(cell.Column + dx, cell.Row + dy);
        if (rearCell.Column < 0 || rearCell.Column >= _grid.Columns || rearCell.Row < 0 || rearCell.Row >= _grid.Rows)
        {
            return false;
        }

        if (_map is not null && _map.IsBlocked(rearCell))
        {
            return false;
        }

        if (_occupancy.OccupantOf(rearCell, agent.Robot.Id) != 0)
        {
            return false;
        }

        return true;
    }

    /// <summary>
    /// 判断两车是否构成「工位出口前车 vs 工位内部后车」结构。
    /// 前车已经在 ExitCell 上离场，后车在工位内部（CenterCell 等）准备驶出。
    /// 无论后车等待多久，出口前车均拥有绝对离场优先权，后车必须让前车先走。
    /// </summary>
    private static bool IsWorkstationExitPair(
        TrafficAgent a,
        TrafficAgent b,
        out TrafficAgent exitingLeader,
        out TrafficAgent waitingInStation)
    {
        exitingLeader = null!;
        waitingInStation = null!;

        foreach (var ws in WarehouseLayout.Workstations)
        {
            if (a.Robot.CurrentCell == ws.ExitCell && ws.Contains(b.Robot.CurrentCell))
            {
                exitingLeader = a;
                waitingInStation = b;
                return true;
            }

            if (b.Robot.CurrentCell == ws.ExitCell && ws.Contains(a.Robot.CurrentCell))
            {
                exitingLeader = b;
                waitingInStation = a;
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// 对向让行期间：<paramref name="opponent"/> 是否<b>仍然挡在</b> <paramref name="yielder"/> 的车头前方。
    /// <para>
    /// 这是对向让行的<b>唯一终止判据</b>。返回 false 即表示「错车已完成」，让行方可以恢复行驶。
    /// </para>
    /// <para>
    /// <b>为什么不用步数计时：</b>对向顶牛期间几何条件每步都成立，
    /// 固定步数窗口的终止与「对方是否真的走开」毫无关系。实测固定 320 步的结果是
    /// 触发率 96.1%、双方 60 s 内都没到达——每轮判定都把窗口续上，「让」永远结束不了。
    /// 而「它还在不在我前面」这个事实单调变化：对方一旦转弯、绕开或驶离就立刻为 false，
    /// 窗口长度自动等于实际错车时间。
    /// </para>
    /// <para>
    /// 三个解除条件（任一成立即视为已让开）：
    /// 纵向不再在车头前方（对方已越过去或退开）、横向已错开车道、纵向已拉开超过 3 格。
    /// </para>
    /// </summary>
    private bool IsStillBlockingOncoming(TrafficAgent yielder, TrafficAgent opponent)
    {
        var heading = yielder.Robot.Snapshot.HeadingRadians;
        var dx = opponent.Robot.Snapshot.XMeters - yielder.Robot.Snapshot.XMeters;
        var dy = opponent.Robot.Snapshot.YMeters - yielder.Robot.Snapshot.YMeters;

        var along = (dx * Math.Cos(heading)) + (dy * Math.Sin(heading));
        var lateral = Math.Abs((-dx * Math.Sin(heading)) + (dy * Math.Cos(heading)));

        // 纵向已不在前方（含对方已越过我）：错车完成。
        if (along <= 0d)
        {
            return false;
        }

        // 纵向已拉开过一个错车尺度：它已经过去了。
        if (along > _grid.CellMeters * 3d)
        {
            return false;
        }

        // 横向已错开车道：它已经绕到旁边去了。
        var laneLimit = yielder.Robot.PhysicalSpec.HalfWidthMeters
            + opponent.Robot.PhysicalSpec.HalfWidthMeters
            + yielder.Robot.PhysicalSpec.SafetyMarginMeters
            + opponent.Robot.PhysicalSpec.SafetyMarginMeters;

        return lateral <= laneLimit;
    }

    /// <summary>
    /// <paramref name="follower"/> 是否正<b>同向跟</b>在 <paramref name="leader"/> 后面。
    /// <para>
    /// 判据：朝向基本一致、对方在正前方 0.5~3.5 格、横向偏移不超过半车宽 + 安全边距。
    /// </para>
    /// <para>
    /// <b>朝向容差必须收紧到 cos ≥ 0.9（约 25°），不能放宽到 0.5（60°）（实测踩过）：</b>
    /// 本判据一旦成立，调用方会<b>跳过该车的全部几何判据</b>直接放行。
    /// 60° 容差下，正交汇的两台车（夹角 90° 时 cos=0）本不该命中，但 45°~60° 的
    /// 斜向接近会命中——那种情形下两车车体正在互相侵入，跳过判据的后果是
    /// 真实碰撞（实测 R01(10.242,8.525) × R02(10.725,8.525)，相距 0.483 m，
    /// 小于车长 0.3356 m + 双方边距，第三条用例同时报同一坐标）。
    /// 同向跟车在几何上是「几乎共线」的，25° 已足够宽容。
    /// </para>
    /// </summary>
    private bool IsSameDirectionFollower(TrafficAgent follower, TrafficAgent leader)
    {
        var myHeading = follower.Robot.Snapshot.HeadingRadians;
        var otherHeading = leader.Robot.Snapshot.HeadingRadians;
        if (Math.Cos(myHeading - otherHeading) < 0.9d)
        {
            return false;
        }

        var dx = leader.Robot.Snapshot.XMeters - follower.Robot.Snapshot.XMeters;
        var dy = leader.Robot.Snapshot.YMeters - follower.Robot.Snapshot.YMeters;

        var along = (dx * Math.Cos(myHeading)) + (dy * Math.Sin(myHeading));
        if (along <= 0d)
        {
            return false;
        }

        var lateral = Math.Abs((-dx * Math.Sin(myHeading)) + (dy * Math.Cos(myHeading)));

        // 横向容差取半车宽 + 边距：再宽就不是「跟在同一车道」，而是并排/斜交，
        // 那种情形必须走完整几何判据。
        var lateralLimit = follower.Robot.PhysicalSpec.HalfWidthMeters
            + leader.Robot.PhysicalSpec.SafetyMarginMeters
            + follower.Robot.PhysicalSpec.SafetyMarginMeters;

        if (lateral > lateralLimit)
        {
            return false;
        }

        return along >= _grid.CellMeters * 0.5d && along <= _grid.CellMeters * 3.5d;
    }

    /// <summary>
    /// 判断两台申请重规划的智能体是否处于相互冲突中。
    /// </summary>
    private bool AreInConflict(TrafficAgent a, TrafficAgent b)
    {
        if (HeldBlocksMotionOf(a, b) || HeldBlocksMotionOf(b, a))
        {
            return true;
        }

        if (a.LastReason?.Contains($"R{b.Robot.Id:00}") == true ||
            b.LastReason?.Contains($"R{a.Robot.Id:00}") == true)
        {
            return true;
        }

        var ca = a.Robot.CurrentCell;
        var cb = b.Robot.CurrentCell;
        if (Math.Abs(ca.Column - cb.Column) + Math.Abs(ca.Row - cb.Row) <= 3)
        {
            return true;
        }

        return false;
    }

    private TrafficAgent? FindAgent(int robotId)
    {
        for (var i = 0; i < _agents.Count; i++)
        {
            if (_agents[i].Robot.Id == robotId)
            {
                return _agents[i];
            }
        }

        return null;
    }

    /// <summary>
    /// 判断两台车是否构成<b>路口交叉冲突</b>：车头朝向垂直正交。
    /// <para>
    /// <b>为什么不在这里追加「共享冲突格」判据（实测结论）：</b>
    /// 曾试过要求双方「当前段 + 下一段」格集合相交才算交叉。
    /// 结果是 <c>TrafficCoordinationTests.四车随机跑</c> 出现真实车体碰撞
    /// （R01 @ (6.997,14.025) × R02 @ (7.425,14.025)），另有两条例路口/重规划用例失败。
    /// </para>
    /// <para>
    /// 原因：本判据的真正用途是<b>放宽</b>——<c>if (isCrossing &amp;&amp; !isYielder) continue;</c>
    /// 让胜出方跳过冲突限速直接通过。一旦把判据收紧，
    /// 「本应被跳过」的冲突重新生效，两车同时被限速；
    /// 而排队/让行逻辑又各自判对方该让，场面比放宽前更糟，最终靠几何硬校验兜底时已经贴上了。
    /// </para>
    /// <para>
    /// 因此交叉判据保持最小口径（只看朝向）。要减少误判带来的乱让行，
    /// 应在<b>裁剪优先级输入</b>（见 <c>PriorityInputOf</c>）或准入层处理，
    /// 不能动这条「放宽开关」的语义。
    /// </para>
    /// </summary>
    private static bool IsOrthogonalCrossing(IRobot a, IRobot b)
    {
        var dirA = Robot.DirectionFromRadians(a.Snapshot.HeadingRadians);
        var dirB = Robot.DirectionFromRadians(b.Snapshot.HeadingRadians);

        return (dirA is GridDirection.East or GridDirection.West && dirB is GridDirection.North or GridDirection.South)
            || (dirA is GridDirection.North or GridDirection.South && dirB is GridDirection.East or GridDirection.West);
    }

    /// <summary>
    /// 路口路权裁决：<b>先到者优先</b>，返回本车是否为让步方。
    /// <para>
    /// <b>为什么必须与通用优先级分开：</b>通用评分含速度、拥堵等随时间抖动的项，
    /// 用它裁决路口会让「谁先走」在相邻步翻转，双方各自在不同步里当让步方，
    /// 结果一起减速、一起停（实测路口双方最低速 0.004 / 0.160 m/s）。
    /// 路口是纯几何问题：谁的车头离交汇点更近，谁就先通过——这个量单调变化、
    /// 不会来回翻转，因此能把「一方停、一方全速过」稳定执行完。
    /// </para>
    /// <para>
    /// <b>平局用编号：</b>距离完全相同时按编号小者优先，保证确定性与可复现。
    /// </para>
    /// </summary>
    private bool IsCrossingYielder(IRobot self, IRobot other)
    {
        var myDistance = DistanceToCrossing(self, other);
        var theirDistance = DistanceToCrossing(other, self);

        // 距离相等（含双方都算不出）：按编号破平局，编号大者让行。
        if (Math.Abs(myDistance - theirDistance) < 1e-6d)
        {
            return self.Id > other.Id;
        }

        return myDistance > theirDistance;
    }

    /// <summary>
    /// 本车到「与对方路径交汇点」的弧长距离（米）。
    /// <para>
    /// 找不到交汇点（例如对方路径缺失）时返回一个很大的有限值，
    /// 让对方优先——保守选择，不放宽自己在未知情形下的路权。
    /// </para>
    /// </summary>
    private double DistanceToCrossing(IRobot self, IRobot other)
    {
        const double Unreachable = 1e6d;

        var myCells = RemainingPathCells(self);
        var theirCells = new HashSet<GridPoint>(RemainingPathCells(other));
        if (myCells.Count == 0 || theirCells.Count == 0)
        {
            return Unreachable;
        }

        // RemainingPathCells 是按顺序展开的格序列，索引×格宽近似弧长：
        // 段内格是连续采样，误差不超过一格，用于比较「谁更近」完全够用。
        for (var i = 0; i < myCells.Count; i++)
        {
            if (theirCells.Contains(myCells[i]))
            {
                return i * _grid.CellMeters;
            }
        }

        return Unreachable;
    }

    /// <summary>
    /// 判定两车是否真的会在<b>同一路口</b>相遇（而非仅朝向垂直）。
    /// <para>
    /// <b>为什么必须补充这个判据：</b>旧实现只有 <see cref="IsOrthogonalCrossing"/>，
    /// 它只看朝向是否垂直。实测「相距 14 格的两台车正交行驶」也会被当成路口冲突，
    /// 于是 <c>isCrossing &amp;&amp; !isYielder → continue</c> 这条<b>放宽</b>规则
    /// 会对完全无关的车对生效，路权裁决彻底失真。
    /// </para>
    /// <para>
    /// <b>【不能用预测位姿判断，必须用剩余路径】</b>早先这里用 <see cref="PosesOf"/> 的位姿落格，
    /// 而预测视野是 <c>HorizonSeconds × 当前速度</c>——车刚起步（0.3~0.75 m/s）时视野只有
    /// 2~3 格，根本够不到 4~6 格外的路口交汇点，于是 <c>isCrossing</c> 恒为 false，
    /// 路权裁决整个失效（实测路口双方最低速 0.015 / 0.135 m/s，双双停死）。
    /// 改用<b>剩余路径的格序列</b>：它与速度无关，只要两车路径在几何上确实交汇，
    /// 无论当前多慢都能判出来。这才是「路口」的空间定义。
    /// </para>
    /// </summary>
    private bool WillMeetAtCrossing(IRobot a, IRobot b)
    {
        var cellsA = RemainingPathCells(a);
        var cellsB = RemainingPathCells(b);
        if (cellsA.Count == 0 || cellsB.Count == 0)
        {
            return false;
        }

        var setB = new HashSet<GridPoint>();
        foreach (var cell in cellsB.Take(CrossingScanCells))
        {
            setB.Add(cell);
        }

        foreach (var cell in cellsA.Take(CrossingScanCells))
        {
            if (setB.Contains(cell))
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// <b>动态冲突点检测</b>：算出本步「有多台车想在相近时刻进入」的格，并指定持有者。
    /// <para>
    /// <b>算法（三遍）：</b>
    /// </para>
    /// <list type="number">
    ///   <item>每台车沿预测轨迹落格，记录<b>首次进入该格的时刻</b>；</item>
    ///   <item>同一格被 ≥2 台车覆盖即标记为冲突点；</item>
    ///   <item>冲突点的持有者 = 到达时刻最早者（平局比编号小），其余车辆必须在其前停等。</item>
    /// </list>
    /// <para>
    /// <b>为什么用「首次进入时刻」而不是「是否经过」：</b>两车先后经过同一格（相隔几秒）
    /// 是完全正常的跟车与流水，不该互相阻塞。只有当两者的到达时刻接近到可能撞上，
    /// 那一格在本步才真的是路口。时间接近判据用 <see cref="ConflictWindowSeconds"/>。
    /// </para>
    /// <para>
    /// <b>为什么持有者取「最早到达」：</b>这与人的直觉一致，也天然单调——车越接近格子，
    /// 该量越小，不会在相邻步之间来回翻转（用优先级评分会导致双方轮流让行、双双停死）。
    /// </para>
    /// </summary>
    private void RebuildDynamicConflicts(TrafficAgent[] snapshot)
    {
        _dynamicConflictOwner.Clear();
        _conflictStalledOwners.Clear();
        _conflictWaitersByOwner.Clear();

        // 优先级分值每步只算一次：路口裁定要与互等仲裁共用同一个口径，
        // 也必须避免同一台车在同一步里被重组多次输入（每次含几何采样）。
        _stepScores.Clear();
        foreach (var agent in snapshot)
        {
            if (agent.Robot.IsStopped || agent.Robot.Arrived)
            {
                continue;
            }

            _stepScores[agent.Robot.Id] = PriorityCalculator.Score(PriorityInputOf(agent));
        }

        // ① 收集：格 → (到达时刻, 车号) 列表。只统计非停止、有预测轨迹的车。
        var arrivals = new Dictionary<GridPoint, List<(double Time, int RobotId)>>();
        var currentCells = new Dictionary<int, GridPoint>();
        var headings = new Dictionary<int, double>();

        foreach (var agent in snapshot)
        {
            var robot = agent.Robot;
            if (robot.IsStopped || robot.Arrived)
            {
                continue;
            }

            var timed = TimedPosesOf(robot);
            if (timed.Count == 0)
            {
                continue;
            }

            // 当前格也算：车已经压在这里，别人要进来必须等它走。
            var currentCell = robot.CurrentCell;
            currentCells[robot.Id] = currentCell;
            headings[robot.Id] = robot.Snapshot.HeadingRadians;
            AddArrival(arrivals, currentCell, 0d, robot.Id);

            var lastCell = currentCell;
            foreach (var pose in timed)
            {
                var cell = GridCellGeometry.CellAt(pose.XMeters, pose.YMeters, _grid.CellMeters);
                if (cell == lastCell)
                {
                    continue;
                }

                AddArrival(arrivals, cell, pose.TimeSeconds, robot.Id);
                lastCell = cell;
            }
        }

        var nextLeases = new Dictionary<GridPoint, ConflictLease>();

        // ②③ 找冲突点并定持有者。
        foreach (var (cell, list) in arrivals)
        {
            if (list.Count < 2)
            {
                continue;
            }

            // 只有「存在时刻差 ≤ 窗口」的两车才算真冲突；否则只是先后流水，放行不干预。
            // 排序后只需比较「次早」与「最早」：如果连最接近的一对都错开窗口，
            // 后面的差距更大，不可能构成冲突。
            list.Sort((a, b) => a.Time != b.Time ? a.Time.CompareTo(b.Time) : a.RobotId.CompareTo(b.RobotId));

            if (list[1].Time - list[0].Time > ConflictWindowSeconds)
            {
                continue;
            }

            // 只有「与最早到达者时刻接近」且<b>不是相向</b>的车才是真争用者。
            //
            // 【为什么相向必须排除】相向错车里「等待者」就站在持有者的前进路径上——
            // 给持有者豁免协商等于允许它直接撞上去，而单格宽通道又根本没有
            // 「路口外可停的位置」。这类场景的唯一正解是段授权 + 让行/后退分级升级，
            // 路口租约在这里是有害的（实测 3 条窄通道相向用例全部死锁）。
            var competitors = new List<int>(list.Count);
            foreach (var (time, id) in list)
            {
                if (time - list[0].Time > ConflictTieSeconds)
                {
                    break;
                }

                if (id != list[0].RobotId
                    && headings.TryGetValue(id, out var heading)
                    && headings.TryGetValue(list[0].RobotId, out var leadHeading)
                    && Math.Cos(heading - leadHeading) < -0.3d)
                {
                    continue;
                }

                competitors.Add(id);
            }

            if (competitors.Count < 2)
            {
                continue;
            }

            var ownerId = ElectConflictOwner(cell, competitors, currentCells, nextLeases, snapshot);
            if (ownerId == 0)
            {
                continue;
            }

            _dynamicConflictOwner[cell] = ownerId;

            // 其余争用者都是「等这个持有者」的车，供 Evaluate 做精准豁免。
            if (!_conflictWaitersByOwner.TryGetValue(ownerId, out var waiters))
            {
                _conflictWaitersByOwner[ownerId] = waiters = new HashSet<int>();
            }

            foreach (var id in competitors)
            {
                if (id != ownerId)
                {
                    waiters.Add(id);
                }
            }
        }

        // ④ 清理不再存在的租约（该格本步已无争用，或争用者都走光了）。
        var stale = new List<GridPoint>();
        foreach (var cell in _conflictLeases.Keys)
        {
            if (!nextLeases.ContainsKey(cell))
            {
                stale.Add(cell);
            }
        }

        foreach (var cell in stale)
        {
            _conflictLeases.Remove(cell);
        }

        foreach (var (cell, lease) in nextLeases)
        {
            _conflictLeases[cell] = lease;
        }
    }

    /// <summary>
    /// 为一条冲突格选出持有者。<b>三个层次的判据依次生效：</b>
    /// <list type="number">
    ///   <item><b>租约粘滞</b>：上一步的持有者只要仍在争用者集合里且未失能，就继续持有——</item>
    ///   <item><b>动态优先级</b>：没有可用租约（首次争用或原持有者已离开）时，
    ///         取动态优先级分值最高者；这正好覆盖「两车几乎同时到达」的并列情形；</item>
    ///   <item><b>失能撤销</b>：原持有者连续 <see cref="ConflictOwnerStallSteps"/> 步
    ///         没能走出一格，撤销其路权并在剩余争用者中重选。</item>
    /// </list>
    /// <para>
    /// 返回 0 表示本格本步不该有持有者：争用者全被淘汰（只剩失能者自己），
    /// 此时该格恢复为普通通道，谁也不必等——这就是「持有者卡住时路口自动解开」。
    /// </para>
    /// </summary>
    private int ElectConflictOwner(
        GridPoint cell,
        List<int> competitors,
        Dictionary<int, GridPoint> currentCells,
        Dictionary<GridPoint, ConflictLease> nextLeases,
        TrafficAgent[] snapshot)
    {
        // ── ⓪ 段授权优先：该格已被某台争用者 Held，它就是持有者 ──
        //
        // 【这是 90° 夹角互锁的根因修复】段授权是<b>跨步承诺</b>——「这段路已经划给你了」，
        // 其他车在 Evaluate 的 ⑤「时段被预约」分支里会因此停等。而动态冲突点是
        // <b>每步重算</b>的当下裁决。两者若不一致，同一对车会各自遵守一条：
        //
        //   实测现场（对角邻格 · 东×南，双方同时零速 559 步）：
        //     R01 reason=「路口等待 R02」  ← 冲突点说 R02 持有
        //     R02 reason=「时段被 R01 预约」← 预约表说 R01 持有
        //   于是 R01 等 R02、R02 等 R01，永久死锁，且两边的 reason 都"有道理"。
        //
        // 裁定的级别必须明确：Held 是已经发出去的承诺，撤销它要付「撕毁授权」的代价；
        // 动态冲突点只是本步的观测。**承诺优先于观测**，否则每次重算都可能推翻承诺，
        // 系统就永远收敛不了。
        foreach (var entry in _spaceTime.Of(cell))
        {
            if (!entry.IsHeld || !competitors.Contains(entry.RobotId))
            {
                continue;
            }

            if (!currentCells.TryGetValue(entry.RobotId, out var heldCell))
            {
                continue;
            }

            // 【承诺优先，但不是无条件优先】Held 持有者仍必须"真能走过去"。
            //
            // 三车环实测：R1 Held 住 (16,15)、R2 等它；R1 自己又被 R3 挡住走不动。
            // 若无条件认 Held 持有者，环内的车会被永久钉死，等待图环检测失去作用
            // （实测「三车循环等待被环检测解开」失败）。
            // 因此在环里自锁的持有者必须失去优先权，交回给后面的滞留/优先级裁定。
            var holder = FindAgent(entry.RobotId);
            if (holder is null || !CanReachJunction(holder, cell))
            {
                continue;
            }

            var priorStall = _conflictLeases.TryGetValue(cell, out var prior)
                && prior.OwnerId == entry.RobotId
                && prior.OwnerCell == heldCell
                    ? prior.StallSteps
                    : 0;

            if (priorStall >= ConflictOwnerStallSteps)
            {
                _conflictStalledOwners.Add((cell, entry.RobotId));
                continue;
            }

            nextLeases[cell] = new ConflictLease(entry.RobotId, heldCell, priorStall);
            return entry.RobotId;
        }

        // ── ① 租约粘滞 + 滞留计量 ──
        var stallSteps = 0;
        if (_conflictLeases.TryGetValue(cell, out var existing)
            && competitors.Contains(existing.OwnerId)
            && currentCells.TryGetValue(existing.OwnerId, out var ownerCell))
        {
            // 持有者真的挪动了一格才清零滞留；速度不算证据（限速下会以极低速蠕行）。
            stallSteps = ownerCell == existing.OwnerCell ? existing.StallSteps + 1 : 0;

            if (stallSteps < ConflictOwnerStallSteps)
            {
                nextLeases[cell] = new ConflictLease(existing.OwnerId, ownerCell, stallSteps);
                return existing.OwnerId;
            }

            // 失能：撤销路权，交给 <see cref="ArbitrateConflictHolders"/> 主动退位。
            _conflictStalledOwners.Add((cell, existing.OwnerId));
        }

        // ── ② 在剩余争用者中按动态优先级重选 ──
        //
        // 【候选准入：前进受阻的车不得当选】这是整套机制能否有效的关键前置。
        // 「持有者自己被别的因素卡住 → 其余车死等」是上一版开启后 stopped 由 12.1%
        // 升到 18.4% 的真正原因（accel 3.6% → 11.3%：车拿到路权却走不动）。
        // 事后「滞留 120 步再撤销路权」只能止损，不能避免——它在等待者身上
        // 白赚了 120 步的停车。正确的做法是把「能不能真的开过去」提前到选举里：
        // 一台连自己眼前都过不去的车，本来就不配置持有路权。
        var bestId = 0;
        var bestScore = double.NegativeInfinity;
        var anyEligible = false;
        foreach (var id in competitors)
        {
            // 本步刚被撤销路权的车不再参选：它是让位方，不该自己接回自己的权。
            if (stallSteps > 0 && _conflictStalledOwners.Exists(s => s.OwnerId == id && s.Cell == cell))
            {
                continue;
            }

            // 处于停选冷却的车不参选：它刚被判定失能，需先看到它真的动起来。
            var candidate = FindAgent(id);
            if (candidate is { ConflictYieldCooldownSteps: > 0 })
            {
                continue;
            }

            if (candidate is null || !CanReachJunction(candidate, cell))
            {
                continue;
            }

            anyEligible = true;
            var score = ScoreOf(id, snapshot);
            if (bestId == 0
                || score > bestScore
                || (score == bestScore && id < bestId))
            {
                bestId = id;
                bestScore = score;
            }
        }

        // 【没人够资格 → 本格不设路口】
        // 所有争用者都前进受阻时，指定任何一个持有者都只会让其余车白等。
        // 撤掉租约后该格回到普通通道语义：各车仍受原有物理/时段判据约束，
        // 但不再被「必须等某个持有者」这条硬约束按住。
        if (!anyEligible)
        {
            return 0;
        }

        if (bestId == 0)
        {
            return 0;
        }

        // ── ③ 幸存者不足 2 台则不构成路口 ──
        var remaining = 0;
        foreach (var id in competitors)
        {
            if (!_conflictStalledOwners.Exists(s => s.OwnerId == id && s.Cell == cell))
            {
                remaining++;
            }
        }

        if (remaining < 2)
        {
            return 0;
        }

        if (currentCells.TryGetValue(bestId, out var bestCell))
        {
            nextLeases[cell] = new ConflictLease(bestId, bestCell, 0);
        }

        return bestId;
    }

    /// <summary>
    /// 这台车<b>能不能真的走到</b> <paramref name="target"/> 这一格：沿剩余路径格序列
    /// 逐格检查，直到目标格为止，沿途不得有他车物理压在格上。
    /// <para>
    /// <b>为什么只看「物理压格」而不看预约：</b>预约是预测，每步重排；用它做准入
    /// 会让选举结果随预约次序抖动。物理压格是确定事实——那里真停着一台车，
    /// 本车就确实过不去，等它也没用（它也在等别人）。
    /// </para>
    /// <para>
    /// 目标格不在本车路径上（极端情况下的地图/路径不一致）时返回 false，
    /// 保守地不让它当选，避免持有者把路权拿在手里却根本不去那里。
    /// </para>
    /// </summary>
    private bool CanReachJunction(TrafficAgent candidate, GridPoint target)
    {
        var robot = candidate.Robot;
        var cells = RemainingPathCells(robot);
        if (cells.Count == 0)
        {
            return false;
        }

        foreach (var pathCell in cells)
        {
            if (pathCell == target)
            {
                return true;
            }

            // 目标之前的格上已经有他车物理压着，而目标还没到：本车走不过去。
            // 起点格除外——那是本车自己所在（或刚离开）的位置，不属于「沿途」。
            if (pathCell != robot.CurrentCell && _occupancy.OccupantOf(pathCell, robot.Id) != 0)
            {
                return false;
            }
        }

        return false;
    }

    /// <summary>取本步缓存的优先级分值（缺失时现场组装，保证取值口径一致）。</summary>
    private double ScoreOf(int robotId, TrafficAgent[] snapshot)
    {
        if (_stepScores.TryGetValue(robotId, out var cached))
        {
            return cached;
        }

        foreach (var agent in snapshot)
        {
            if (agent.Robot.Id != robotId)
            {
                continue;
            }

            var score = PriorityCalculator.Score(PriorityInputOf(agent));
            _stepScores[robotId] = score;
            return score;
        }

        return 0d;
    }

    /// <summary>
    /// <paramref name="otherId"/> 本步是否正在等「我持有的路口」。
    /// <para>
    /// 这是持有者豁免的<b>唯一</b>适用范围：对等待者免于协商，对其它车照常做几何判定。
    /// 判据取自本步 <see cref="_conflictWaitersByOwner"/>，不做任何几何重算——
    /// 它由 <see cref="RebuildDynamicConflicts"/> 与裁定同源生成，两边结论必定一致。
    /// </para>
    /// </summary>
    private bool IsWaitingOnMyJunction(int myId, int otherId)
        => _conflictWaitersByOwner.TryGetValue(myId, out var waiters) && waiters.Contains(otherId);

    /// <summary>本车是否是 <paramref name="cell"/> 这一格的路口持有者。</summary>
    private bool IsConflictOwnerFor(int robotId, GridPoint cell)
        => _dynamicConflictOwner.TryGetValue(cell, out var owner) && owner == robotId;
    /// <para>
    /// <b>为什么撤销路权还不够：</b>撤销只是让等待者不再受「非持有者必须停等」的约束，
    /// 但失能的车体仍然物理占着那一带，靠对方硬挤只会互锁。
    /// 必须让它自己按「停让 → 绕行 → 后退」分级让开，才真正腾出通路。
    /// </para>
    /// <para>
    /// <b>对手标识用负数格签名：</b>它与任何车号都不冲突，且同一路口反复失能时保持稳定，
    /// 于是升级计数能正常累积到「后退」这一级，而不是每步被重置回「纯停让」。
    /// </para>
    /// </summary>
    private void ArbitrateConflictHolders()
    {
        if (_conflictStalledOwners.Count == 0)
        {
            return;
        }

        foreach (var (cell, ownerId) in _conflictStalledOwners)
        {
            // 本步立即释放该格路权：等待者下一步即可通行，不必再等一个滞留周期。
            _dynamicConflictOwner.Remove(cell);

            var owner = FindAgent(ownerId);
            if (owner is null
                || owner.Robot.IsStopped
                || owner.Robot.IsUnderManualControl
                || owner.Robot.Arrived)
            {
                continue;
            }

            if (owner.YieldCooldownSteps > 0 || owner.RetreatPending)
            {
                continue;
            }

            var cellKey = -((cell.Column * 10000) + cell.Row + 1);
            owner.WaitSteps = 0;
            ApplyGradedYield(
                owner,
                cellKey,
                $"路口滞留释放 ({cell.Column},{cell.Row})");

            if (MetricsEnabled)
            {
                Metrics.OnArbitration();
            }
        }

        _conflictStalledOwners.Clear();
    }

    /// <summary>向「格 → 到达记录」表插入一条，同车同格只保留最早时刻。</summary>
    private static void AddArrival(
        Dictionary<GridPoint, List<(double Time, int RobotId)>> arrivals,
        GridPoint cell,
        double timeSeconds,
        int robotId)
    {
        if (!arrivals.TryGetValue(cell, out var list))
        {
            arrivals[cell] = list = new List<(double, int)>(4);
        }

        for (var i = 0; i < list.Count; i++)
        {
            if (list[i].RobotId == robotId)
            {
                if (timeSeconds < list[i].Time)
                {
                    list[i] = (timeSeconds, robotId);
                }

                return;
            }
        }

        list.Add((timeSeconds, robotId));
    }

    /// <summary>取本步缓存的时间化位姿（缺失时现场采样，异常路径兜底）。</summary>
    private IReadOnlyList<TimedPose> TimedPosesOf(IRobot robot)
        => _stepTimedPoses.TryGetValue(robot.Id, out var timed)
            ? timed
            : robot.PredictTimedPoses(SampleSpacingMeters, HorizonSeconds);

    /// <summary>
    /// 取车辆<b>尚未走完的运动段</b>所覆盖的格序列（从当前段之后开始），与速度无关。
    /// <para>
    /// <b>为什么用段而不是预测位姿：</b>预测视野是 <c>HorizonSeconds × 当前速度</c>，
    /// 起步时只有 2~3 格，够不到 4~6 格外的路口。段是路径的静态切分，
    /// 只要路径存在就能确定「接下来会压过哪些格」，不受速度影响。
    /// </para>
    /// <para>无段（未段化 / 无路径）时返回空集合，调用方按「不交汇」处理（保守：不放宽）。</para>
    /// </summary>
    private IReadOnlyList<GridPoint> RemainingPathCells(IRobot robot)
    {
        var segments = robot.Segments;
        if (segments.Count == 0)
        {
            return Array.Empty<GridPoint>();
        }

        var from = Math.Max(0, robot.CurrentSegment?.Index ?? 0);
        var result = new List<GridPoint>(CrossingScanCells);

        for (var i = from; i < segments.Count && result.Count < CrossingScanCells; i++)
        {
            foreach (var cell in segments[i].Cells)
            {
                result.Add(cell);
                if (result.Count >= CrossingScanCells)
                {
                    break;
                }
            }
        }

        return result;
    }

    /// <summary>
    /// 从协调器决策原因中解析出阻塞源机器人编号（如 "旋转扫掠被 R03 占用" → 3）。
    /// </summary>
    private static int ExtractOpponentIdFromReason(string? reason)
    {
        if (string.IsNullOrEmpty(reason))
        {
            return 0;
        }

        var idx = reason.IndexOf('R');
        if (idx >= 0 && idx + 2 < reason.Length
            && char.IsDigit(reason[idx + 1])
            && char.IsDigit(reason[idx + 2]))
        {
            return ((reason[idx + 1] - '0') * 10) + (reason[idx + 2] - '0');
        }

        return 0;
    }

    /// <summary>
    /// 死锁环检测（等待图）：三车及以上可以形成「R1 等 R2 的格、R2 等 R3 的格、
    /// R3 等 R1 的格」的循环等待——两两互等阈值永远凑不齐（任何一对都不满足
    /// 双方都在等对方），旧的两两仲裁对它失明，环路永久锁死。
    /// <para>
    /// 构图：A → B 表示「A 的下一格被 B 预约/占用」（A 等 B 让出）。对每个
    /// 强连通分量取<b>编号最大者</b>让行（与两两仲裁的确定性规则一致），复用
    /// 让行后退物理把通道让出来。两车互等（A→B→A）在这里同样成环，提前于
    /// 阈值触发，属于对既有仲裁的加速而非冲突。
    /// </para>
    /// </summary>
    private void ArbitrateWaitCycles()
    {
        // 等待图：等待者 → 阻挡者集合（支持多出边网状依赖感知）。
        var waitFor = new Dictionary<int, HashSet<int>>();
        foreach (var agent in _agents)
        {
            // 用户键盘接管中的车不进入等待图：它的下一格去向由人决定，
            // 据其自动路径推断「它在等谁」会把人工车误选为环内让步方。
            if (agent.Robot.IsStopped
                || agent.Robot.IsUnderManualControl
                || agent.YieldCooldownSteps > 0
                || agent.RetreatPending)
            {
                continue;
            }

            // 仅对真正受阻停滞等待的车辆构建等待依赖，杜绝行进中的正常巡航车辆被误判为死锁环
            if (agent.WaitSteps < 30 || agent.Robot.CurrentSpeed > 0.1d)
            {
                continue;
            }

            var robot = agent.Robot;
            var blockers = new HashSet<int>();

            // 1. 真实旋转扫掠受阻感知（升维覆盖旋转扫掠被占用的死锁）
            if (robot.IsRotatingNow && agent.WaitSteps >= 30)
            {
                var opponentId = ExtractOpponentIdFromReason(agent.LastReason);
                if (opponentId > 0 && opponentId != robot.Id)
                {
                    blockers.Add(opponentId);
                }
            }

            // 2. 预约时空表后备
            var poses = robot.SampleFuturePoses(_grid.CellMeters);
            if (poses.Count > 0)
            {
                var nextCell = GridCellGeometry.CellAt(poses[0].X, poses[0].Y, _grid.CellMeters);
                if (nextCell != robot.CurrentCell)
                {
                    var owner = _spaceTime.FindConflict(nextCell, robot.Id, 0d, CellTransitSeconds(robot));
                    if (owner != 0 && owner != robot.Id)
                    {
                        blockers.Add(owner);
                    }
                }
            }

            if (blockers.Count > 0)
            {
                waitFor[robot.Id] = blockers;
            }
        }

        if (waitFor.Count == 0)
        {
            return;
        }

        // 调用独立的死锁检测器提取死锁环事实（方案 §5.6 解耦）
        var report = DeadlockDetector.DetectCycle(waitFor);
        if (!report.HasDeadlock)
        {
            return;
        }

        var members = report.CycleMembers;
        var candidateAgents = members.Select(id => _agents.First(a => a.Robot.Id == id)).ToList();

        // 【死锁环让步方决策：横向空地感知优先】
        // 用户核心设计：一车无横向空地就判断另外两车。有横向空地的车优先承担避让绕行；
        // 全部无横向空地时才按优先级选车后退。
        var agentsWithRoom = candidateAgents.Where(HasLateralBypassRoom).ToList();
        var pool = agentsWithRoom.Count > 0 ? agentsWithRoom : candidateAgents;

        var yielder = pool
            .OrderBy(a => PriorityCalculator.Score(PriorityInputOf(a)))
            .ThenByDescending(a => a.Robot.Id)
            .First();
        if (yielder.YieldCooldownSteps > 0 || yielder.RetreatPending)
        {
            return;
        }

        var cycleKey = members.Count == 2
            ? members.First(id => id != yielder.Robot.Id)
            : members.OrderBy(id => id).Aggregate(0, (acc, id) => (acc * 31) + id);
        yielder.WaitSteps = 0;
        ApplyGradedYield(
            yielder,
            cycleKey,
            $"等待环 {string.Join("→", members)}");

        if (MetricsEnabled)
        {
            Metrics.OnArbitration();
        }
    }

    /// <summary>
    /// 分级让行：<b>纯停让 → 尝试绕路 → 后退兜底</b>。三级依次升级，能停就不绕、能绕就不退。
    /// <para>
    /// <b>为什么后退必须是最后一级：</b>后退要丢弃自动路径（退完得重新寻路），
    /// 且后退期间车体扫过的面积比前进大，本身可能撞进第三台车。
    /// 实测基线中 60 秒内 4~5 次后退全部发生在「其实等一会儿对方就走了」的场合，是纯负收益。
    /// </para>
    /// <para>
    /// <b>为什么中间要插一级「先试绕路」：</b>停让无效有两种原因——对方只是慢（继续等就对），
    /// 或者这条路确实走不通（该换路）。换路比后退便宜得多：不丢当前位次，
    /// 也不会让车体扫过额外面积。只有「连绕路都没有」时才轮到后退，
    /// 那正是单格宽通道这种物理上无法错车的场合——此时后退不是选择，是唯一解。
    /// </para>
    /// <para>
    /// 对手标识 <paramref name="opponentKey"/> 用编号或环签名：换了对手说明这是
    /// 另一场冲突，升级计数重置，重新从最便宜的停让开始。
    /// </para>
    /// </summary>
    private void ApplyGradedYield(TrafficAgent yielder, int opponentKey, string context, bool skipInitialPause = false)
    {
        yielder.YieldCooldownSteps = YieldSteps;

        if (yielder.LastYieldOpponentId != opponentKey)
        {
            yielder.LastYieldOpponentId = opponentKey;
            yielder.YieldEscalations = 0;
        }

        // 确定性物理死锁（对顶/互锁）：直接跳过第 1 级纯停让，立即升级到换道或倒车
        if (yielder.YieldEscalations == 0 && skipInitialPause)
        {
            yielder.YieldEscalations = 1;
        }

        if (yielder.YieldEscalations == 0)
        {
            // 第一级：纯停让。保留路径与目的地，冷却结束即可直接继续。
            yielder.YieldEscalations = 1;
            LastArbitration = $"R{yielder.Robot.Id:00} 停让（{context}，保留路径）";
            return;
        }

        if (yielder.YieldEscalations == 1)
        {
            // 第二级：尝试绕路重规划（优先换道，杜绝无意义倒车）
            yielder.YieldEscalations = 2;
            ReplanAround(yielder);
            LastArbitration = $"R{yielder.Robot.Id:00} 尝试绕行（{context}，不倒车）";
            return;
        }

        // 第三级：后退兜底。走到这里说明「停也不成、绕也没路」，
        // 典型是单格宽通道相向——物理上无法错车，只能一方退出去。
        BeginYieldRetreat(yielder);
        LockOpponentsForRetreat(yielder, opponentKey);
        LastArbitration = $"R{yielder.Robot.Id:00} 后退让行（{context}，无路可绕）";
    }

    /// <summary>
    /// 锁定对手车辆：当 <paramref name="yielder"/> 后退让路时，相关对手车辆严禁前冲抢占已释放的格子！
    /// </summary>
    private void LockOpponentsForRetreat(TrafficAgent yielder, int opponentKey)
    {
        var directOpponent = FindAgent(opponentKey);
        if (directOpponent is not null)
        {
            directOpponent.WaitRetreatOpponentId = yielder.Robot.Id;
            return;
        }

        // 若 opponentKey 为环签名，将所有物理上与 yielder 产生阻塞依赖的死锁成员全部挂上等待锁
        foreach (var other in _agents)
        {
            if (ReferenceEquals(other, yielder))
            {
                continue;
            }

            if (HeldBlocksMotionOf(other, yielder) || HeldBlocksMotionOf(yielder, other))
            {
                other.WaitRetreatOpponentId = yielder.Robot.Id;
            }
        }
    }

    /// <summary>
    /// 让行后退：调用机器人既有的让行后退物理（速度积分 + 后方净空裁决），
    /// 退回身后一格把争抢的通道/格让出来。
    /// </summary>
    private void BeginYieldRetreat(TrafficAgent yielder)
    {
        yielder.Robot.YieldRetreatOneCell();
        yielder.RetreatPending = true;

        // 让行倒车当帧立即彻底注销其在前方道路持有的 Held 承诺！
        // 确保胜出方在下一帧申请该格时不会因“他车Held持有”而被段门控钉死在原地。
        _spaceTime.RemoveHeldOf(yielder.Robot.Id);

        if (MetricsEnabled)
        {
            Metrics.OnRetreat();
        }
    }

    /// <summary>
    /// 单独计算「原地旋转是否被挡」：手动链路不过完整 Evaluate，
    /// 但旋转扫掠区盖住他车时必须冻结，否则键盘原地转身会把旁边车扫穿。
    /// 返回 null 表示无干预（可自由旋转）。
    /// </summary>
    private bool? ComputeRotationAllowed(TrafficAgent agent)
    {
        var robot = agent.Robot;
        if (!robot.IsRotatingNow)
        {
            return null;
        }

        var myCenter = new PointF((float)robot.Snapshot.XMeters, (float)robot.Snapshot.YMeters);
        var mySpec = robot.PhysicalSpec;

        foreach (var other in _agents)
        {
            if (ReferenceEquals(other, agent))
            {
                continue;
            }

            var otherRobot = other.Robot;
            var otherCenter = new PointF(
                (float)otherRobot.Snapshot.XMeters, (float)otherRobot.Snapshot.YMeters);

            if (!FootprintGeometry.IsSweepClear(
                myCenter, mySpec, otherCenter, otherRobot.PhysicalSpec,
                otherRobot.Snapshot.HeadingRadians, otherRobot.IsRotatingNow))
            {
                return false;
            }
        }

        return null;
    }

    /// <summary>
    /// 构造一台车的退让/解卡车×车净空判据：候选车体中心必须与所有他车
    /// 当前车体保持安全间隔（矩形精确距离 + 双方边距）；他车在旋转时
    /// 还不得伸进其扫掠圆。判据读实时快照——退让逐帧校验时他车可能已经
    /// 在本步先动过（引擎按编号升序推进），必须用最新位置而不是步首快照。
    /// </summary>
    private Func<double, double, bool> BuildRetreatClearance(TrafficAgent agent, TrafficAgent[] snapshot)
    {
        var robot = agent.Robot;
        return (x, y) =>
        {
            var center = new PointF((float)x, (float)y);
            var heading = robot.Snapshot.HeadingRadians;
            foreach (var other in snapshot)
            {
                if (ReferenceEquals(other, agent))
                {
                    continue;
                }

                var otherRobot = other.Robot;
                var otherCenter = new PointF(
                    (float)otherRobot.Snapshot.XMeters, (float)otherRobot.Snapshot.YMeters);

                // 【只有「真正停驻」或「在我侧后方」的他车不算动态障碍】
                //
                // 本回调被 Robot 用作「从当前位置到候选终点的整段扫掠，每个采样点安全吗」，
                // 而它对每个采样点都用对方的<b>当前</b>位姿比较——等价于宣称对方永远不动。
                //
                // 【为什么不能一律把零速车当墙（实测）】被交通层停住的车间速度也是 0，
                // 但它们随时会起步。把侧后方的零速车当墙会造成双向死锁：
                // 实测三车环末段 R02 朝北 v=0 reason=(空)，被朝西、同样 v=0 的 R03
                // 判成「挡住扫掠」，usable=0 → 速度归零；而 R03 也在等 R02。
                //
                // 【为什么也不能一律放行（实测）】八十台压测里，把全部非停驻车放行
                // 直接导致车体相交——正交方向的车必须仍然被当成墙。
                //
                // 正确的边界：对方<b>不在我车头正前方</b>才是「不会挡我」。
                // 用侧向偏移判定：把对方中心投影到「我的横向轴」上，
                // 投影量超过一个车体半宽 + 边距，说明它不占我的前进通道。
                var isParkedObstacle = otherRobot.IsStopped
                    || otherRobot.Arrived
                    || otherRobot.Mode == RobotMode.Manual;

                if (!isParkedObstacle)
                {
                    var relX = otherCenter.X - (float)robot.Snapshot.XMeters;
                    var relY = otherCenter.Y - (float)robot.Snapshot.YMeters;

                    // 【投影轴用「车头朝向」】下面 behindMe 的语义是「在我车尾方向」，
                    // 因此投影必须按车头算，不能用实际运动方向——否则后退中的车
                    // 会把「运动方向后方」（即车头前方）的车误判成跟车。真正需要
                    // 堵的漏洞是「后退时别豁免」，见下方 movingBackward。
                    var travelCos = Math.Cos(heading);
                    var travelSin = Math.Sin(heading);

                    // 侧向偏移：对方中心投影到我横向轴的绝对值。
                    var lateral = Math.Abs((-relX * travelSin) + (relY * travelCos));

                    // 纵向偏移：对方中心投影到我前进轴的值（负值 = 在我后方）。
                    var longitudinal = (relX * travelCos) + (relY * travelSin);

                    // 【豁免条件必须同时满足：不在我车前、在我正后方一个车体之内】
                    //
                    // 单看侧向偏移不够：擦身而过时侧向偏移很小，但双方都有速度、
                    // 由交通层按时间窗裁决，执行层不该额外压。单看「在我后方」也不够：
                    // 后方跟进的车若横向偏出我的车道，本来就撞不上。
                    //
                    // 取两者交集后，被豁免的只剩「同向跟在正后方、且此刻未动」这一种情况——
                    // 正是实测造成 R02 死锁的那一类（R03 朝西 v=0 却被当成挡住 R02 朝北的墙）。
                    // 八十台压测证实：放宽到「仅侧向偏移」会让正交车流互相穿模。
                    var lateralLimit = robot.PhysicalSpec.HalfWidthMeters
                        + robot.PhysicalSpec.SafetyMarginMeters
                        + otherRobot.PhysicalSpec.SafetyMarginMeters;

                    var behindMe = longitudinal < 0d
                        && longitudinal > -(robot.PhysicalSpec.HalfLengthMeters * 4d);

                    // 【后退/解卡时不得豁免】——车体碾压的根因就在这一条缺失
                    //
                    // behindMe 豁免的前提是「对方在我车尾方向、我正背离它走」。
                    // 但让行后退与解卡微退时，车是<b>朝车尾方向开的</b>：
                    // 对方确实在我车尾，我却正朝它退过去。此时豁免等于闭眼倒车。
                    //
                    // 实测（overlap-diag，16 车 120 s）：R08 让行后退中 h=π（朝西）、
                    // 实际向 +x 东退，R09 停在其东侧 0.358 m。以朝向投影得
                    // longitudinal = −0.358、lateral = 0 → 命中 behindMe 豁免
                    // → 判据放行 → R08 径直退进 R09 车体，两者相交 6754 步（56.28%），
                    // 最小裸距 0.0000 m。R09 还是 arr=False/stop=False 的正常车。
                    var movingBackward = robot.IsRetreating;

                    if (!movingBackward && behindMe && lateral < lateralLimit)
                    {
                        continue;
                    }
                }

                if (otherRobot.IsRotatingNow)
                {
                    if (!FootprintGeometry.IsPoseOutsideSweep(
                        center, robot.PhysicalSpec, heading, otherCenter, otherRobot.PhysicalSpec))
                    {
                        return false;
                    }
                }
                else if (!FootprintGeometry.IsClear(
                    center, robot.PhysicalSpec, heading,
                    otherCenter, otherRobot.PhysicalSpec, otherRobot.Snapshot.HeadingRadians))
                {
                    return false;
                }
            }

            return true;
        };
    }

    /// <summary>
    /// 解卡：车体已压上障碍/墙体（多车互挤后被顶进货架）时，强制后退脱困。
    /// <para>
    /// 为什么需要它：交通限速只约束「前进」，但三车互挤时让行后退可能把车
    /// 顶进侧向障碍（后退只查车尾净空，不查侧向 footprint）。一旦压上障碍，
    /// 前进被安全控制器堵死、后退又无指令，车就永久卡死。这里每步检查 footprint，
    /// 压上即触发一次让行后退（退到身后格心），退完重新派题。
    /// </para>
    /// </summary>
    private void RescueStuckRobots()
    {
        foreach (var agent in _agents)
        {
            if (agent.Robot.IsStopped || agent.YieldCooldownSteps > 0)
            {
                continue;
            }

            if (!agent.Robot.IsFootprintBlocked())
            {
                agent.StuckSteps = 0;
                continue;
            }

            agent.StuckSteps++;

            // 压上障碍即（重）触发脱困：EscapeObstacle 每次重选「落位后安全」的格心，
            // 即使上一次目标被新障碍/他车占据也能换方向，不会永久卡死。
            // 已在脱困途中也允许重选目标（位置连续，只是换落点），保证最终脱困。
            // 目的地保持不变：脱困只换位置与路径，退完对原目标重导航。
            agent.Robot.EscapeObstacle();
            agent.RetreatPending = true;
            agent.WaitSteps = 0;
            LastArbitration = $"R{agent.Robot.Id:00} 压障解卡后退";

            if (MetricsEnabled)
            {
                Metrics.OnRescue();
            }
        }
    }

    /// <summary>对一台车做五项检查，返回本步限速裁决。</summary>
    private TrafficDecision Evaluate(TrafficAgent agent, double dt)
    {
        var robot = agent.Robot;

        // 单机停止锁定：保留该车作为他车的真实空间占用（在上方 RebuildReservations 与下方
        // 其他车遍历 other 时可见），但本车自身不计等待/不重规划/不推进。
        if (robot.IsStopped)
        {
            agent.WaitSteps = 0;
            agent.WaitTenureSteps = 0;
            agent.RetreatPending = false;
            agent.YieldCooldownSteps = 0;
            return new TrafficDecision(0d, Reason: null, RotationAllowed: false);
        }

        // ── 用户键盘接管：交通层的最高优先级豁免，必须排在任何让行裁决之前 ──
        //
        // 【这是「手动按键没反应」的真正根因（两处叠加）】
        // ① 协调器对手动车依然走完整的段门控与预约检查，而 <c>GrantSegments</c>
        //    只给 Auto 模式的车授段，于是车一被人接管就再也拿不到段授权 →
        //    每步返回 cap=0 → Robot 侧 <c>min(手动目标速度, 交通上限)</c> 恒为 0。
        // ② 更隐蔽的一处：死锁仲裁对手动车同样下发「让行冷却 / 让行后退」，
        //    而这两条 return 排在手动分支<b>之前</b>，于是人一按键就被自己的
        //    让行冷气压成 0 速度，松手后还会继续被 RetreatPending 按住。
        //
        // 【为什么必须排在最前面】人在开车 = 最高优先级意图。协调器的让行、
        // 后退、段门控都是「派题之后怎么走」的内部调度，一旦人接管就全部失效：
        // 这里顺手清掉让行冷却与后退待决，把控制权完整交回用户。
        // 手动链路自带两道安全裁决（前方净空由 SafetyController 反解制动曲线，
        // 车×车净空在 ApplyLinearMotionLocked 里逐帧校验落点），
        // 协调器再叠一层限速只会让人「按了没反应」。
        // 唯一必须保留的干预是旋转许可——原地转向的扫掠区可能盖住他车。
        if (robot.Mode == RobotMode.Manual && robot.IsUnderManualControl)
        {
            agent.YieldCooldownSteps = 0;
            agent.YieldEscalations = 0;
            agent.LastYieldOpponentId = 0;
            agent.RetreatPending = false;
            agent.WaitRetreatOpponentId = 0;
            agent.WaitSteps = 0;
            agent.WaitTenureSteps = 0;

            return new TrafficDecision(
                double.PositiveInfinity,
                Reason: null,
                RotationAllowed: ComputeRotationAllowed(agent));
        }

        // 让行后退/解卡进行中：退让物理自带后方净空 + 车×车逐帧校验
        // （SetTrafficBodyClearance 已写入），这里不叠加限速。
        // 结束判定必须看 IsRetreating：触发当步速度恰为 0，只凭「停稳」会立刻误判退让完成。
        if (agent.RetreatPending)
        {
            if (!robot.IsRetreating && robot.CurrentSpeed <= 1e-9 && robot.Mode == RobotMode.Manual)
            {
                agent.RetreatPending = false;

                // 【核心死锁机制：退后一步后，重新判断新位置有没有横向空地】
                // 用户核心设计：如果全部没有空地，就让一车后退，退后停稳后重新检查
                // 新格是否有横向空地；若有空地，立即向横向空地避让重规划！
                if (HasLateralBypassRoom(agent)
                    && agent.ReplanCooldownSteps >= TrafficAgent.ReplanMinIntervalSteps
                    && agent.ConsecutiveReplans < TrafficAgent.ReplanMaxPerEpisode)
                {
                    ReplanAround(agent);
                }
            }
            else
            {
                return new TrafficDecision(double.PositiveInfinity, Reason: "让行后退");
            }
        }

        // ── 对向错车：让行方让到「对车完成转弯/起步驶离」为止 ──
        //
        // 【必须排在普通让行冷却之前】两条冷却会在同一场冲突里同时挂上
        // （仲裁既给了 YieldCooldownSteps，也给了 OncomingOpponentId）。
        // 若先返回普通冷却，对向判定根本不会被求值，`OncomingOpponentId`
        // 永不解除——实测 oc 恒为 600 不递减、step=600 后仍带 on=2 残留。
        //
        // 这里每步重新判断「对车是否还在我车头前方的同一车道上」：
        //   · 还在 → 继续让（无论过去多少步，它没走开我就不能动）；
        //   · 已走开（横向错开、纵向拉开、或已越过我）→ 立刻解除并恢复行驶。
        // 窗口长度因此自动等于「对方实际需要的错车时间」，不需要调参。
        if (agent.OncomingOpponentId != 0)
        {
            var opponent = FindAgent(agent.OncomingOpponentId);

            // 【对向让行必须能被「升级后退」接管（实测踩过）】
            //
            // 单格宽通道里对方永远走不开（它也堵着），若本分支一直让下去，
            // ApplyGradedYield 的第三级后退永远等不到执行机会。
            // 实测：「单格宽通道相向必须升级为后退才能通过」「狭窄通道相向通行」
            // 两条用例直接失败，车在通道口对顶到超时。
            //
            // 分工：对向让行只负责「等对方错车」这一段，等得太久
            // （YieldSteps 一轮，即普通让行一个周期）就认定「让不出结果」，
            // 把控制权交还分级让行去升级后退——那才是窄通道的物理解。
            if (opponent is null
                || agent.OncomingYieldSteps <= 0
                || agent.OncomingYieldSteps <= OncomingYieldMaxSteps - YieldSteps
                || !IsStillBlockingOncoming(agent, opponent))
            {
                agent.OncomingOpponentId = 0;
                agent.OncomingYieldSteps = 0;
            }
            else
            {
                agent.OncomingYieldSteps--;
                return new TrafficDecision(0d, Reason: $"对向让行 R{agent.OncomingOpponentId:00}");
            }
        }

        // 让行冷却：主动停让，把路权交给对方。
        // 给 cap=0 而非 MustStopNow：车可能正以巡航速度行进，靠减速度平滑停下即可，
        // 停让不赶这一两步（瞬停的效果就是「直行中途猛减速」）。
        if (agent.YieldCooldownSteps > 0)
        {
            return new TrafficDecision(0d, Reason: "让行冷却");
        }

        // ── 段授权等待：段化后的「正常阻塞」入口 ──
        //
        // 【为什么必须在这里显式记账】未获授权的车在 Robot 侧只是把速度减到 0，
        // 协调器若不把它算作「被压住」，WaitSteps 就永远不涨，
        // 互等仲裁与饥饿仲裁全部失明 → 两台车各自等对方释放段，永久死锁。
        if (robot.SegmentGateEnabled && !robot.IsSegmentGranted)
        {
            agent.WaitSteps++;
            agent.WaitTenureSteps++;

            if (robot.CurrentSegment is { } waiting)
            {
                RecordCongestion(waiting.FromCell);
            }

            if (MetricsEnabled)
            {
                // 只读归因：谁持有我当前段的第一格，谁就是我在等的车。
                Metrics.OnGrantWait(robot.Id, FindGrantBlocker(agent));
            }

            var mayReplan = agent.ReplanCooldownSteps >= TrafficAgent.ReplanMinIntervalSteps
                && agent.ConsecutiveReplans < TrafficAgent.ReplanMaxPerEpisode
                && agent.WaitSteps >= DeadlockSteps
                && robot.Mode == RobotMode.Auto;

            return new TrafficDecision(
                0d,
                MustReplan: mayReplan,
                Reason: "等待段授权");
        }

        if (MetricsEnabled)
        {
            // 本步已不在等待段授权：结算上一次等待 episode 的长度。
            Metrics.EndGrantWait(robot.Id);
        }

        // 冷却结束且已真正往前走了一格：说明上一轮停让奏效，升级计数必须清零。
        // 否则「很久以前被同一编号解开过一次」的记忆会让下一次普通冲突直接被判为
        // 「停让无效」，跳过最便宜的手段直接后退。
        if (agent.YieldEscalations > 0
            && agent.LastObservedCell is { } lastCell
            && lastCell != robot.CurrentCell)
        {
            agent.YieldEscalations = 0;
            agent.LastYieldOpponentId = 0;
        }

        var mySpec = robot.PhysicalSpec;
        var myCenter = new PointF((float)robot.Snapshot.XMeters, (float)robot.Snapshot.YMeters);
        var myHeading = robot.Snapshot.HeadingRadians;
        var mySpeed = Math.Max(robot.CurrentSpeed, 0.3); // 时间窗估算下限，避免除零/无限窗
        var myPoses = PosesOf(robot);

        var cap = double.PositiveInfinity;
        string? reason = null;
        var blocked = false;
        var mustStopNow = false;
        bool? rotationAllowed = null;

        // ── 交通资源预约与门控校验（路口/窄通道前瞻检查） ──
        if (myPoses.Count > 0)
        {
            for (var i = 0; i < Math.Min(myPoses.Count, 6); i++)
            {
                var cell = GridCellGeometry.CellAt(myPoses[i].X, myPoses[i].Y, _grid.CellMeters);
                var res = _resourceManager.FindByCell(cell);
                if (res is not null)
                {
                    // 若已经在资源内部，或者已持有该资源授权，直接放行通过！
                    if (res.Cells.Contains(robot.CurrentCell) || res.IsHeldBy(robot.Id))
                    {
                        break;
                    }

                    var distToRes = myPoses[i].DistanceAlong;

                    // 阶段 4 路口出口净空核验（Exit Buffer Clearance Check）：
                    // 仅当资源为 Intersection 时，不仅要求自身能获得路口授权，
                    // 还必须核验路口后续出口处是否有足够净空；若出口已被他车堵死，绝对不能进入路口核心格！
                    if (res.Type == TrafficResourceType.Intersection)
                    {
                        var exitBlocked = false;
                        for (var exitIdx = i + 1; exitIdx < Math.Min(myPoses.Count, i + 4); exitIdx++)
                        {
                            var exitCell = GridCellGeometry.CellAt(myPoses[exitIdx].X, myPoses[exitIdx].Y, _grid.CellMeters);
                            if (!res.Cells.Contains(exitCell))
                            {
                                var occupantOnExit = _occupancy.OccupantOf(exitCell, robot.Id);
                                if (occupantOnExit != 0)
                                {
                                    exitBlocked = true;
                                    break;
                                }
                            }
                        }

                        if (exitBlocked)
                        {
                            var stopDist = Math.Max(0d, distToRes - (_grid.CellMeters * 0.5));
                            var exitSafeSpeed = SpeedLimitForConflict(stopDist, stopDist, robot.Acceleration, dt);
                            if (exitSafeSpeed < cap)
                            {
                                cap = exitSafeSpeed;
                                reason = $"等待路口出口净空 ({res.Name})";
                            }
                            if (distToRes <= _grid.CellMeters * 0.8)
                            {
                                blocked = true;
                            }
                            break;
                        }
                    }

                    // 未持有授权且位于资源外部：基于前车剩余通过时间进行时空错峰平滑调速（绿波控速）
                    var safeResSpeed = SpeedLimitForConflict(distToRes, distToRes, robot.Acceleration, dt);

                    // 阶段 3 时空窗调速：若距离尚充裕，根据前车剩余通过时间平缓压低巡航速度（避免一脚刹死到底）
                    var remainingTransit = res.GetRemainingTransitSeconds();
                    if (remainingTransit > 0.3 && distToRes > _grid.CellMeters * 1.2)
                    {
                        var greenWaveSpeed = Math.Clamp(distToRes / remainingTransit, 0.2, robot.MaxSpeed);
                        safeResSpeed = Math.Min(safeResSpeed, greenWaveSpeed);
                    }

                    if (safeResSpeed < cap)
                    {
                        cap = safeResSpeed;
                        reason = $"排队等待{res.Name}";
                    }

                    if (distToRes <= _grid.CellMeters * 0.8)
                    {
                        blocked = true;
                    }
                    break;
                }
            }
        }

        // ── 动态冲突点裁决（路口 = 当下多车争用同一格）──
        //
        // 【这是「一车停、一车过」的执行点】不依赖地图静态检测，
        // 而是用本步算出的 _dynamicConflictOwner：
        //   · 我是持有者 → 本步对该格不加任何限速，可以全速直穿；
        //   · 我不是持有者 → 必须在进入该格前把速度降到 0，停在路口外等。
        //
        // 【为什么不能靠成对的时间窗判定】那种判定是双向的：双方各自算出
        // 「对方要占我要去的格」，于是一起减速一起停。动态冲突点把它变成
        // <b>单一真源</b>：一格只有一个持有者，双方结果必然一致，不可能互相让成死锁。
        //
        // 【持有者豁免为什么必须精准到「等我的那些车」】曾把持有者设成对整个
        // foreach(other) 全部 continue，等于撤掉全部物理判据，实测 80 车对撞。
        // 正确边界：持有者只对「本步正在等它过这个路口」的车免于协商（那些车的
        // 让路请求正是它拿到路权的依据），对其它车的几何限速照常生效。
        var isConflictOwner = false;
        var conflictWaitOwnerId = 0;

        if (DynamicConflictEnabled)
        {
            var conflictStopDistance = double.PositiveInfinity;
            var conflictOwnerId = 0;

            for (var i = 0; i < myPoses.Count; i++)
            {
                if (myPoses[i].DistanceAlong / mySpeed > HorizonSeconds)
                {
                    break;
                }

                var cell = GridCellGeometry.CellAt(myPoses[i].X, myPoses[i].Y, _grid.CellMeters);
                if (cell == robot.CurrentCell)
                {
                    continue;
                }

                if (!_dynamicConflictOwner.TryGetValue(cell, out var owner))
                {
                    continue;
                }

                if (owner == robot.Id)
                {
                    isConflictOwner = true;
                }
                else
                {
                    conflictOwnerId = owner;
                    conflictStopDistance = myPoses[i].DistanceAlong;
                }

                break;
            }

            if (conflictOwnerId != 0)
            {
                conflictWaitOwnerId = conflictOwnerId;

                var safeToConflict = SafeSpeedForDistance(
                    conflictStopDistance, robot.Acceleration, dt);

                if (safeToConflict < cap)
                {
                    cap = safeToConflict;
                    reason = $"路口等待 R{conflictOwnerId:00}";
                }

                // 避让停等线：为让步方保留至少 1.3 格停车距离，确保车头停在路口外安全缓冲线，
                // 彻底避免车身探入交汇格包络区导致对方南转/北拐进巷时发生死锁
                var stopLineThreshold = _grid.CellMeters * 1.3d;
                if (conflictStopDistance <= stopLineThreshold)
                {
                    blocked = true;
                    cap = 0d;
                    reason = $"路口等待 R{conflictOwnerId:00}";
                }
            }
        }

        foreach (var other in _agents)
        {
            if (ReferenceEquals(other, agent))
            {
                continue;
            }

            // 粗筛：时域内不可能相遇的车对直接跳过，省掉整段 O(P²) 几何判定。
            // 这一步不改任何语义——被判为「不可能相遇」的组合，后面每条判据都会返回净空。
            if (!IsNeighbor(robot, other.Robot))
            {
                continue;
            }

            var otherRobot = other.Robot;
            var otherSpec = otherRobot.PhysicalSpec;
            var otherCenter = new PointF(
                (float)otherRobot.Snapshot.XMeters, (float)otherRobot.Snapshot.YMeters);
            var otherHeading = otherRobot.Snapshot.HeadingRadians;

            // 双方相对优先级与交叉场景判定：在十字路口垂直相交时裁决路权。
            // 十字交叉时胜出方拥有路权直接通过，让步方主动停让等待。
            //
            // 【为什么必须同时要求「朝向垂直」与「真会相遇」】
            // 只看朝向会把相隔十几格、各走各路的正交车误判为路口争用，
            // 从而让放宽规则对无关车对生效。WillMeetAtCrossing 用前瞻轨迹的公共格
            // 确认「确实存在同一个交汇点」，两者同时成立才是真路口冲突。
            var isCrossing = IsOrthogonalCrossing(robot, otherRobot) && WillMeetAtCrossing(robot, otherRobot);

            // 路口路权：确定性「先到先过」，不参与通用优先级评分。
            //
            // 【为什么必须与通用评分分开】通用评分含 MovingBonus（行进中 +60）与
            // 前方拥堵扣分，两者都随速度抖动。用它裁决路口时，同一对车会在相邻步里
            // 「谁让谁」反复翻转——双方各自在不同步当让步方，结果一起减速、一起停。
            var isYielder = isCrossing
                ? IsCrossingYielder(robot, otherRobot)
                : ReferenceEquals(
                    PriorityCalculator.DecideYielder(agent, PriorityInputOf(agent), other, PriorityInputOf(other)),
                    agent);

            // 相向判定：车头大致相对。用于区分「迎面而来」与「同向跟车」——
            // 二者的正确处置相反，尤其是「安全速度门控」只能对非相向生效
            // （相向错车依赖被判冲突来累积 WaitSteps，从而升级为让行/后退）。
            var isOncoming = Math.Cos(myHeading - otherHeading) < -0.3d;

            // 两车车体表面的真实最短距离再扣除双方安全边距，即「还能走多远才会贴上」。
            // 它随车前进单调递减，是速度曲线的真准制动距离（位姿距离是采样台阶，不是距离）。
            var myGap = FootprintGeometry.Distance(
                    myCenter, mySpec.HalfLengthMeters, mySpec.HalfWidthMeters, myHeading,
                    otherCenter, otherSpec.HalfLengthMeters, otherSpec.HalfWidthMeters, otherHeading)
                - mySpec.SafetyMarginMeters - otherSpec.SafetyMarginMeters;

            // ── 同向跟车（本文件新增机制） ──
            //
            // 用户要的机制：前方车开出去几秒后，后车可以<b>同向出发、保持车距跟上去</b>，
            // 而不是先卡一下、然后判定冲突直接重规划绕路。
            //
            // 旧行为的病根：同向排队时后车被时空协商判成"冲突"，WaitSteps 一路涨到
            // DeadlockSteps，于是触发绕路。可绕路对同向车队毫无意义——前车就在我要去的
            // 那条路上，绕开只是换个地方再撞上，同时还多烧一次重规划预算。
            //
            // 【只在「净距确实够一格」时跳过协商（实测踩过两次）】
            // 曾把「车体未相交」当成可以跳过全部几何判据的条件。那是错的：
            // `IsClear` 是按最小边距判的宽松口径，它成立时两车车体仍可能只有
            // 0.48 m 间距——而 cap=0 只是目标速度，车会带着残余速度再前冲一步。
            // 原有的几何判据有一套「截断到安全弧长 + 反解制动曲线」的精确兜底，
            // 跳过它就等于撤掉唯一的防撞闸门，实测三条用例出现真实车体相交
            // （R01(10.242,8.525) × R02(10.725,8.525)）。
            //
            // 因此本分支只做一件事：<b>距离真的拉开到 FollowMinGapCells 以上时</b>，
            // 把这台前车从时空协商里摘掉，避免"前车已走远、后车还在等冲突"。
            // 距离不够时一律落到原判据，由它们按既有口径决定减速与硬停。
            if (IsSameDirectionFollower(agent, other))
            {
                var followGapCells = myGap / _grid.CellMeters;
                agent.FollowLeaderId = otherRobot.Id;

                if (followGapCells >= FollowMinGapCells)
                {
                    // 距离够了：同向出发，跳过得整段时空协商。
                    agent.FollowLaunchDelaySteps = 0;
                    continue;
                }

                // 距离不够：只记一笔"在跟车"，具体走多慢交给原判据。
                if (agent.FollowLaunchDelaySteps == 0)
                {
                    agent.FollowLaunchDelaySteps = FollowLaunchDelaySteps;
                }
            }

            // ⓪ 旋转扫掠占用：我在转（或即将转）时车体扫过外接圆，
            //    对方车体/扫掠圆伸进来就冻结我的旋转——「一车转弯另一车进入转弯范围」的正解。
            if (robot.IsRotatingNow)
            {
                var sweepClear = FootprintGeometry.IsSweepClear(
                    myCenter, mySpec, otherCenter, otherSpec, otherHeading, otherRobot.IsRotatingNow);
                if (!sweepClear)
                {
                    rotationAllowed = false;
                    reason = $"旋转扫掠被 R{otherRobot.Id:00} 占用";
                }
            }

            // 对方在转：它的扫掠圆是静止障碍，我的预测位姿不得伸进去。
            if (otherRobot.IsRotatingNow)
            {
                foreach (var mine in myPoses)
                {
                    if (mine.DistanceAlong / mySpeed > HorizonSeconds)
                    {
                        break;
                    }

                    var myPoint = new PointF((float)mine.X, (float)mine.Y);
                    if (FootprintGeometry.IsPoseOutsideSweep(myPoint, mySpec, mine.Heading, otherCenter, otherSpec))
                    {
                        continue;
                    }

                    var safe = SpeedLimitForConflict(mine.DistanceAlong, myGap, robot.Acceleration, dt);
                    if (safe < cap)
                    {
                        cap = safe;
                        reason = $"R{otherRobot.Id:00} 旋转扫掠区";
                    }

                    if (mine.DistanceAlong <= _grid.CellMeters)
                    {
                        blocked = true;
                        reason ??= $"R{otherRobot.Id:00} 旋转扫掠区（近距）";
                    }

                    break;
                }
            }

            // ① 当前占用：此刻两车矩形距离必须 > 双方边距和。
            if (!FootprintGeometry.IsClear(myCenter, mySpec, myHeading, otherCenter, otherSpec, otherHeading))
            {
                // 解决【后车紧跟前车，前车被逼停卡死】：
                // 只有当「对方在我车头前方（阻挡了我）」时才需要我停下避让；
                // 如果对方是在我车尾后方（追尾方/后车），前车绝不能因为后车贴近自己而刹停！
                // 否则后车一靠近，前车就动不了，导致两车永久锁死。
                var forwardVecX = Math.Cos(myHeading);
                var forwardVecY = Math.Sin(myHeading);
                var toOtherX = otherCenter.X - myCenter.X;
                var toOtherY = otherCenter.Y - myCenter.Y;
                var dotForward = (toOtherX * forwardVecX) + (toOtherY * forwardVecY);

                // 只有对方确实处于我的车头前方（dotForward > 0）才是我避让对方
                if (dotForward > 0.05d)
                {
                    blocked = true;
                    cap = 0d;
                    mustStopNow = true;
                    reason = $"前方贴近 R{otherRobot.Id:00}";
                    break;
                }

                // 对方在我车身后方跟车：我享有通行权迅速驶离，不在此处被归零截停！
            }

            // ②③④ 预测占用 × 目标冲突 × 时间窗：
            // 我的每个未来位姿 vs 对方当前+未来位姿，矩形距离不足且时间窗重叠 → 冲突。
            var otherSpeed = Math.Max(otherRobot.CurrentSpeed, 0.3);
            var otherPoses = PosesOf(otherRobot);

            // 【对方在我身后的同向跟车不得压我的 cap】
            //
            // `myGap` 是无向的最短车体间距：后车贴近时它同样极小，于是
            // `SpeedLimitForConflict` 反解出接近 0 的 cap —— 但又不置 blocked，
            // 于是返回 `TrafficDecision(0.0x, Reason: null)`：交通层把速度压到 0、
            // 却报不出任何原因。这就是长期存在的「零速且 reason 为空」黑箱，
            // 实测在三车环末段让 R02 停止移动（R03 就在它正后方一格）。
            //
            // ① 分支早已处理过这件事（dotForward > 0 才避让），而 ②③④ 漏了同样的门控。
            // 现在统一：对方的重心不在我车头方向，就不参与我的前进限速——
            // 我必须尽快驶离，而不是被后车拖住。相向/正交（dotForward ≈ 0）不受影响，
            // 因为它们的重心侧向偏移，dotForward 仍可能为正。
            var toOtherAlong = ((otherCenter.X - myCenter.X) * Math.Cos(myHeading))
                + ((otherCenter.Y - myCenter.Y) * Math.Sin(myHeading));
            var otherIsBehind = toOtherAlong < -0.05d
                && Math.Cos(myHeading - otherHeading) > 0.3d;

            if (!otherIsBehind)
            {

            // 【内层粗筛】把对方位姿按时间窗切成桶索引：只有时间接近的位姿才可能构成
            // 「时间窗重叠冲突」。原来是对每个 mine 遍历全部 theirs，即使两者到达时间
            // 相差几秒也照样做一次精确几何判定——这是 N²×P² 的真正来源。
            // 桶宽取时间窗本身，保证任何可能重叠的组合都落在相邻桶里，不漏判。
            // 【桶内计时仍用「弧长 ÷ 当前速度」，这是一处已知的保守近似】
            // 曾试着把它换成预测曲线的真实时刻，意图是让两侧时间口径完全对称。
            // 实测反而全面变差：停车占比 10.2% → 12.5%，重规划 12 → 19，让行后退 5 → 8。
            // 原因是对方的时间被系统性推迟后，桶里落进时域的位姿变少，
            // 相邻桶的覆盖关系变了，而窗口宽度 windowSeconds 仍按速度估算——
            // 两者不再匹配，反而制造出更多"看起来冲突"的组合。
            // 要改对必须连窗口宽度一起重新推导，属于阶段 3（冲突区域）的工作，此处不强行推进。
            var windowSeconds = (_grid.CellMeters / Math.Min(mySpeed, otherSpeed)) + (dt * 2);
            var maxTheirsTime = 0d;
            foreach (var p in otherPoses)
            {
                if (p.DistanceAlong / otherSpeed > maxTheirsTime)
                {
                    maxTheirsTime = p.DistanceAlong / otherSpeed;
                }
            }

            var bucketCount = (int)Math.Ceiling(maxTheirsTime / windowSeconds) + 1;
            var buckets = bucketCount > 0 && bucketCount < 4096
                ? new List<(double X, double Y, double Heading, double Time)>?[bucketCount]
                : null;

            if (buckets is not null)
            {
                foreach (var p in otherPoses)
                {
                    var time = p.DistanceAlong / otherSpeed;
                    if (time > HorizonSeconds)
                    {
                        break;
                    }

                    var index = (int)(time / windowSeconds);
                    if (index >= buckets.Length)
                    {
                        index = buckets.Length - 1;
                    }

                    (buckets[index] ??= new List<(double, double, double, double)>())
                        .Add((p.X, p.Y, p.Heading, time));
                }
            }

            foreach (var mine in myPoses)
            {
                // 用预测曲线求真实时刻，而不是「弧长 ÷ 当前速度」。
                // 后者把起步加速、拐角减速、原地旋转全部忽略，与对方的时间口径错位，
                // 冲突判定既漏判也误判（实测这一类占了停车的 60~85%）。
                if (!TryTimeAtDistance(robot.Id, mine.DistanceAlong, out var myTime))
                {
                    break;
                }

                if (myTime > HorizonSeconds)
                {
                    break;
                }

                var myPoint = new PointF((float)mine.X, (float)mine.Y);

                // 对方在「我到达这里的那一刻」的位置：这才是真正要比较的东西。
                //
                // 【旧实现比的是对方的当前位置】等价于宣称它会永远停在原地。
                // 对方在「我到达这里的那一刻」的位置：这才是真正要比较的东西。
                //
                // 【旧实现比的是对方的当前位置】等价于宣称它会永远停在原地。
                // 它明明正在开走，我也被判成必然冲突而停死——实测 80~100% 的停车来自这条。
                // 现在改成取同一时刻的插值位姿；对方那时已走远，就说明根本不冲突。
                if (TryPoseAtTime(otherRobot.Id, myTime, out var otherAtMyTime))
                {
                    var here = new PointF((float)otherAtMyTime.XMeters, (float)otherAtMyTime.YMeters);
                    if (!FootprintGeometry.IsClearFast(myPoint, mySpec, mine.Heading, here, otherSpec, otherAtMyTime.HeadingRadians))
                    {
                        // 优先级路权：十字交叉时胜出方直接通过，让步方减速停让
                        if (isCrossing && !isYielder)
                        {
                            continue;
                        }

                        // 【同向跟车：后车让前车，前车绝不被后车限速】
                        //
                        // 这是同向车流的唯一正解，也是「两车贴住互等」这类死锁的根治点。
                        // 实测现场（三车环末段）：R03 @ (19,12) 与 R02 @ (19,13) 同向紧邻，
                        // R03 在前却按「预测占用 R02」停下等后车，R02 又被 R03 的车体
                        // 物理挡死（几何兜底 usable=0），两车同向互锁直至超时。
                        //
                        // 同向时后车永远追不上前车（车速上限相同、路径重合），
                        // 所以「前车让后车」在任何情况下都没有意义，只会制造死锁。
                        // 因此：同向且对方<b>在我后方</b> → 它不参与我的限速判定。
                        // 同向且对方在我前方 → 正常跟车减速（下面各判据照常生效）。
                        if (Math.Cos(myHeading - otherHeading) > 0.5d)
                        {
                            var toOtherForward = ((otherCenter.X - myCenter.X) * Math.Cos(myHeading))
                                + ((otherCenter.Y - myCenter.Y) * Math.Sin(myHeading));
                            if (toOtherForward < 0d)
                            {
                                continue;
                            }
                        }

                        // 【动态冲突点持有者豁免】该格的路权已判给我，
                        // <b>正在等这个路口的那台车</b>再以「预测占用」为由压我，
                        // 会把刚定下来的裁决抵消掉，于是双方各自在不同格上互让、一起停死。
                        //
                        // 【豁免必须限定到「等我的车」】曾把持有者设成对整个
                        // foreach(other) 全部 continue，等于本步撤掉全部几何判据，
                        // 实测 80 车对撞（R01 × R02 相距 0.428 m）。
                        // 只对等待者豁免，其余车的物理安全判定照旧。
                        if (isConflictOwner && IsWaitingOnMyJunction(robot.Id, otherRobot.Id))
                        {
                            continue;
                        }

                        // 【关键门控：只有真需要刹车才算冲突】
                        //
                        // 实测数据：全部冲突记录中 93.6% 的步车根本没减速，26% 的判据
                        // 算出的安全速度已 ≥ MaxSpeed（1.5 m/s），即「就算执行了也不用减速」。
                        // 原实现只要几何重叠 + 时间窗接近就写 reason / 置 blocked，
                        // 于是 3 格（甚至 9 格）外的车也被记成「冲突」并触发重规划——
                        // 这正是「肉眼看着还很远却在重规划」的直接来源。
                        //
                        // 【为什么相向不能套这个门控】相向错车的破局依赖「我确实被判冲突」
                        // 这条事实去累积 WaitSteps，进而升级为让行/后退。双方迎面时安全速度
                        // 往往还很高（间距大），若按门控放行，两边都不会记账，
                        // 于是既不停也不退——单格通道直接死锁（实测该用例 90 s 无进展）。
                        var stopDistance = mine.DistanceAlong;
                        var safe = SpeedLimitForConflict(stopDistance, myGap, robot.Acceleration, dt);
                        if (!isOncoming && safe >= robot.CurrentSpeed && safe >= robot.MaxSpeed * 0.9d)
                        {
                            // 制动余量充足且非相向：不算冲突，继续沿路径检查更近的点。
                            continue;
                        }

                        if (safe < cap)
                        {
                            cap = safe;
                            reason = $"预测占用 R{otherRobot.Id:00}";
                        }

                        if (stopDistance <= _grid.CellMeters)
                        {
                            blocked = true;
                        }

                        continue;
                    }
                }
                else if (otherRobot.CurrentSpeed <= 0.05d
                    && !FootprintGeometry.IsClearFast(myPoint, mySpec, mine.Heading, otherCenter, otherSpec, otherHeading))
                {
                    // 若对方正交相遇且为让步方，或者正在路口等待本车通过，持有路权的本车不把对方当静态水泥墙直接锁死
                    if (isCrossing && !isYielder)
                    {
                        continue;
                    }

                    if (isConflictOwner && IsWaitingOnMyJunction(robot.Id, otherRobot.Id))
                    {
                        continue;
                    }

                    // 对方此刻静止（或已停住）且预测为空：它就是站在那里的障碍，
                    // 必须提前减速。这是唯一合理使用「当前位置」的情形。
                    var stopDistance = mine.DistanceAlong;
                    var safe = SpeedLimitForConflict(stopDistance, myGap, robot.Acceleration, dt);
                    if (safe < cap)
                    {
                        cap = safe;
                        reason = $"静止占用 R{otherRobot.Id:00}";
                    }

                    if (stopDistance <= _grid.CellMeters)
                    {
                        blocked = true;
                    }

                    continue;
                }

                if (buckets is null)
                {
                    // 时间窗过小导致桶数失控：退回原来的全量比较（保守，不改变正确性）。
                    if (ScanAllTheirs(
                        otherPoses, myPoint, mySpec, mine.Heading, otherSpec,
                        myTime, otherSpeed, windowSeconds, dt, _grid.CellMeters, myGap, robot,
                        ref cap, ref reason, ref blocked, otherRobot.Id, mine.DistanceAlong))
                    {
                        break;
                    }

                    continue;
                }

                // 只比较相邻 3 个桶（当前桶与前后各一个）：任何时间差 ≤ window 的组合必在其中。
                var centerBucket = (int)(myTime / windowSeconds);
                var conflictFound = false;
                for (var b = centerBucket - 1; b <= centerBucket + 1 && !conflictFound; b++)
                {
                    if (b < 0 || b >= buckets.Length || buckets[b] is not { } list)
                    {
                        continue;
                    }

                    foreach (var their in list)
                    {
                        // ④ 时间窗重叠：到达冲突点的时间差小于「通过该点所需时间」才构成冲突。
                        if (Math.Abs(myTime - their.Time) > windowSeconds)
                        {
                            continue;
                        }

                        var theirPoint = new PointF((float)their.X, (float)their.Y);
                        if (FootprintGeometry.IsClearFast(myPoint, mySpec, mine.Heading, theirPoint, otherSpec, their.Heading))
                        {
                            continue;
                        }

                        // 【路口路权：胜出方直接通过，让步方停在路口外等待】
                        //
                        // 这才是「一车停、一车不减速通过」的正确实现：
                        // 胜出方在这里 <b>无条件 continue</b>，连限速都不写，
                        // 于是它的 cap 保持 PositiveInfinity，可以按 MaxSpeed 直穿路口。
                        // 让步方走下面正常的限速/停让路径，在路口前停下等它过完。
                        //
                        // 前置条件是 isCrossing（朝向垂直 <b>且</b> 前瞻轨迹真有公共交汇格），
                        // 避免把相隔十几格的正交车误判成路口争用。
                        if (isCrossing && !isYielder)
                        {
                            continue;
                        }

                        // 动态冲突点持有者豁免（同「预测占用」分支，同样只限等待者）。
                        if (isConflictOwner && IsWaitingOnMyJunction(robot.Id, otherRobot.Id))
                        {
                            continue;
                        }

                        var safe = SpeedLimitForConflict(mine.DistanceAlong, myGap, robot.Acceleration, dt);

                        // 冲突成立：限速到能在冲突点前停住；近距冲突直接停让。
                        if (safe < cap)
                        {
                            cap = safe;
                            reason = $"时间窗冲突 R{otherRobot.Id:00}";
                        }

                        if (mine.DistanceAlong <= _grid.CellMeters)
                        {
                            blocked = true;
                        }

                        conflictFound = true;
                        break;
                    }
                }

                if (conflictFound)
                {
                    break;
                }
            }
            }

            // ⑤ 时空预约：下一格若被他车在<b>我到达的那段时间</b>占用，本步不得进入。
            //
            // 【从「格级独占」升级为「时段独占」】旧实现只要下一格在预约表里就 cap=0，
            // 完全不问对方几点走。对方两秒后才到、我现在完全来得及过去，也照停不误——
            // 这是车队在开阔地图上频繁停车与互锁的主因。
            //
            // 【为什么仍然要 cap=0 而不是按距离限速】格是空间资源，一旦时间窗真的重叠，
            // 不存在「慢慢挤进去」这回事。曾经改成按距离反解限速，结果限速恒卡在
            // √(2a·采样间距) ≈ 0.63 m/s，车以恒速爬进别人预约的格，协议失效、相向相遇直接互锁。
            //
            // 停车本身仍平滑：cap=0 只表示目标速度，机器人按本车最大常规制动能力降到 0。
            if (myPoses.Count > 0)
            {
                var nextCell = GridCellGeometry.CellAt(myPoses[0].X, myPoses[0].Y, _grid.CellMeters);
                if (nextCell != robot.CurrentCell)
                {
                    // 我抵达该格的时刻：按位姿弧长与当前速度估算（与预约侧同一口径）。
                    var arrivalSeconds = myPoses[0].DistanceAlong / mySpeed;
                    var departSeconds = arrivalSeconds + CellTransitSeconds(robot) + ReservationTrailSeconds;
                    var owner = _spaceTime.FindConflict(
                        nextCell,
                        robot.Id,
                        Math.Max(0d, arrivalSeconds - ReservationLeadSeconds),
                        departSeconds);

                    if (owner != 0)
                    {
                        var ownerAgent = FindAgent(owner);
                        var isOrthogonal = ownerAgent is not null && IsOrthogonalCrossing(robot, ownerAgent.Robot);
                        var ownerIsYielder = ownerAgent is not null && ReferenceEquals(
                            PriorityCalculator.DecideYielder(agent, PriorityInputOf(agent), ownerAgent, PriorityInputOf(ownerAgent)),
                            ownerAgent);

                        // 核心让行逻辑：仅在十字路口正交相遇时，若对方物理人不在 nextCell（人停在路口外等待），
                        // 且对方正在停让或为让步方，则本车作为路权方享有通行权直接通过
                        var ownerYieldingOutside = isOrthogonal
                            && ownerAgent!.Robot.CurrentCell != nextCell
                            && (ownerAgent.YieldCooldownSteps > 0 || ownerIsYielder);

                        // 【动态冲突点持有者的时段豁免】
                        //
                        // 这一条漏掉是整个机制失效的直接原因：前面 ②③④ 三个分支都给持有者
                        // 开了「正在等我的车」豁免，唯独 ⑤ 这条硬写入 `blocked = true; cap = 0`。
                        // 于是持有者刚拿到路口路权，下一步就被自己场上的时空预约表
                        // （等待者按预测把自己排进了同一时段）按成 0 速度——
                        // 路权给了它，通行能力却被这一条拿走了（实测 accel 3.6% → 11.3%：
                        // 车有路权、有路径、满速许可，却零速不动）。
                        //
                        // 豁免范围仍严格限定为「本步正在等我过路口的车」：那些车的预约
                        // 本来就是以「我会先过」为前提排出来的，反过来压我没有意义。
                        // 对其它车（含真正物理占着 nextCell 的）判据照常生效。
                        var ownerWaitingOnMe = ownerAgent is not null
                            && IsWaitingOnMyJunction(robot.Id, owner)
                            && IsConflictOwnerFor(robot.Id, nextCell);

                        if (!ownerYieldingOutside && !ownerWaitingOnMe)
                        {
                            blocked = true;
                            cap = 0d;
                            reason = $"时段被 R{owner:00} 预约";
                        }
                    }
                }
            }
        }

        // ── 后退防抢锁：对手车正在后退退让，本车严禁前冲抢占已释放的格子！──
        //
        // 用户核心死锁铁律：后退车腾出前方格子时，对方绝不能检测到格子被释放就直接前行！
        // 否则两车相对距离不变，后退被抵消，双方在新的格子里重新卡死。
        //
        // 核心安全距离保护：当对手处于后退退避期间，本车车头前方必须保留至少 1.5 格安全退让缓冲；
        // 间距不足时强制原地停等（cap = 0），绝不允许前冲贴脸抢占已释放的格位！
        if (agent.WaitRetreatOpponentId != 0)
        {
            var retreatTarget = FindAgent(agent.WaitRetreatOpponentId);
            if (retreatTarget is null || !retreatTarget.RetreatPending)
            {
                agent.WaitRetreatOpponentId = 0;
            }
            else
            {
                var dx = retreatTarget.Robot.Snapshot.XMeters - robot.Snapshot.XMeters;
                var dy = retreatTarget.Robot.Snapshot.YMeters - robot.Snapshot.YMeters;
                var travelCos = Math.Cos(myHeading);
                var travelSin = Math.Sin(myHeading);
                var along = (dx * travelCos) + (dy * travelSin);
                var lateral = Math.Abs((-dx * travelSin) + (dy * travelCos));

                // 侧向安全间距：本车半宽 + 对方半宽 + 0.1m 安全边隙
                var safeLateral = mySpec.HalfWidthMeters + retreatTarget.Robot.PhysicalSpec.HalfWidthMeters + 0.1d;

                // 仅当对方确实还在本车正前方同一走廊（侧向偏离在安全宽度内）且距离不足 1.2 格时才停等；
                // 一旦对方已退开、或已闪开到侧向车道，立刻解除锁定，胜出方无缝起步！
                if (along > 0 && along <= _grid.CellMeters * 1.2d && lateral < safeLateral)
                {
                    blocked = true;
                    cap = 0d;
                    reason = $"等待 R{agent.WaitRetreatOpponentId:00} 退避";
                }
                else
                {
                    agent.WaitRetreatOpponentId = 0;
                }
            }
        }

        // 【实质停住必须等价于 blocked】
        //
        // 见 EffectiveStallSpeedMetersPerSecond 的注释：cap 被几何制动曲线压低到 0.0x 时，
        // 车在调度意义上已经停住，但 blocked 仍为 false，于是等待计数不增长，
        // 让行分级、饥饿仲裁、重规划预算全部失明——这是「交通层放行却零速不动」
        // 最主要的来源（实测占零速样本的 99.5%）。
        //
        // 为什么不直接依赖 LastReason 非空：reason 只说明「有判据写过值」，
        // 不说明「本车真的走不动」。1 格外的远距冲突也会写 reason，
        // 那种情况车仍在正常行进，不该记账。
        if (!blocked
            && !double.IsPositiveInfinity(cap)
            && (cap <= EffectiveStallSpeedMetersPerSecond || robot.CurrentSpeed <= EffectiveStallSpeedMetersPerSecond))
        {
            blocked = true;
            cap = 0d;
            reason ??= "低速等待";
        }

        if (blocked)
        {
            agent.WaitSteps++;
            agent.WaitTenureSteps++;

            // 路口等待单独记一笔：持有者不占我的 NextCell，互等判据看不到它，
            // 只能靠这个计数器让「等路口」也能升级为让行/后退。
            if (conflictWaitOwnerId != 0)
            {
                agent.ConflictWaitSteps++;
                agent.ConflictWaitOwnerId = conflictWaitOwnerId;
            }
            else
            {
                agent.ConflictWaitSteps = 0;
                agent.ConflictWaitOwnerId = 0;
            }

            // 拥堵记忆：被压住的格（下一格与当前格）记账，供绕路与派题回避。
            if (myPoses.Count > 0)
            {
                RecordCongestion(GridCellGeometry.CellAt(myPoses[0].X, myPoses[0].Y, _grid.CellMeters));
            }

            // 重规划预算：到达阈值才申请，且受最小间隔与连续次数约束——【重规划收敛准则】
            //
            // 【回归教训（实测）】曾把 isCrossingConflict 从「靠停等解决」排除项里
            // 移除，并意图让交叉冲突直接进重规划候选。结果三条用例失败：
            //   · 四车随机跑 → 真实车体碰撞（R01 × R02 相距 0.428 m）；
            //   · 十字路口一方停一方过 → 双方都停（4 步 / 44 步）；
            //   · 重规划受预算约束 → 单格通道 90 s 内无进展。
            // 原因：交叉场景的破局依赖「一方停让 + 段授权」的串行握手，
            // 让双方都去换路只会把冲突搬到新路径上，且换路期间限速被撤，
            // 几何硬校验兜底时已经贴上。
            //
            // 因此保留原策略：交叉冲突与排队等待优先靠停等 + 让行解决；
            // 「仅一方重规划」由 Step 的簇裁决保证（簇内只留优先级最低者）。
            var isWaitingForResource = reason?.StartsWith("排队等待") == true;
            var isDistantObstacle = false;
            if (myPoses.Count > 0)
            {
                // 获取当前被阻塞点的实际物理距离
                for (var pIdx = 0; pIdx < Math.Min(myPoses.Count, 10); pIdx++)
                {
                    var pCell = GridCellGeometry.CellAt(myPoses[pIdx].X, myPoses[pIdx].Y, _grid.CellMeters);
                    if (_occupancy.OccupantOf(pCell, robot.Id) != 0 || _spaceTime.FindConflict(pCell, robot.Id, 0d, 3d) != 0)
                    {
                        if (myPoses[pIdx].DistanceAlong > _grid.CellMeters * 2.5)
                        {
                            isDistantObstacle = true;
                        }
                        break;
                    }
                }
            }

            // 交叉格冲突判断（十字/T 字垂直汇流相遇冲突）：这类冲突在短时间内优先靠停等 + 让行解决。
            // 但若等待已达到 DeadlockSteps 且双方仍未解开，说明停等已经失效，不再封锁重规划，允许自适应绕行。
            var isCrossingConflict = false;
            if (reason != null && agent.WaitSteps < DeadlockSteps)
            {
                foreach (var other in _agents)
                {
                    if (!ReferenceEquals(other, agent)
                        && reason.Contains($"R{other.Robot.Id:00}")
                        && IsOrthogonalCrossing(robot, other.Robot))
                    {
                        isCrossingConflict = true;
                        break;
                    }
                }
            }

            // 等待段授权：正常流水中前车过弯只需 0.2~0.4s，在此期间（WaitSteps < DeadlockSteps）依靠停等解决，绝不随意重规划。
            // 但若前车停滞、下游拥堵或已到达阻塞通道，导致等待步数持续达到或超过死锁阈值，
            // 说明停等已经彻底失效，不再封锁重规划，允许后车自适应换道绕行！
            var isShortWaitSegment = reason?.StartsWith("等待段授权") == true && agent.WaitSteps < DeadlockSteps;

            var canResolveByStopWaiting = isCrossingConflict
                || isWaitingForResource
                || isDistantObstacle
                || isShortWaitSegment
                || reason?.Contains("退避") == true;

            var replanAllowed = !canResolveByStopWaiting
                && agent.ReplanCooldownSteps >= TrafficAgent.ReplanMinIntervalSteps
                && agent.ConsecutiveReplans < TrafficAgent.ReplanMaxPerEpisode;
            var mustReplan = agent.WaitSteps >= DeadlockSteps
                && robot.Mode == RobotMode.Auto
                && replanAllowed;

            // 【本分支返回 0d，这是有意的，不是 bug】
            //
            // `if (blocked)` 内部三元恒等于 0d，读起来像「无条件硬停」，
            // 上方还留着两遍「不要一律归零」的旧注释——曾经据此把它改成 `cap`，
            // 结果<b>窄通道相向、单格通道后退、预约冲突授权、狭窄通道恢复</b>
            // 共 5 条用例全部失败（R01/R02 永远到不了终点）。实测确认：
            // 这些场景的破局恰好依赖「被压住即真停」，因为停住才会让
            // WaitSteps 累积到死锁阈值，进而触发让行分级与后退。
            // 若改成 cap，车会以 0.1~0.3 m/s 无限蠕行，等待计数照样涨，
            // 但视觉上一直占着通道，对方也进不来，形成「双方都在爬」的双输局面。
            //
            // 因此：blocked 一律返回 0d（目标速度 0，由机器人按本车最大常规
            // 制动能力平滑降到 0，不是瞬停）；cap 的几何制动曲线在
            // <b>未被 blocked 但被限速</b>的分支里仍然生效（见下方 return）。
            return new TrafficDecision(
                blocked ? 0d : cap,
                MustReplan: mustReplan,
                Reason: reason,
                RotationAllowed: rotationAllowed,
                MustStopNow: mustStopNow);
        }

        // 未被压住：步内等待计数归零；资历只在真正获得通行权（往前走了一格）
        // 时清零——松一下又堵住不丢排队位置。
        //
        // 【不能用速度当判据】改为按减速度平滑后，被压住的车会以极低速度爬行，
        // 速度恒 > 0 却没有真正让出拥堵；若用它清零资历，预约仲裁永远不会
        // 授权给久等者，相向相遇就死锁。只有所在格变了才算获得通行权。
        agent.WaitSteps = 0;
        agent.ConflictWaitSteps = 0;
        agent.ConflictWaitOwnerId = 0;
        var observedCell = robot.CurrentCell;
        if (agent.LastObservedCell is { } previousCell && previousCell != observedCell)
        {
            agent.WaitTenureSteps = 0;
            agent.ConsecutiveReplans = 0;
        }

        agent.LastObservedCell = observedCell;

        return double.IsPositiveInfinity(cap)
            ? new TrafficDecision(double.PositiveInfinity, RotationAllowed: rotationAllowed)
            : new TrafficDecision(cap, Reason: reason, RotationAllowed: rotationAllowed);
    }
    /// <summary>
    /// 「实质停住」的速度阈值（m/s）：限速低于它时，车走过一格需要 11 秒以上，
    /// 在调度意义上等同于停住。
    /// <para>
    /// <b>为什么需要这个判据：</b><c>blocked</c> 原本只在「冲突点落在 1 格内」时置真，
    /// 而 <see cref="SpeedLimitForConflict"/> 用 <c>min(位姿距离, 车体间距)</c> 反解限速——
    /// 车体间距很小时 <c>cap</c> 可以低到 0.001 m/s。于是车在 3~8 格外就停住不动，
    /// 却<b>永远不算 blocked</b>，<see cref="TrafficAgent.WaitSteps"/> 恒为 0，
    /// 让行分级、饥饿仲裁（150/450/600 步）与重规划预算全部失明，只能干等到随机派题。
    /// </para>
    /// <para>
    /// 实测（36×24 货架仓 / 8 车 / 120 s，<c>ui-diag</c>）：stopped 30.9%，
    /// 其中 99.5% 的零速样本属于「cap 有限但 blocked=false」，单台最长连续零速 56 秒。
    /// </para>
    /// </summary>
    private const double EffectiveStallSpeedMetersPerSecond = 0.15d;

    /// <summary>拥堵记忆记账：权重封顶，重复拥堵快速抬头。</summary>
    private void RecordCongestion(GridPoint cell)
    {
        var current = _congestion.TryGetValue(cell, out var weight) ? weight : 0d;
        _congestion[cell] = Math.Min(current + 0.25, CongestionWeightMax);
    }

    // ══════════════════════════════════════════════════════════════════
    // 运动段授权（确定性距离指令的交通侧）
    // ══════════════════════════════════════════════════════════════════

    /// <summary>
    /// <b>段授权主流程</b>：先按「实际离开」释放，再给等待中的车发放新段。
    /// <para>
    /// <b>与普通预约的关系：</b>两者共用一张 <see cref="SpaceTimeTable"/>，
    /// 区别只在 <see cref="Reservation.HeldSegment"/>：普通预约每步重建，
    /// Held 条目跨步保留。这样只有一套冲突判定、一套释放时机，
    /// 不存在「三套裁决互相打架」的问题。
    /// </para>
    /// <para>
    /// <b>为什么授权是事件而不是每步限速：</b>每步算一次速度上限时，授权在两步之间
    /// 就可能翻转——A 车刚拿到格，下一步 B 车等待资历涨一格、优先级反超，
    /// 同一格就改判给 B，而 A 已经开进去了。段授权把仲裁频率从「每步」降到「每段」。
    /// </para>
    /// </summary>
    private void GrantSegments()
    {
        var agent = null as TrafficAgent;
        foreach (var a in _agents)
        {
            var robotA = a.Robot;

            // ① 释放：按「实际完成的段号」结合「真实物理占用」删掉对应 Held 条目。
            //    只有在段号已完成且车体物理上彻底脱离旧格时才释放，杜绝车尾残留时旧格被他人抢占。
            var completed = robotA.CompletedSegmentCount;
            if (completed > 0)
            {
                var currentPhysicalCells = _occupancy.Of(robotA.Id);
                _spaceTime.RemoveHeldBelowSegment(robotA.Id, completed, currentPhysicalCells);
            }

            // ② 对齐：持有区间必须与授权区间一致。
            //
            // 【为什么必须有这一步】路径重建会把授权上界重置为 -1，
            // 但 Held 条目还留在表里——于是「资源被该车持有、它自己却没授权」，
            // 其他车也拿不到这段路，形成双向死锁。实测：窄通道相向时
            // R01 held=[2] 却 v=0 且无被压原因（卡在门控里）。
            // 每步把 Held 收敛到「当前段..授权上界」，任何一侧变化都会立即对齐。
            var gateOn = robotA.SegmentGateEnabled;
            if (!gateOn)
            {
                // 门控没开（尚未参与段化）：不该持有任何段。
                _spaceTime.RemoveHeldOf(robotA.Id);
            }
            else
            {
                var lower = robotA.CurrentSegment?.Index ?? int.MaxValue;
                var upper = robotA.GrantedThroughSegment;

                // 【让行/退让中的车不得被清掉手持段】——修复「让行者永久卡死」
                //
                // 死循环现场：R01 被判让行冷却 → 第 2757 行跳过续授 → 这里 upper&lt;lower
                // 触发 RemoveHeldOf 清空持有 → IsSegmentGranted 变 false →
                // 段门控把它钉在段起点走不动 → 冷却结束重新申请，但脚下格已被他车预约
                // → 再判让行 → 无限循环。实测 R01 连续 1534 步（25.6%）零速不动。
                //
                // 让行的语义是「把<b>前方</b>的路让出去」，不是「连自己脚下的路也交出去」。
                // 因此让行/退让期间只收缩到「当前段」为止，保留脚下次序最小的那一段持有。
                var yieldingNow = a.YieldCooldownSteps > 0 || a.RetreatPending;
                if (upper < lower)
                {
                    if (yieldingNow && lower != int.MaxValue)
                    {
                        // 让行中：保留当前段（脚下这一格），只清掉更远的段。
                        _spaceTime.RetainHeldSegments(robotA.Id, lower, lower);
                    }
                    else
                    {
                        // 当前段未授权且不在让行：不该持有任何段。
                        _spaceTime.RemoveHeldOf(robotA.Id);
                    }
                }
                else
                {
                    _spaceTime.RetainHeldSegments(robotA.Id, lower, upper);
                }
            }

            if (robotA.IsStopped || robotA.Mode != RobotMode.Auto)
            {
                continue;
            }

            // ③ 发放：<b>前瞻式续授</b>——不管当前段是否已授权，都尝试把授权区间向前延伸。
            //
            // 【为什么必须续授而不是「未授权才授」】最初只在当前段未授权时尝试，
            // 且每次最多授 2 段。结果车跑到第 2 段末时第 3 段还没授，只能在段末停车等待——
            // 实测表现为「第 460 步 0.1595 → 0」的硬停，等于每 2.75 m 停一次。
            // 需求要的正是「提前申请后续段授权，确保连续衔接」。
            if (robotA.CurrentSegment is not { } segment)
            {
                continue;
            }

            if (a.YieldCooldownSteps > 0 || a.RetreatPending)
            {
                continue;
            }

            // 从「当前段」与「已授权上界 + 1」中取较大者开始延伸：
            //   · 当前段未授权 → 从当前段开始（首次授权）；
            //   · 当前段已授权 → 从下一段开始（续授）。
            var from = Math.Max(segment.Index, robotA.GrantedThroughSegment + 1);
            if (from >= robotA.Segments.Count)
            {
                continue;
            }

            // 只在「段末不转向」时续授：转向必须在本段末停稳后完成，
            // 转向期间持有下一段毫无意义（它不会立即使用），反而占死走廊。
            if (from > segment.Index && segment.EndsInTurn)
            {
                continue;
            }

            TryGrantSegmentsFrom(a, robotA.Segments[from]);
        }
    }

    /// <summary>
    /// 判断挡住本车前进的 <paramref name="blockerId"/> 是否与本车<b>同向</b>。
    /// <para>
    /// <b>为什么必须区分同向/相向：</b>两者的正确处置完全相反——
    /// </para>
    /// <list type="bullet">
    ///   <item><b>同向跟车</b>：前车会一直向前开走，后车只需原地排队。此时后车的预约<b>必须</b>
    ///         在前车车体处截断，否则会把前车的下一格预约走，反过来把前车锁死（互锁）。</item>
    ///   <item><b>相向错车</b>：双方都在往对方身上挤，谁也走不掉。破局依赖后方让行/后退，
    ///         而触发条件正是「预约冲突累积到 WaitSteps 阈值」。此时预约<b>绝不能</b>截断，
    ///         否则双方都停在各自车尾、谁都不记账，永远等不到后退（实测 3 条窄通道用例失败）。</item>
    /// </list>
    /// <para>
    /// 判据用双方车头朝向的点积：&gt; 0 视为同向。阈值取 0.5（约 ±60°），
    /// 让「略微斜着靠近」仍算同向，而垂直交叉不会误判成跟车。
    /// </para>
    /// </summary>
    private bool IsSameDirectionOccupant(IRobot robot, int blockerId)
    {
        var blocker = FindAgent(blockerId);
        if (blocker is null)
        {
            return false;
        }

        var myHeading = robot.Snapshot.HeadingRadians;
        var otherHeading = blocker.Robot.Snapshot.HeadingRadians;
        return Math.Cos(myHeading - otherHeading) > 0.5d;
    }

    /// <summary>
    /// 找出「让本车拿不到段授权的车」（只读诊断，不参与裁决）。
    /// <para>
    /// 判定顺序刻意与 <see cref="TryHoldSegmentPrefix"/> 一致，否则归因会和真实拒绝原因错位：
    /// 先看 Held 持有者，再看物理占用者，最后看「他车当前格恰好是我段内某格」。
    /// 全部不命中返回 0（无明确阻挡者——多为本车尚无路径或段已被自身逻辑截断）。
    /// </para>
    /// </summary>
    private int FindGrantBlocker(TrafficAgent agent)
    {
        var robot = agent.Robot;

        // 显式标注非空类型：CurrentSegment 是 MotionSegment?，用 var 会把 Cells 访问判成可空。
        if (robot.CurrentSegment is not { } segment)
        {
            return 0;
        }

        var cells = segment.Cells;
        if (cells.Count == 0)
        {
            return 0;
        }

        // ① 他车 Held（与 TryHoldSegmentPrefix 的第一条判据一致）。
        if (_spaceTime.FindHeldConflictOwner(cells, robot.Id, out var holder) is not null)
        {
            return holder;
        }

        // ② 他车物理占用 / 他车当前格。
        foreach (var cell in cells)
        {
            var occupant = _occupancy.OccupantOf(cell, robot.Id);
            if (occupant != 0)
            {
                return occupant;
            }

            foreach (var other in _agents)
            {
                if (ReferenceEquals(other, agent))
                {
                    continue;
                }

                if (other.Robot.CurrentCell == cell)
                {
                    return other.Robot.Id;
                }
            }
        }

        return 0;
    }

    /// <summary>
    /// 尝试为某台车从指定段开始连续授权（支持跨段连授与<b>前缀授权</b>）。
    /// <para>
    /// <b>前缀授权为什么不等于「按格预约」：</b>资源宽裕时一整段一次授权到位，
    /// 授权频率是「每段一次」而不是「每格一次」；只有段的前缀里出现他车
    /// （窄通道相向、路口交汇）时才退化为「能授多少授多少」。
    /// 这样段长与格数的取舍是自适应的，而不是全局固定。
    /// </para>
    /// <para>
    /// <b>前缀授权为什么必须存在：</b>单格宽通道里「整段全空」永远不成立
    /// （两车分别在通道两端，各自段都覆盖整条通道），双方永久互等。
    /// </para>
    /// </summary>
    private void TryGrantSegmentsFrom(TrafficAgent agent, MotionSegment first)
    {
        var robot = agent.Robot;
        var segments = robot.Segments;

        var grantedSegment = -1;
        var grantedCells = 0;

        for (var i = first.Index; i < segments.Count && i - first.Index < MaxChainedSegments; i++)
        {
            var candidate = segments[i];
            var reserved = TryHoldSegmentPrefix(agent, candidate);
            if (reserved <= 0)
            {
                break;
            }

            grantedSegment = i;
            grantedCells = reserved;

            // 只授到前缀（未覆盖整段）或该段末要转向：都不能再往后连授。
            if (reserved < candidate.Cells.Count || candidate.EndsInTurn)
            {
                break;
            }
        }

        if (grantedSegment < first.Index)
        {
            return;
        }

        robot.GrantSegmentThrough(grantedSegment);
        robot.SegmentGateEnabled = true;
        agent.SegmentGrantCount++;

        if (MetricsEnabled)
        {
            Metrics.OnSegmentGrant();
        }

        var total = segments[grantedSegment].Cells.Count;
        var suffix = grantedCells < total ? $"（前缀 {grantedCells}/{total} 格）" : string.Empty;
        LastArbitration = $"R{robot.Id:00} 段授权 → 段 {first.Index}..{grantedSegment}{suffix}";
    }

    /// <summary>
    /// 尝试为单个段登记<b>可行前缀</b>的 Held 预约，返回成功登记的格数（0 表示一格都不行）。
    /// <para>
    /// 满足以下任一条件即停止延长前缀：
    /// </para>
    /// <list type="bullet">
    ///   <item>该格被他车 Held（已承诺给别人）；</item>
    ///   <item>该格被他车当前真实占用（含停机车——它是物理占着位置的矩形）。</item>
    /// </list>
    /// <para>
    /// <b>为什么只查 Held 不查普通预约：</b>普通预约是预测，每步会重排；
    /// 拿它做持有判定等于把「预测」当「承诺」，永远授不出权。
    /// </para>
    /// </summary>
    private int TryHoldSegmentPrefix(TrafficAgent agent, MotionSegment segment)
    {
        var robot = agent.Robot;
        var usable = new List<GridPoint>(segment.Cells.Count);

        // 首个被拒格的原因类别：供只读诊断统计「为什么授不下去」。
        string? denyReason = null;

        // 本车当前车体真实压住的格：这些格我<b>已经在里面</b>，物理事实优先于任何
        // 他车的预约承诺。若让 Held 判据在这里生效，后车一旦把前缀伸进我脚下，
        // 我就永远拿不到自己当前段的授权——表现为「前后车一起卡死」，
        // 而正确行为是前车照常驶离、后车等待。实测该情形占段授权等待的 26%（2036 次判定）。
        var myOccupied = _occupancy.Of(robot.Id);

        foreach (var cell in segment.Cells)
        {
            var isMyCurrent = cell == robot.CurrentCell || myOccupied.Contains(cell);

            // 若前方格属于受控路口资源（Intersection），且本车尚未获得该路口的通行授权：
            // 绝对不能越权预占，段前缀授权必须在进入路口前严格截断！
            var res = _resourceManager.FindByCell(cell);
            if (res is not null && !isMyCurrent && !res.IsHeldBy(robot.Id) && res.Type == TrafficResourceType.Intersection)
            {
                denyReason = $"未持有路口授权 {res.Name}";
                break;
            }

            // 他车 Held：已承诺给别人（我自己已压住的格除外，理由见上）。
            if (!isMyCurrent && _spaceTime.FindHeldConflict([cell], robot.Id) is not null)
            {
                // 【关键区分】被拒的格若正是<b>本车当前真实所在的格</b>，
                // 说明他车的 Held 承诺压住了我自己的车身——这是「后车请求前车所在格反锁前车」的
                // 直接判据。正常排队不会出现这种情况：排在别人后面时被拒的是前方格，不是自己脚下的格。
                denyReason = cell == robot.CurrentCell
                    ? "他车Held压住我当前格"
                    : "他车Held持有前方格";
                break;
            }

            // 他车当前真实物理占用（PhysicalOccupancy，按车体矩形真实占地，绝不仅看中心格）。
            var occupant = _occupancy.OccupantOf(cell, robot.Id);
            if (occupant != 0)
            {
                denyReason = "他车物理占用";
                break;
            }

            // 停机车或未录入占用者的兜底检查
            var blockedByOther = false;
            foreach (var other in _agents)
            {
                if (ReferenceEquals(other, agent))
                {
                    continue;
                }

                if (other.Robot.CurrentCell == cell)
                {
                    blockedByOther = true;
                    break;
                }
            }

            if (blockedByOther)
            {
                denyReason = "他车当前格阻挡";
                break;
            }

            usable.Add(cell);
        }

        if (denyReason is not null && MetricsEnabled)
        {
            Metrics.OnGrantDeny(denyReason);
        }

        // 【饥饿保障】若整段都被卡住一格都拿不到，而本车已等过饥饿阈值，
        // 则强行授出「本车所在格之外的第一格」——否则相向两车会永久互等：
        // 双方都持有自己那一侧、都拿不到对方那一格，谁都不退。
        //
        // 这只在「本车已严重饥饿」时触发，且只抢一格，不整段抢占，
        // 因此不会把正常车流挡死。抢到之后对方会被判定为「待避」，
        // 由既有让行分级（停让 → 后退）把路让开。
        if (usable.Count == 0 && agent.WaitTenureSteps >= TrafficAgent.TenureGrantSteps)
        {
            var firstCell = segment.Cells[0];
            usable.Add(firstCell);
        }

        // 【授权前的轨迹级安全校验】——当前<b>关闭</b>，保留实现供后续研究。
        //
        // 实测结论：仅靠「授权前一次性轨迹校验」不足以承担执行期安全责任。
        // 授权覆盖整段（2.2 m ≈ 3.4 s），而他车状态在这段时间内会变化：
        // 它可能因为前方拥堵而没按时走开，于是「我 1.2 s 后到第 5 格，它那时已离开」
        // 这个快照假设失效。实测八十台场景第 170 步出现 R26 × R28 车体相交。
        //
        // 要真正替代执行期限速，授权必须<i>每步重验</i>（已尝试，会让 80 台
        // 性能用例与 15 条协调用例同时失败，因为重验本身改变了授权的时序语义），
        // 正确做法需要把时间维度引入段授权协议本身，属独立课题。
        // 在此之前保留逐帧几何限速作为执行期安全网。
        // usable = TrimPrefixByTrajectory(agent, segment, usable);

        // 原子登记：授权与预约同时成立才算成功。
        foreach (var cell in usable)
        {
            _spaceTime.Add(new Reservation(
                cell, robot.Id, 0d, HorizonSeconds + OccupancyMarginSeconds,
                agent.WaitTenureSteps, segment.Index));
        }

        return usable.Count;
    }

    /// <summary>
    /// <b>轨迹级安全校验</b>：按时间参数化轨迹判断「本车经过 <paramref name="candidate"/>
    /// 中每一格的时刻」与「他车占据同格的时刻」是否重叠，把前缀截短到第一个不安全格之前。
    /// <para>
    /// <b>为什么必须在授权前做：</b>只有授权前的校验通过，「已授权 = 这段时间这条路安全」
    /// 才成立，执行期间才敢不再叠加限速。若把校验留到执行中（逐帧几何限速），
    /// 那就是本阶段要消灭的「运动过程中临时干预」。
    /// </para>
    /// <para>
    /// <b>比他车静止判定强在哪：</b>旧路径只排除「他车现在占着该格」。他车正在开过来、
    /// 三秒后正好与我同时到，旧判据完全看不见；时间轴一配上就能判出来。
    /// </para>
    /// <para>
    /// <b>刻意保守的两点：</b>
    /// </para>
    /// <list type="bullet">
    ///   <item>他车轨迹未知（超出预测时域）时按<b>冲突</b>处理，不按空闲——宁可多等一步；</item>
    ///   <item>双方各留 <see cref="ReservationLeadSeconds"/> / <see cref="ReservationTrailSeconds"/>
    ///         余量，允许「我刚走你刚到」这种错时复用。</item>
    /// </list>
    /// </summary>
    private List<GridPoint> TrimPrefixByTrajectory(
        TrafficAgent agent, MotionSegment segment, List<GridPoint> candidate)
    {
        if (candidate.Count == 0)
        {
            return candidate;
        }

        var robot = agent.Robot;
        var myTimed = robot.PredictTimedPoses(SampleSpacingMeters, HorizonSeconds);
        if (myTimed.Count == 0)
        {
            // 我和他车都在等/静止：没有未来轨迹就没有时间轴冲突，交给格级排他处理。
            return candidate;
        }

        // 我进入每个「新格」的时刻。预测点按弧长递增，格号变化即为进入该格。
        var myArrivals = BuildCellArrivals(robot.CurrentCell, myTimed, _grid.CellMeters);

        // 只校验前缀命中的格；前缀外本来就没授权，不必算。
        var limit = candidate.Count;
        for (var k = 0; k < candidate.Count; k++)
        {
            var cell = candidate[k];

            // 我几时到、几时离开这一格（离开 ≈ 到下一格的时刻）。
            if (!myArrivals.TryGetValue(cell, out var myEnter))
            {
                // 预测时域（HorizonSeconds）没覆盖到这一格。
                //
                // 【这里必须「通过」而不是「拒绝」】时域外只说明「我几时到还不确定」，
                // 不说明「有冲突」。把它当冲突会让所有长段直接授权失败——
                // 实测单车无障碍场景一步都授不出权（3 条授权用例当场挂掉）。
                //
                // 真正的安全边界由另外两道闸把住：
                //   · 时域内的格已在此处逐格校验；
                //   · 时域外的格要真正进入，必须等机器人走近后重新授权，
                //     届时它会落进时域、被正常校验。
                // 因此「时域外即放行」不会漏判，只是把校验推迟到更近的时刻。
                continue;
            }

            var myLeave = myEnter + CellTransitSeconds(robot) + ReservationTrailSeconds;
            if (HasTrajectoryConflict(agent, cell, myEnter, myLeave))
            {
                limit = k;
                break;
            }
        }

        if (limit >= candidate.Count)
        {
            return candidate;
        }

        return candidate.GetRange(0, limit);
    }

    /// <summary>
    /// 时间参数化位姿序列 → 「进入某格的时刻」映射。
    /// <para>
    /// 同一个格可能被多次进入（绕路/回头），只保留<b>最早</b>一次：那是最危险的时刻，
    /// 后面再经过时对方早已知道这一格被占用过。
    /// </para>
    /// </summary>
    private static Dictionary<GridPoint, double> BuildCellArrivals(
        GridPoint startCell, IReadOnlyList<TimedPose> timed, double cellMeters)
    {
        var arrivals = new Dictionary<GridPoint, double>();
        var last = startCell;
        foreach (var pose in timed)
        {
            var cell = GridCellGeometry.CellAt(pose.XMeters, pose.YMeters, cellMeters);
            if (cell == last)
            {
                continue;
            }

            if (!arrivals.ContainsKey(cell))
            {
                arrivals[cell] = pose.TimeSeconds;
            }

            last = cell;
        }

        return arrivals;
    }

    /// <summary>
    /// 我的时间窗 [<paramref name="myEnter"/>, <paramref name="myLeave"/>] 是否与任何他车
    /// 占据 <paramref name="cell"/> 的时间窗重叠。
    /// </summary>
    private bool HasTrajectoryConflict(
        TrafficAgent agent, GridPoint cell, double myEnter, double myLeave)
    {
        var robot = agent.Robot;
        var cellMeters = _grid.CellMeters;

        // 窗口两端各留余量：允许「我刚走你刚到」的错时复用，
        // 与预约表同一口径（同一套余量，避免两处判据不一致）。
        var start = Math.Max(0d, myEnter - ReservationLeadSeconds);
        var end = myLeave + ReservationTrailSeconds;

        // ① 普通预约（每步重建的预测）：说明对方计划在这段时间用这一格。
        foreach (var entry in _spaceTime.Of(cell))
        {
            if (entry.RobotId == robot.Id)
            {
                continue;
            }

            if (start < entry.EndSeconds && entry.StartSeconds < end)
            {
                return true;
            }
        }

        // ② 他车真实轨迹：预约表只覆盖时域内的预测，窄通道慢速场景下对方可能
        //    还没写进预约表就已经在路上。直接按它的时间参数化轨迹再判一次。
        foreach (var other in _agents)
        {
            if (ReferenceEquals(other, agent))
            {
                continue;
            }

            var otherRobot = other.Robot;
            if (otherRobot.IsStopped)
            {
                // 完全停止的车：只看它是否物理压在这一格上。
                if (otherRobot.CurrentCell == cell)
                {
                    return true;
                }

                continue;
            }

            var otherTimed = otherRobot.PredictTimedPoses(SampleSpacingMeters, HorizonSeconds);
            if (otherTimed.Count == 0)
            {
                // 它不动（速度、路径均为空）：等价于停在原地。
                if (otherRobot.CurrentCell == cell)
                {
                    return true;
                }

                continue;
            }

            var otherArrivals = BuildCellArrivals(otherRobot.CurrentCell, otherTimed, cellMeters);
            if (!otherArrivals.TryGetValue(cell, out var otherEnter))
            {
                continue;
            }

            var otherLeave = otherEnter + CellTransitSeconds(otherRobot) + ReservationTrailSeconds;
            if (start < otherLeave && otherEnter < end)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// 单次连续授权的段数上限。取 2：允许「本段 + 下一段」跨段连续通行，
    /// 但不允许一次占住三段以上的走廊。
    /// </summary>
    private const int MaxChainedSegments = 2;

    /// <summary>
    /// 前瞻扫描未来路径上的关键交通资源（路口与通道），提前构建并提交申请凭证。
    /// 优先锁定眼前的最近目标资源，若连续存在直接关联的复合资源则通过原子事务接口申请。
    /// </summary>
    private void SubmitResourceRequestsAhead(TrafficAgent agent)
    {
        var robot = agent.Robot;
        if (robot.Arrived)
        {
            return;
        }

        var segments = robot.Segments;
        if (segments.Count == 0)
        {
            return;
        }

        TrafficResource? targetRes = null;
        var startIdx = robot.CurrentSegment?.Index ?? 0;

        for (var s = startIdx; s < Math.Min(segments.Count, startIdx + 3); s++)
        {
            var seg = segments[s];
            for (var c = 0; c < seg.Cells.Count; c++)
            {
                var cell = seg.Cells[c];
                var res = _resourceManager.FindByCell(cell);
                if (res is not null && !res.IsHeldBy(robot.Id))
                {
                    targetRes = res;
                    break;
                }
            }
            if (targetRes is not null)
            {
                break;
            }
        }

        if (targetRes is null)
        {
            return;
        }

        var resTrajectory = new List<GridPoint>();
        var lastCell = new GridPoint(-1, -1);
        for (var s = startIdx; s < Math.Min(segments.Count, startIdx + 3); s++)
        {
            var seg = segments[s];
            for (var c = 0; c < seg.Cells.Count; c++)
            {
                var cell = seg.Cells[c];
                if (targetRes.Cells.Contains(cell) && cell != lastCell)
                {
                    resTrajectory.Add(cell);
                    lastCell = cell;
                }
            }
        }

        var arrival = 0.5;
        var transit = Math.Max(0.5, resTrajectory.Count * CellTransitSeconds(robot));
        var dir = Robot.DirectionFromRadians(robot.Snapshot.HeadingRadians);
        var score = PriorityCalculator.Score(PriorityInputOf(agent));

        var request = new ResourceRequest(
            robot.Id,
            0d,
            arrival,
            transit,
            score,
            dir,
            resTrajectory);

        targetRes.EnqueueOrUpdate(request);
    }

    /// <summary>
    /// 时间桶不可用时的回退路径：按原语义遍历全部位姿做比较。
    /// 仅在「时间窗过小导致桶数失控」这种退化情形下被调用，保证正确性不因优化而丢失。
    /// </summary>
    /// <returns>是否已找到冲突（调用方据此提前跳出外层循环）。</returns>
    private static bool ScanAllTheirs(
        IReadOnlyList<(double X, double Y, double Heading, double DistanceAlong)> otherPoses,
        PointF myPoint,
        RobotPhysicalSpec mySpec,
        double myHeading,
        RobotPhysicalSpec otherSpec,
        double myTime,
        double otherSpeed,
        double windowSeconds,
        double dt,
        double cellMeters,
        double surfaceGap,
        IRobot robot,
        ref double cap,
        ref string? reason,
        ref bool blocked,
        int otherId,
        double myDistanceAlong)
    {
        foreach (var theirs in otherPoses)
        {
            var theirTime = theirs.DistanceAlong / otherSpeed;
            if (theirTime > HorizonSeconds)
            {
                break;
            }

            if (Math.Abs(myTime - theirTime) > windowSeconds)
            {
                continue;
            }

            var theirPoint = new PointF((float)theirs.X, (float)theirs.Y);
            if (FootprintGeometry.IsClearFast(myPoint, mySpec, myHeading, theirPoint, otherSpec, theirs.Heading))
            {
                continue;
            }

            var safe = SpeedLimitForConflict(myDistanceAlong, surfaceGap, robot.Acceleration, dt);
            if (safe < cap)
            {
                cap = safe;
                reason = $"时间窗冲突 R{otherId:00}";
            }

            if (myDistanceAlong <= cellMeters)
            {
                blocked = true;
            }

            return true;
        }

        return false;
    }

    /// <summary>离散安全速度：与 SafetyController 同口径（预留半步抗欧拉超调）。</summary>
    private static double SafeSpeedForDistance(double distance, double acceleration, double dt)
    {
        if (distance <= 0)
        {
            return 0d;
        }

        var continuous = Math.Sqrt(2d * acceleration * distance);
        return Math.Max(0d, continuous - (acceleration * dt));
    }

    /// <summary>
    /// 由可用制动距离反解允许速度。
    /// <para>
    /// <b>为什么可用距离要取 min(位姿距离, 真实车体间距)：</b>两者只取一个都不行。
    /// </para>
    /// <list type="bullet">
    ///   <item>只用位姿距离：采样点相对车体恒定（永远是 <see cref="SampleSpacingMeters"/> 米），
    ///         它冲突就恒冲突，限速卡在 √(2a·spacing) 不变——车以恒速爬到车体相贴，
    ///         然后一步硬停（实测 0.627 m/s → 0）。</item>
    ///   <item>只用真实间距：远处障碍时真实间距很大，但前方几十厘米内已经被占，
    ///         会允许过高速度。</item>
    /// </list>
    /// <para>
    /// 取较小者：真实间距随车前进单调递减，于是限速也单调降到 0，减速在贴合前就完成。
    /// </para>
    /// </summary>
    private static double SpeedLimitForConflict(
        double poseDistance, double surfaceGap, double acceleration, double dt)
    {
        var usable = Math.Min(poseDistance, surfaceGap);
        return SafeSpeedForDistance(usable, acceleration, dt);
    }
    /// <summary>
    /// 绕路重规划：把争抢格临时视为障碍再寻路；无路可绕时保持原路径等待仲裁。
    /// <para>
    /// <b>预算门控：</b>连续两次绕路至少间隔 <see cref="TrafficAgent.ReplanMinIntervalSteps"/>
    /// 步，单段等待最多绕 <see cref="TrafficAgent.ReplanMaxPerEpisode"/> 次——
    /// 超出预算只等不绕，交给死锁仲裁/让行处理，防止「绕了又冲突、冲突再绕」的抖动。
    /// </para>
    /// <para>
    /// <b>绕行图三要素：</b>原静态障碍 + 他车当前格与<b>前瞻预约格</b>（不再只看
    /// 当前格，否则新路径立刻又撞进他车预约区）+ 拥堵记忆热点格（按权重概率
    /// 强化绕开）。成功绕路后重置冷却与计数。
    /// </para>
    /// </summary>
    private bool ReplanAround(TrafficAgent agent)
    {
        var rawGoal = agent.Goal ?? agent.Robot.NavigationDestination;
        if (rawGoal is not { } goal || agent.Robot.IsRotatingNow)
        {
            return false;
        }

        var robot = agent.Robot;
        var current = robot.CurrentCell;

        // 临时障碍图：原障碍 + 他车当前格（只绕眼前争抢区）。
        var detour = _map is not null
            ? CloneMap(_map)
            : new GridObstacleMap(_grid.Columns, _grid.Rows);

        foreach (var other in _agents)
        {
            if (ReferenceEquals(other, agent))
            {
                continue;
            }

            var otherRobot = other.Robot;
            if (otherRobot.CurrentCell != current && otherRobot.CurrentCell != goal
                && detour.Contains(otherRobot.CurrentCell))
            {
                detour.SetBlocked(otherRobot.CurrentCell);
            }
        }

        // 他车前瞻预约格：只将他车已持有的确权走廊（IsHeld）视为硬障碍。
        // 若将未来 3 秒所有非持有预测全拍成 2D 静态障碍，会把整条走廊打散成虚假蜂窝，
        // 诱发无意义的变道与频繁 90 度折线拐角。
        foreach (var reservation in _spaceTime.Snapshot())
        {
            if (reservation.RobotId == robot.Id)
            {
                continue;
            }

            if (reservation.IsHeld && reservation.Cell != current && reservation.Cell != goal && detour.Contains(reservation.Cell))
            {
                detour.SetBlocked(reservation.Cell);
            }
        }

        // 拥堵记忆热点：仅回避严重拥堵/高冲突瓶颈格（权重达到阈值），
        // 彻底禁止随机采样（禁止投骰子在走廊上撒散点障碍导致蛇形走位）。
        const double heavyCongestionThreshold = CongestionWeightMax * 0.75;
        foreach (var (cell, weight) in _congestion)
        {
            if (cell == current || cell == goal || !detour.Contains(cell))
            {
                continue;
            }

            if (weight >= heavyCongestionThreshold)
            {
                detour.SetBlocked(cell);
            }
        }

        // 统一使用机器人当前绑定的寻路器（与 UI 下拉框所选算法严格一致），
        // 并在朝向寻路器时同步当前车头的物理朝向，避免硬编码几何 A* 产生阶梯拐弯。
        var finder = robot.Pathfinder;
        if (finder is OrientedPathfinderAdapter oriented)
        {
            oriented.StartHeading = Robot.DirectionFromRadians(robot.Snapshot.HeadingRadians);
        }

        var probe = finder.Search(detour, current, goal);
        if (probe.Found)
        {
            robot.NavigateAlong(probe);
            agent.Goal ??= goal;
            agent.ReplanCooldownSteps = 0;
            agent.ConsecutiveReplans++;
            LastArbitration = $"R{robot.Id:00} 绕路重规划 → ({goal.Column},{goal.Row})";

            if (MetricsEnabled)
            {
                Metrics.OnReplan();
            }

            return true;
        }

        // 无路可绕：保持原路径，下一步继续限速等待；死锁仲裁会介入让行。
        return false;
    }

    private static GridObstacleMap CloneMap(GridObstacleMap source)
    {
        var clone = new GridObstacleMap(source.Columns, source.Rows);
        for (var row = 0; row < source.Rows; row++)
        {
            for (var col = 0; col < source.Columns; col++)
            {
                var cell = new GridPoint(col, row);
                if (source.IsBlocked(cell))
                {
                    clone.SetBlocked(cell);
                }
            }
        }

        return clone;
    }
}
