using System.Drawing;
using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Motion;
using Rcs.Core.Pathfinding;

namespace Rcs.Core.Robots;

/// <summary>机器人的驱动方式。</summary>
public enum RobotMode
{
    /// <summary>沿预设路径自主巡航。</summary>
    Auto,

    /// <summary>由键盘（或卡片上的虚拟按键）手动驾驶。</summary>
    Manual,
}

/// <summary>
/// 自动巡航的阶段。物理世界里没有「零秒转弯」，所以一道路径拐点要被拆成多步完成：
/// <list type="number">
///   <item><see cref="Aligning"/>：移动中改道需要转向时，先按减速度制动到前方格心。</item>
///   <item><see cref="Driving"/>：沿当前路段行驶，到段末减速停住。</item>
///   <item><see cref="Rotating"/>：在段末格心原地旋转到下一段的朝向。</item>
///   <item><see cref="Finished"/>：全部路段走完且朝向已到位。</item>
/// </list>
/// <see cref="Idle"/> 表示尚未规划过路径。
/// </summary>
public enum CruisePhase
{
    /// <summary>尚未规划路径，或路径已清空。</summary>
    Idle,

    /// <summary>正在沿折线行驶（含加速、匀速、制动减速）。</summary>
    Driving,

    /// <summary>改道转向前的制动段：沿旧朝向减速到可达格心，停稳后才开始旋转。</summary>
    Aligning,

    /// <summary>已停在路段端点，正在原地旋转到下一段朝向。</summary>
    Rotating,

    /// <summary>路径走完且朝向到位。</summary>
    Finished,
}

/// <summary>
/// 机器人的统一实现：既能沿栅格路径自主巡航，也能被键盘接管。
///
/// <para><b>线程模型（本项目最关键的设计）：</b>内部状态（位置、朝向、路径进度）
/// 只由 <see cref="Advance"/> 的调用者推进——生产路径上是 <c>Simulation.SimulationEngine</c>
/// 的统一仿真线程，单步时是 UI 线程（引擎已暂停/停止）。UI 线程只通过加锁的指令队列投递意图，
/// 并读取 <see cref="Snapshot"/> 这个不可变引用。因此 UI 侧不需要 Invoke、也不会读到撕裂状态。
/// 本类<b>不自持线程</b>：启动/停止/暂停/恢复归引擎所有（设计方案 V3 §3.9/§8.2）。</para>
///
/// <para><b>本文件为什么这么长，以及为什么刻意不拆：</b></para>
/// <para>
/// 它承担四件事：①运动学积分（速度/加速度/制动）、②路径进度（沿折线的弧长插值）、
/// ③手动驾驶状态机（按键去重、轻点与长按）、④快照生成。
/// 看起来该拆成四个类，但这些逻辑共享<b>同一把锁</b>和<b>同一组字段</b>
/// （<c>_path</c>/<c>_cumulative</c>/<c>_distanceAlong</c>/<c>_x</c>/<c>_y</c>/<c>_speed</c>）。
/// </para>
/// <para>
/// 强行拆开会让每个跨模块动作都变成"拿锁 A → 调另一个对象 → 它再去拿锁 B"，
/// 既引入死锁风险，也会把一次原子更新拆成两步可被观察到的中间态
/// （例如位置已更新但路径进度还没更新，此时读快照就会看到自相矛盾的状态）。
/// 换句话说，这里的"长"是<b>共享不变量被迫集中</b>的结果，不是职责没分清。
/// 设计方案 V3 §3.2 提出按「状态/运动/导航」进一步拆分，但那要求运动执行改为
/// 无状态服务、单向数据流（§3.3 D8），属于多机器人阶段的重构，不在本次「仅保持现有功能」范围内。
/// </para>
/// <para>
/// <b>阅读导航（按此顺序看最省力）：</b>
/// <list type="number">
///   <item>公开属性区：<see cref="CurrentCell"/>、<see cref="Snapshot"/>、<see cref="Mode"/>、<see cref="Arrived"/>。</item>
///   <item>外部入口：<see cref="Press"/>/<see cref="Release"/>（手动）、<see cref="NavigateTo"/>/<see cref="NavigateAlong"/>（自动）、<see cref="ResetTo"/>。</item>
///   <item>推进逻辑：<see cref="Advance"/> 分派到 <c>AdvanceAuto</c> / <c>AdvanceManual</c>。</item>
///   <item>停止结算：<see cref="SettleStopped"/>（速度归零，由引擎 Stop 调用）。</item>
///   <item>纯几何工具：<c>PoseAt</c>、<c>CellFromMeters</c>、<c>CreateSnapshot</c>。</item>
/// </list>
/// </para>
/// <para>
/// 若要降低本文件体积，安全的做法是把<b>无状态纯函数</b>搬出去
/// （例如已抽出的 <see cref="RobotKinematics"/>，以及可再抽的 <c>PoseAt</c> 弧长插值），
/// 而不要拆分带锁的状态机。
/// </para>
/// </summary>
public sealed class Robot : IRobot
{
    /// <summary>
    /// 默认巡航速度 1.5 m/s（用户指定，回到课题参考值）。
    /// <para>
    /// <b>演进过程：</b>课题参考值 1.5 → 3.0（交互提速）→ 5.0（演示三段曲线）
    /// → 现在按用户要求回到 1.5。
    /// </para>
    /// <para>
    /// <b>1.5 配合加速度 1.5 的意义：</b>起步到巡航需要 <c>v/a = 1 s</c>，
    /// 制动距离 <c>v²/(2a) = 0.75 m</c>（约 1.4 格）。
    /// 加速与减速过程仍肉眼可见，适合演示“加速—匀速—减速”三段曲线
    /// 与“转弯前必须刹车”的物理约束；短制动距离也让逐格驾驶更跟手。
    /// </para>
    /// </summary>
    public const double DefaultMaxSpeed = 1.5d;

    /// <summary>
    /// 默认加速度 1.5 m/s²（演进：1.0 → 2.0 → 1.5，用户指定）。
    /// <para>
    /// 与 <see cref="DefaultMaxSpeed"/> 配合，起步耗时 1 s、制动距离 0.75 m。
    /// 加速段、匀速段、减速段仍各占足够长的帧数，运动学过程可被观察，
    /// 而不是一闪而过。
    /// </para>
    /// </summary>
    public const double DefaultAcceleration = 1.5d;

    /// <summary>仿真固定步长：10 ms。与 UI 重绘频率解耦。</summary>
    public const double SimulationStepSeconds = 0.01d;

    /// <summary>没有显式指定障碍地图时，用仿真默认尺寸兜底（列）。</summary>
    private const int GridColumnsFallback = 30;

    /// <summary>没有显式指定障碍地图时，用仿真默认尺寸兜底（行）。</summary>
    private const int GridRowsFallback = 30;

    /// <summary>
    /// 手动驾驶的默认制动减速度（m/s²），明显大于默认加速度 1.5。
    /// <para>
    /// 键盘驾驶大多是把车调整到用户期望的精确位置，松键后应当尽快停稳：
    /// 1.5 m/s 松键的滑行距离 v²/(2a) 从 0.75 m（a=1.5）缩短到 0.1875 m（a=6）。
    /// 它只作用于手动分支的限速曲线与刹车（两者必须同源），自动巡航仍用
    /// <see cref="Acceleration"/>，两条链路共用同一套运动执行与安全裁决结构。
    /// </para>
    /// </summary>
    public const double DefaultManualDeceleration = 6.0d;

    /// <summary>
    /// 单个运动段的默认长度上限（米）。
    /// <para>
    /// <b>为什么需要上限：</b>运动段是「授权后必须完整执行」的最小单位，
    /// 授权即意味着段内全部格在此期间被本车持有。段太长 → 提前占住整条走廊，
    /// 其他车全都进不来，全局通行效率反而下降；段太短 → 授权频率与
    /// 交通裁决次数成比例上升，调度开销与停顿机会都变差。
    /// </para>
    /// <para>
    /// 取值 2.2 m ≈ 4 格（默认格距 0.55 m）。该值由实测扫描确定，
    /// 见 <c>artifacts/p6-segment-sweep.txt</c>；改动它必须重跑同一扫描，
    /// 不能凭直觉调。
    /// </para>
    /// </summary>
    public const double DefaultSegmentLengthMeters = 2.2d;

    private const double Epsilon = 1e-9d;

    private readonly object _lock = new();
    private readonly double _cellMeters;
    private readonly DriveTrain _train;
    private readonly DriveInputState _input = new();

    /// <summary>
    /// 独立安全控制器：<b>键盘与自动巡航的请求都必须经它裁决</b>。
    /// <para>
    /// 它持有障碍地图的引用，但<b>不读任何按键状态</b>——这是「用户一直按着上键
    /// 也不能继续前进」的结构性保证：放行决策的输入里没有按键这一项。
    /// </para>
    /// </summary>
    private readonly Motion.SafetyController _safety;

    /// <summary>最近一次安全裁决，供界面显示限速原因与诊断。</summary>
    private Motion.SafetyDecision? _lastSafety;

    /// <summary>
    /// 多机交通限速（m/s）：由 Traffic 协调器每步写入，本步生效、步末自动失效。
    /// null 表示无交通干预（单车模式恒为 null，既有行为一字不变）。
    /// 它只收紧不放宽：执行层与自身安全裁决取小。
    /// </summary>
    private double? _trafficSpeedCap;

    /// <summary>
    /// 交通协调器要求本步立即停车（车体已达安全间隔下限，任何前进都是碰撞）。
    /// 步末自动失效。与「限速低」严格区分：后者按减速度平滑跟进。
    /// </summary>
    private bool _trafficStopNow;

    /// <summary>
    /// 本帧旋转被交通冻结：朝向不推进，因此也不构成扫掠障碍（见 <see cref="IsRotatingNow"/>）。
    /// </summary>
    private bool _rotationFrozen;

    /// <summary>交通协调器要求本步结束后重规划（路径被他车预约占用）。</summary>
    private bool _trafficReplanRequested;

    /// <summary>
    /// 旋转许可（多机）：协调器每步写入，false 时旋转阶段冻结（车体扫掠区被他车占用）。
    /// null 表示无交通干预（单车模式恒为 null，旋转行为一字不变）。步末自动失效。
    /// </summary>
    private bool? _trafficRotationAllowed;

    /// <summary>
    /// 本步的<b>车×车净空判据</b>（多机）：给定候选车体中心，返回是否与他车
    /// 保持安全间隔。由协调器每步写入、步末自动失效；null 表示无多机干预
    /// （单车模式恒为 null，行为一字不变）。
    /// <para>
    /// 【命名说明】它服务于<b>全部</b>位移路径，不只是退让：普通前进的落点硬校验
    /// （<see cref="ApplyLinearMotionLocked"/>）、让行后退、解卡微退都用同一判据。
    /// 旧名 <c>_trafficRetreatClear</c>（退让净空）会让读者误以为只管后退，
    /// 从而误删进而打开车体互穿的缺口——因此改名为 body clear。
    /// </para>
    /// </summary>
    private Func<double, double, bool>? _trafficBodyClear;
    private Func<double, double, double, bool>? _trafficBodyClearWithHeading;

    /// <summary>
    /// 交通让行后退的剩余距离（米）：>0 时独占帧沿朝向反方向退到目标格心。
    /// 与手动退回同形：速度积分 + 后方净空裁决，不瞬移。
    /// </summary>
    private double _yieldRetreatRemaining;

    /// <summary>格定义，供净空判定使用。与 <c>_cellMeters</c> 描述同一个仓库。</summary>
    private readonly GridDefinition _gridDefinition;

    /// <summary>
    /// 车体物理参数。默认按当前格距反解缩放系数，保证原地旋转变可行。
    /// </summary>
    private readonly RobotPhysicalSpec _spec;

    // 自动巡航状态。
    private List<PointF> _path = new();
    private double[] _cumulative = Array.Empty<double>();
    private double _totalLength;
    private double _distanceAlong;

    // ── 运动段（确定性距离指令）────────────────────────────────────────

    /// <summary>当前路径切分出的运动段；路径变更时重建，无路径为空。</summary>
    private IReadOnlyList<MotionSegment> _segments = Array.Empty<MotionSegment>();

    /// <summary>
    /// 当前正在执行（或等待授权）的段下标。-1 表示全部段已跑完或尚无路径。
    /// </summary>
    private int _activeSegmentIndex = -1;

    /// <summary>
    /// 已获授权的段上界（含）：段 <c>i</c> 已授权 ⟺ <c>i &lt;= _grantedThroughSegment</c>。
    /// <para>
    /// 用「连续授权上界」而不是「每段一个布尔」，是为了支持<b>跨段连续通行</b>：
    /// 协调器可以一次授权第 N 段和第 N+1 段，让机器人从 N 飞到 N+1 而不减速。
    /// 一个上界天然保证授权区间连续，不会出现「第 2 段授权了、第 1 段没有」这种
    /// 无法解释的状态。
    /// </para>
    /// </summary>
    private int _grantedThroughSegment = -1;

    /// <summary>已完成（已实际离开其格集合）的段数量，供协调器释放预约。</summary>
    private int _completedSegmentCount;

    /// <summary>
    /// <b>段门控开关</b>：是否把「运动段授权」作为自动巡航前进的必要条件。
    /// <para>
    /// <b>默认 false。</b>关闭时自动巡航沿用原来的每步连续速度指令（交通协调器
    /// 用限速介入），手动驾驶完全不受影响（它走 <see cref="AdvanceManual"/>，
    /// 从不经过段逻辑）。开启后段授权成为自动巡航的硬门控：未授权的段一步不走。
    /// </para>
    /// <para>
    /// <b>为什么需要这个开关而不是直接永久开启：</b>段授权是一个需要与交通预约
    /// 体系协同的新机制。在协同方案落地前把它默认关掉，能保证既有 295 条回归
    /// 全部有效——否则「段化是否有害」与「段授权协议是否有害」两件事会混在一起，
    /// 无法归因（实测混在一起时失败数在 2~65 之间反复摆动）。
    /// </para>
    /// </summary>
    private bool _segmentGateEnabled;

    /// <summary>
    /// 段的长度上限（米）。由外部（UI/测试/参数扫描）可调，改动在下次重建段时生效。
    /// </summary>
    private double _segmentLengthMeters = DefaultSegmentLengthMeters;

    /// <summary>
    /// 自动巡航的阶段。转弯不再是「瞬间完成」，而是必须在路段端点停住、
    /// 原地转到位、再重新起步，所以需要一个显式状态机。
    /// </summary>
    private CruisePhase _phase = CruisePhase.Idle;

    /// <summary>当前正在进行的原地旋转的剩余角度（弧度，带符号）；不在旋转时为 0。</summary>
    private double _rotationRemainingRadians;

    /// <summary>当前旋转的角速度（rad/s，带符号）。</summary>
    private double _angularSpeed;

    /// <summary>
    /// 诊断日志接收器：默认 null（零开销）。测试与调试宿主可挂接它观察
    /// 导航起步、复位前后、手动转向的关键状态，不影响仿真行为。
    /// </summary>
    public Action<string>? DiagnosticLog { get; set; }

    private double _maxSpeed = DefaultMaxSpeed;
    private double _acceleration = DefaultAcceleration;
    private double _manualDeceleration = DefaultManualDeceleration;
    private double _speed;
    private double _heading;
    private double _x;
    private double _y;

    private RobotMode _mode = RobotMode.Auto;
    private volatile RobotSnapshot _snapshot;

    /// <summary>
    /// 手动接管是否来自用户键盘（而非协调器的让行后退/解卡）。
    /// 协调器据此区分「用户主动接管」与「退让临时切手动」：前者目的地挂起、
    /// 等待恢复，不得被自动重导航拉回；后者退完仍对原目标自动续航。
    /// <para>
    /// 它与「挂起的任务」是两件事：用户可能在一台<b>没有未完成任务</b>的车
    /// （刚到达、尚未派新题）上接管，此时没有目的地可挂起，但「人在开车」
    /// 这件事仍必须让协调器停手——否则随机派题/重导航会把车抢回自动，
    /// 用户按键看起来完全没反应。
    /// </para>
    /// </summary>
    private bool _manualByUser;

    /// <summary>
    /// 用户接管期间挂起的目的地：接管那一刻「有任务且未完成」才有值。
    /// 恢复导航（用户点「恢复导航」按钮）以它为唯一目标源，
    /// 已到达的旧任务不会被当成待恢复任务（否则车会自己开回上一站）。
    /// <para>
    /// <b>它不随手动会话结束而清空</b>：手动控制结束后任务继续挂在这里等用户按钮，
    /// 直到用户显式恢复或下发新任务（NavigateTo / NavigateAlong / SetRoute / Reset）。
    /// </para>
    /// </summary>
    private GridPoint? _manualResumeGoal;

    /// <summary>
    /// 用户已点「恢复导航」，但当时车仍在动：等停稳后再切自动。
    /// <para>
    /// <b>为何不在动的时候直接切：</b>手动驾驶的朝向是任意角，带着速度切自动后
    /// 起步对齐会沿该方向先制动（<c>Aligning</c> 阶段），画出斜向位移。
    /// 导航必须全程四方向移动，因此把恢复推迟到停稳那一刻，
    /// 此时速度为零、可以直接原地对齐再沿格轴走。
    /// </para>
    /// </summary>
    private bool _manualResumeRequested;

    // 【线程职责已迁出】启动/停止/暂停/恢复与固定步长循环归 Simulation.SimulationEngine
    // 所有（设计方案 V3 §3.9：所有机器人由统一引擎推进，不为每台建线程）。
    // 本类只保留状态与 Advance 推进逻辑；停止时的速度归零由 SettleStopped 结算。

    /// <summary>
    /// 当前使用的寻路算法。默认<b>时间代价 A*</b>（状态 = 格 × 朝向），可换成几何版做对比。
    /// <para>
    /// 字段类型是接口 <see cref="IPathfinder"/> 而不是具体类，因此业务层（Robot）
    /// 完全不知道具体是哪种算法。这就是「依赖抽象而不依赖实现」在寻路环节的体现：
    /// 换算法不需要改 Robot 的任何一行代码。
    /// </para>
    /// <para>
    /// <b>为什么默认不是几何 A*：</b>几何版把状态索引为 <c>row * width + column</c>，
    /// 朝向不进状态，边代价恒为 1 格（见 <c>GridSearchCore</c>）。转弯在结构上
    /// 无法计价，等长路径里转弯最多的那种会被系统性选中——实测同一组起终点、
    /// 同一条 31.90 m 路径，几何 A* 给出 23 次转弯、纯转弯开销 41.8 s，
    /// 时间版给出 1 次转弯。一次转弯总价 1.8165 s ≈ 5 格直行，这笔开销不能不计。
    /// </para>
    /// <para>
    /// 具体实例在构造函数里创建而不是字段初始化：转弯代价由车体转动惯量参数决定，
    /// 而 <see cref="RobotPhysicalSpec"/> 依赖格距，构造前拿不到。
    /// </para>
    /// </summary>
    private IPathfinder _pathfinder;

    /// <summary>当前障碍地图；null 表示视为无障碍。</summary>
    private GridObstacleMap? _obstacleMap;

    /// <summary>最近一次寻路结果，供 UI 展示路径代价与扩展节点数。</summary>
    private PathfindingResult? _lastSearch;

    /// <summary>当前导航任务的目的地；无任务为 null。显式导航与随机派题共用此真源。</summary>
    private GridPoint? _navigationDestination;

    /// <summary>单机停止锁定标志：true 时不推进物理运动、不响应按键，保留位置与真实空间占用。</summary>
    private bool _stopped;

    /// <summary>累计完成的有效导航任务次数。</summary>
    private int _completedTaskCount;

    /// <summary>当前路径的完成事件是否已记账（防止到点停驻后重复累加）。</summary>
    private bool _taskCompletionCounted;

    public Robot(int id, GridDefinition grid, GridPoint start, GridDirection heading = GridDirection.East)
    {
        ArgumentNullException.ThrowIfNull(grid);

        Id = id;
        _cellMeters = grid.CellMeters;
        _gridDefinition = grid;

        // 按当前格距反解车体缩放系数，保证原地旋转变在最紧身的格心也放得下。
        // 这个计算依赖格距，所以必须在这里（而非静态字段）完成。
        _spec = RobotPhysicalSpec.ForGrid(grid);

        // 默认寻路器：时间代价 A*。必须放在 _spec 之后——转弯代价由车体物理参数
        // 决定（一次 90° 转弯 0.8165 s + 起步 1.0 s），拿不到 spec 就算不出转弯时间。
        _pathfinder = OrientedPathfinderAdapter.Create(
            new OrientedAStarPathfinder(), grid, _spec, _maxSpeed, _acceleration);

        // 初始位置取格心（而非格角），与后续所有路径点保持同一基准。
        var startCenter = GridCellGeometry.CenterOf(start, _cellMeters);
        _x = startCenter.X;
        _y = startCenter.Y;
        _heading = heading.HeadingRadians();
        _train = new DriveTrain(grid, start, heading);

        // 安全控制器从一开始就存在，哪怕还没有障碍地图——
        // 那时它仍然约束墙体，所以「地图边界」与「货架」走的是同一套判定。
        _safety = new Motion.SafetyController(grid, _spec, map: null);

        _snapshot = CreateSnapshot();
    }

    /// <summary>净空判定用的格定义。</summary>
    private GridDefinition GridForClearance() => _gridDefinition;

    /// <summary>
    /// 最近一次安全裁决；null 表示尚未产生过运动请求。
    /// <para>
    /// 公开它是为了让「为什么车停了」可被观察：限速原因、前方净空、
    /// 制动距离三个数字足以判断是用户松了键还是安全控制器介入。
    /// </para>
    /// </summary>
    public Motion.SafetyDecision? LastSafetyDecision
    {
        get
        {
            lock (_lock)
            {
                return _lastSafety;
            }
        }
    }

    public int Id { get; }

    /// <summary>当前不可变快照。UI 线程读取此属性即可，无需加锁。</summary>
    public RobotSnapshot Snapshot => _snapshot;

    /// <summary>
    /// 车体物理参数。供渲染层按实物比例绘制，并供上层查询旋转耗时等派生量。
    /// </summary>
    public RobotPhysicalSpec PhysicalSpec
    {
        get
        {
            lock (_lock)
            {
                return _spec;
            }
        }
    }

    /// <summary>当前自动巡航阶段。手动模式下恒为 <see cref="CruisePhase.Idle"/>。</summary>
    public CruisePhase Phase
    {
        get
        {
            lock (_lock)
            {
                return _phase;
            }
        }
    }

    /// <summary>是否正在原地旋转（此时线速度为 0，位置不变）。</summary>
    public bool IsRotating
    {
        get
        {
            lock (_lock)
            {
                return !_stopped && _phase == CruisePhase.Rotating;
            }
        }
    }

    public RobotMode Mode
    {
        get
        {
            lock (_lock)
            {
                return _mode;
            }
        }
    }

    /// <summary>栅格朝向；手动驾驶时由转向指令改变。</summary>
    public GridDirection Heading
    {
        get
        {
            lock (_lock)
            {
                return _train.Heading;
            }
        }
    }

    public double MaxSpeed
    {
        get
        {
            lock (_lock)
            {
                return _maxSpeed;
            }
        }

        set
        {
            lock (_lock)
            {
                _maxSpeed = Math.Max(0d, value);
            }
        }
    }

    public double Acceleration
    {
        get
        {
            lock (_lock)
            {
                return _acceleration;
            }
        }

        set
        {
            lock (_lock)
            {
                // 下限防零（车永久卡死），上限防无穷。
                //
                // 旧 DriveTrain 用 double.PositiveInfinity 作「理想传送」测试通道，
                // 但连续运动模型里 ∞·dt = ∞、∞−∞ = NaN，会污染位置与速度。
                // 这里把无穷（及超大值）夹到一个极大的有限值 1e6：
                // 单步速度增量 1e6·0.01 = 1e4 m/s，远超任何巡航速度，
                // 效果上仍是「瞬间达到目标速度」，保留了测试通道的语义，又不产生 NaN。
                _acceleration = Math.Clamp(value, 1e-4d, 1e6d);
            }
        }
    }

    /// <summary>
    /// 手动驾驶的制动减速度（m/s²），赋值即刻生效。默认 <see cref="DefaultManualDeceleration"/>。
    /// <para>
    /// 只作用于手动分支：限速曲线与刹车共用此值（同源），自动巡航仍用
    /// <see cref="Acceleration"/>。下限不低于加速度，保证「松键尽快停」的手感语义。
    /// </para>
    /// </summary>
    public double ManualDeceleration
    {
        get
        {
            lock (_lock)
            {
                return _manualDeceleration;
            }
        }

        set
        {
            lock (_lock)
            {
                _manualDeceleration = Math.Clamp(value, _acceleration, 1e6d);
            }
        }
    }

    /// <summary>
    /// 机器人当前所在的格（以实际位置为准）。
    /// <para>
    /// <b>为什么需要这个属性？</b>历史实现里"当前格"有两个数据源：
    /// 手动模式用 <c>_train.Cell</c>，自动模式用 <c>_x/_y</c>。
    /// 而 <c>_train</c> 只在 <see cref="ResetTo"/> 与手动接管时才对位，
    /// 自动巡航期间<b>从不更新</b>，于是 <c>_train.Cell</c> 会一直停在最后一次复位的位置。
    /// 任何拿它当寻路起点的代码都会从旧位置重新规划 —— 这正是
    /// "途中切换算法会绕回起点"这个 bug 的根因。
    /// </para>
    /// <para>
    /// 现在把所有"当前格"的读取统一收拢到 <see cref="CurrentCellLocked"/>，
    /// 由它按模式分派到真正的权威数据源，杜绝两处状态不一致。
    /// </para>
    /// </summary>
    public GridPoint CurrentCell
    {
        get
        {
            lock (_lock)
            {
                return CurrentCellLocked();
            }
        }
    }

    /// <summary>
    /// 重规划起点格（公开口径）：行进中取前方第一个未走到的格心，静止时取当前格。
    /// UI 点击重规划用它作寻路起点，保证新路径从前方接上、不回退当前格心。
    /// </summary>
    public GridPoint PlanningStartCell
    {
        get
        {
            lock (_lock)
            {
                return PlanningStartLocked();
            }
        }
    }

    /// <summary>
    /// 求「当前格」的唯一权威实现。调用方必须已持有 <see cref="_lock"/>。
    /// <list type="bullet">
    ///   <item>手动模式：<c>_train</c> 是权威（它逐格推进，位置就是格心或格间进度）。</item>
    ///   <item>自动模式：<c>_x/_y</c> 是权威（由路径弧长插值得到），<c>_train</c> 已过期。</item>
    /// </list>
    /// </summary>
    private GridPoint CurrentCellLocked()
        => _mode == RobotMode.Manual ? _train.Cell : CellFromMeters(_x, _y);

    /// <summary>
    /// 把世界坐标（米）反推成所属的格。
    /// <para>
    /// 用 <see cref="GridCellGeometry.CellAt"/>（内部是 <see cref="Math.Floor"/>），
    /// 而不是改造前的 <see cref="Math.Round"/>。原因是格子本质是一段<b>区间</b>：
    /// 第 c 列覆盖 [c·边长, (c+1)·边长)，判断「属于哪个区间」的正确操作是向下取整。
    /// 四舍五入得到的是「最近的格心」，它会让机器人刚走出格心 0.275 m 就宣称自己
    /// 已经到了下一格——格号比实际位置提前半格跳变，调度、碰撞检测、到达判定全部跟着错。
    /// </para>
    /// <para>
    /// 改造前这里用 Round，而 <c>GridViewport.ScreenToCell</c> 用 Floor，
    /// 两套约定共存。现在统一到 Floor，全局只剩一个事实来源。
    /// </para>
    /// </summary>
    private GridPoint CellFromMeters(double x, double y)
    {
        var cell = GridCellGeometry.CellAt(x, y, _cellMeters);
        return cell.Clamp(MapColumns, MapRows);
    }

    /// <summary>
    /// 构造「真实位置 → 路点格心」折线，并跳过已经走过（或正好停在其上）的起点格心。
    /// <para>
    /// 【为什么必须跳过】寻路结果含起点格，而起点格用 Floor 取整：车停在格心偏东
    /// 0.2 m 时，起点格心在<b>身后</b>。若保留，第一段方向朝西，起步对齐会先原地转
    /// 180°、倒退 0.2 m，到该顶点后再转 180°——这就是「明明同向却转一圈还倒退一格」。
    /// 判据是「沿首段行进方向的投影」：投影 ≥ −容差才丢，真正的掉头任务
    /// （下一路点在身后）投影为负，不受影响。
    /// </para>
    /// <para>
    /// 【横向校验不可省】投影只度量沿首段方向的分量：首步垂直于行进轴时，
    /// 横向偏移的投影恒为 0，同样满足「≥ −容差」。若只看投影，拐点会被误删，
    /// 「实时位置 → 垂直邻格心」就成了对角线段——车会真的斜着开过去。
    /// 因此还要求横向偏移 ≈ 0（当前位置在首段轴线上）才允许跳过。
    /// </para>
    /// </summary>
    private List<PointF> BuildRoutePointsLocked(IReadOnlyList<GridPoint> waypoints)
    {
        var points = new List<PointF>(waypoints.Count + 1) { new((float)_x, (float)_y) };
        points.AddRange(waypoints.Select(p => GridCellGeometry.CenterOf(p, _cellMeters)));

        // 只在「首路点是当前格心、且还有后续路点」时判断是否已走过它。
        if (waypoints.Count >= 2
            && waypoints[0] == GridCellGeometry.CellAt(_x, _y, _cellMeters))
        {
            var start = points[0];
            var center = points[1];
            var next = points[2];
            var dx = next.X - center.X;
            var dy = next.Y - center.Y;
            var length = Math.Sqrt((dx * dx) + (dy * dy));

            if (length > 1e-9)
            {
                // 当前位置沿首段方向的投影：> 0 表示格心在身后（已走过）。
                var projection = (((start.X - center.X) * dx) + ((start.Y - center.Y) * dy)) / length;

                // 垂直首段的分量：非零说明当前位置不在首段轴线上，跳过会造出对角线段。
                var lateral = Math.Abs(((start.X - center.X) * dy) - ((start.Y - center.Y) * dx)) / length;

                if (projection >= -_cellMeters * 1e-4 && lateral <= _cellMeters * 1e-4)
                {
                    points.RemoveAt(1);
                }
            }
        }

        return points;
    }

    /// <summary>
    /// 构造「进入自动巡航」的折线：在 <see cref="BuildRoutePointsLocked"/> 之前，
    /// 为<b>离轴/任意朝向的手动停车姿态</b>补一段回轴引导，保证巡航折线恒为四方向。
    /// <para>
    /// 手动连续驾驶可以把车停在任意点、任意朝向；而自动巡航的弧长插值与
    /// 侧向净空推导都假设「车在格轴上、朝向沿格轴」。直接把手动姿态接上格心路点
    /// 会造出对角线段（车真的斜着开）。引导段的做法：
    /// </para>
    /// <list type="number">
    ///   <item>沿<b>最近的格轴方向</b>（当前朝向量化到的四方向之一，至多相差 45°）
    ///         直行到第一条垂直格轴——这段方向是轴对齐的，<b>不是</b>当前朝向；</item>
    ///   <item>在轴上点原地旋转到首段路点方向（起步对齐负责），再沿轴驶入格心路网。</item>
    /// </list>
    /// <para>
    /// <b>为什么第一段必须量化而不是沿真实朝向？</b>「导航只允许四方向移动」是硬约束。
    /// 若第一段沿手动遗留的任意朝向（例如 37°）直行，画出的是货真价实的斜线段，
    /// 恢复导航的瞬间车就会斜着飘出去——这正是「刚恢复自动导航时斜向行驶」的成因。
    /// 量化到最近的格轴只会让车先转一下（≤45°），之后全程四方向。
    /// </para>
    /// <para>
    /// 轴上点若压障碍/不可旋转则沿轴向前换下一条轴；找不到安全落点时不加引导段，
    /// 由起步对齐与安全裁决兜底。引导段本身仍受安全裁决约束。
    /// </para>
    /// </summary>
    private List<PointF> BuildEntryRouteLocked(IReadOnlyList<GridPoint> waypoints)
    {
        var tolerance = _cellMeters * 1e-4;

        // 在轴上（处于水平或垂直走廊轴线上）：沿用原逻辑（含「跳过已走过的起点格心」）。
        // 注意：小车在两格之间巡航时，必有一维坐标精确位于走廊轴线上（offsetX <= tolerance 或 offsetY <= tolerance）。
        // 曾误写为 &&，导致通道巡航中的正常改道全被误判为离轴自由停车，进而引入对角斜线。
        var nearestCol = Math.Round((_x / _cellMeters) - 0.5d);
        var nearestRow = Math.Round((_y / _cellMeters) - 0.5d);
        var offsetX = Math.Abs(_x - ((nearestCol + 0.5d) * _cellMeters));
        var offsetY = Math.Abs(_y - ((nearestRow + 0.5d) * _cellMeters));
        if (offsetX <= tolerance || offsetY <= tolerance)
        {
            return BuildRoutePointsLocked(waypoints);
        }

        if (waypoints.Count == 0)
        {
            return new List<PointF> { new((float)_x, (float)_y) };
        }

        // 离轴（手动自由停车）：先沿量化后的格轴走到第一条安全格轴，再吸到最近格心，
        // 之后接全部路点格心。三段方向分别为「格轴 / 另一条格轴 / 格轴」，恒轴对齐。
        var axis = DirectionFromRadians(_heading);
        var (axisDx, axisDy) = axis.Delta();
        var ux = axisDx;
        var uy = axisDy;
        var axisHeading = axis.HeadingRadians();

        var guided = new List<PointF>(waypoints.Count + 3) { new((float)_x, (float)_y) };

        if (FindAxisEntryLocked(axisHeading, ux, uy) is { } entryPoint)
        {
            guided.Add(entryPoint);

            // 轴上点 → 最近格心（沿另一条轴平移）。
            var col = Math.Round((entryPoint.X / _cellMeters) - 0.5d);
            var row = Math.Round((entryPoint.Y / _cellMeters) - 0.5d);
            var center = new PointF(
                (float)((col + 0.5d) * _cellMeters),
                (float)((row + 0.5d) * _cellMeters));
            guided.Add(center);
        }

        // 路点格心：相邻格心恒轴对齐；与引导段末端重合者由 SetPathLocked 去重。
        // 【跳过已走过的起点格心】与 BuildRoutePointsLocked 同判据：
        // 首路点 = 当前格且其格心在引导段末端身后（沿首段投影 ≥ −容差、横向 ≈ 0）时丢弃，
        // 否则车会先倒退半格回起点格心再掉头——正是「格心偏东导航倒退」缺陷。
        var skipFirst = false;
        if (waypoints.Count >= 2
            && waypoints[0] == GridCellGeometry.CellAt(_x, _y, _cellMeters)
            && guided.Count >= 2)
        {
            var tail = guided[^1];
            var firstCenter = GridCellGeometry.CenterOf(waypoints[0], _cellMeters);
            var nextCenter = GridCellGeometry.CenterOf(waypoints[1], _cellMeters);
            var dx = nextCenter.X - firstCenter.X;
            var dy = nextCenter.Y - firstCenter.Y;
            var length = Math.Sqrt((dx * dx) + (dy * dy));
            if (length > 1e-9)
            {
                var projection = (((tail.X - firstCenter.X) * dx) + ((tail.Y - firstCenter.Y) * dy)) / length;
                var lateral = Math.Abs(((tail.X - firstCenter.X) * dy) - ((tail.Y - firstCenter.Y) * dx)) / length;
                skipFirst = projection >= -tolerance && lateral <= tolerance;
            }
        }

        for (var i = skipFirst ? 1 : 0; i < waypoints.Count; i++)
        {
            guided.Add(GridCellGeometry.CenterOf(waypoints[i], _cellMeters));
        }

        return guided;
    }

    /// <summary>
    /// 沿<b>量化后的格轴方向</b> (ux,uy)（恰有一个非零分量）找第一条垂直格轴上的安全落点：
    /// 该点必须 footprint 安全、扫掠圆可旋转、且在前方停止线内。
    /// 逐轴向前试（最多整张地图），找不到返回 null。
    /// <para>
    /// 入参传的是<b>格轴方向</b>而不是真实朝向：引导段必须严格四方向，
    /// 若沿真实朝向（可能是 37° 这种斜角）推进，恢复导航的第一段就是斜线。
    /// </para>
    /// </summary>
    /// <param name="axisHeading">量化后的格轴朝向（90° 整数倍），用于求沿轴净空。</param>
    /// <param name="ux">格轴方向的 x 分量：0 或 ±1。</param>
    /// <param name="uy">格轴方向的 y 分量：0 或 ±1。</param>
    private PointF? FindAxisEntryLocked(double axisHeading, double ux, double uy)
    {
        var free = _safety.FreeDistanceAlongArbitrary(_x, _y, axisHeading);
        var tolerance = _cellMeters * 1e-4;

        // 垂直格轴：朝向近水平时跨的是列轴（x = (n+0.5)·格宽），近垂直时跨行轴。
        var horizontal = Math.Abs(ux) >= Math.Abs(uy);
        var axis = horizontal ? _x : _y;
        var sign = horizontal ? Math.Sign(ux) : Math.Sign(uy);
        if (sign == 0)
        {
            return null;
        }

        var index = (axis / _cellMeters) - 0.5d;
        var nextIndex = sign > 0
            ? Math.Floor(index + 1e-4) + 1d
            : Math.Ceiling(index - 1e-4) - 1d;

        for (var i = 0; i < Math.Max(MapColumns, MapRows) + 1; i++)
        {
            var axisValue = (nextIndex + (sign * i) + 0.5d) * _cellMeters;
            var distance = (axisValue - axis) * sign;
            if (distance > free + tolerance)
            {
                break;
            }

            // 轴上点：沿格轴走 distance 米（只有一个分量在变，严格轴对齐）。
            var px = _x + (ux * distance);
            var py = _y + (uy * distance);

            // 精确落轴（消除积分残差）：水平方向锁 y，垂直方向锁 x。
            if (horizontal)
            {
                px = axisValue;
                py = _y;
            }
            else
            {
                px = _x;
                py = axisValue;
            }

            if (px < 0 || px > _gridDefinition.WidthMeters || py < 0 || py > _gridDefinition.HeightMeters)
            {
                break;
            }

            // 落点按「转好向之后的姿态」判安全：车会先原地转到格轴朝向再走，
            // 用真实（任意角）朝向去判会得到与实际行驶姿态不符的结论。
            if (!_safety.ProbeFootprint(px, py, axisHeading).Collides
                && SweepClearAtLocked(px, py))
            {
                return new PointF((float)px, (float)py);
            }
        }

        return null;
    }

    /// <summary>指定点的旋转扫掠圆（外接圆 + 边距）是否不压障碍/墙（仅供回轴引导选点）。</summary>
    private bool SweepClearAtLocked(double x, double y)
    {
        var radius = _spec.RotationClearanceMeters;
        if (x - radius < 0d || x + radius > _gridDefinition.WidthMeters
            || y - radius < 0d || y + radius > _gridDefinition.HeightMeters)
        {
            return false;
        }

        if (_obstacleMap is null)
        {
            return true;
        }

        var cell = GridCellGeometry.CellAt(x, y, _cellMeters);
        var reach = (int)Math.Ceiling(radius / _cellMeters) + 1;
        for (var row = cell.Row - reach; row <= cell.Row + reach; row++)
        {
            if (row < 0 || row >= MapRows)
            {
                continue;
            }

            for (var column = cell.Column - reach; column <= cell.Column + reach; column++)
            {
                if (column < 0 || column >= MapColumns)
                {
                    continue;
                }

                var probe = new GridPoint(column, row);
                if (!_obstacleMap.IsBlocked(probe))
                {
                    continue;
                }

                var bounds = GridCellGeometry.BoundsOf(probe, _cellMeters);
                var nearestX = Math.Clamp(x, bounds.Left, bounds.Right);
                var nearestY = Math.Clamp(y, bounds.Top, bounds.Bottom);
                var dx = x - nearestX;
                var dy = y - nearestY;
                if ((dx * dx) + (dy * dy) <= radius * radius)
                {
                    return false;
                }
            }
        }

        return true;
    }

    /// <summary>当前地图的列数。没有显式障碍地图时用默认尺寸兜底。</summary>
    private int MapColumns => _obstacleMap?.Columns ?? GridColumnsFallback;

    /// <summary>当前地图的行数。没有显式障碍地图时用默认尺寸兜底。</summary>
    private int MapRows => _obstacleMap?.Rows ?? GridRowsFallback;

    /// <summary>
    /// 求"重新规划"应当使用的起点格。
    /// <para>
    /// 直接取最近的格心有个手感问题：如果机器人正卡在两格中间，
    /// 最近格心往往是它<b>刚离开</b>的那一格，新路径会先让它倒退半步。
    /// 因此移动途中优先取路径上"还没走到的第一个格心"，
    /// 新路径就从前方那一格接上，行进方向保持连续。
    /// </para>
    /// <para>
    /// 【制动可达约束】前方格心还必须<b>刹得住</b>：距离 ≥ v²/(2a)。
    /// 高速改道时若取太近的格心作拐点，常规减速度来不及停，
    /// 段末夹断会把速度瞬间归零（瞬停）。取制动可达的前方格心，
    /// 车沿正常速度曲线平滑减速到该格心再转向：正交、不瞬停、不回退。
    /// </para>
    /// </summary>
    private GridPoint PlanningStartLocked()
    {
        // 不在自动巡航、没有路径、或已停下时，四舍五入得到的位置就是正确起点。
        if (_mode != RobotMode.Auto || _path.Count < 2 || _speed <= Epsilon)
        {
            return CurrentCellLocked();
        }

        // 制动距离 v²/(2a)：前方格心至少要有这么远才刹得住。
        var brakeDistance = (_speed * _speed) / (2d * _acceleration);

        GridPoint? firstAhead = null;
        GridPoint? lastAhead = null;

        // _path[0] 是当前位置（可能不在格心），所以从 1 开始找真正位于前方的格点。
        for (var i = 1; i < _path.Count; i++)
        {
            var ahead = _cumulative[i] - _distanceAlong;
            if (ahead <= Epsilon)
            {
                continue;
            }

            var cell = CellFromMeters(_path[i].X, _path[i].Y);
            firstAhead ??= cell;
            lastAhead = cell;

            if (ahead >= brakeDistance - 1e-9)
            {
                return cell;
            }
        }

        // 整条剩余路径都不够制动距离：取最远的前方格心，把瞬停风险降到最低。
        return lastAhead ?? firstAhead ?? CurrentCellLocked();
    }

    /// <summary>当前角速度（rad/s，带符号）；不在旋转时为 0。供诊断与断言观察旋转物理过程。</summary>
    public double AngularSpeed
    {
        get
        {
            lock (_lock)
            {
                return _angularSpeed;
            }
        }
    }

    /// <summary>
    /// 交通限速的降速能力（m/s²）：交通限速只做<b>上限</b>，实际速度必须按物理减速度
    /// 逐步逼近，不允许一步跳变。
    /// <para>
    /// 取「加速度」与「手动制动减速度」中较大者：后者本就是本车模型定义的最大常规
    /// 制动能力（默认 6 m/s²，且不变量上永远 ≥ 加速度），用它作交通降速上限既不会
    /// 超出本车可实现的制动性能，又能让限速下降时平稳跟进而不是瞬停。
    /// </para>
    /// </summary>
    private double TrafficDeceleration => Math.Max(_acceleration, _manualDeceleration);

    /// <summary>自动巡航是否循环往复。</summary>
    public bool LoopRoute { get; set; }

    /// <summary>当前使用的寻路算法。赋值线程安全，下一次规划时生效。</summary>
    public IPathfinder Pathfinder
    {
        get
        {
            lock (_lock)
            {
                return _pathfinder;
            }
        }

        set
        {
            ArgumentNullException.ThrowIfNull(value);

            lock (_lock)
            {
                _pathfinder = value;
            }
        }
    }

    /// <summary>最近一次寻路结果；从未规划过时为 null。</summary>
    public PathfindingResult? LastSearch
    {
        get
        {
            lock (_lock)
            {
                return _lastSearch;
            }
        }
    }

    /// <summary>
    /// 当前路径切分出的运动段（只读快照）。无路径时为空序列。
    /// </summary>
    public IReadOnlyList<MotionSegment> Segments
    {
        get
        {
            lock (_lock)
            {
                return _segments;
            }
        }
    }

    /// <summary>
    /// 当前正在执行/等待授权的段；无路径或已跑完为 null。
    /// </summary>
    public MotionSegment? CurrentSegment
    {
        get
        {
            lock (_lock)
            {
                if (_activeSegmentIndex < 0 || _activeSegmentIndex >= _segments.Count)
                {
                    return null;
                }

                return _segments[_activeSegmentIndex];
            }
        }
    }

    /// <summary>当前段是否已获交通授权（未授权时车停在段起点等待）。</summary>
    public bool IsSegmentGranted
    {
        get
        {
            lock (_lock)
            {
                // 不要求授权时（单车模式）恒为 true：没有仲裁者就不存在等待。
                if (!_segmentGateEnabled)
                {
                    return true;
                }

                return _activeSegmentIndex >= 0 && _activeSegmentIndex <= _grantedThroughSegment;
            }
        }
    }

    /// <summary>
    /// 段门控开关：是否把运动段授权作为自动巡航前进的必要条件。
    /// 默认 false（沿用每步连续速度指令）；交通协调器在启用段化时设为 true。
    /// 手动驾驶走 <see cref="AdvanceManual"/>，从不经过段逻辑，不受本开关影响。
    /// </summary>
    public bool SegmentGateEnabled
    {
        get
        {
            lock (_lock)
            {
                return _segmentGateEnabled;
            }
        }

        set
        {
            lock (_lock)
            {
                _segmentGateEnabled = value;
            }
        }
    }

    /// <summary>已获授权的最后一段下标（含）；-1 表示一段都没授权。</summary>
    public int GrantedThroughSegment
    {
        get
        {
            lock (_lock)
            {
                return _grantedThroughSegment;
            }
        }
    }

    /// <summary>
    /// 已完成（已实际离开其格集合）的段数量。协调器据此释放对应预约。
    /// </summary>
    public int CompletedSegmentCount
    {
        get
        {
            lock (_lock)
            {
                return _completedSegmentCount;
            }
        }
    }

    /// <summary>
    /// 当前段内剩余距离（米）；无当前段时为 0。
    /// </summary>
    public double SegmentRemainingMeters
    {
        get
        {
            lock (_lock)
            {
                if (_activeSegmentIndex < 0 || _activeSegmentIndex >= _segments.Count)
                {
                    return 0d;
                }

                return Math.Max(0d, _segments[_activeSegmentIndex].EndMeters - _distanceAlong);
            }
        }
    }

    /// <summary>当前已行驶的累计弧长（米），供交通协调器对齐段坐标系。</summary>
    public double DistanceAlongMeters
    {
        get
        {
            lock (_lock)
            {
                return _distanceAlong;
            }
        }
    }

    /// <summary>
    /// 段长度上限（米）。赋值在<b>下一次路径变更</b>时生效（不即时重切当前段，
    /// 否则运行途中改参数会打乱正在执行的授权范围）。
    /// </summary>
    public double SegmentLengthMeters
    {
        get
        {
            lock (_lock)
            {
                return _segmentLengthMeters;
            }
        }

        set
        {
            lock (_lock)
            {
                _segmentLengthMeters = Math.Max(value, _cellMeters);
            }
        }
    }

    /// <summary>
    /// 授权到指定段（含）：第 0 至 <paramref name="segmentIndex"/> 段全部可通行。
    /// 由交通协调器在完成资源预约后调用；未授权的段不会产生任何位移。
    /// <para>
    /// <b>为什么参数是「上界」而不是「当前段」：</b>跨段连续通行要求协调器可以一次
    /// 授权第 N 段与 N+1 段，机器人才能在 N 段末不减速直接进 N+1 段。
    /// 用上界还天然保证授权区间连续——不会出现「第 2 段授权了、第 1 段没有」。
    /// </para>
    /// <para>
    /// <b>授权必须能收缩（实测安全缺口）：</b>早先这里写成
    /// <c>if (upper &gt;= _grantedThroughSegment)</c>，即只增不减。后果是契约被结算或
    /// 过期后授权上界仍停在旧值，车继续按「已授权」行驶。
    /// </para>
    /// </summary>
    public void GrantSegmentThrough(int segmentIndex)
    {
        lock (_lock)
        {
            var upper = Math.Min(segmentIndex, _segments.Count - 1);
            _grantedThroughSegment = upper;
            _snapshot = CreateSnapshot();
        }
    }

    /// <summary>
    /// 撤销全部段授权（尚未执行完的段被打回等待态）。
    /// <para>
    /// 只在「尚未产生位移」时正常使用：段执行中撤权会留下半段现场，
    /// 那不是本方法的目标场景——执行中的中断只允许来自
    /// <c>SetTrafficStopNow</c> 与安全控制器。
    /// </para>
    /// </summary>
    public void RevokeSegmentGrant()
    {
        lock (_lock)
        {
            _grantedThroughSegment = -1;
            _snapshot = CreateSnapshot();
        }
    }

    /// <summary>
    /// 当前导航任务的目的地；无任务为 null。与 <see cref="Arrived"/> 合用即
    /// 「有任务且未完成」判据，供交通协调器保护显式任务不被随机派题覆盖。
    /// <para>
    /// 生命周期：NavigateTo/NavigateAlong/SetRoute 建立任务时写入；
    /// 手动接管/复位/让行后退/解卡丢弃路径时清空（任务失效）；
    /// 到达后保留（供上层读取完成的目标），直到下一次导航或失效。
    /// </para>
    /// </summary>
    public GridPoint? NavigationDestination
    {
        get
        {
            lock (_lock)
            {
                return _navigationDestination;
            }
        }
    }

    /// <summary>
    /// 是否已经抵达最近一次导航的目标格，即"任务完成"。
    /// <para>
    /// 判定条件是「有路径且路径已走完」。不额外复核"当前位置是否落在目标格上"，
    /// 因为那是恒真的冗余判断：路径末点就是目标格心，而 <see cref="PoseAt"/>
    /// 在弧长走满时返回的正是路径末点，所以位置必然等于目标格。
    /// 加上这条复核只会写成永远成立的条件（我最初确实写了，反向验证时发现它无法被任何用例击破）。
    /// </para>
    /// <para>
    /// <b>零长度路径（目标即脚下格）必须视为已到达：</b>当上层把小车当前所在格作为
    /// 导航目标时，寻路返回单点路径，<c>_totalLength == 0</c>。若此时仍返回 false，
    /// 该车会永久处于「有任务却永不完成」的僵尸态——协调器的显式任务同步分支会因此
    /// 每帧 <c>continue</c>，任务派发主循环再无机会给它派题，实测表现为「若干台车
    /// 长期停在原地、队列里堆着几十单也接不到」。
    /// </para>
    /// <para>
    /// 该属性是 UI 判定"任务完成"的唯一依据，因此放在 Robot 内部而不是让 UI 自己算，
    /// 避免两边用不同口径得出不同结论。
    /// </para>
    /// </summary>
    public bool Arrived
    {
        get
        {
            lock (_lock)
            {
                // 没有路径：谈不"到达"。
                if (_path.Count == 0)
                {
                    return false;
                }

                // 零长度路径 = 目标与当前位置重合（或已在目标格上），天然已到达。
                if (_totalLength <= 0)
                {
                    return _navigationDestination is not null;
                }

                // 弧长走完才算到达。
                return _distanceAlong >= _totalLength - Epsilon;
            }
        }
    }

    /// <summary>累计完成的有效导航任务次数（每到达一次非零路径终点自增 1）。</summary>
    public int CompletedTaskCount
    {
        get
        {
            lock (_lock)
            {
                return _completedTaskCount;
            }
        }
    }

    /// <summary>单机是否处于停止锁定状态（停机期间不推进运动，但保留真实空间占用）。</summary>
    public bool IsStopped
    {
        get
        {
            lock (_lock)
            {
                return _stopped;
            }
        }
    }

    /// <summary>
    /// 设置障碍地图。之后规划路径时会自动绕开被占用的格子。
    /// </summary>
    /// <param name="map">障碍地图；传 null 表示视为无障碍。</param>
    public void SetObstacleMap(GridObstacleMap? map)
    {
        lock (_lock)
        {
            _obstacleMap = map;

            // 安全控制器必须同步换图，否则会出现「寻路用新图、避障用旧图」——
            // 那正是「障碍物不起作用」这类缺陷的典型成因。
            _safety.SetMap(map);
        }
    }

    /// <summary>
    /// 是否仍在运动（自动巡航有剩余路段或仍在旋转、手动驾驶正在跨格或仍在旋转）。
    /// <para>
    /// 旋转必须被算进「运动中」：旋转期间线速度为 0、位置不变，
    /// 若只看位移就会认为机器人已经停下，导致界面上出现
    /// 「已经不动了但也没到终点」的矛盾状态。
    /// </para>
    /// </summary>
    public bool IsMoving
    {
        get
        {
            lock (_lock)
            {
                if (_stopped)
                {
                    return false;
                }

                if (_phase == CruisePhase.Rotating)
                {
                    return true;
                }

                // 手动模式改看速度而不是底盘的跨格状态。
                // 底盘已退化为「当前在哪一格」的派生视图，它的 IsMoving 恒为 false，
                // 继续用它会让「松键后正在滑行减速」被误判成已经停下。
                //
                // 【按住的驾驶键也算「仍在运动」】车静止时按住转向键，速度是 0、
                // 旋转还没启动（启动发生在 Advance 里），若只看速度就会返回 false，
                // 于是所有「推进到停下」的循环一帧都不跑，转向永远不会发生。
                // 前进键同理：按下当帧速度仍为 0，必须算运动中才能被驱动起来。
                // 制动段同理：改道对齐的制动途中弧长为 0，若不算运动会被误判已停。
                return _mode == RobotMode.Manual
                    ? _speed > Epsilon || _input.HeldCount > 0
                    : _phase == CruisePhase.Aligning
                        || (_totalLength > 0 && (LoopRoute || _distanceAlong < _totalLength - Epsilon));
            }
        }
    }

    /// <summary>某个驾驶键当前是否处于按住状态。</summary>
    public bool IsKeyHeld(DriveCommand command)
    {
        lock (_lock)
        {
            return _input.IsHeld(command);
        }
    }

    /// <summary>该键已按住多久（仿真秒）；未按下时为 0。</summary>
    public double HeldSeconds(DriveCommand command)
    {
        lock (_lock)
        {
            return _input.HeldSeconds(command);
        }
    }

    /// <summary>
    /// 处理一次按键按下。新指令被采纳后进入按住状态，运动在 <see cref="Advance"/>
    /// 里由该指令持续驱动（前进=加速到限速，左右=匀速无极旋转）；
    /// 操作系统自动重复产生的 KeyDown 会被丢弃。
    /// <para>
    /// <b>单指令语义：</b>不存在等待队列。同按只保留前进；先后按则新指令立即抢占旧指令
    /// （旧指令的累计时长作废）。返回 true 表示「指令发生了变化」。
    /// </para>
    /// </summary>
    /// <returns>本次是否采纳了新指令。</returns>
    public bool Press(DriveCommand command)
    {
        lock (_lock)
        {
            if (_stopped || !_input.OnKeyDown(command))
            {
                return false;
            }

            // 用户接管：本次会话开始，「可恢复的目的地」取接管那一刻尚未完成的任务。
            // 已到达的任务不进入恢复列表——否则键完车它会自己开回上一站（幽灵任务）。
            _manualByUser = true;
            _manualResumeGoal = _navigationDestination is { } goal && !Arrived ? goal : null;

            // 人又开始开车了，先前点的「恢复导航」请求作废：
            // 否则停稳后车会自己跑起来，撞在用户「我还在开」的意图上。
            _manualResumeRequested = false;

            // 收到驾驶指令即接管：从自动巡航切到手动，保留连续位置/朝向/速度。
            TakeManualControl();
            return true;
        }
    }

    /// <summary>处理一次按键抬起，返回实际按住时长。</summary>
    public double Release(DriveCommand command)
    {
        lock (_lock)
        {
            return _input.OnKeyUp(command);
        }
    }

    /// <summary>窗口失焦或切换受控机器人时调用，防止按键卡住。</summary>
    public void ResetInput()
    {
        lock (_lock)
        {
            _input.Reset();
        }
    }

    /// <summary>
    /// 显式恢复挂起的导航任务（UI「恢复导航」入口）：对原目的地重新寻路。
    /// <para>
    /// <b>车还在动时不会硬切自动</b>：只登记恢复请求，等手动滑行停稳（速度归零）
    /// 后由 <c>AdvanceManual</c> 收尾时真正接管。带速度切自动会让起步对齐
    /// 沿手动遗留的任意朝向先制动，画出斜向位移，而导航只允许四方向移动。
    /// 这个延迟对手动驾驶几乎没有感知——松键后按加大的手动减速度很快停稳。
    /// </para>
    /// <para>
    /// 无挂起任务时（包括「人在开车但当时没有未完成任务」）只结束手动会话、
    /// 返回失败结果，机器人原地不动。
    /// </para>
    /// </summary>
    public PathfindingResult ResumeNavigation()
    {
        lock (_lock)
        {
            if (_manualResumeGoal is not { } goal)
            {
                _manualByUser = false;
                _manualResumeRequested = false;
                _snapshot = CreateSnapshot();
                return PathfindingResult.Failed(0, 0);
            }

            // 仍在滑行：登记请求，停稳那一帧再切自动（保持四方向）。
            if (_speed > Epsilon || _input.HeldCount > 0)
            {
                _manualResumeRequested = true;
                _snapshot = CreateSnapshot();
                return PathfindingResult.Failed(0, 0);
            }

            _manualByUser = false;
            _manualResumeRequested = false;
            _manualResumeGoal = null;
            return NavigateTo(goal);
        }
    }

    /// <summary>
    /// 退出手动、回到自动待命（协调器专用）。不自动续跑，只把人放开。
    /// <para>
    /// 让行后退走的是手动链路，退完若仍留在 Manual 模式，车就变成
    /// 「无路径 + 无任务」的静止车：不移动、挡路、还被别的车当障碍，
    /// 能把整条通道锁死（实测一台车锁死另两台 56 秒）。
    /// </para>
    /// </summary>
    public void ReleaseManualControl()
    {
        lock (_lock)
        {
            if (_mode != RobotMode.Manual)
            {
                return;
            }

            // 只清「人已接管」与「恢复请求」两个标记；挂起目的地一并作废——
            // 协调器随后会按需重新派题，留一个陈旧目的地反而会阻塞派题链路。
            _manualByUser = false;
            _manualResumeRequested = false;
            _manualResumeGoal = null;
            _input.Reset();
            _mode = RobotMode.Auto;
            _phase = CruisePhase.Idle;
            _speed = 0d;
            _angularSpeed = 0d;
            _snapshot = CreateSnapshot();
        }
    }

    /// <summary>
    /// 是否有挂起、等用户点「恢复导航」的导航任务。
    /// <para>
    /// <b>与「车辆此刻是否手动」无关：</b>手动结束后任务依旧挂在这里等按钮，
    /// 这才是「不自动恢复」的完整含义。只有新任务下发、复位、或协调器让行
    /// 等非用户切手动才会清空它。
    /// </para>
    /// </summary>
    public bool HasSuspendedNavigation
    {
        get
        {
            lock (_lock)
            {
                return _manualResumeGoal is not null;
            }
        }
    }

    /// <summary>
    /// 此刻是否由用户键盘控制（含「没开过车也已按下键」的瞬间）。
    /// 协调器据此在本车被人接管期间停止派题与自动重导航，保证手动优先。
    /// </summary>
    public bool IsUnderManualControl
    {
        get
        {
            lock (_lock)
            {
                return _manualByUser;
            }
        }
    }

    /// <summary>
    /// 用一份**已经算好的**寻路结果直接巡航，跳过重复的寻路计算。
    /// <para>
    /// <see cref="DestinationPlanner"/> 在判断"目标是否可达"时已经跑过一次算法，
    /// 若这里再让 <see cref="NavigateTo"/> 跑一遍，同一个问题就会算两次。
    /// 更进一步，两次计算的起点可能因为机器人又往前挪了半步而不同，
    /// 导致"校验的路径"和"实际走的路径"不是同一条。直接把结果交进来可以杜绝这种不一致。
    /// </para>
    /// </summary>
    /// <param name="search">已经规划好的路径，必须包含当前位置附近的起点。</param>
    /// <returns>是否成功接管该路径。</returns>
    public bool NavigateAlong(PathfindingResult search)
    {
        ArgumentNullException.ThrowIfNull(search);

        lock (_lock)
        {
            if (!search.Found)
            {
                return false;
            }

            _input.Reset();

            SetPathLocked(BuildEntryRouteLocked(search.Path));
            _distanceAlong = 0;
            _taskCompletionCounted = false;
            _mode = RobotMode.Auto;
            _manualByUser = false;
            _manualResumeRequested = false;
            _manualResumeGoal = null;
            _lastSearch = search;
            _navigationDestination = search.Path[^1];

            // 定速巡航到点：手动指定目的地时应当"到点即停"，
            // 若继承循环往复模式，机器人会在目标与起点之间来回跑，永远不算完成。
            LoopRoute = false;

            // 起步前先把车头转到第一段的方向。若省略，朝向会在第一帧
            // 被 PoseAt 瞬间吸附到线段方向，中间那次转向从未发生——
            // 而时间寻路已经把它算进了代价，造成预估与执行不一致。
            TryEnterStartAlignmentLocked();
            LogNavigationStartLocked("NavigateAlong");

            _snapshot = CreateSnapshot();
            return true;
        }
    }

    /// <summary>
    /// 自动寻路并巡航到目的地：用当前 <see cref="Pathfinder"/> 绕开障碍算出一条最短路径。
    /// <para>
    /// <b>支持在运行途中改道。</b>寻路起点由 <see cref="PlanningStartLocked"/> 求出，
    /// 它取的是"机器人当前真正所在的位置"（自动巡航途中取前方还没走到的格心），
    /// 而不是某个会被忘记更新的历史坐标。因此无论是切换算法、还是重新指定目的地，
    /// 新路径都从机器人当前位置接上，可以直接掉头去新目标，不需要先退回出发地。
    /// </para>
    /// <para>
    /// 与旧的 <c>GridRoutePlanner</c> 折线相比：那条折线只是「先竖后横」地走，
    /// 遇到障碍会直接穿过去；本方法走真正的寻路算法，会绕开货架。
    /// </para>
    /// </summary>
    /// <returns>本次寻路结果；无路可达时机器人保持原位不动。</returns>
    public PathfindingResult NavigateTo(GridPoint destination)
    {
        lock (_lock)
        {
            _input.Reset();

            var start = PlanningStartLocked();
            var result = PlanLocked(start, destination);

            if (!result.Found)
            {
                // 无路可达：不改变位置与模式，只把结果留给调用方提示。
                _snapshot = CreateSnapshot();
                return result;
            }

            // 路径首点用**真实位置**（可能是格间任意一点），而不是格心，
            // 这样改道时机器人眼下这一段不会先跳到格心再走，看起来才连贯。
            // 手动自由停车（离轴/任意朝向）时先接一段回轴引导，巡航折线保持四方向。
            SetPathLocked(BuildEntryRouteLocked(result.Path));
            _distanceAlong = 0;
            _taskCompletionCounted = false;
            _mode = RobotMode.Auto;

            // 收到明确的新导航任务：手动接管的挂起标记作废（任务已被新城目标取代）。
            // 不清会让 HasSuspendedNavigation 长期为 true，协调器以为「人在开车」
            // 而永久停止派题。
            _manualByUser = false;
            _manualResumeRequested = false;
            _manualResumeGoal = null;
            _navigationDestination = destination;

            // 速度不清零：改道是"接着走"，不是"重新起步"。
            // 保留当前速度可以避免切换算法时机器人先刹停再重新加速，观感更自然。
            // 加速度积分仍由 AdvanceAuto 负责，若新方向需要减速它会自动处理。

            // 但挡向必须对齐：改道时新路径第一段的方向常常与当前行进方向不同，
            // 若直接从新方向开走，车身会在第一帧“横着挥过去”，且少算一次转向。
            TryEnterStartAlignmentLocked();
            LogNavigationStartLocked("NavigateTo");

            _snapshot = CreateSnapshot();
            return result;
        }
    }

    /// <summary>
    /// 在持锁状态下调用寻路算法。
    /// <para>
    /// 起点与终点都先 <c>Clamp</c> 到地图内，避免调用方传入越界坐标导致算法直接报不可达。
    /// </para>
    /// <para>
    /// <b>关于朝向：</b>若当前算法是朝向感知的（<see cref="OrientedPathfinderAdapter"/>），
    /// 就在规划前把机器人<b>实时朝向</b>写进去。这一步不可省：
    /// 适配器的起始朝向若是陈旧值，"朝东要多转一次弯"这个差异就不会体现在路径里，
    /// 时间代价也就退化成只要按格数算——而那种退化<b>不会报错</b>，
    /// 只会让寻路默默给出与几何寻路相同的答案。
    /// </para>
    /// <para>
    /// 朝向取 <c>_heading</c> 而不是 <c>_train.Heading</c>：自动巡航期间
    /// <c>_train</c> 已过期（它只在手动模式与复位时对位），
    /// 拿它算朝向会得到“上一次手动驾驶结束时的朝向”这种陈旧值。
    /// </para>
    /// </summary>
    private PathfindingResult PlanLocked(GridPoint start, GridPoint goal)
    {
        var map = _obstacleMap ?? new GridObstacleMap(GridColumnsFallback, GridRowsFallback);

        if (_pathfinder is OrientedPathfinderAdapter oriented)
        {
            oriented.StartHeading = DirectionFromRadians(_heading);
        }

        var result = _pathfinder.Search(
            map,
            start.Clamp(map.Columns, map.Rows),
            goal.Clamp(map.Columns, map.Rows));

        _lastSearch = result;
        return result;
    }

    /// <summary>
    /// 复位到指定格与朝向：<b>完整的仿真状态重置</b>，直接恢复初始静止，不走制动。
    /// 不重建对象，因此仿真线程与外部引用都不受影响。
    /// <para>
    /// 【必须清全部运动状态，不能只清路径与速度】漏清旋转残余会让旧转向在
    /// 复位后继续生效，漏清按键状态会让复位后的车继续被旧指令驱动。
    /// </para>
    /// </summary>
    public void ResetTo(GridPoint cell, GridDirection heading)
    {
        lock (_lock)
        {
            DiagnosticLog?.Invoke(
                $"[复位·前] 位置=({_x:F4},{_y:F4}) 朝向={_heading:F4} v={_speed:F3} ω={_angularSpeed:F3} "
                + $"phase={_phase} mode={_mode} 剩余转角={_rotationRemainingRadians:F4} "
                + $"按住键={_input.HeldCount} 弧长={_distanceAlong:F3}/{_totalLength:F3} Loop={LoopRoute}");

            _input.Reset();
            _path.Clear();
            _cumulative = Array.Empty<double>();
            _totalLength = 0;
            _distanceAlong = 0;
            _speed = 0;

            // 运动阶段与旋转任务一并归零，见方法注释里的缺陷记录。
            _phase = CruisePhase.Idle;
            _rotationRemainingRadians = 0;
            _angularSpeed = 0;
            _yieldRetreatRemaining = 0d;
            _escaping = false;
            _lastSafety = null;
            _safety.Reset();
            LoopRoute = false;
            _lastSearch = null;
            _navigationDestination = null;
            _manualByUser = false;
            _manualResumeRequested = false;
            _manualResumeGoal = null;

            _train.SnapTo(cell);
            _train.Face(heading);

            _x = _train.PositionMeters().X;
            _y = _train.PositionMeters().Y;
            _heading = heading.HeadingRadians();
            _mode = RobotMode.Manual;

            DiagnosticLog?.Invoke(
                $"[复位·后] 位置=({_x:F4},{_y:F4}) 朝向={_heading:F4} v={_speed:F3} ω={_angularSpeed:F3} "
                + $"phase={_phase} mode={_mode} 剩余转角={_rotationRemainingRadians:F4} "
                + $"按住键={_input.HeldCount} 弧长={_distanceAlong:F3}/{_totalLength:F3} Loop={LoopRoute}");

            _snapshot = CreateSnapshot();
        }
    }

    /// <summary>
    /// 清空任务现场，<b>保留位置与朝向</b>：目的地、剩余路径、挂起任务、按键状态、
    /// 退让/解卡残余全部丢弃，速度归零，回到「停在原地、没有任务」的状态。
    /// <para>
    /// <b>与 <see cref="ResetTo"/> 的分工：</b>ResetTo 会把车搬回指定格心（位置也重置），
    /// 本方法只清<b>任务</b>。UI 的「停止」用本方法——停止应当结束当前这趟活，
    /// 但车不必凭空瞬移回起点；用户若要把车摆回起点，那是「复位」的语义。
    /// </para>
    /// </summary>
    public void ResetRoute()
    {
        lock (_lock)
        {
            _input.Reset();
            _path.Clear();
            _cumulative = Array.Empty<double>();
            _totalLength = 0;
            _distanceAlong = 0;
            _speed = 0d;

            // 任务与手动接管现场一起作废：停止之后没有任何待续状态。
            _navigationDestination = null;
            _manualByUser = false;
            _manualResumeRequested = false;
            _manualResumeGoal = null;

            // 运动残余：旋转、退让后退、解卡都要清，否则停止后再启动会接着转/接着退。
            _phase = CruisePhase.Idle;
            _rotationRemainingRadians = 0d;
            _angularSpeed = 0d;
            _yieldRetreatRemaining = 0d;
            _escaping = false;
            _lastSafety = null;
            _safety.Reset();
            LoopRoute = false;
            _lastSearch = null;

            _snapshot = CreateSnapshot();
        }
    }

    /// <summary>按栅格节点设置新路径，机器人从当前位置开始沿该折线运动。</summary>
    public void SetRoute(IReadOnlyList<GridPoint> waypoints)
    {
        ArgumentNullException.ThrowIfNull(waypoints);

        lock (_lock)
        {
            SetPathLocked(BuildRoutePointsLocked(waypoints));
            _distanceAlong = 0;
            _taskCompletionCounted = false;
            _mode = RobotMode.Auto;
            _manualByUser = false;
            _manualResumeRequested = false;
            _manualResumeGoal = null;
            _navigationDestination = waypoints.Count > 0 ? waypoints[^1] : null;
            _snapshot = CreateSnapshot();
        }
    }

    /// <summary>
    /// 推进一个时间步。自动模式沿折线巡航，手动模式按指令逐格移动。
    /// </summary>
    /// <returns>推进后是否仍在运动中。</returns>
    public bool Advance(double dt)
    {
        if (dt > 0)
        {
            lock (_lock)
            {
                // 单机停止锁定：绝不推进位置或朝向，清除步内交通干预并保持速度归零。
                if (_stopped)
                {
                    _speed = 0d;
                    _angularSpeed = 0d;
                    ClearStepTrafficLocked();
                    _snapshot = CreateSnapshot();
                    return false;
                }

                // 解卡/让行后退独占帧：退完才回到正常驾驶链路。
                if (_escaping)
                {
                    AdvanceEscapeLocked(dt);
                    ClearStepTrafficLocked();
                }
                else if (_yieldRetreatRemaining > 0)
                {
                    AdvanceYieldRetreatLocked(dt);
                    ClearStepTrafficLocked();
                }
                else if (_mode == RobotMode.Manual)
                {
                    AdvanceManual(dt);
                    ClearStepTrafficLocked();
                }
                else
                {
                    AdvanceAuto(dt);
                    ClearStepTrafficLocked();
                }

                // 路径走完（Finished 阶段）时累计任务完成数，每趟只记一次。
                // 判据用阶段而不是 Arrived：弧长走满但还需原地转向时 Arrived 已经为 true，
                // 那一趟其实还没走完，提前记账会让「转完最后一圈」被漏算或重复算。
                if (!_taskCompletionCounted && _phase == CruisePhase.Finished)
                {
                    _completedTaskCount++;
                    _taskCompletionCounted = true;
                }
            }
        }

        _snapshot = CreateSnapshot();
        return IsMoving;
    }

    /// <summary>
    /// 写入本步交通限速（m/s）。由 Traffic 协调器在 Advance 之前调用；
    /// 执行层与自身安全裁决取小，只收紧不放宽。null 清除干预。
    /// </summary>
    public void SetTrafficSpeedCap(double? capMetersPerSecond)
    {
        lock (_lock)
        {
            _trafficSpeedCap = capMetersPerSecond is { } cap ? Math.Max(0d, cap) : null;
        }
    }

    /// <summary>本步生效的交通限速（只读，诊断用）。null 表示无干预。</summary>
    public double? TrafficSpeedCap
    {
        get
        {
            lock (_lock)
            {
                return _trafficSpeedCap;
            }
        }
    }

    /// <summary>
    /// 清除本步交通干预（限速/立即停车/旋转许可/退让净空）。步末调用，
    /// 保证下一位调用方拿到的是干净现场，不会残留上一步的裁决。
    /// </summary>
    private void ClearStepTrafficLocked()
    {
        _trafficSpeedCap = null;
        _trafficStopNow = false;
        _trafficRotationAllowed = null;
        _trafficBodyClear = null;
        _trafficBodyClearWithHeading = null;
    }

    /// <summary>
    /// 写入本步「必须立即停车」标记：车体已贴合到安全间隔下限时由协调器置位，
    /// 速度立即归零。步末自动失效。
    /// </summary>
    public void SetTrafficStopNow(bool stopNow)
    {
        lock (_lock)
        {
            _trafficStopNow = stopNow;
        }
    }

    /// <summary>本步是否被交通协调器要求重规划（读取后不清除，由协调器负责复位）。</summary>
    public bool TrafficReplanRequested
    {
        get
        {
            lock (_lock)
            {
                return _trafficReplanRequested;
            }
        }
    }

    /// <summary>交通协调器标记/清除「需要重规划」。</summary>
    public void SetTrafficReplanRequested(bool requested)
    {
        lock (_lock)
        {
            _trafficReplanRequested = requested;
        }
    }

    /// <summary>
    /// 写入本步旋转许可（多机）：false 时旋转阶段冻结（扫掠区被他车占用）；
    /// null 清除干预。步末自动失效，单车模式恒无干预。
    /// </summary>
    public void SetTrafficRotationAllowed(bool? allowed)
    {
        lock (_lock)
        {
            _trafficRotationAllowed = allowed;
        }
    }

    /// <summary>
    /// 写入本步的<b>车×车净空判据</b>（多机）：给定候选车体中心坐标，
    /// 返回是否与他车保持安全间隔。
    /// <para>
    /// 三条位移路径都会用它：<b>普通前进的落点硬校验</b>
    /// （<see cref="ApplyLinearMotionLocked"/>）、让行后退、解卡微退。
    /// 后退不是「离障碍更远就安全」，身后可能正是另一台车。
    /// </para>
    /// null 清除干预；步末自动失效，单车模式恒无干预。
    /// </summary>
    public void SetTrafficBodyClearance(Func<double, double, bool>? isClear)
    {
        lock (_lock)
        {
            _trafficBodyClear = isClear;
        }
    }

    /// <summary>
    /// 写入本步带朝向的<b>车×车几何净空判据</b>（多机）。
    /// </summary>
    public void SetTrafficBodyClearanceWithHeading(Func<double, double, double, bool>? isClear)
    {
        lock (_lock)
        {
            _trafficBodyClearWithHeading = isClear;
        }
    }

    /// <summary>
    /// 是否<b>正在真正旋转</b>（本帧实际改变朝向）。协调器据此检查扫掠占用。
    /// <para>
    /// <b>被交通冻结时不算「正在旋转」——这一条打破了一个自我维持的死锁环：</b>
    /// </para>
    /// <para>
    /// 旧实现返回 <c>_phase == Rotating</c>，而旋转被 <c>rotationAllowed=false</c> 冻结时
    /// <c>_phase</c> 仍是 <c>Rotating</c>。于是协调器继续把它的<b>扫掠圆</b>当成障碍，
    /// 让周围所有车绕开——周围车因此不动，扫掠圆永远被占，它自己也就永远转不了。
    /// 实测现场（36×24 货架仓 / 8 车）：R02 冻结在 (0,9) 的 Rotating 上，
    /// R08 在 (1,10) 以「时间窗冲突 R02」等了 128 步并持续升级，双方锁死 56 秒。
    /// </para>
    /// <para>
    /// <b>物理依据：</b>被冻结的车朝向与位置都不变，扫过的面积为零——
    /// 它此时占据的就是「当前朝向的那个矩形」，与其他静止车没有任何区别。
    /// 把零面积扫掠当成障碍既不保守也不安全，纯粹是死锁来源。
    /// </para>
    /// </summary>
    public bool IsRotatingNow
    {
        get
        {
            lock (_lock)
            {
                return !_stopped && _phase == CruisePhase.Rotating && !_rotationFrozen;
            }
        }
    }

    /// <summary>
    /// 本帧旋转是否被交通冻结（诊断用）。冻结中的车不构成扫掠障碍。
    /// </summary>
    public bool IsRotationFrozen
    {
        get
        {
            lock (_lock)
            {
                return _phase == CruisePhase.Rotating && _rotationFrozen;
            }
        }
    }

    /// <summary>
    /// 是否正在交通退让（让行后退或解卡微退）。协调器据此判断 RetreatPending
    /// 是否真正结束——触发当步速度恰为 0，不能只凭「停稳」就认为退让完成。
    /// </summary>
    public bool IsRetreating
    {
        get
        {
            lock (_lock)
            {
                return _escaping || _yieldRetreatRemaining > 0;
            }
        }
    }

    /// <summary>
    /// 车体是否压上障碍/墙体（矩形 footprint 判定）。协调器用它发现「卡入障碍」的车并触发解卡。
    /// </summary>
    public bool IsFootprintBlocked()
    {
        lock (_lock)
        {
            return _safety.ProbeFootprint(_x, _y, _heading).Collides;
        }
    }

    /// <summary>
    /// 解卡脱困：车体已压上障碍时，朝「退完 footprint 安全」的最近格心微退。
    /// <para>
    /// 与 <see cref="YieldRetreatOneCell"/> 的区别：让行后退沿朝向反方向退一格，
    /// 但压障时反方向可能正是障碍深处。这里沿四邻 + 本格试探，选第一个
    /// 「落位后 footprint 安全」的格心作为脱困目标，保证退完真的脱困。
    /// 找不到安全落点时保持原地（协调器下一步会再试/仲裁）。
    /// </para>
    /// </summary>
    public void EscapeObstacle()
    {
        lock (_lock)
        {
            // 已在脱困途中且当前目标落位仍安全（障碍与车×车都查）：不打断，
            // 继续微退（避免每步重置速度永远走不完）。
            if (_escaping
                && !_safety.ProbeFootprint(_escapeTargetX, _escapeTargetY, _heading).Collides
                && (_trafficBodyClear is not { } keepClear || keepClear(_escapeTargetX, _escapeTargetY)))
            {
                return;
            }

            TakeManualControl();
            _input.Reset();
            _yieldRetreatRemaining = 0d;

            var cell = GridCellGeometry.CellAt(_x, _y, _cellMeters).Clamp(MapColumns, MapRows);

            // 候选落点：本格 + 四邻 + 四邻再外一格（两格远）。
            // 孤立障碍格的四邻格心虽不在障碍内，但车体半长 0.168 + 边距 0.06 = 0.228 m
            // 仍可能压到障碍近边（半格 0.275 − 0.228 = 0.047 m 余量看似够，
            // 但旋转/朝向偏斜时外接圆 0.213 + 0.06 = 0.273 ≈ 半格，极易判压）。
            // 两格外的格心距障碍 ≥ 1.5 格 = 0.825 m，必然安全，保证脱困有解。
            var candidates = new List<GridPoint> { cell };
            foreach (var (dc, dr) in new[] { (-1, 0), (1, 0), (0, -1), (0, 1) })
            {
                candidates.Add(new GridPoint(cell.Column + dc, cell.Row + dr));
                candidates.Add(new GridPoint(cell.Column + (dc * 2), cell.Row + (dr * 2)));
            }

            foreach (var candidate in candidates)
            {
                if (candidate.Column < 0 || candidate.Column >= MapColumns
                    || candidate.Row < 0 || candidate.Row >= MapRows)
                {
                    continue;
                }

                var center = GridCellGeometry.CenterOf(candidate, _cellMeters);
                if (_safety.ProbeFootprint(center.X, center.Y, _heading).Collides)
                {
                    continue;
                }

                // 车×车：落点与整段微退路径都不得压上他车（多机判据由协调器写入；
                // 单车恒无干预）。只查落点会选中「隔着他车」的两格外的格心，
                // 半路被逐帧校验拦停后永远脱不了困。
                if (_trafficBodyClear is { } carClear
                    && !RetreatLineClearLocked(_x, _y, center.X, center.Y, carClear))
                {
                    continue;
                }

                _escapeTargetX = center.X;
                _escapeTargetY = center.Y;
                _escaping = true;
                _speed = 0d;
                return;
            }
        }
    }

    /// <summary>
    /// 退让直线段的车×车净空：从 (fromX,fromY) 到 (toX,toY) 每四分之一格采样
    /// （含终点），全部通过判据才算空闲。采样间距小于车体最短跨度，不会漏检。
    /// </summary>
    private bool RetreatLineClearLocked(
        double fromX, double fromY, double toX, double toY, Func<double, double, bool> carClear)
    {
        var vx = toX - fromX;
        var vy = toY - fromY;
        var length = Math.Sqrt((vx * vx) + (vy * vy));
        if (length <= _cellMeters * 1e-4)
        {
            return carClear(toX, toY);
        }

        var step = _cellMeters * 0.25;
        for (var s = step; s < length; s += step)
        {
            if (!carClear(fromX + (vx / length * s), fromY + (vy / length * s)))
            {
                return false;
            }
        }

        return carClear(toX, toY);
    }

    /// <summary>解卡目标格心坐标与进行标志。</summary>
    private double _escapeTargetX;
    private double _escapeTargetY;
    private bool _escaping;

    /// <summary>推进解卡一帧：朝安全格心直线微退（限速 0.3 m/s），到位停稳。</summary>
    private void AdvanceEscapeLocked(double dt)
    {
        var dx = _escapeTargetX - _x;
        var dy = _escapeTargetY - _y;
        var distance = Math.Sqrt((dx * dx) + (dy * dy));

        if (distance <= _cellMeters * 1e-4)
        {
            _x = _escapeTargetX;
            _y = _escapeTargetY;
            _speed = 0d;
            _escaping = false;
            SyncTrainToPositionLocked();
            return;
        }

        // 脱困限速 0.3 m/s：慢速微退避免再次冲撞；按剩余距离反解精确停到格心。
        var allowed = Math.Min(0.3d, SafetyController.DiscreteSafeSpeed(distance, _acceleration, dt));
        var delta = _acceleration * dt;
        _speed = _speed < allowed ? Math.Min(_speed + delta, allowed) : Math.Max(_speed - delta, allowed);

        var traveled = Math.Min(_speed * dt, distance);
        var ux = dx / distance;
        var uy = dy / distance;

        // 车×车逐帧硬校验：落点选定时安全不代表路上安全（他车会动）。
        // 下一帧位置若压上他车就停住等下一步协调器重选落点，绝不硬穿。
        if (_trafficBodyClear is { } carClear && traveled > 0
            && !carClear(_x + (ux * traveled), _y + (uy * traveled)))
        {
            _speed = 0d;
            SyncTrainToPositionLocked();
            return;
        }

        _x += ux * traveled;
        _y += uy * traveled;

        if (distance - traveled <= _cellMeters * 1e-4)
        {
            _x = _escapeTargetX;
            _y = _escapeTargetY;
            _speed = 0d;
            _escaping = false;
        }

        SyncTrainToPositionLocked();
    }

    /// <summary>
    /// 未来路径位姿采样：沿剩余路径每隔 <paramref name="spacingMeters"/> 取一个位姿
    /// （位置 + 该段朝向），供交通协调器做「预测占用 × 时间窗」冲突检查。
    /// 不含当前位置本身（调用方单独提供），末点必含。
    /// <para>
    /// 让行后退/解卡没有折线路径，但有确定的运动方向：按剩余退让距离采样
    /// 后退直线上的位姿（朝向不变），否则协调器对退让中的车「看不见未来」，
    /// 他车会径直开进它正在退入的区域——那正是车体重叠的一条成因。
    /// </para>
    /// <para>
    /// 手动连续驾驶同理：没有折线路径，但按住前进时运动方向确定，
    /// 按当前速度沿朝向外推一个制动时域（含松键滑行），否则协调器对手动车
    /// 「看不见未来」，预测/时间窗/预约全部失明，车×车只剩贴近即停一层。
    /// </para>
    /// <para>
    /// <b>为什么必须有 <paramref name="maxDistanceMeters"/>：</b>协调器的冲突检查
    /// 一律带时间窗（<c>HorizonSeconds</c>），超出时域的位姿采了也不会被读。
    /// 若按整条剩余路径采样，点数随路径长度线性增长，冲突检查被放大成
    /// <c>N² × P²</c>——实测 80 台时每步 100 ms，仿真慢到看起来像卡死。
    /// 由调用方按时域给出上限，是本轮性能修复的核心手段。
    /// </para>
    /// </summary>
    public IReadOnlyList<(double X, double Y, double Heading, double DistanceAlong)> SampleFuturePoses(
        double spacingMeters,
        double maxDistanceMeters = double.PositiveInfinity)
    {
        lock (_lock)
        {
            // 已单机停止的车不会继续前进，未来占用为空（只占当前所在格与真实矩形）。
            if (_stopped)
            {
                return Array.Empty<(double, double, double, double)>();
            }

            var spacing = Math.Max(spacingMeters, _cellMeters * 0.25);

            if (_escaping)
            {
                return SampleRetreatPosesLocked(
                    _escapeTargetX - _x, _escapeTargetY - _y, spacing);
            }

            if (_yieldRetreatRemaining > 0)
            {
                var ux = Math.Cos(_heading);
                var uy = Math.Sin(_heading);
                return SampleRetreatPosesLocked(
                    -ux * _yieldRetreatRemaining, -uy * _yieldRetreatRemaining, spacing);
            }

            var result = new List<(double, double, double, double)>();
            if (_path.Count < 2 || _totalLength <= 0)
            {
                // 手动驾驶：沿当前朝向前瞻外推。时域取「当前速度的完整停车距离 + 一格」，
                // 覆盖松键后的全部滑行；静止手动车不外推（旋转扫掠由 IsRotatingNow 另行保护）。
                if (_mode == RobotMode.Manual && _speed > Epsilon)
                {
                    var horizon = _safety.StoppingDistance(_speed, _manualDeceleration)
                        + _cellMeters;

                    // 协调器给的时域上限同样作用于手动外推：超出部分它根本不会检查。
                    if (maxDistanceMeters < horizon)
                    {
                        horizon = Math.Max(maxDistanceMeters, spacing);
                    }

                    var fx = Math.Cos(_heading);
                    var fy = Math.Sin(_heading);
                    for (var s = spacing; s < horizon; s += spacing)
                    {
                        result.Add((_x + (fx * s), _y + (fy * s), _heading, s));
                    }

                    result.Add((_x + (fx * horizon), _y + (fy * horizon), _heading, horizon));
                }

                return result;
            }

            // 【性能关键】只采到「剩余弧长」与「时域上限」中较短的那个。
            // 协调器的冲突检查一律带 HorizonSeconds 时间窗，超出时域的位姿采了也不会被读；
            // 按整条剩余路径采样会让点数随路径长度线性增长，进而把冲突检查放大成
            // N² × P² —— 台数一多就是每步上百毫秒（实测 80 台 100ms）。
            var limit = _totalLength;
            if (!double.IsPositiveInfinity(maxDistanceMeters))
            {
                limit = Math.Min(limit, _distanceAlong + Math.Max(maxDistanceMeters, spacing));
            }

            for (var s = _distanceAlong + spacing; s < limit; s += spacing)
            {
                var pose = PoseAt(s);
                result.Add((pose.Position.X, pose.Position.Y, pose.Heading, s - _distanceAlong));
            }

            // 末点必含：时域截断时取截断点，否则取路径终点（调用方据此估算最远到达时间）。
            var endAt = Math.Min(limit, _totalLength);
            var end = PoseAt(endAt);
            result.Add((end.Position.X, end.Position.Y, end.Heading, endAt - _distanceAlong));
            return result;
        }
    }

    /// <summary>沿退让位移向量 (vx,vy) 采样未来位姿（朝向不变），末点必含。</summary>
    private List<(double X, double Y, double Heading, double DistanceAlong)> SampleRetreatPosesLocked(
        double vx, double vy, double spacing)
    {
        var result = new List<(double, double, double, double)>();
        var length = Math.Sqrt((vx * vx) + (vy * vy));
        if (length <= _cellMeters * 1e-4)
        {
            return result;
        }

        var ux = vx / length;
        var uy = vy / length;
        for (var s = spacing; s < length; s += spacing)
        {
            result.Add((_x + (ux * s), _y + (uy * s), _heading, s));
        }

        result.Add((_x + vx, _y + vy, _heading, length));
        return result;
    }

    /// <summary>
    /// 未来轨迹的<b>时间参数化</b>采样：每个点都带「从此刻起多久到达」。
    /// <para>
    /// <b>与 <see cref="SampleFuturePoses"/> 的分工：</b>后者只有几何位置，服务的是
    /// 「车体会不会碰上」；这里多出时间维度，服务的是「同一资源能否错时复用」。
    /// 时空预约必须知道「对方几点走完」，只知道「对方在不在那里」就只能整格独占。
    /// </para>
    /// <para>
    /// <b>怎么算时间：</b>把剩余路径按「下一个必须转弯的顶点」切成若干段，每段用
    /// <see cref="MotionProfile"/> 的解析梯形/三角形曲线求到达时刻（末速为 0，
    /// 因为拐角必须先停稳），拐角处再叠加 <see cref="RobotPhysicalSpec.RotationTimeSeconds"/>
    /// 的原地旋转耗时。这与 <c>AdvanceAuto</c> 的真实控制律同源，但不必逐帧积分。
    /// </para>
    /// <para>
    /// 刻意忽略交通限速与他车影响：这里回答的是「若无人阻挡，我最快到什么时候到」，
    /// 即<b>理想最早到达时间</b>。预约时在它之上叠加安全余量，方向偏保守。
    /// </para>
    /// </summary>
    public IReadOnlyList<TimedPose> PredictTimedPoses(double spacingMeters, double horizonSeconds)
    {
        lock (_lock)
        {
            var result = new List<TimedPose>();
            if (_stopped || horizonSeconds <= 0d)
            {
                return result;
            }

            var spacing = Math.Max(spacingMeters, _cellMeters * 0.25);
            var maxSpeed = _maxSpeed;

            // ── 退让/解卡：沿退让位移外推，速度上限 0.3 m/s，末点静止 ──
            if (_escaping || _yieldRetreatRemaining > 0d)
            {
                double vx;
                double vy;
                double retreatLength;
                if (_escaping)
                {
                    vx = _escapeTargetX - _x;
                    vy = _escapeTargetY - _y;
                    retreatLength = Math.Sqrt((vx * vx) + (vy * vy));
                }
                else
                {
                    var ux = Math.Cos(_heading);
                    var uy = Math.Sin(_heading);
                    vx = -ux * _yieldRetreatRemaining;
                    vy = -uy * _yieldRetreatRemaining;
                    retreatLength = _yieldRetreatRemaining;
                }

                if (retreatLength <= _cellMeters * 1e-4)
                {
                    return result;
                }

                var uxr = vx / retreatLength;
                var uyr = vy / retreatLength;
                var retreatProfile = MotionProfile.ForLeg(
                    retreatLength, _speed, Math.Min(maxSpeed, 0.3d), _acceleration);
                for (var s = spacing; s < retreatLength; s += spacing)
                {
                    var t = retreatProfile.TimeAt(s);
                    if (t > horizonSeconds)
                    {
                        break;
                    }

                    result.Add(new TimedPose(_x + (uxr * s), _y + (uyr * s), _heading, s, t));
                }

                if (retreatProfile.TotalTime <= horizonSeconds)
                {
                    result.Add(new TimedPose(_x + vx, _y + vy, _heading, retreatLength, retreatProfile.TotalTime));
                }

                return result;
            }

            // ── 无路径（手动驾驶）：沿当前朝向按停车距离外推 ──
            if (_path.Count < 2 || _totalLength <= 0d)
            {
                if (_mode != RobotMode.Manual || _speed <= Epsilon)
                {
                    return result;
                }

                var stopDistance = (_speed * _speed) / (2d * _acceleration) + _cellMeters;
                var fx = Math.Cos(_heading);
                var fy = Math.Sin(_heading);
                var manualProfile = MotionProfile.ForLeg(stopDistance, _speed, maxSpeed, _acceleration);
                for (var s = spacing; s < stopDistance; s += spacing)
                {
                    var t = manualProfile.TimeAt(s);
                    if (t > horizonSeconds)
                    {
                        break;
                    }

                    result.Add(new TimedPose(_x + (fx * s), _y + (fy * s), _heading, s, t));
                }

                return result;
            }

            var clock = 0d;      // 已累计时间
            var arc = _distanceAlong;
            var speed = _speed;
            var heading = _heading;
            var startArc = _distanceAlong;

            // 起步对齐阶段：先沿当前朝向刹停，再转到首段方向（不进 while 的常规分支）。
            if (_phase == CruisePhase.Aligning)
            {
                var stopDistance = (_speed * _speed) / (2d * _acceleration);
                if (stopDistance > 1e-9d)
                {
                    var ux = Math.Cos(heading);
                    var uy = Math.Sin(heading);
                    var alignProfile = MotionProfile.ForLeg(stopDistance, speed, maxSpeed, _acceleration);
                    for (var s = spacing; s < stopDistance; s += spacing)
                    {
                        var t = alignProfile.TimeAt(s);
                        if (t > horizonSeconds)
                        {
                            return result;
                        }

                        result.Add(new TimedPose(_x + (ux * s), _y + (uy * s), heading, arc - startArc + s, t));
                    }

                    clock = alignProfile.TotalTime;
                    arc += stopDistance;
                }

                speed = 0d;
                var firstHeading = Math.Atan2(
                    _path[1].Y - _path[0].Y, _path[1].X - _path[0].X);
                AppendRotationLocked(result, ref clock, arc - startArc, heading, firstHeading,
                    _x, _y, spacing, horizonSeconds);
                heading = firstHeading;
            }

            // 原地旋转阶段：位置不动，只有朝向在变。
            if (_phase == CruisePhase.Rotating && Math.Abs(_rotationRemainingRadians) > Epsilon)
            {
                var targetHeading = heading + _rotationRemainingRadians;
                AppendRotationLocked(result, ref clock, arc - startArc, heading, targetHeading,
                    _x, _y, spacing, horizonSeconds);
                heading = targetHeading;
                speed = 0d;
            }

            // ── 逐段推进：每段终点是「下一个必须转弯的顶点」或路径终点 ──
            var guard = 0;
            while (clock <= horizonSeconds && guard++ < 1024)
            {
                var segmentIndex = SegmentIndexAtDistanceLocked(arc);
                var legEnd = _totalLength;
                var cornerIndex = -1;
                for (var i = segmentIndex; i < _path.Count - 1; i++)
                {
                    if (IsCornerLocked(i))
                    {
                        cornerIndex = i;
                        legEnd = _cumulative[i];
                        break;
                    }
                }

                if (legEnd < arc - 1e-9d)
                {
                    break;
                }

                var legLength = legEnd - arc;
                if (legLength > 1e-9d)
                {
                    var legProfile = MotionProfile.ForLeg(legLength, speed, maxSpeed, _acceleration);
                    var legOffset = arc - startArc;
                    for (var s = spacing; s < legLength; s += spacing)
                    {
                        var t = clock + legProfile.TimeAt(s);
                        if (t > horizonSeconds)
                        {
                            return result;
                        }

                        var pose = PoseAt(arc + s);
                        result.Add(new TimedPose(
                            pose.Position.X, pose.Position.Y, pose.Heading, legOffset + s, t));
                    }

                    var legTime = clock + legProfile.TotalTime;
                    if (legTime > horizonSeconds)
                    {
                        return result;
                    }

                    var endPose = PoseAt(legEnd);
                    result.Add(new TimedPose(
                        endPose.Position.X, endPose.Position.Y, endPose.Heading, legOffset + legLength, legTime));
                    clock = legTime;
                    heading = endPose.Heading;
                    arc = legEnd;
                }

                speed = 0d;

                if (cornerIndex < 0)
                {
                    break; // 已到路径终点
                }

                var nextHeading = Math.Atan2(
                    _path[cornerIndex + 1].Y - _path[cornerIndex].Y,
                    _path[cornerIndex + 1].X - _path[cornerIndex].X);
                AppendRotationLocked(result, ref clock, arc - startArc, heading, nextHeading,
                    _path[cornerIndex].X, _path[cornerIndex].Y, spacing, horizonSeconds);
                heading = nextHeading;

                if (clock > horizonSeconds)
                {
                    return result;
                }
            }

            return result;
        }
    }

    /// <summary>
    /// 把一段原地旋转写入预测序列：位置固定，朝向线性插值。
    /// 采样数是「角速度给定时按时间均匀」，至少首末两点，保证调用方拿得到精确的结束时刻。
    /// </summary>
    private void AppendRotationLocked(
        List<TimedPose> result,
        ref double clock,
        double distanceAlong,
        double fromHeading,
        double toHeading,
        double x,
        double y,
        double spacing,
        double horizonSeconds)
    {
        var delta = NormalizeAngle(toHeading - fromHeading);
        if (Math.Abs(delta) <= 1e-6d)
        {
            return;
        }

        var duration = _spec.RotationTimeSeconds(delta);
        if (duration <= 1e-9d)
        {
            return;
        }

        if (clock > horizonSeconds)
        {
            return;
        }

        // 旋转期间的采样密度按「扫过一格车体尺度所需时间」近似，最少 2 段。
        var pieces = Math.Clamp((int)Math.Ceiling(duration / 0.25d), 2, 16);
        for (var i = 1; i <= pieces; i++)
        {
            var fraction = (double)i / pieces;
            var t = clock + (duration * fraction);
            if (t > horizonSeconds)
            {
                break;
            }

            result.Add(new TimedPose(
                x, y, fromHeading + (delta * fraction), distanceAlong, t));
        }

        clock += duration;
    }

    /// <summary>当前速度（m/s），交通协调器估算时间窗用。</summary>
    public double CurrentSpeed
    {
        get
        {
            lock (_lock)
            {
                return _speed;
            }
        }
    }

    /// <summary>剩余路径长度（米）；无路径为 0。</summary>
    public double RemainingRouteMeters
    {
        get
        {
            lock (_lock)
            {
                return Math.Max(0d, _totalLength - _distanceAlong);
            }
        }
    }

    /// <summary>
    /// 交通让行后退：沿当前朝向反方向退到身后一格的格心（走速度积分 + 后方净空裁决）。
    /// 由协调器死锁仲裁调用；退完自动停稳并回到手动待命，等待协调器重新派题。
    /// <para>
    /// 身后一格若被他车占据（车×车判据由协调器写入），逐格向更远处找空位；
    /// 都占则原地停让（剩余距离 0），由冷却与后续仲裁接手，绝不退进他车车体。
    /// </para>
    /// </summary>
    public void YieldRetreatOneCell()
    {
        lock (_lock)
        {
            // 先切手动、丢弃自动路径（让行期间不再沿旧路径冲）。
            TakeManualControl();
            _input.Reset();

            // 后退方向：必须严格沿当前网格正交轴线反方向（东/南/西/北），绝不允许沿任意斜向脱轨倒车
            var axis = DirectionFromRadians(_heading);
            var (axisDx, axisDy) = axis.Delta();
            var ux = (double)axisDx;
            var uy = (double)axisDy;

            // 身后一格：退让让行的物理目标就是给对方让出路口，严格限定最多后退恰好 1 格（_cellMeters）！
            // 彻底废除向后无限制扫描累加循环，杜绝一路倒退七八格的恶性缺陷。
            var retreat = _cellMeters;
            if (_trafficBodyClear is { } carClear)
            {
                var px = _x - (ux * retreat);
                var py = _y - (uy * retreat);
                if (px < 0 || px > _gridDefinition.WidthMeters
                    || py < 0 || py > _gridDefinition.HeightMeters
                    || !RetreatLineClearLocked(_x, _y, px, py, carClear)
                    || _safety.ProbeFootprint(px, py, _heading).Collides)
                {
                    // 身后一格不净空或出界：直接就地停让，由后续仲裁接手，严禁向后深倒车！
                    _yieldRetreatRemaining = 0d;
                    _speed = 0d;
                    return;
                }
            }

            _yieldRetreatRemaining = retreat;
        }
    }

    /// <summary>推进让行后退一帧：速度积分 + 后方净空限速 + 车×车逐帧校验（严格沿正交格轴）。</summary>
    private void AdvanceYieldRetreatLocked(double dt)
    {
        var axis = DirectionFromRadians(_heading);
        var (axisDx, axisDy) = axis.Delta();
        var ux = (double)axisDx;
        var uy = (double)axisDy;
        var axisHeading = axis.HeadingRadians();

        var rearFree = _safety.FreeDistanceAlongArbitrary(_x, _y, axisHeading + Math.PI);
        var distance = Math.Min(_yieldRetreatRemaining, rearFree);

        if (distance <= _cellMeters * 1e-4)
        {
            // 后方无净空：就地停稳结束让行。
            _speed = 0d;
            _yieldRetreatRemaining = 0d;
            SyncTrainToPositionLocked();
            return;
        }

        var allowed = SafetyController.DiscreteSafeSpeed(distance, _acceleration, dt);
        var delta = _acceleration * dt;
        _speed = _speed < allowed ? Math.Min(_speed + delta, allowed) : Math.Max(_speed - delta, allowed);

        var traveled = Math.Min(_speed * dt, distance);

        // 车×车逐帧硬校验：身后落点选定时空闲不代表退到一半仍空闲（他车会动）。
        // 下一帧位置压上他车就停住，剩余距离作废，由协调器下一步重新仲裁。
        if (_trafficBodyClear is { } carClear && traveled > 0
            && !carClear(_x - (ux * traveled), _y - (uy * traveled)))
        {
            _speed = 0d;
            _yieldRetreatRemaining = 0d;
            SyncTrainToPositionLocked();
            return;
        }

        _x -= ux * traveled;
        _y -= uy * traveled;
        _yieldRetreatRemaining -= traveled;

        if (_yieldRetreatRemaining <= _cellMeters * 1e-4)
        {
            _speed = 0d;
            _yieldRetreatRemaining = 0d;
        }

        SyncTrainToPositionLocked();
    }

    private void AdvanceAuto(double dt)
    {
        if (_totalLength <= 0)
        {
            // 【路径被清空时必须退出旋转/对齐阶段】
            //
            // 这是「交通层放行却零速不动」最隐蔽的一处（实测单台卡死 56 秒）：
            // 让行后退会调 TakeManualControl，它清空 _path/_totalLength 但
            // <b>不重置 _phase</b>。若车恰好在段末转向阶段被杀断，_phase 会停在
            // CruisePhase.Rotating，而旋转推进就在本方法内——本方法提前 return，
            // 旋转永远不推进、永远退不出 Rotating。
            //
            // 更糟的是 _segments 也没被清，于是 CurrentSegment / RemainingRouteMeters
            // 仍返回<b>陈旧值</b>：外部看到「还有 0.55 m 要走、段末 0.55 m」，
            // 而实际路径为空。这正是「明明前方什么都没有、路径也规划好了，车就是不动」
            // 的成因——路径其实已经被清掉了，只是没人告诉调用方。
            //
            // 正确语义：没有路径就没有「行驶/旋转」可言，回到 Idle 并停稳。
            // 后续由协调器同目标重导航（DispatchRandomGoals 的 resume 分支）重新驱动。
            if (_phase is CruisePhase.Rotating or CruisePhase.Aligning)
            {
                _phase = CruisePhase.Driving;
                _speed = 0d;
                _angularSpeed = 0d;
                _rotationRemainingRadians = 0d;
                _rotationFrozen = false;
                BuildSegmentsLocked();
                SyncTrainToPositionLocked();
            }

            return;
        }

        switch (_phase)
        {
            case CruisePhase.Aligning:
                AdvanceAlignmentBrakingLocked(dt);
                return;

            case CruisePhase.Rotating:
                AdvanceRotationLocked(dt);
                return;

            case CruisePhase.Finished:
                _speed = 0d;
                return;

            case CruisePhase.Idle:
            case CruisePhase.Driving:
            default:
                break;
        }

        // ── 行驶阶段：沿折线推进弧长 ──

        // 【段指令门控】自动巡航走「段指令」语义：一段未获通行权就一步不走，
        // 已获权则整段连续走完。手动驾驶不经过本方法（AdvanceManual 独立），
        // 因此这里只需区分「自动巡航是否受段约束」。
        //
        // 门控只在自动模式下生效；_segmentGateEnabled 由交通协调器开启。
        // 未开启时（单车、无协调器）自动巡航沿用原来的每步连续速度指令，
        // 保证既有行为一字不变。
        if (_segmentGateEnabled && !IsSegmentGranted)
        {
            // 门控只在「段起点」拦住车：已走到段中间时即便授权被撤，
            // 也不能停在段中间——那会挡住整条走廊，且不是任何一个可停车点。
            //
            // 【这是实测踩出来的】最初无条件在门控里减速，结果车停在段中途，
            // 既挡住他车又让 WaitSteps 累积到仲裁阈值，饥饿用例报
            // 「R02 最长等待 477 步 > 阈值 450」。段的设计意图是
            // 「要么整段走完、要么一步不走」，中途停车违反了这个不变量。
            var atSegmentStart = _activeSegmentIndex < 0
                || _activeSegmentIndex >= _segments.Count
                || _distanceAlong <= _segments[_activeSegmentIndex].StartMeters + (_cellMeters * 1e-3);

            if (atSegmentStart)
            {
                _speed = Math.Max(0d, _speed - (_acceleration * dt));
                if (_speed <= Epsilon)
                {
                    _speed = 0d;
                    SyncTrainToPositionLocked();
                }

                return;
            }

            // 已在本段途中：把本段走完再停。授权被撤只影响下一段。
            // 这不破坏「授权后完整执行」——它正是那条要求的体现。
        }

        var remaining = _totalLength - _distanceAlong;
        if (remaining > Epsilon)
        {
            // 【关键】必须先判断本步会不会越过「当前路段的终点」，并在越过之前把它截断。
            //
            // 之前把转弯判断放在位移之后，结果是永远判不到：位移一过段末，
            // 弧长就落进下一段了，`SegmentIndexAtDistanceLocked` 返回的是下一段的终点，
            // 于是「已到段末」永远为假，旋转阶段从不进入，朝向仍然靠 PoseAt 瞬间跳变。
            // 实测确认过这个缺陷：200 tick 处朝向从 0° 直接跳到 -90°，旋转步数为 0。
            var segmentIndex = SegmentIndexAtDistanceLocked(_distanceAlong);
            var segmentEnd = _cumulative[segmentIndex];
            var distanceToSegmentEnd = segmentEnd - _distanceAlong;

            // 【制动目标由运动段决定，不再每次向后扫描拐角】
            //
            // 旧实现每次调用都从当前位置向后扫到「下一个需要转弯的顶点」。逻辑本身没错，
            // 但它隐含了「制动目标可以随时改变」——而这正是走走停停的来源之一：
            // 每步重算意味着每步都可能得出与上一步不同的停车点。
            // 现在制动目标由<b>已授权段</b>决定，段在执行中不会被改写：
            //   · 段末要转向（EndsInTurn）→ 目标是段末，到点必须停稳再转；
            //   · 段末不转向且下一段已授权 → 目标延伸到下一段末，连续通过不停车；
            //   · 段末不转向但下一段未授权 → 目标仍是本段末，停在干净停车点等待。
            var brakingTarget = SegmentBrakingTargetLocked(_distanceAlong, remaining);
            var step = RobotKinematics.Step(_speed, brakingTarget, _maxSpeed, _acceleration, dt, !LoopRoute);

            // 交通干预两条通道，缺一不可：
            //   ① 车体已贴合 → 立即停车（任何前进都是碰撞）；
            //   ② 几何安全限速 → 按本车最大常规制动能力逐步逼近。
            //
            // 【为什么不能只保留①】最初以为「段已授权就不该再被限速」，把②整个删了。
            // 结果后车全速冲到前车车体上才触发①，一个 10 ms 步内从 0.16 m/s 归零，
            // 「跟车减速全程不得出现速度跳变」当场失败。段授权解决的是
            // 预约层面的抢路（我不再和自己段内的格冲突），不是「可以撞上前车」——
            // 几何安全与预约是两件事，不能互相替代。
            if (_trafficStopNow)
            {
                step = new RobotKinematics.StepResult(0d, 0d);
            }
            else if (_trafficSpeedCap is { } trafficCap && step.Speed > trafficCap)
            {
                var capped = Math.Max(trafficCap, step.Speed - (TrafficDeceleration * dt));
                var cappedTravel = Math.Min(capped * dt, step.Traveled);
                step = new RobotKinematics.StepResult(capped, cappedTravel);
            }

            // 【执行层独立物理几何防撞硬兜底】
            // 契约授权解决的是预约排队，不能单独保证车体几何不相交。
            // 在实际推进位移前，核验「从当前位置到候选终点」的整个运动扫掠区间几何净空；
            // 若途中任意采样姿态与他车占地冲突，立即截断位移并刹停。
            if (step.Traveled > 0d)
            {
                // 【必须先判「起点是否已经贴合」】——修复「车被自己的兜底永久锁死」
                //
                // 实测现场：R01 在 (10,20) 连续 1534 步（25.6%）零速不动，
                // 而交通层给出 cap=∞（放行）、段已授权（through=7）、有剩余路径。
                // 也就是说裁决认为「你可以走」，但这一层把它按住了。
                //
                // 原因：兜底要求「每一个采样姿态都必须与他车 clear」。当车与另一台车
                // 已经贴合到安全边距边界时，连当前位置都不 clear，于是任何前进都被判
                // blocked → _speed=0 → 永远不动。双方各自被自己的兜底锁死，形成死锁。
                //
                // 正确语义：兜底的作用是「不要让车撞上去」，不是「已经贴着就不许动」。
                // 已经贴合时，车只能远离或维持，向前推进至少不会更糟；
                // 真正的穿透由交通限速（_trafficSpeedCap）与安全控制器负责。
                // 因此：起点已不 clear 时跳过本层拦截，只保留「起点 clean 时才拦」。
                var startBlocked = false;
                if (_trafficBodyClearWithHeading is { } startGuardH)
                {
                    startBlocked = !startGuardH(_x, _y, _heading);
                }
                else if (_trafficBodyClear is { } startGuard)
                {
                    startBlocked = !startGuard(_x, _y);
                }

                if (!startBlocked)
                {
                    var targetAlong = Math.Min(_totalLength, _distanceAlong + step.Traveled);
                    var travelDist = targetAlong - _distanceAlong;

                    // 扫掠采样间距：不超过半个格心或 0.05m，确保高速穿透时不漏判
                    var sampleInterval = Math.Min(0.05d, _cellMeters * 0.1d);
                    var samples = Math.Max(1, (int)Math.Ceiling(travelDist / sampleInterval));

                    var isBlocked = false;
                    var lastClearAlong = _distanceAlong;
                    for (var s = 1; s <= samples; s++)
                    {
                        var sampleAlong = _distanceAlong + (travelDist * (s / (double)samples));
                        var candPose = PoseAt(sampleAlong);
                        var cx = candPose.Position.X;
                        var cy = candPose.Position.Y;
                        var ch = candPose.Heading;

                        if (_trafficBodyClearWithHeading is { } guardH)
                        {
                            if (!guardH(cx, cy, ch))
                            {
                                isBlocked = true;
                                break;
                            }
                        }
                        else if (_trafficBodyClear is { } guard)
                        {
                            if (!guard(cx, cy))
                            {
                                isBlocked = true;
                                break;
                            }
                        }

                        lastClearAlong = sampleAlong;
                    }

                    if (isBlocked)
                    {
                        // 【截断到最后一个净空采样点，并按可用净空反解限速】
                        //
                        // 旧实现一旦发现扫掠被挡就 `_speed = 0` 硬停，实测造成
                        // 「跟车减速全程不得出现速度跳变」失败：R10 从 1.245 一步归零，
                        // 而车体并未贴合（交通层当时已放行，reason 为空）。
                        //
                        // 物理事实是「再往前走会碰上」，不是「不许再走」。正确处理是按
                        // 可用净空反解限速，让减速在本步之前就完成——否则限速一旦被撤
                        // （对方开走），车又以全速冲出，形成走停振荡。
                        var usable = lastClearAlong - _distanceAlong;
                        var safeSpeed = usable <= Epsilon
                            ? 0d
                            : Math.Max(0d, Math.Sqrt(2d * _acceleration * usable) - (_acceleration * dt));

                        if (safeSpeed <= Epsilon && startBlocked)
                        {
                            // 当前位姿已贴上：任何推进都是碰撞，只能停。
                            _speed = 0d;
                            SyncTrainToPositionLocked();
                            return;
                        }

                        if (safeSpeed <= Epsilon)
                        {
                            // 当前位姿净空、但本步第一个采样点就被挡：障碍是这一步之间才
                            // 出现的（他车横移过来），本车不可能在 10 ms 内消掉已有动能。
                            // 按本车最大减速度收敛，不推进位移——速度连续，位移不越界。
                            _speed = Math.Max(0d, _speed - (TrafficDeceleration * dt));
                            SyncTrainToPositionLocked();
                            return;
                        }

                        if (safeSpeed < step.Speed)
                        {
                            step = new RobotKinematics.StepResult(
                                safeSpeed, Math.Min(safeSpeed * dt, usable));
                        }
                    }
                }
            }

            if (step.Traveled >= distanceToSegmentEnd - Epsilon && segmentIndex + 1 < _path.Count)
            {
                // 本步会走到（或越过）段末：精确停在段末格心，把多余的行程度量丢掉。
                //
                // 丢掉的距离确实让总耗时略微偏长（最多一个步长的位移），
                // 但这个代价换来的是「转弯一定发生在格心」这个不变量——
                // 它比省下 1 毫秒重要得多，安全距离的侧向净空推导依赖它。
                _speed = step.Speed;
                _distanceAlong = segmentEnd;

                var endPose = PoseAt(_distanceAlong);
                _x = endPose.Position.X;
                _y = endPose.Position.Y;

                // 段指针必须先推进：它决定「下一步还算不算同一个已授权段」。
                AdvanceActiveSegmentLocked();

                // 只有真的需要转向的顶点才进入旋转阶段；直行途中的格心直接继续。
                // 注意：即便如此也要在这一帧返回，因为 `_distanceAlong` 已被精确对齐到
                // 格心，下一帧才能从干净的状态重新计算制动目标。
                TryEnterRotationAtSegmentEndLocked(segmentIndex);
                return;
            }

            _speed = step.Speed;
            _distanceAlong = Math.Min(_totalLength, _distanceAlong + step.Traveled);

            var pose = PoseAt(_distanceAlong);
            _x = pose.Position.X;
            _y = pose.Position.Y;

            // 跨段连续通行时一步可能直接越过段末（不与格心对齐），
            // 段指针仍必须推进，否则会一直停在旧段上重复计算制动目标。
            AdvanceActiveSegmentLocked();

            // 同一路段内部：朝向直接按线段方向给出，与弧长插值一致。
            _heading = pose.Heading;
            return;
        }

        // 弧长已走满。
        if (!TryEnterRotationAtSegmentEndLocked(SegmentIndexAtDistanceLocked(_distanceAlong)))
        {
            _speed = 0d;

            if (LoopRoute)
            {
                // 循环往复：掉头重跑。物理上并非"瞬间反向"，
                // 但因为 LoopRoute 只在诊断场景使用，这里保持简单。
                ReverseDirection();
                _phase = CruisePhase.Driving;
            }
            else
            {
                _phase = CruisePhase.Finished;
            }
        }
    }

    /// <summary>
    /// 求当前已授权段的制动目标距离（从当前位置到「本次连续运动必须停下的地方」）。
    /// <para>
    /// <b>与旧 <see cref="BrakingTargetDistanceLocked"/> 的区别：</b>旧方法是「每步向后扫描
    /// 下一个拐角」，目标是动态的；本方法只看<b>已授权的连续段区间</b>，目标是稳定的。
    /// 稳定性是「不走走停停」的前提：制动目标每步都可能变，速度曲线就无法规整。
    /// </para>
    /// <para>
    /// <b>延伸规则（跨段连续通行）：</b>从当前段开始逐段向前看，只有当
    /// ①下一段已授权、且②当前段末不需要转向（<see cref="MotionSegment.EndsInTurn"/> 为 false）
    /// 时，制动目标才延伸到下一段末。任一条件不成立就停在当前段末——
    /// 那是距离最近的一个完整格心停车点。
    /// </para>
    /// </summary>
    private double SegmentBrakingTargetLocked(double distanceAlong, double remaining)
    {
        // 【自动/手动分离的第一道闸】没有交通协调器时，段化不参与任何决策，
        // 直接回落到既有的「扫下一个拐角」逻辑。
        //
        // 这一条不是性能优化，是<b>风险隔离</b>：段是为「自动巡航 + 交通授权」
        // 设计的，单车场景根本没有授权概念，让段边界参与制动目标计算只会
        // 引入新的停车点。实测把段目标用在无协调器场景时，窄通道与相向类
        // 5 条用例全部失败（R01 永远到不了）——因为段的 EndMeters 与
        // 路径顶点下标是两套坐标系，混用会在跨段时算出负的剩余距离。
        if (!_segmentGateEnabled)
        {
            return BrakingTargetDistanceLocked(distanceAlong, remaining);
        }

        if (_activeSegmentIndex < 0 || _activeSegmentIndex >= _segments.Count)
        {
            return remaining;
        }

        var target = _activeSegmentIndex;
        while (target + 1 < _segments.Count
            && target + 1 <= _grantedThroughSegment
            && !_segments[target].EndsInTurn)
        {
            // 本段末<b>不需要转向</b>、且下一段已授权：继续向前合入下一段。
            //
            // 【只判「本段是否转向」，绝不能判下一段】
            // 旧实现多加了 `&& !_segments[target + 1].EndsInTurn`，意图是「下一段
            // 到末也要停，那不如现在就停」——这恰恰是需求明令禁止的行为。
            // 它使每一个同向续段的段末都变成物理停车点：2.2 m 的直路被切成
            // 6 段就停 6 次，需要停的地方其实只有路径终点。
            // 需求原文：「相邻指令方向相同且能够安全衔接时，应直接连续执行，
            // 不应在每条指令的结束位置进行不必要的减速、停车或重新加速。」
            //
            // 判下一段是否转向是<b>下一步</b>的事：走到下一段后，本段变成
            // target，届时那个判断才真正表达「本段末要转向」。
            target++;
        }

        return Math.Max(0d, _segments[target].EndMeters - distanceAlong);
    }

    /// <summary>
    /// 按当前弧长推进「活动段」指针：一旦越过某段末，该段即完成。
    /// 完成时机由弧长决定而不是由段末循环决定，因为跨段连续通行时
    /// 机器人可能一步跨越两个段末。
    /// </summary>
    private void AdvanceActiveSegmentLocked()
    {
        while (_activeSegmentIndex >= 0
            && _activeSegmentIndex < _segments.Count
            && _distanceAlong >= _segments[_activeSegmentIndex].EndMeters - Epsilon)
        {
            var finished = _segments[_activeSegmentIndex];

            // 完成一段就是「已实际离开该段格集合」——释放预约的时机。
            // 协调器每步读 CompletedSegmentCount 与持有段区间，自行对比释放。
            if (finished.Index >= _completedSegmentCount)
            {
                _completedSegmentCount = finished.Index + 1;
            }

            _activeSegmentIndex++;

            if (_activeSegmentIndex >= _segments.Count)
            {
                _activeSegmentIndex = -1;
                return;
            }

            // 新段起点就是当前位置；若新段未授权，IsSegmentGranted 自然为 false，
            // 行驶阶段会停在段起点等待。
        }
    }

    /// <summary>
    /// 求「从当前位置到下一个必须停车的地方」的距离，用作速度规划的制动目标。
    /// <para>
    /// <b>保留它的理由：</b>段化后主链路走 <see cref="SegmentBrakingTargetLocked"/>，
    /// 但循环往复（<see cref="LoopRoute"/>）与无段兜底路径仍需要「扫下一个拐角」的语义。
    /// 两者互不替代：段化版本目标是稳定的，扫描版本无段时也能工作。
    /// </para>
    /// </summary>
    private double BrakingTargetDistanceLocked(double distanceAlong, double remaining)
    {
        // 从当前所在段往后找：哪一段的起点方向与下一段不同，那里就是要转弯的顶点。
        for (var i = SegmentIndexAtDistanceLocked(distanceAlong); i < _path.Count - 1; i++)
        {
            if (IsCornerLocked(i))
            {
                return _cumulative[i] - distanceAlong;
            }
        }

        // 后面没有转弯了：目标是路径终点。
        return remaining;
    }

    /// <summary>
    /// 判断路径顶点 <paramref name="index"/> 是否为「拐角」（进入方向与离开方向不同）。
    /// <para>
    /// 用方向夹角判断而不是比较格坐标：折线相邻两段若共线（哪怕是长直路上的
    /// 多个格心），就不是拐角，车不该在那里停车。
    /// </para>
    /// </summary>
    private bool IsCornerLocked(int index)
    {
        if (index <= 0 || index + 1 >= _path.Count)
        {
            return false;
        }

        // 进入该点的方向 vs 离开该点的方向。
        var inX = _path[index].X - _path[index - 1].X;
        var inY = _path[index].Y - _path[index - 1].Y;
        var outX = _path[index + 1].X - _path[index].X;
        var outY = _path[index + 1].Y - _path[index].Y;

        var inLength = Math.Sqrt((inX * inX) + (inY * inY));
        var outLength = Math.Sqrt((outX * outX) + (outY * outY));

        // 退化线段（零长度）：不构成拐角。
        if (inLength <= 1e-9 || outLength <= 1e-9)
        {
            return false;
        }

        // 归一化点积 = cos(夹角)。1 表示完全同向。
        // 容差 1e-6：只需要区分"同向"与"真的拐了"，不需要精确角度。
        var dot = ((inX / inLength) * (outX / outLength)) + ((inY / inLength) * (outY / outLength));
        return dot < 1d - 1e-6;
    }

    /// <summary>
    /// 检查机器人是否停在路径下标为 <paramref name="segmentIndex"/> 的顶点且下一段朝向不同。
    /// 若是，则切换进旋转阶段并返回 true。
    /// <para>
    /// <b>为什么要等到段末才转？</b>因为转弯必须先停车。在路段中途开始转向，
    /// 车体既在平移又在旋转，位置就不再落在格心连线上——这会破坏安全距离推导
    /// （侧向净空是按「车头与走廊平行」算出来的）。
    /// </para>
    /// </summary>
    /// <param name="segmentIndex">当前已到达的路径顶点下标（<c>_cumulative</c> 的索引）。</param>
    private bool TryEnterRotationAtSegmentEndLocked(int segmentIndex)
    {
        if (_path.Count < 2 || segmentIndex <= 0 || segmentIndex >= _path.Count)
        {
            return false;
        }

        // 必须真正停在该顶点上。
        if (Math.Abs(_distanceAlong - _cumulative[segmentIndex]) > 1e-6)
        {
            return false;
        }

        // 已是最后一个顶点：没有下一段，不需要转。
        if (segmentIndex + 1 >= _path.Count)
        {
            return false;
        }

        var nextHeading = Math.Atan2(
            _path[segmentIndex + 1].Y - _path[segmentIndex].Y,
            _path[segmentIndex + 1].X - _path[segmentIndex].X);

        var delta = NormalizeAngle(nextHeading - _heading);
        if (Math.Abs(delta) <= 1e-6)
        {
            return false;
        }

        // 位置精确对准格心，避免浮点残差让车"偏"在格线上。
        // 必须在进入旋转前就位：转向指令期间位置必须完全不变。
        _x = _path[segmentIndex].X;
        _y = _path[segmentIndex].Y;

        TryEnterTurnLocked(delta);
        return true;
    }

    /// <summary>
    /// <b>确定性转向指令入口</b>：把「还要转多少弧度」交给旋转状态机完整执行。
    /// <para>
    /// <b>为什么它是「指令」而不是「持续发送期望角速度」：</b>旧实现靠手动的
    /// <c>SpinRateFromInputLocked</c> 每步给一个角速度增量，角速度一变朝向就变，
    /// 没有任何「目标角」概念——转到哪算哪。转向指令则是一次性给出<b>确定目标角</b>
    /// （90° / -90° / 180°），由 <see cref="RotationKinematics.Step"/> 自主完成
    /// 加速—匀速—减速—精确停住，与直线运动是同一套「距离指令」思想的角度版。
    /// </para>
    /// <para>
    /// <b>两个不变量：</b>
    /// </para>
    /// <list type="number">
    ///   <item>转向期间<b>不得平移</b>：<c>_speed</c> 强制为 0，
    ///         <see cref="AdvanceRotationLocked"/> 全程不改 <c>_x/_y</c>。</item>
    ///   <item>转向期间<b>不受交通限速影响</b>：只受
    ///         <see cref="SetTrafficRotationAllowed"/>（扫掠区是否被占）约束——
    ///         这是「资源预约」在转向上的对应物。</item>
    /// </list>
    /// </summary>
    /// <param name="deltaRadians">目标相对角（弧度，带符号；正值逆时针）。</param>
    /// <param name="snapToQuarter">是否吸附到 90° 整数倍（段末常规直角拐弯传 true；起步对齐精确转正传 false）。</param>
    private void TryEnterTurnLocked(double deltaRadians, bool snapToQuarter = true)
    {
        // 只有当明确要求吸附到 90° 整数倍（段末常规正交拐弯）时才吸附；
        // 若当前小车处于任意姿态进行起步对齐，必须精确旋转真实 delta 弧度，
        // 确保转完后车头能百分之百精准对齐到正交首段，绝不把 <45° 的旋转差吸附为 0 导致跳过转向！
        var delta = snapToQuarter ? SnapToRightAngle(deltaRadians) : NormalizeAngle(deltaRadians);
        if (Math.Abs(delta) <= 1e-4)
        {
            return;
        }

        _phase = CruisePhase.Rotating;
        _rotationRemainingRadians = delta;
        _angularSpeed = 0d;
        _speed = 0d;
    }

    /// <summary>
    /// 求弧长 <paramref name="distance"/> 所属路段的下标（满足 cumulative[i] &gt; distance 的最小 i）。
    /// <para>
    /// 用「严格大于」而不是「大于等于」：若 <c>distance</c> 恰好等于某段累计长度，
    /// 那说明机器人正停在该段末尾，此刻应该看的是<b>下一段</b>，否则会算出
    /// <c>distanceToSegmentEnd == 0</c> 并立即再次触发转弯判定，陷入死循环。
    /// </para>
    /// </summary>
    private int SegmentIndexAtDistanceLocked(double distance)
    {
        for (var i = 1; i < _cumulative.Length; i++)
        {
            if (_cumulative[i] > distance + 1e-9)
            {
                return i;
            }
        }

        // 已到达或超过末端：返回最后一个顶点下标。
        return _cumulative.Length - 1;
    }

    /// <summary>
    /// 推进原地旋转。旋转期间线速度恒为 0、位置不变，只有朝向在变。
    /// 多机模式下若协调器判定扫掠区被他车占用（旋转许可 false），本帧冻结不转。
    /// </summary>
    private void AdvanceRotationLocked(double dt)
    {
        _speed = 0d;

        // 【每帧重置】：冻结只反映「本帧是否因交通而没转」。
        // 若不重置，一旦冻结就会永久冻结——即使对方已经让开也再也不会恢复。
        _rotationFrozen = false;

        // 交通旋转许可：扫掠区（外接圆）被他车占用时冻结，等对方让出再转。
        if (_trafficRotationAllowed == false)
        {
            // 标记「冻结」：本帧朝向不变，因此不构成扫掠障碍。
            // 若不标记，协调器会继续把扫掠圆当障碍让周围车绕开，
            // 周围车不动 → 扫掠圆永远被占 → 自己永远转不了（实测死锁 56 s）。
            _rotationFrozen = true;
            return;
        }

        if (Math.Abs(_rotationRemainingRadians) <= Epsilon)
        {
            FinishRotationLocked();
            return;
        }

        var step = RotationKinematics.Step(
            _angularSpeed,
            _rotationRemainingRadians,
            _spec.MaxAngularSpeedRadPerSecond,
            _spec.AngularAccelerationRadPerSecondSquared,
            dt);

        _angularSpeed = step.AngularSpeed;
        _rotationRemainingRadians -= step.RotatedRadians;
        _heading += step.RotatedRadians;

        // 把朝向规范到 (-π, π]，避免长时间运行后累积成很大的数。
        _heading = NormalizeAngle(_heading);

        if (step.Done || Math.Abs(_rotationRemainingRadians) <= Epsilon)
        {
            _rotationRemainingRadians = 0d;
            FinishRotationLocked();
        }
    }

    /// <summary>旋转结束：把朝向吸附到最近的 90° 倍数（自动巡航折线方向），回到行驶阶段。</summary>
    private void FinishRotationLocked()
    {
        _angularSpeed = 0d;
        _rotationRemainingRadians = 0d;

        // 浮点积分不可能恰好停在 π/2 上，若不吸附，下一次算朝向差时会拿到
        // 1e-16 量级的残余并触发一次"零度旋转"。手动无极旋转不走这里
        // （它没有目标角，松键即停，朝向保持任意角）。
        _heading = SnapToRightAngle(_heading);

        // 若弧长已经走满，说明这就是最后一段，直接判定完成。
        if (_distanceAlong >= _totalLength - Epsilon)
        {
            _phase = LoopRoute ? CruisePhase.Driving : CruisePhase.Finished;

            if (LoopRoute)
            {
                ReverseDirection();
            }

            return;
        }

        _phase = CruisePhase.Driving;

        // 旋转结束后重新起步：速度从 0 开始爬升，这正是"停车—旋转—再加速"的最后一步。
        _speed = 0d;
    }

    /// <summary>把角度规范到 (-π, π]。</summary>
    private static double NormalizeAngle(double radians)
    {
        var wrapped = radians % (2d * Math.PI);
        if (wrapped <= -Math.PI)
        {
            wrapped += 2d * Math.PI;
        }
        else if (wrapped > Math.PI)
        {
            wrapped -= 2d * Math.PI;
        }

        return wrapped;
    }

    /// <summary>把朝向吸附到最近的 90° 倍数。</summary>
    private static double SnapToRightAngle(double radians)
    {
        var quarter = Math.Round(radians / (Math.PI / 2d));
        return NormalizeAngle(quarter * (Math.PI / 2d));
    }

    /// <summary>
    /// 手动驾驶一帧：<b>连续自由运动模型——按键只提请求，安全控制器裁决，运动学执行。</b>
    /// <para>
    /// <b>与自动巡航的关系：</b>两条链路共用同一套运动执行结构
    /// （<see cref="ApplyLinearMotionLocked"/> 速度积分 + <see cref="SafetyController"/>
    /// 三层防线裁决），差别只在指令来源与操作语义：
    /// </para>
    /// <list type="bullet">
    ///   <item><b>前进 = 按住状态驱动目标速度。</b>按住即请求限速，按加速度爬升、
    ///         到限速匀速；松开目标归零，按<b>加大的手动减速度</b>尽快停稳
    ///         （键盘驾驶多是把车调到期望位置，松键滑行必须短）。
    ///         没有格心终点、没有轻点/长按阈值——位移完全由速度积分产生，
    ///         朝向任意角（沿 (cosθ, sinθ) 平移），格子只是派生量。</item>
    ///   <item><b>转向 = 匀速无极旋转。</b>左右键按住期间以最大角速度匀速旋转，
    ///         无角加速度过程、无 90° 吸附，可连续转过 360° 以上；松键即停。
    ///         旋转仍须先停稳直线运动（物理约束）；静态安全与自动巡航同规则
    ///         （原地旋转不查扫掠圆），他车侵入扫掠区时由交通旋转许可冻结。</item>
    ///   <item><b>安全不打折。</b>任意朝向净空走 <see cref="SafetyController.Evaluate"/>
    ///         的任意角分支（有向矩形精确距离），停止线/提前限速/紧急制动与
    ///         自动巡航同构；车×车由交通限速与逐帧位移硬校验兜底。</item>
    /// </list>
    /// </summary>
    private void AdvanceManual(double dt)
    {
        // 按住时长按仿真时间累积，与位移用同一个 dt，保证判定与运动严格同步。
        _input.AdvanceHeldTime(dt);

        // 单指令语义：同一时刻至多一条生效指令（无等待队列）。
        var active = _input.ActiveCommand;
        var holdingForward = active == DriveCommand.Forward;
        var spin = SpinRateFromInputLocked();

        // ── 手动控制结束 ──
        // 判据：本车是用户接管（退让切的手动走协调器自己的恢复链）、
        // 没有任何键按住、速度已为零（制动完毕）。
        // <para>
        // <b>这里不自动恢复导航。</b>手动结束后车就停在原地待命，
        // 是否续跑由用户点「恢复导航」按钮决定（<see cref="ResumeNavigation"/>）：
        // 自动把车开走会违背用户「我就想把它停这儿」的意图。
        // 但会话必须结束，不能挂在那里——会话开着等于「人在开车」，
        // 协调器不会派题，这台车就永久退出随机派题。
        // </para>
        if (_manualByUser
            && _input.HeldCount == 0
            && _speed <= Epsilon)
        {
            _manualByUser = false;

            // 用户已点过「恢复导航」且此刻已停稳：现在才切自动，
            // 保证恢复后的第一段位移沿格轴而不是沿手动遗留的任意朝向。
            if (_manualResumeRequested)
            {
                _manualResumeRequested = false;
                if (_manualResumeGoal is { } resumeGoal)
                {
                    _manualResumeGoal = null;
                    NavigateTo(resumeGoal);
                    return;
                }
            }

            _snapshot = CreateSnapshot();
        }

        // ── 旋转分支：生效指令是转向且直线已停稳 → 匀速无极旋转 ──
        //
        // 【为什么必须先停稳】行进中改朝向等于车体「横着挥过去」，
        // 扫掠区不可控；真实差速底盘也是先停再转。转向指令会在制动完成后
        // 自动接管——这正是「新指令抢占旧指令」在运动学上的体现。
        //
        // 注意这里不再需要 `!holdingForward` 守卫：单指令语义下「转向生效」
        // 与「前进生效」互斥，不存在两键同按需要一方待命的情形。
        if (spin != 0d && _speed <= Epsilon)
        {
            AdvanceManualSpinLocked(spin, dt);
            return;
        }

        // 旋转松键/被前进打断：角速度立即归零（匀速旋转没有制动段），
        // 朝向保持当前任意角，不吸附。
        _angularSpeed = 0d;
        if (_phase == CruisePhase.Rotating)
        {
            _phase = CruisePhase.Driving;
        }

        // ── 直线分支：构造请求 → 安全裁决 → 运动学执行 ──
        var desired = holdingForward ? _maxSpeed : 0d;
        var request = new MotionRequest(MotionSource.Manual, desired, _heading);

        // 【安全控制器独立于按键】它只看位置、朝向、速度与前方净空，
        // 完全不知道用户是否按着键。所以「一直按着上键」不可能让它放行。
        // 手动减速度同时喂给限速曲线与刹车（两者必须同源，见 Evaluate 注释）。
        var decision = _safety.Evaluate(
            request, _x, _y, _speed, _manualDeceleration, dt, useArbitraryHeadingClearance: true);
        _lastSafety = decision;

        // 【堵死：完全无法前进，不尝试、不蠕动】
        // 停止线已贴死（净空 ≈ 0）时，无论用户是否还按着前进键，
        // 车的状态就是「前方无路」：速度清零。现实中机器人顶到货架后
        // 反复尝试前冲只会磨损车体，正确行为就是停住等待新指令（转向）。
        if (decision.FreeDistanceMeters <= StopLineToleranceMeters)
        {
            _speed = 0d;
            SyncTrainToPositionLocked();
            return;
        }

        // 目标速度取「请求」与「安全允许」的较小值；松键时请求为 0，
        // 车按手动减速度匀减速到停（不再沿安全曲线滑行——那会先加速溜车）。
        var target = holdingForward ? decision.AllowedSpeedMetersPerSecond : 0d;

        // 多机交通限速：与自身安全裁决取小，只收紧不放宽（单车模式恒无干预）。
        if (_trafficSpeedCap is { } trafficCap)
        {
            target = Math.Min(target, trafficCap);
        }

        ApplyLinearMotionLocked(target, dt, decision);
    }

    /// <summary>
    /// 由当前生效指令求旋转角速度（rad/s，带符号）：左转负（屏幕逆时针）、右转正。
    /// <para>
    /// <b>单指令语义下不再需要「双键抵消」</b>：状态机保证同一时刻至多一条指令。
    /// 旧实现允许两键同时按住并在此处抵消为 0，那与「一次只执行一条指令」矛盾。
    /// </para>
    /// </summary>
    private double SpinRateFromInputLocked()
    {
        return _input.ActiveCommand switch
        {
            DriveCommand.TurnLeft => -_spec.MaxAngularSpeedRadPerSecond,
            DriveCommand.TurnRight => _spec.MaxAngularSpeedRadPerSecond,
            _ => 0d,
        };
    }

    /// <summary>
    /// 推进一帧手动匀速无极旋转：朝向按 ±ω·dt 积分，位置不变、线速度为零。
    /// <para>
    /// <b>静态安全与自动巡航同一套规则：</b>旋转前保证车体 footprint 安全
    /// （停靠时已由平移安全裁决保证），旋转中不做额外的扫掠圆冻结——
    /// 与 <see cref="AdvanceRotationLocked"/> 一致。旧实现按「外接圆 + 边距」
    /// 逐帧裁决，停止线处（车头距障碍一个边距）扫掠圆必然压障碍，
    /// 导致贴障碍时键盘转向永远冻结，而自动巡航在同一位置却能转——
    /// 两条链路裁决不一致。现统一为自动的规则：原地旋转不查静态扫掠。
    /// </para>
    /// <para>
    /// <b>车×车：</b>交通协调器的旋转许可（false 即冻结）仍然生效，
    /// 他车侵入扫掠区时由协调器冻结，两条链路同样共用该裁决。
    /// </para>
    /// </summary>
    private void AdvanceManualSpinLocked(double spin, double dt)
    {
        _speed = 0d;

        // 交通旋转许可：扫掠区被他车占用时冻结，等对方让出再转。
        if (_trafficRotationAllowed == false)
        {
            _angularSpeed = 0d;
            _phase = CruisePhase.Rotating;
            return;
        }

        _phase = CruisePhase.Rotating;
        _angularSpeed = spin;
        _heading = NormalizeAngle(_heading + (spin * dt));
        SyncTrainToPositionLocked();
    }

    /// <summary>停止线判定容差（米）：0.055 mm，格宽的万分之一，与格心容差同量级。</summary>
    private double StopLineToleranceMeters => _cellMeters * 1e-4;

    /// <summary>
    /// 按目标速度推进一帧直线运动：加速 / 匀速 / 制动都由减速度限幅，不允许跳变。
    /// 手动与自动共用本执行结构；位移沿<b>当前朝向</b> (cosθ, sinθ) 积分，
    /// 朝向任意角成立，不存在格心处的中断。
    /// <para>
    /// <b>紧急制动：</b>当安全裁决标记 <see cref="SafetyDecision.EmergencyBrake"/>
    /// （常规减速度已无法在停止线前刹停）时，减速改用裁决锁存的紧急减速度
    /// （按物理反解、绝对上限封顶，见 <c>SafetyController</c>）。
    /// 加速仍用常规加速度——急停回路只管刹车，不管油门。
    /// 位移永远被停止线硬夹断：即便急停也刹不住的极端情况，
    /// 车也只会停在线上，不会越线撞上去。
    /// </para>
    /// </summary>
    /// <param name="targetSpeed">本帧允许的目标速度（已被安全控制器裁剪）。</param>
    /// <param name="dt">时间步长。</param>
    /// <param name="decision">本帧安全裁决，提供停止线与急停标记。</param>
    private void ApplyLinearMotionLocked(double targetSpeed, double dt, Motion.SafetyDecision decision)
    {
        // 减速用裁决给出的减速度：正常流程是设定值，急停时是按物理反解的紧急值。
        // 必须与限速用的减速度一致（同一个 decision 算出），否则两者不一致会跳变。
        // 加速永远用设定值，所以这里只在「降速」分支用裁决值。
        var decel = decision.DecelerationToUse;

        var accelDelta = _acceleration * dt;
        var decelDelta = decel * dt;

        // 速度向目标逼近：加速按 a·dt，减速按（可能是紧急的）减速度·dt。
        _speed = _speed < targetSpeed
            ? Math.Min(_speed + accelDelta, targetSpeed)
            : Math.Max(_speed - decelDelta, targetSpeed);

        if (_speed <= Epsilon)
        {
            _speed = 0d;
            SyncTrainToPositionLocked();
            return;
        }

        var traveled = _speed * dt;

        // 【停止线硬夹断】v ≤ √(2as) 只保证连续时间下刹得住，离散积分里
        // v·dt 仍会略微越过 s。夹断只修剪浮点残差（正常制动由限速曲线提前完成），
        // 触线即停稳，车头永不越过障碍前的安全距离边界。
        var limit = decision.FreeDistanceMeters;
        if (traveled >= limit)
        {
            traveled = Math.Max(0d, limit);
            _speed = 0d;
        }

        // 车×车逐帧硬校验（多机）：落点压上他车车体就停住，绝不硬穿。
        // 判据由协调器每步写入（含他车最新位置）；单车模式恒无干预。
        if (traveled > 0d && _trafficBodyClear is { } carClear)
        {
            var nx = _x + (Math.Cos(_heading) * traveled);
            var ny = _y + (Math.Sin(_heading) * traveled);
            if (!carClear(nx, ny))
            {
                _speed = 0d;
                SyncTrainToPositionLocked();
                return;
            }
        }

        _x += Math.Cos(_heading) * traveled;
        _y += Math.Sin(_heading) * traveled;

        SyncTrainToPositionLocked();
    }

    /// <summary>
    /// 把底盘的格号与朝向同步到当前连续位置。
    /// <para>
    /// 底盘不再是运动的驱动者，只作为「当前在哪一格」的派生视图，
    /// 供 <see cref="CurrentCell"/>、<see cref="Heading"/> 等既有 API 使用。
    /// 这样上层与渲染层不需要知道运动模型已经换了。
    /// </para>
    /// </summary>
    private void SyncTrainToPositionLocked()
    {
        var cell = GridCellGeometry.CellAt(_x, _y, _cellMeters).Clamp(MapColumns, MapRows);
        _train.SnapTo(cell);
        _train.Face(DirectionFromRadians(_heading));
    }

    /// <summary>
    /// 从自动巡航切到手动：<b>保留当前连续位置、朝向与速度</b>，只丢弃路径。
    /// <para>
    /// <b>改造前这里会把位置吸附到最近格心</b>，造成最多半格（0.275 m）的位置跳变。
    /// 当时那是必要的——手动的运动单位是格子，不吸附就无法开始跨格。
    /// 现在位置本身是连续量，吸附反而成了缺陷：接管瞬间车会「闪」一下，
    /// 而且如果原本正在高速巡航，跳变后的位置与速度不再自洽。
    /// </para>
    /// <para>
    /// 速度也保留：接管不等于急停。用户按下方向键的瞬间，车应当继续按物理滑行，
    /// 再由新的请求决定加速还是制动。
    /// </para>
    /// </summary>
    private void TakeManualControl()
    {
        if (_mode == RobotMode.Manual)
        {
            return;
        }

        _mode = RobotMode.Manual;
        _path.Clear();
        _cumulative = Array.Empty<double>();
        _totalLength = 0;
        _distanceAlong = 0;
        _phase = CruisePhase.Driving;

        // 目的地挂起不清空：用户键盘接管意味着「暂由人开车」，任务还在。
        // 恢复导航由用户点「恢复导航」按钮触发，不自动续航；
        // 只有让行后退/解卡等协调器触发的临时切手动才清空任务（它们退完
        // 会立即按原目标重导航，挂起没有意义）。
        if (!_manualByUser)
        {
            _navigationDestination = null;
            _manualResumeGoal = null;
            _manualResumeRequested = false;
        }

        // 自动旋转残余一并清掉：接管瞬间若正在 Rotating，剩余角任务不能悬置，
        // 且必须无条件将朝向吸附到最近的网格正交直角（东/南/西/北），杜绝任何旋转中途的倾角残留！
        _rotationRemainingRadians = 0d;
        _angularSpeed = 0d;
        _heading = SnapToRightAngle(_heading);

        // 只同步派生视图，不动 _x/_y/_speed。
        SyncTrainToPositionLocked();
    }

    /// <summary>
    /// 弧度转栅格朝向。公开供断言直接验证：这类「偏 90°」的错位若只在端到端暴露，很难定位。
    /// </summary>
    public static GridDirection DirectionFromRadians(double radians)
    {
        var normalized = Math.Atan2(Math.Sin(radians), Math.Cos(radians));

        // HeadingRadians 的基准是「东 = 0」，而枚举是「北 = 0」，
        // 因此 quarter 要先 +1 再取模，否则每次接管朝向都会偏 90°。
        var quarter = (int)Math.Round(normalized / (Math.PI / 2), MidpointRounding.AwayFromZero);
        return (GridDirection)(((quarter + 1) % 4 + 4) % 4);
    }

    /// <summary>释放即停止结算（速度归零）。推进线程由 SimulationEngine 持有与管理。</summary>
    public void Dispose() => SettleStopped();

    private void SetPathLocked(List<PointF> points)
    {
        // 【去重】连续重合的点会产生零长度路段，它们会让「当前路段终点」
        // 与「当前弧长」相等，导致转弯判定在同一个位置反复触发。
        // 典型来源：机器人正停在格心上时 SetRoute，首点（当前位置）与
        // 第一个路点恰好重合。
        // 容差必须按格宽取比例（万分之一 ≈ 0.055 mm）：PointF 是 float，
        // 「同一个格心」经两条计算路径（直接 CenterOf vs 弧长插值）会差 1 ulp
        // （≈6e-8 m），1e-9 拦不住——纳米级幽灵段若方向朝后，会触发
        // 「原地转 180° 走一步再转回来」的双转。与格心容差同约定（格宽的万分之一）。
        var dedupTolerance = _cellMeters * 1e-4;
        var cleaned = new List<PointF>(points.Count);
        foreach (var point in points)
        {
            if (cleaned.Count == 0 || Distance(cleaned[^1], point) > dedupTolerance)
            {
                cleaned.Add(point);
            }
        }

        _path = cleaned;
        _cumulative = new double[cleaned.Count];
        _totalLength = 0;
        for (var i = 1; i < cleaned.Count; i++)
        {
            _totalLength += Distance(cleaned[i - 1], cleaned[i]);
            _cumulative[i] = _totalLength;
        }

        // 新路径意味着重新开始巡航：阶段回到行驶态，并把残留的旋转状态清掉。
        // 若不清，上一段没转完的残余角度会在新路径上莫名其妙地生效一次。
        _phase = cleaned.Count > 0 ? CruisePhase.Driving : CruisePhase.Idle;
        _rotationRemainingRadians = 0d;
        _angularSpeed = 0d;

        // 段划分必须紧跟路径重建：段是授权单位，路径变了旧段全部作废。
        BuildSegmentsLocked();
    }

    /// <summary>
    /// 把当前折线切成<b>确定性距离指令段</b>。
    /// <para>
    /// <b>切分规则（三条，缺一不可）：</b>
    /// </para>
    /// <list type="number">
    ///   <item>段末必须落在<b>路径顶点（格心）</b>上：段内不允许出现半格许可证，
    ///         否则「授权范围」与「实际占用范围」不再一一对应。</item>
    ///   <item>遇到<b>拐角</b>必须断段，并把该段的 <see cref="MotionSegment.EndsInTurn"/>
    ///         置 true——转弯前必须停稳（侧向净空推导假设车头与走廊平行）。</item>
    ///   <item>累计长度达到 <see cref="DefaultSegmentLengthMeters"/> 就断段，
    ///         即使前方还是同一方向的直行。</item>
    /// </list>
    /// <para>
    /// <b>为什么第 3 条要留出「超一点」而不是严格卡上限：</b>段末只能落在格心上，
    /// 而格距是 0.55 m 这种不整除的数。若严格卡 2.2 m，一段就永远只能取到
    /// ≤ 2.2 的那几格（4 格 = 2.2 m 恰好整除时好看，换格距就变成 3 格 = 1.65 m，
    /// 长度上限形同虚设）。这里允许「跨过上限后的第一个格心」作段末，
    /// 于是真实段长 ∈ [上限, 上限 + 格距)，与格距解耦。
    /// </para>
    /// </summary>
    private void BuildSegmentsLocked()
    {
        _segments = Array.Empty<MotionSegment>();                                // 换了新路径，先把旧的运动段列表彻底清空
        _activeSegmentIndex = -1;                                               // 活动段指针置为 -1，代表目前尚未启动执行任何段
        _grantedThroughSegment = -1;                                            // 授权上界清零，新路径此时还没拿到调度系统的任何通行许可
        _completedSegmentCount = 0;                                             // 已跑完的段数归零，防止旧任务残留的计数值搞乱新任务

        if (_path.Count < 2 || _totalLength <= Epsilon)                         // 检查路径顶点数是否少于 2，或者总长度是否几乎为 0
        {
            return;                                                             // 如果构不成一条可开行的折线，直接退出不切段
        }

        var limit = Math.Max(_segmentLengthMeters, _cellMeters);                // 取段长度上限（默认 2.2 米，约 4 个标准栅格长）
        var result = new List<MotionSegment>();                                 // 准备一个临时列表，存放切出来的一个个运动段
        var firstVertex = 0;                                                    // 记录当前段起点的顶点序号，最开始是第 0 个点（出发点）

        for (var i = 1; i < _path.Count; i++)                                   // 从第 1 个点开始顺着折线顶点挨个向前扫描
        {
            var isCorner = IsCornerLocked(i);                                   // 检查第 i 个顶点是不是拐角（行进方向是否发生改变）
            var isLast = i == _path.Count - 1;                                  // 检查第 i 个顶点是不是整条路线的最终终点
            var length = _cumulative[i] - _cumulative[firstVertex];             // 计算从本段起点到当前顶点已经累积了多少米

            if (!isCorner && !isLast && length < limit)                         // 如果没到拐弯、没到终点，且长度没超过 2.2 米
            {
                continue;                                                       // 说明这条直路还可以继续延伸，跳过不切断
            }

            result.Add(CreateSegmentLocked(result.Count, firstVertex, i, isCorner)); // 遇到拐弯/终点/满 2.2 米，立刻切下一段并打包存入
            firstVertex = i;                                                    // 把当前断开的这个顶点作为下一个新段的起点

            if (isLast)                                                         // 如果已经切到整条路径的最后一个终点
            {
                break;                                                          // 全部切完，退出循环
            }
        }

        _segments = MergeDegenerateSegmentsLocked(result);                      // 合并厘米级的微小残段（避免原地起停产生的超短段）
        _activeSegmentIndex = _segments.Count > 0 ? 0 : -1;                     // 如果有切出来的段，将当前活动段指针指向第 0 段
    }

    /// <summary>
    /// 把长度不足「格距 5%」的退化段并入<b>下一段</b>（实测残段长度约 1.4 cm，
    /// 格距 0.55 m 的 5% 是 2.75 cm，足以区分真实短段与浮点残差）。
    /// <para>
    /// 并入方向必须是「向后」：残段在车身后方，向前并会让段起点越过车身；
    /// 向后并则段起点仍是当前位置，段末仍是原顶点，位置与转向时机都不变。
    /// </para>
    /// <para>
    /// 末尾若仍剩残段（整条路径只有一小段）则原样保留——那是真实路径，
    /// 不能凭空丢弃，否则车会停在没有终点的路径上。
    /// </para>
    /// </summary>
    private List<MotionSegment> MergeDegenerateSegmentsLocked(List<MotionSegment> segments)
    {
        if (segments.Count < 2)
        {
            return segments;
        }

        var minLength = _cellMeters * 0.05d;
        var kept = new List<MotionSegment>(segments.Count);
        var pendingFirstVertex = -1;

        foreach (var segment in segments)
        {
            if (pendingFirstVertex >= 0)
            {
                // 上一段是退化残段：从它的起点一直延续到本段末。
                kept.Add(CreateSegmentLocked(
                    kept.Count, pendingFirstVertex, segment.LastVertex, segment.EndsInTurn));
                pendingFirstVertex = -1;
                continue;
            }

            if (segment.LengthMeters < minLength)
            {
                pendingFirstVertex = segment.FirstVertex;
                continue;
            }

            kept.Add(CreateSegmentLocked(
                kept.Count, segment.FirstVertex, segment.LastVertex, segment.EndsInTurn));
        }

        if (pendingFirstVertex >= 0)
        {
            kept.Add(CreateSegmentLocked(kept.Count, pendingFirstVertex, _path.Count - 1, false));
        }

        return kept;
    }

    /// <summary>
    /// 构造一段运动段：收集段内经过的全部格（沿行进方向有序、去重）。
    /// <para>
    /// <b>为什么要按弧长采样而不是直接取折线顶点：</b>路径顶点只保证「格心」，
    /// 但相邻两格心之间可能跨越格边界；授权需要的是「本段实际压过哪些格」，
    /// 必须按弧长等距采样反推格号，才不会漏掉中间格。
    /// 采样间距取格距的四分之一——与交通协调器的预测采样同一口径。
    /// </para>
    /// </summary>
    private MotionSegment CreateSegmentLocked(int index, int firstVertex, int lastVertex, bool endsInTurn)
    {
        var startMeters = _cumulative[firstVertex];                             // 本段起点在整条总路径尺子上的刻度米数（起点弧长）
        var endMeters = _cumulative[lastVertex];                                // 本段终点在整条总路径尺子上的刻度米数（终点弧长）
        var step = _cellMeters * 0.25d;                                         // 采样步长取 1/4 格宽（约 13.7cm），密集采样防漏格

        var cells = new List<GridPoint>();                                      // 记录本段轨迹车轮会压过的所有栅格清单
        var lastCell = new GridPoint(int.MinValue, int.MinValue);               // 记录上一个添加的格子坐标，用于连续去重
        for (var s = startMeters; s <= endMeters + Epsilon; s += step)          // 从起点米数一路踩点踩到终点米数
        {
            var pose = PoseAt(Math.Min(s, endMeters));                          // 算出开到距离 s 米时小车在地图上的 (X, Y) 坐标
            var cell = GridCellGeometry.CellAt(pose.Position.X, pose.Position.Y, _cellMeters); // 反求该坐标对应哪一列哪一行
            if (cell != lastCell)                                               // 如果进入了一个新的栅格
            {
                cells.Add(cell);                                                // 把它登记进本段指令的占用清单里
                lastCell = cell;                                                // 更新记录，防止同一格子连续重复记录
            }
        }

        var endPose = PoseAt(endMeters);                                        // 获取终点刻度米数处的精确位姿
        var endCell = GridCellGeometry.CellAt(endPose.Position.X, endPose.Position.Y, _cellMeters); // 反求终点所在的格子
        if (cells.Count == 0 || cells[^1] != endCell)                           // 确保终点所在的格子百分之百被收录在清单中
        {
            cells.Add(endCell);                                                 // 如果浮点误差漏了，手动兜底补上
        }

        var startPose = PoseAt(startMeters);                                    // 获取起点刻度米数处的精确位姿
        return new MotionSegment(                                               // 组装并返回该运动段数据结构：
            index,                                                              // ① 全局递增的段序号
            firstVertex,                                                        // ② 起始折线顶点序号
            lastVertex,                                                         // ③ 结束折线顶点序号
            startMeters,                                                        // ④ 本段起点在全图总尺子上的里程刻度 (m)
            endMeters,                                                          // ⑤ 本段终点在全图总尺子上的里程刻度 (m)
            endsInTurn,                                                         // ⑥ 段末尾是否是 90° 直角转弯
            GridCellGeometry.CellAt(startPose.Position.X, startPose.Position.Y, _cellMeters), // ⑦ 起始栅格坐标
            endCell,                                                            // ⑧ 结束栅格坐标
            cells);                                                             // ⑨ 整段轨迹覆盖的全部栅格清单
    }

    /// <summary>
    /// 输出一次导航起步的关键状态：实际位置与朝向、首个有效路径节点、
    /// 目标方向与角度差、阶段与当前/目标速度。供排查「多余旋转 / 倒退」直接对账。
    /// </summary>
    private void LogNavigationStartLocked(string entry)
    {
        var log = DiagnosticLog;
        if (log is null)
        {
            return;
        }

        var firstNode = _path.Count > 1 ? _path[1] : new PointF((float)_x, (float)_y);
        var targetHeading = _path.Count > 1
            ? Math.Atan2(_path[1].Y - _path[0].Y, _path[1].X - _path[0].X)
            : _heading;
        var delta = NormalizeAngle(targetHeading - _heading);

        log(
            $"[导航起步·{entry}] 位置=({_x:F4},{_y:F4}) 实际朝向={_heading:F4}({DirectionFromRadians(_heading)}) "
            + $"首有效节点=({firstNode.X:F4},{firstNode.Y:F4}) 目标方向={targetHeading:F4} 角度差={delta:F4} "
            + $"路径点数={_path.Count} 总长={_totalLength:F3} mode={_mode} phase={_phase} "
            + $"v={_speed:F3} ω={_angularSpeed:F3} 目标v={_maxSpeed:F3} 目标ω={_spec.MaxAngularSpeedRadPerSecond:F3}");
    }

    /// <summary>
    /// 若车头朝向与新路径第一段的方向不一致，就先原地转到该方向再起步。
    /// <para>
    /// <b>这是补上一个真实缺陷。端到端实测发现：朝南起步、路径第一段向东时，
    /// 寻路预估"转 2 次"，而机器人实际只转了 1 次</b>——起步对齐这一转被整个跳过了。
    /// </para>
    /// <para>
    /// 根因：自动行驶的朝向是 <see cref="PoseAt"/> 按<b>线段方向</b>推出来的，
    /// 而它只在"沿线段行进"时有意义。设完路径后 <c>_phase</c> 直接是
    /// <see cref="CruisePhase.Driving"/>，第一步就进入行驶阶段，
    /// 于是朝向在第一帧被瞬间吸附到线段方向，中间那次 90° 转向从未发生。
    /// 表现为车"朝南却直接朝东开走"：既不符合物理，也白拿了一段不该省的时间。
    /// </para>
    /// <para>
    /// <b>为什么时间代价寻路必须先修这个？</b>因为时间寻路会把"起步对齐"算作一次
    /// 转弯并据此选路。若执行端不真的转，预估与执行就系统性不一致——
    /// 更糟的是，它会<b>虚报</b>某些朝向起步更慢，从而在两种朝向间选错路径。
    /// </para>
    /// <para>
    /// <b>为什么不用 <c>_mode</c> 判断？</b>因为两个调用点
    /// （<see cref="NavigateTo"/> / <see cref="NavigateAlong"/>）都是先调
    /// <c>SetPathLocked</c> 再设 <c>_mode = Auto</c>。在 <c>SetPathLocked</c> 里读
    /// <c>_mode</c> 会拿到<b>上一次</b>的值（首次导航时是 Manual），
    /// 于是起步对齐在"从手动切到自动"这个最常见的场景下恰好失效——
    /// 而这个失败模式不会报错，只会默默少转一次弯。
    /// 因此改由调用方在设完路径后显式调用，语义更清楚且不依赖字段时序。
    /// </para>
    /// </summary>
    private void TryEnterStartAlignmentLocked()
    {
        if (_path.Count < 2)
        {
            return;
        }

        var firstHeading = Math.Atan2(
            _path[1].Y - _path[0].Y,
            _path[1].X - _path[0].X);

        var delta = NormalizeAngle(firstHeading - _heading);

        // 已对准（或只差浮点残余）：无需起步转向，直接行驶。
        if (Math.Abs(delta) <= 1e-6)
        {
            return;
        }

        // 【移动中改道：先制动，后旋转】不能把速度直接赋 0——那是瞬停不是刹车。
        // 进入 Aligning 阶段沿当前朝向匀减速到停稳，再重建路径首点并重新对齐。
        if (_speed > Epsilon)
        {
            _phase = CruisePhase.Aligning;
            _rotationRemainingRadians = 0d;
            _angularSpeed = 0d;
            return;
        }

        // 静止起步：直接下确定性转向指令，精确对齐到新路径首段（禁用 90° 吸附，杜绝漏转）。
        TryEnterTurnLocked(delta, snapToQuarter: false);
    }

    /// <summary>
    /// 改道对齐的制动段：沿<b>当前朝向</b>直线匀减速到停稳，位置连续不跳变。
    /// <para>
    /// 停稳后把路径首点更新为真实停车位置（制动期间车又前进了 v²/(2a)），
    /// 再重新调用起步对齐：此时速度为 0，要么直接行驶（已对准），
    /// 要么进入原地旋转。目标角在停稳后重算，不存挂起值，避免陈旧朝向。
    /// </para>
    /// <para>
    /// 减速只受常规减速度约束，另按前方净空限速（读 <c>FreeDistanceAlong</c>，
    /// 不引入完整 Evaluate）：制动段也不得冲向障碍。位移夹断仅作最后防线。
    /// </para>
    /// </summary>
    private void AdvanceAlignmentBrakingLocked(double dt)
    {
        // 手动自由停车后朝向可能任意，净空必须走任意角分支。
        var free = _safety.FreeDistanceAlongArbitrary(_x, _y, _heading);
        var curve = Motion.SafetyController.DelayAwareDiscreteSafeSpeed(
            free, _acceleration, dt, _safety.ReactionDelaySeconds);

        // 纯减速：目标 0，每帧降 a·dt；净空不足时再按安全曲线压低。
        _speed = Math.Max(0d, _speed - (_acceleration * dt));
        _speed = Math.Min(_speed, curve);

        // 交通限速同样约束制动段：他车占用前方时不得继续冲。
        if (_trafficSpeedCap is { } trafficCap)
        {
            _speed = Math.Min(_speed, trafficCap);
        }

        if (_speed <= Epsilon)
        {
            _speed = 0d;

            // 停稳：重建路径首点为真实停车位置，再重新对齐（此时必走静止分支）。
            var points = new List<PointF>(_path.Count) { new((float)_x, (float)_y) };
            points.AddRange(_path.Skip(1));
            SetPathLocked(points);
            _distanceAlong = 0;
            TryEnterStartAlignmentLocked();
            return;
        }

        var traveled = Math.Min(_speed * dt, free);
        _x += Math.Cos(_heading) * traveled;
        _y += Math.Sin(_heading) * traveled;
    }

    /// <summary>把当前路径反向，用于循环往复。</summary>
    private void ReverseDirection()
    {
        _path.Reverse();

        _cumulative = new double[_path.Count];
        _totalLength = 0;
        for (var i = 1; i < _path.Count; i++)
        {
            _totalLength += Distance(_path[i - 1], _path[i]);
            _cumulative[i] = _totalLength;
        }

        _distanceAlong = 0;
    }

    /// <summary>
    /// 停止结算：速度归零并发布快照，位置/路径/目标保留。
    /// <para>
    /// 由 <c>Simulation.SimulationEngine.Stop</c> 在停线程后逐台调用。
    /// 保持原「停止即结束本次运行」语义：与暂停（冻结现场保速度）严格区分，
    /// 停止后再启动是从 0 重新加速，而不是从冻结速度继续。
    /// </para>
    /// </summary>
    public void SettleStopped()
    {
        lock (_lock)
        {
            _speed = 0;
            _angularSpeed = 0;
        }

        _snapshot = CreateSnapshot();
    }

    /// <summary>
    /// 切换单机停止状态（由 <see cref="Simulation.SimulationEngine"/> 统一调用）。
    /// 设为停止时立即清空速度、角速度、按键及交通退让/解卡残余，
    /// 保留位置、朝向、路径与目的地（再启动可继续，同时保留真实空间占用）。
    /// </summary>
    public void SetStopped(bool stopped)
    {
        lock (_lock)
        {
            if (_stopped == stopped)
            {
                return;
            }

            _stopped = stopped;
            if (stopped)
            {
                _input.Reset();
                _speed = 0d;
                _angularSpeed = 0d;
                _yieldRetreatRemaining = 0d;
                _escaping = false;
                ClearStepTrafficLocked();
            }

            _snapshot = CreateSnapshot();
        }
    }

    private (PointF Position, double Heading) PoseAt(double s)
    {
        if (_path.Count < 2)
        {
            return (_path.Count == 1 ? _path[0] : new PointF((float)_x, (float)_y), _heading);
        }

        var clamped = Math.Clamp(s, 0d, _totalLength);
        for (var i = 1; i < _path.Count; i++)
        {
            if (clamped > _cumulative[i] + 1e-12)
            {
                continue;
            }

            var from = _path[i - 1];
            var to = _path[i];
            var segment = _cumulative[i] - _cumulative[i - 1];
            var t = segment <= Epsilon ? 0d : (clamped - _cumulative[i - 1]) / segment;

            return (
                new PointF(
                    (float)(from.X + ((to.X - from.X) * t)),
                    (float)(from.Y + ((to.Y - from.Y) * t))),
                Math.Atan2(to.Y - from.Y, to.X - from.X));
        }

        var lastFrom = _path[^2];
        var lastTo = _path[^1];
        return (lastTo, Math.Atan2(lastTo.Y - lastFrom.Y, lastTo.X - lastFrom.X));
    }

    private RobotSnapshot CreateSnapshot()
    {
        lock (_lock)
        {
            var route = new List<PointF>();

            if (_mode == RobotMode.Manual)
            {
                // 手动连续驾驶没有目标格/路径，路线只留当前位置一个点。
                route.Add(new PointF((float)_x, (float)_y));

                // 【快照必须用 _heading 而不是 _train.Heading】
                // 旋转时只更新 _heading，底盘枚举朝向是最近方向的派生视图。
                // 改造中这里曾用 _train.Heading，结果旋转期间快照朝向恒定，
                // 界面上的车根本不会转身——逻辑在转、画面不动，是最难查的那类不一致。
                return new RobotSnapshot(
                    Id,
                    _x,
                    _y,
                    _speed,
                    _heading,
                    _speed > Epsilon || _phase == CruisePhase.Rotating,
                    route.ToArray(),
                    IsRotating: _phase == CruisePhase.Rotating);
            }

            if (_path.Count > 0)
            {
                route.Add(new PointF((float)_x, (float)_y));
                for (var i = 1; i < _path.Count; i++)
                {
                    if (_cumulative[i] > _distanceAlong + Epsilon)
                    {
                        route.Add(_path[i]);
                    }
                }
            }

            // 运动判定必须把「还在旋转」也算进去：旋转期间弧长不再增长，
            // 若只看弧长就会认为机器人已经停下，导致 UI 提前显示"已到达"，
            // 而车头还在原地打转——这正是改造初期出现过的观感错误。
            var moving = _phase == CruisePhase.Rotating
                || (_totalLength > 0 && (LoopRoute || _distanceAlong < _totalLength - Epsilon));

            return new RobotSnapshot(
                Id,
                _x,
                _y,
                _speed,
                _heading,
                moving,
                route.ToArray(),
                IsRotating: _phase == CruisePhase.Rotating);
        }
    }

    private static double Distance(PointF a, PointF b)
    {
        var dx = b.X - a.X;
        var dy = b.Y - a.Y;
        return Math.Sqrt((dx * dx) + (dy * dy));
    }
}

