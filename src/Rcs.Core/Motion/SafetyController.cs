using Rcs.Core.Geometry;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Motion;

/// <summary>
/// 安全控制器对一次运动请求的裁决：<b>实际允许跑多快</b>、离停止线还有多远、要不要紧急制动。
/// </summary>
/// <param name="AllowedSpeedMetersPerSecond">裁剪后允许的速度（m/s），非负。</param>
/// <param name="FreeDistanceMeters">沿请求方向到<b>停止线</b>的剩余距离（已扣全额安全边距）。</param>
/// <param name="StoppingDistanceMeters">以当前速度、常规减速度计算的完整停车距离（含反应延迟）。</param>
/// <param name="EmergencyBrake">
/// 是否必须紧急制动：常规减速度已无法在停止线前刹停，执行层必须改用紧急减速度。
/// </param>
/// <param name="DecelerationToUse">
/// 执行层本帧应使用的减速度：正常时为常规值，急停时为按物理反解的紧急值。
/// <b>限速与刹车必须用同一个减速度</b>，否则两者不一致会导致速度跳变。
/// </param>
/// <param name="Reason">限速原因，供界面与诊断显示；未被限速时为 null。</param>
public readonly record struct SafetyDecision(
    double AllowedSpeedMetersPerSecond,
    double FreeDistanceMeters,
    double StoppingDistanceMeters,
    bool EmergencyBrake,
    double DecelerationToUse,
    string? Reason)
{
    /// <summary>本次请求是否被安全控制器削减过。</summary>
    public bool WasLimited => Reason is not null;

    /// <summary>是否已完全禁止前进（停在停止线上或线内）。</summary>
    public bool IsBlocked => AllowedSpeedMetersPerSecond <= 0d;
}

/// <summary>
/// <b>独立的安全控制器：键盘只能提请求，能不能走由这里决定。</b>
/// <para>
/// 这是本次改造要解决的核心缺陷。改造前键盘直接驱动底盘跨格，
/// 而底盘的 <c>TryStepForward()</c> <b>只检查地图边界、完全不看障碍物</b>，
/// 于是键盘控制下机器人可以直接穿过货架。自动巡航之所以没这个问题，
/// 是因为它走的是寻路算好的路径——障碍 avoidance 发生在<b>规划期</b>，
/// 而不是运行期。两条路径的安全强度根本不对等。
/// </para>
/// <para>
/// <b>为什么不能「快到障碍时才检测」？</b>用户举的例子正是要点：
/// 车以 1.5 m/s 前进、前方 1 m 有障碍、用户仍按着上键。
/// 若等到「下一格是障碍」才拒绝，车已经贴到障碍边上了——
/// 此时哪怕立刻把目标速度设为 0，制动也需要 v²/(2a) = 1.125 m，
/// <b>比剩余的 1 m 还长</b>，物理上必然撞上去。
/// 所以判据必须是「以当前速度还刹得住吗」，而不是「有没有撞上去」。
/// </para>
/// <para>
/// <b>三层防线，从远到近：</b>
/// </para>
/// <list type="number">
///   <item><b>停止线（硬边界）。</b>障碍近边前预留全额安全边距 0.06 m。
///         任何控制逻辑——包括紧急制动——都不得让车头越过这条线。</item>
///   <item><b>提前限速。</b>由到停止线的距离反解允许速度 <c>v = √(2·a·s)</c>。
///         距离远时它大于巡航速度，不起作用；距离缩短后它开始压低速度，
///         车<b>提前</b>进入常规减速，最终以常规减速度精确停在停止线上。
///         用户举的例子（1.5 m/s、前方 1 m 有障碍、仍按着上键）在这一层就被化解：
///         制动需要 1.125 m &gt; 1 m，限速会在更远处就开始压速度。</item>
///   <item><b>紧急制动。</b>若参数在运动中途被改动（a 调小、v 调大），
///         当前速度的常规制动距离可能已超过剩余距离，常规减速物理上刹不住。
///         此时裁决标记 <see cref="SafetyDecision.EmergencyBrake"/>，
///         执行层改用紧急减速度（常规的 8 倍）把车停在停止线内。
///         松键滑行同样适用：不能因为「用户松手了」就允许滑到撞上才停。</item>
/// </list>
/// <para>
/// <b>为什么这里不做「碰撞后回退」？</b>那是把安全当成事后补救。
/// 一旦需要回退，说明已经撞了，而真实机器人撞了就是事故。
/// 本控制器的目标是<b>永不进入需要回退的状态</b>。
/// </para>
/// </summary>
public sealed class SafetyController
{
    private readonly GridDefinition _grid;
    private readonly RobotPhysicalSpec _spec;
    private readonly FootprintCollisionDetector _footprint;

    // 「本帧已访问格」标记缓冲，按 列×行 下标打点。
    // 净空查询在手动驾驶时每帧每车调一次；旧实现每次 new HashSet<GridPoint>()，
    // 高车数下就是持续的 GC 压力。这里复用同一个数组，每帧清零。
    private bool[]? _visitedCells;

    public SafetyController(GridDefinition grid, RobotPhysicalSpec spec, GridObstacleMap? map)
    {
        ArgumentNullException.ThrowIfNull(grid);
        ArgumentNullException.ThrowIfNull(spec);

        _grid = grid;
        _spec = spec;
        Map = map;
        _footprint = new FootprintCollisionDetector(grid, spec, map);
    }

    /// <summary>当前障碍地图；null 表示只有墙体约束。</summary>
    public GridObstacleMap? Map { get; private set; }

    /// <summary>换地图（界面上编辑障碍后调用）。车身检测器同步换图。</summary>
    public void SetMap(GridObstacleMap? map)
    {
        Map = map;
        _footprint.SetMap(map);
    }

    /// <summary>
    /// 车身占地碰撞检测：给定姿态，车身矩形（含安全边距）是否安全。
    /// <para>
    /// 这是「格心空闲 ≠ 车身安全」的直接判据，供上层在<b>落位前</b>校验目标姿态，
    /// 尤其是跨格与转向这类车身会伸入邻格的动作。
    /// </para>
    /// </summary>
    public FootprintProbe ProbeFootprint(double xMeters, double yMeters, double headingRadians)
        => _footprint.Probe(xMeters, yMeters, headingRadians);

    /// <summary>
    /// 制动反应延迟（秒）：从「判定需要停车」到「制动真正生效」之间的时间。
    /// <para>
    /// <b>为什么必须建模这段延迟？</b>现实里机器人发现前方障碍后，
    /// 传感器采样、决策、驱动器响应都需要时间，这期间车<b>仍以当前速度前进</b>。
    /// 若停车距离只算 v²/(2a)，就会漏掉这段「延迟滑行」，
    /// 车会在以为刹得住的地方实际冲过头。完整停车距离 =
    /// <b>延迟距离 v·t_delay + 减速距离 v²/(2a) + 安全余量</b>。
    /// </para>
    /// <para>
    /// 默认取一个仿真步长（0.01 s）：本仿真是固定步长离散系统，
    /// 「本帧判定、下一帧才生效」天然就是一步延迟，把它显式计入，
    /// 与真实控制系统的采样延迟同构。需要模拟更长延迟时调大此值即可。
    /// </para>
    /// </summary>
    public double ReactionDelaySeconds { get; set; } = 0.01d;

    // 急停减速度锁存值：紧急制动一旦启动，就把减速度固定在这个值，直到停稳或脱离急停。
    //
    // 【为什么必须锁存】若每帧按当前速度重算 v²/(2·safety)，速度越降所需减速度越小，
    // 执行层就「越刹越软」，永远追不上安全速度曲线——实测车速始终高于允许速度，
    // 缺口越拉越大，最后贴着停止线只能靠位移夹断瞬移归零（188 m/s²）。
    // 锁存成常数后，执行层走的是真正的匀减速斜坡，与安全曲线同形，平滑收敛到 0。
    private double? _latchedEmergencyDecel;

    /// <summary>
    /// 清空急停锁存。仿真复位时调用：锁存是按「触发急停那一刻的速度与净空」反解的，
    /// 复位后那两个前提都已不存在，带着旧值进入下一次运动就是陈旧状态。
    /// </summary>
    public void Reset()
    {
        _latchedEmergencyDecel = null;
    }

    /// <summary>
    /// 紧急制动安全距离（米）：车头距障碍小于此值时，进入「提前减速」区。
    /// <para>
    /// <b>这是本次修正的核心。</b>之前的紧急减速度按 <c>v²/(2·free)</c> 反解，
    /// 当 free→0 时减速度→∞，最后一帧把速度从 1.4 m/s 直接砸到 0（实测 142 m/s²），
    /// 那不是制动，是瞬移。物理世界里没有无穷大的减速度。
    /// </para>
    /// <para>
    /// 正确做法是<b>设一个固定的安全距离</b>：车进入这个距离就开始用一个
    /// <b>有限、适度放大</b>的减速度匀减速，靠「提前够远」保证停得进停止线，
    /// 而不是靠「最后一刻无穷大减速度」。安全距离取巡航速度下常规停车距离的量级，
    /// 让减速过程有足够长的时间展开，速度曲线是平滑的斜坡而非断崖。
    /// </para>
    /// </summary>
    public double EmergencySafetyDistanceMeters { get; set; } = 1.5d;

    /// <summary>
    /// 紧急减速度上限（m/s²）：一个<b>绝对</b>的物理上限，而不是常规加速度的倍数。
    /// <para>
    /// <b>为什么必须是绝对值？</b>之前用「常规的 4 倍」做上限，当用户把常规加速度
    /// 调到 0.1 时，上限只有 0.4 m/s²——巡航 3 m/s 的车根本刹不住，
    /// 最后只能靠位移夹断瞬移归零（实测 289 m/s²）。倍数上限会随常规值一起塌缩，
    /// 失去「兜底」的意义。
    /// </para>
    /// <para>
    /// 取 10 m/s²（约 1 g）：这是仓储 AGV 急停回路的典型量级，
    /// 比常规加速度（默认 1.0）明显更硬，体现「紧急」；又远小于「瞬移归零」的几百 m/s²，
    /// 在仿真里是一段平滑可见的减速斜坡。它是<b>封顶</b>，正常急停达不到它。
    /// </para>
    /// </summary>
    public double EmergencyDecelerationCap { get; set; } = 10d;

    /// <summary>
    /// 紧急减速度：在「安全距离内匀减速停住」所需值与「绝对上限」之间取小，再与常规取大。
    /// <para>
    /// <b>关键区别于旧实现：</b>反解用的距离是<b>固定的安全距离</b>
    /// <see cref="EmergencySafetyDistanceMeters"/>，<b>不是</b>当前剩余净空 free。
    /// 用固定距离反解，减速度就是一个与 free 无关的有限值；
    /// 再用绝对上限封顶，双重保证它不会随 free→0 爆炸。
    /// 车靠「提前进入安全距离」来停住，而不是靠「贴近障碍时无穷大减速度」。
    /// </para>
    /// <para>
    /// 若当前速度低到「常规减速度就能在安全距离内停住」，则不必放大，直接用常规——
    /// 紧急制动只在确实需要更硬刹车时才放大，平时与正常减速无异。
    /// </para>
    /// </summary>
    /// <param name="acceleration">常规加速度。</param>
    /// <param name="speed">当前速度。</param>
    public double EmergencyDeceleration(double acceleration, double speed)
    {
        if (speed <= 0d)
        {
            return acceleration;
        }

        // 在固定安全距离内从 speed 匀减速停住所需的减速度 v²/(2·safety)。
        // 注意分母是固定安全距离，不是 free——这是减速度有限的关键。
        var required = (speed * speed) / (2d * EmergencySafetyDistanceMeters);

        // 绝对上限封顶：无论速度多高、常规多小，紧急减速度不超过物理上限。
        var capped = Math.Min(required, EmergencyDecelerationCap);

        // 不低于常规：紧急制动至少和正常减速一样硬。
        return Math.Max(acceleration, capped);
    }

    /// <summary>
    /// <b>完整停车距离</b> = 延迟距离 + 减速距离（安全余量已计入停止线，不在此重复）。
    /// <para>
    /// 这是「以当前速度 v 行驶，发现障碍后到完全停住」车头实际前进的总距离：
    /// </para>
    /// <list type="bullet">
    ///   <item><b>延迟距离</b> <c>v · t_delay</c>：反应期间匀速前进；</item>
    ///   <item><b>减速距离</b> <c>v²/(2a)</c>：制动生效后匀减速到 0。</item>
    /// </list>
    /// <para>
    /// 安全余量（0.06 m）不在这里加，因为它已经体现在<b>停止线的位置</b>上——
    /// 停止线 = 障碍近边 − 半车长 − 安全余量。把余量再加进停车距离会重复扣减，
    /// 让车在离障碍老远的地方就停住。两者各管一段，不重叠。
    /// </para>
    /// </summary>
    public double StoppingDistance(double speed, double deceleration)
        => speed <= 0d
            ? 0d
            : (speed * ReactionDelaySeconds) + BrakingDistance(speed, deceleration);

    /// <summary>
    /// 裁决一次运动请求。
    /// <para>
    /// <b>本方法不读任何按键状态</b>，这是「安全独立于输入」的字面保证：
    /// 参数里只有位置、朝向、当前速度与请求速度，没有 <c>IsHeld</c> 之类的东西。
    /// 因此不可能出现「因为用户一直按着所以放行」这种逻辑。
    /// </para>
    /// </summary>
    /// <param name="request">运动请求（键盘或自动巡航提出）。</param>
    /// <param name="xMeters">当前车心 X（米）。</param>
    /// <param name="yMeters">当前车心 Y（米）。</param>
    /// <param name="currentSpeed">当前实际速度（m/s），用于制动距离判据。</param>
    /// <param name="deceleration">常规制动减速度（m/s²），必须为正。</param>
    /// <param name="dt">仿真步长（秒），用于离散精确限速。</param>
    public SafetyDecision Evaluate(
        MotionRequest request,
        double xMeters,
        double yMeters,
        double currentSpeed,
        double deceleration,
        double dt)
        => Evaluate(request, xMeters, yMeters, currentSpeed, deceleration, dt, useArbitraryHeadingClearance: false);

    /// <summary>
    /// 裁决一次运动请求（可指定净空算法）。
    /// <para>
    /// <paramref name="useArbitraryHeadingClearance"/> 为 true 时改用
    /// <see cref="FreeDistanceAlongArbitrary"/>：净空射线支持任意朝向（手动连续驾驶），
    /// 不再把朝向取整到最近的正交轴。自动巡航保持 false——它的朝向恒为 90° 整数倍，
    /// 逐格射线是精确解且零几何开销，两条路径共用同一套三层防线速度数学。
    /// </para>
    /// </summary>
    public SafetyDecision Evaluate(
        MotionRequest request,
        double xMeters,
        double yMeters,
        double currentSpeed,
        double deceleration,
        double dt,
        bool useArbitraryHeadingClearance)
    {
        if (deceleration <= 0d)
        {
            throw new ArgumentOutOfRangeException(nameof(deceleration), "制动减速度必须为正。");
        }

        var free = useArbitraryHeadingClearance
            ? FreeDistanceAlongArbitrary(xMeters, yMeters, request.HeadingRadians)
            : FreeDistanceAlong(xMeters, yMeters, request.HeadingRadians);

        // 完整停车距离含反应延迟：延迟期间车还在走，这段必须预留。
        var stopping = StoppingDistance(currentSpeed, deceleration);

        // 【紧急制动判据：进入安全距离 + 常规减速刹不住】
        //
        // 两个条件缺一不可：
        //   · free < 安全距离：车已接近障碍，需要比常规更硬的刹车；
        //   · 常规停车距离 > free：常规减速度确实停不进剩余净空。
        // 只有两者同时成立才放大减速度。若车虽近但速度很低（常规就能停住），
        // 不必急停，正常减速即可——避免「离障碍近就一律猛刹」的过度反应。
        var emergency = currentSpeed > 0d
            && free < EmergencySafetyDistanceMeters
            && stopping > free + 1e-3;

        // 【急停减速度锁存】
        //
        // 启动急停的那一帧，按「当时的速度 + 当时的净空」反解一个减速度并锁存：
        // 要在 (free − 延迟滑行) 内从 currentSpeed 匀减速停住，需要 v²/(2·(free−v·delay))。
        // 用绝对上限封顶，保证它是有限的物理值。此后只要还在急停，就一直用这个常数，
        // 不随速度下降而变软——执行层因此走真正的匀减速斜坡，平滑停在停止线内。
        //
        // 脱离急停（停稳或净空恢复充足）时清除锁存，下次急停重新反解。
        double decelToUse;
        if (emergency)
        {
            if (_latchedEmergencyDecel is null)
            {
                var delaySlide = currentSpeed * ReactionDelaySeconds;
                var brakingRoom = Math.Max(free - delaySlide, 1e-3);
                var required = (currentSpeed * currentSpeed) / (2d * brakingRoom);
                _latchedEmergencyDecel = Math.Min(Math.Max(required, deceleration), EmergencyDecelerationCap);
            }

            decelToUse = _latchedEmergencyDecel.Value;
        }
        else
        {
            _latchedEmergencyDecel = null;
            decelToUse = deceleration;
        }

        // 【速度限制曲线是主控量，无论是否请求前进都要算】
        //
        // 由剩余净空反解「此刻还允许跑多快」，含反应延迟与离散积分修正，
        // 且用与执行层一致的减速度。这条曲线 v_safe(free) 随 free 减小而平滑下降，
        // 车跟着它走就能在停止线内匀减速停住——而不是「松键就把目标设 0 然后猛刹」。
        //
        // 关键：松键滑行时也要返回这条曲线值（而非 0），让执行层<b>沿着曲线</b>
        // 逐步降速。若直接给 0，执行层会以有限减速度冲向 0，但剩余距离不够，
        // 最后只能靠位移夹断瞬移归零（实测 289 m/s² 的骤降）。给曲线值则天然平滑。
        var safeSpeed = DelayAwareDiscreteSafeSpeed(free, decelToUse, dt, ReactionDelaySeconds);

        // 请求前进：允许速度 = min(请求速度, 安全曲线)。
        // 请求停车：允许速度 = 安全曲线本身（车沿曲线滑行到 0），不是硬 0。
        var allowed = request.WantsMotion
            ? Math.Min(request.DesiredSpeedMetersPerSecond, safeSpeed)
            : safeSpeed;

        string? reason = null;
        if (emergency)
        {
            reason = $"进入安全距离 {EmergencySafetyDistanceMeters:F2} m，紧急减速 {decelToUse:F2} m/s²";
        }
        else if (request.WantsMotion && allowed <= 0d)
        {
            reason = $"前方净空 {free:F3} m 不足，禁止前进";
        }
        else if (request.WantsMotion && allowed < request.DesiredSpeedMetersPerSecond - 1e-9)
        {
            reason = $"前方净空 {free:F3} m，限速 {allowed:F2} m/s";
        }

        return new SafetyDecision(allowed, free, stopping, emergency, decelToUse, reason);
    }

    /// <summary>
    /// 以减速度 <paramref name="deceleration"/> 从 <paramref name="speed"/> 刹停所需距离：v²/(2a)。
    /// </summary>
    public static double BrakingDistance(double speed, double deceleration)
        => speed <= 0d ? 0d : (speed * speed) / (2d * deceleration);

    /// <summary>
    /// 剩余 <paramref name="distance"/> 米时还允许跑多快：√(2·a·s)。
    /// <para>
    /// 这是 <see cref="BrakingDistance"/> 的反函数（连续时间版），
    /// 用于单步终点等「不涉及安全」的制动目标。
    /// <b>安全停止线的限速必须用 <see cref="DiscreteSafeSpeed"/>。</b>
    /// </para>
    /// </summary>
    public static double SafeSpeedForDistance(double distance, double deceleration)
        => distance <= 0d ? 0d : Math.Sqrt(2d * deceleration * distance);

    /// <summary>
    /// <b>离散积分下</b>剩余 <paramref name="distance"/> 米时允许的最高速度。
    /// <para>
    /// <b>为什么不能用连续的 √(2as)？</b>执行层用显式欧拉积分：先更新速度再走
    /// <c>v_new·dt</c>。从 v 按减速度 d 刹停，真实滑行距离是
    /// <c>v²/(2d) + v·dt/2</c>——比连续公式多出 <c>v·dt/2</c>。
    /// 高速长距离制动时这一项逐步累积（实测 3.2 m/s 刹 222 步累积约 1.1 m），
    /// 会把限速预留的裕量吃光，最后车以 1.4 m/s 贴着停止线，
    /// 只能靠位移夹断把速度瞬间归零——单步减速度 145 m/s²，完全不物理。
    /// </para>
    /// <para>
    /// 这里直接反解离散制动距离：令 <c>v²/(2d) + v·dt/2 = s</c>，
    /// 解得 <c>v = (√(d²dt² + 8ds) − d·dt) / 2</c>。
    /// 用它限速，车在任何参数组合下都能以设定减速度<b>平滑</b>停在停止线内，
    /// 位移夹断只兜 1e-12 级的浮点残差，不再承担制动职责。
    /// </para>
    /// </summary>
    /// <param name="distance">到停止线的剩余距离（米）。</param>
    /// <param name="deceleration">本帧实际使用的减速度（常规或紧急）。</param>
    /// <param name="dt">仿真步长（秒）。</param>
    public static double DiscreteSafeSpeed(double distance, double deceleration, double dt)
    {
        if (distance <= 0d || deceleration <= 0d || dt <= 0d)
        {
            return 0d;
        }

        var ddt = deceleration * dt;
        return (Math.Sqrt((ddt * ddt) + (8d * deceleration * distance)) - ddt) / 2d;
    }

    /// <summary>
    /// <b>含反应延迟 + 离散积分修正</b>的允许速度：完整停车距离恰好等于剩余距离时的 v。
    /// <para>
    /// 完整停车距离（离散）= 延迟距离 + 离散减速距离：
    /// <c>s = v·t_delay + v²/(2d) + v·dt/2</c>。
    /// 整理成关于 v 的一元二次方程 <c>v²/(2d) + v·(t_delay + dt/2) − s = 0</c>，
    /// 取正根：
    /// <c>v = d·( −(t_delay + dt/2) + √((t_delay + dt/2)² + 2s/d) )</c>。
    /// </para>
    /// <para>
    /// 这是安全限速的最终公式：它同时保证「反应延迟期间滑行的距离」与
    /// 「离散积分多走的半步」都被预留，车在任何参数下都能平滑停在停止线内，
    /// 不需要靠位移夹断把速度瞬间归零。
    /// </para>
    /// </summary>
    /// <param name="distance">到停止线的剩余距离（米）。</param>
    /// <param name="deceleration">制动减速度（m/s²）。</param>
    /// <param name="dt">仿真步长（秒）。</param>
    /// <param name="reactionDelaySeconds">反应延迟（秒）。</param>
    public static double DelayAwareDiscreteSafeSpeed(
        double distance,
        double deceleration,
        double dt,
        double reactionDelaySeconds)
    {
        if (distance <= 0d || deceleration <= 0d)
        {
            return 0d;
        }

        // 一次项系数 b = t_delay + dt/2（延迟 + 离散半步）。
        var b = Math.Max(0d, reactionDelaySeconds) + (Math.Max(0d, dt) / 2d);

        // v = d·(√(b² + 2s/d) − b)。用这个形式而不是直接套求根公式，
        // 避免 b 很大时两个相近大数相减的精度损失。
        var root = Math.Sqrt((b * b) + (2d * distance / deceleration));
        return deceleration * (root - b);
    }

    /// <summary>
    /// 沿 <paramref name="headingRadians"/> 方向，车心到<b>停止线</b>的剩余可行驶距离（米）。
    /// <para>
    /// <b>停止线 = 障碍近边 − 半车长 − 全额安全边距（0.06 m）。</b>
    /// 车停稳时车头距障碍/墙体恰好还有 0.06 m——这是业务要求的安全距离，
    /// 任何情况下车头都不得越过它。现实里机器人撞墙撞货架就是事故，
    /// 对车体和仓库都造成伤害，所以这条线是「不可过」，不是「尽量别过」。
    /// </para>
    /// <para>
    /// 改造初期这里只扣半额边距（0.03 m），理由是「纵向净空天生不足」。
    /// 那个理由混淆了两件事：纵向净空描述的是「停在格心时车头离<b>本格边界</b>多远」，
    /// 停止线描述的是「离<b>障碍</b>多远」。停在障碍前一格的格心时，
    /// 车头距障碍 0.307 m，远大于 0.06 m——全额边距完全放得下，两者并不冲突。
    /// </para>
    /// <para>
    /// <b>算法：逐格射线步进。</b>本车沿格心轴线直行（朝向恒为 90° 整数倍），
    /// 射线必然穿过一串格心，「前方第一个障碍格」可以精确求出，无需几何近似。
    /// 墙体与障碍格同等对待：地图外一律视为占用，最外圈格子朝外时距离天然为 0。
    /// </para>
    /// </summary>
    public double FreeDistanceAlong(double xMeters, double yMeters, double headingRadians)
    {
        var (dx, dy) = AxisFromHeading(headingRadians);

        // 当前车心所在格。注意用几何换算而不是底盘的格号：
        // 连续运动后车可能停在两格之间，底盘格号未必反映真实位置。
        var cell = GridCellGeometry.CellAt(xMeters, yMeters, _grid.CellMeters);

        // 沿射线逐格找第一个被占用的格子（含地图外）。
        var steps = 0;
        var probe = cell;
        while (true)
        {
            probe = new GridPoint(probe.Column + dx, probe.Row + dy);
            steps++;

            if (!IsFree(probe))
            {
                break;
            }

            // 射线不可能穿过比整张地图更远的地方；兜底防御死循环。
            if (steps > _grid.Columns + _grid.Rows)
            {
                break;
            }
        }

        // 第一个障碍格的近边界坐标。车心到它的轴向距离减去半车长与全额安全边距，
        // 就是车心到停止线的距离。
        var obstacleNearEdge = NearEdgeOf(probe, dx, dy);
        var axisPosition = dx != 0 ? xMeters : yMeters;

        // dx/dy 为负时方向朝坐标减小侧，距离取反号。
        var gap = dx != 0
            ? (obstacleNearEdge - axisPosition) * Math.Sign(dx)
            : (obstacleNearEdge - axisPosition) * Math.Sign(dy);

        var travelable = gap - _spec.HalfLengthMeters - _spec.SafetyMarginMeters;
        return Math.Max(0d, travelable);
    }

    /// <summary>
    /// 该格是否可通行。<b>地图外一律视为占用</b>，这样墙体不需要单独建模。
    /// </summary>
    private bool IsFree(GridPoint cell)
    {
        if (cell.Column < 0 || cell.Column >= _grid.Columns
            || cell.Row < 0 || cell.Row >= _grid.Rows)
        {
            return false;
        }

        return Map is null || !Map.IsBlocked(cell);
    }

    /// <summary>
    /// 障碍格朝向来车一侧的边界坐标（米）。
    /// <para>
    /// 朝东走时撞的是障碍格的<b>左</b>边界，朝西走时撞的是<b>右</b>边界。
    /// 取错边会让距离偏整整一格 0.55 m——那足以让车直接顶进障碍。
    /// </para>
    /// </summary>
    private double NearEdgeOf(GridPoint cell, int dx, int dy)
    {
        if (dx > 0)
        {
            return cell.Column * _grid.CellMeters;
        }

        if (dx < 0)
        {
            return (cell.Column + 1) * _grid.CellMeters;
        }

        return dy > 0
            ? cell.Row * _grid.CellMeters
            : (cell.Row + 1) * _grid.CellMeters;
    }

    /// <summary>
    /// 把朝向弧度归一成轴向单位增量。
    /// <para>
    /// 自动巡航的朝向恒为 90° 的整数倍（转向走 <c>RotationKinematics</c> 精确吸附），
    /// 所以这里取最近的正交轴而不是做三角函数投影。
    /// 用投影会让「朝向偏了 1e-16」的格心射线斜着穿格，破坏逐格扫描的前提。
    /// 手动连续驾驶的朝向可以是任意角，走 <see cref="FreeDistanceAlongArbitrary"/>。
    /// </para>
    /// </summary>
    private static (int Dx, int Dy) AxisFromHeading(double headingRadians)
    {
        var direction = Robot.DirectionFromRadians(headingRadians);
        return direction.Delta();
    }

    /// <summary>
    /// 任意朝向的停止线净空（米）：车心沿 <paramref name="headingRadians"/> 方向
    /// 还能平移多远，车身（含安全边距）才碰到障碍/墙体。
    /// <para>
    /// <b>与四方向版 <see cref="FreeDistanceAlong"/> 的分工：</b>自动巡航朝向恒为
    /// 90° 整数倍，逐格射线是精确解；手动连续驾驶朝向任意，射线会斜穿格，
    /// 「前方第一个障碍格的近边」不再等于车身接触点，必须改用
    /// <b>有向矩形 × 障碍矩形的精确距离</b>（与 <see cref="FootprintCollisionDetector"/>
    /// 同一套几何），沿射线粗扫候选格后逐格反解接触距离取最小。
    /// </para>
    /// <para>
    /// 墙体按解析式计算：车身沿方向平移时，角点坐标线性变化，
    /// 每个角点到四面墙的剩余距离除以方向分量即接触距离，取全局最小。
    /// 障碍格只粗扫「射线两侧 ± 扫掠半径」的走廊带，带外格的距离必大于带内接触点，
    /// 不会漏检；扫掠半径取外接圆 + 边距（车头角前伸随朝向变化，半长不够）。
    /// </para>
    /// </summary>
    public double FreeDistanceAlongArbitrary(double xMeters, double yMeters, double headingRadians)
    {
        var ux = Math.Cos(headingRadians);
        var uy = Math.Sin(headingRadians);

        // 墙体：四个角点各自到四面墙的接触距离取最小。方向分量 ≈0 时该面墙永不接触。
        var corners = Geometry2D.OrientedRectCorners(
            new System.Drawing.PointF((float)xMeters, (float)yMeters),
            _spec.HalfLengthMeters, _spec.HalfWidthMeters, headingRadians);
        var best = double.PositiveInfinity;
        foreach (var c in corners)
        {
            if (ux > 1e-12)
            {
                best = Math.Min(best, (_grid.WidthMeters - c.X) / ux);
            }
            else if (ux < -1e-12)
            {
                best = Math.Min(best, c.X / -ux);
            }

            if (uy > 1e-12)
            {
                best = Math.Min(best, (_grid.HeightMeters - c.Y) / uy);
            }
            else if (uy < -1e-12)
            {
                best = Math.Min(best, c.Y / -uy);
            }
        }

        if (Map is not null)
        {
            // 粗扫走廊带：沿射线走到地图出口，横向 ±(外接圆+边距) 内的被占格都可能是接触格。
            var sweepRadius = _spec.CircumscribedRadiusMeters + _spec.SafetyMarginMeters;
            var cell = GridCellGeometry.CellAt(xMeters, yMeters, _grid.CellMeters);
            var radiusCells = (int)Math.Ceiling(sweepRadius / _grid.CellMeters) + 1;
            var maxSteps = _grid.Columns + _grid.Rows + 2;

            // 去重缓冲：按格子下标打标记，O(1) 查/置。
            var visited = EnsureVisitedBuffer();

            for (var step = 0; step <= maxSteps; step++)
            {
                var px = xMeters + (ux * step * _grid.CellMeters);
                var py = yMeters + (uy * step * _grid.CellMeters);
                if (px < -_grid.CellMeters || px > _grid.WidthMeters + _grid.CellMeters
                    || py < -_grid.CellMeters || py > _grid.HeightMeters + _grid.CellMeters)
                {
                    break;
                }

                var probe = GridCellGeometry.CellAt(px, py, _grid.CellMeters);
                for (var row = probe.Row - radiusCells; row <= probe.Row + radiusCells; row++)
                {
                    if (row < 0 || row >= _grid.Rows)
                    {
                        continue;
                    }

                    var rowBase = row * _grid.Columns;
                    for (var column = probe.Column - radiusCells; column <= probe.Column + radiusCells; column++)
                    {
                        if (column < 0 || column >= _grid.Columns)
                        {
                            continue;
                        }

                        var index = rowBase + column;
                        if (visited[index])
                        {
                            continue;
                        }

                        visited[index] = true;
                        var candidate = new GridPoint(column, row);
                        if (!Map.IsBlocked(candidate))
                        {
                            continue;
                        }

                        var contact = ContactDistanceAlong(
                            xMeters, yMeters, headingRadians, ux, uy,
                            GridCellGeometry.BoundsOf(candidate, _grid.CellMeters));
                        if (contact < best)
                        {
                            best = contact;
                        }
                    }
                }
            }
        }

        // 接触距离扣全额安全边距即停止线；已压线（当前姿态不安全）时净空为 0。
        return Math.Max(0d, best - _spec.SafetyMarginMeters);
    }

    /// <summary>
    /// 车心沿 (ux,uy) 平移到「车身与障碍格距离恰好为 0」的距离（米）；
    /// 当前已相交返回 0，沿该方向永不接触返回 +∞。
    /// <para>
    /// <b>解析解法（分离轴定理）：</b>车体平移时朝向不变，是沿射线滑动的凸多边形。
    /// 两个凸体相交的充要条件是「<b>所有</b>轴上的投影区间都重叠」；
    /// 因此首次接触时刻 = 各轴分离量归零所需时间的<b>最大值</b>
    /// （最后一个轴重叠时才是真正碰上）。
    /// </para>
    /// <para>
    /// <b>为什么换掉原实现？</b>旧版从 0 粗扫到地图对角线（约 24 m）再二分 40 次，
    /// 每个候选格约 48 次几何调用、每次还要分配 4 个角点，实测单次净空 4.85 ms。
    /// 而手驾车每帧每车都要调它——这正是「车一多就卡」的主因。
    /// 解析解只有 4 个轴、常数次浮点运算、零分配。
    /// </para>
    /// </summary>
    private double ContactDistanceAlong(
        double x, double y, double heading, double ux, double uy, RectF obstacle)
    {
        // 车体两个轴向的基向量（forward / right）与半长半宽。
        var fx = Math.Cos(heading);
        var fy = Math.Sin(heading);
        var rx = -fy;
        var ry = fx;
        var hx = _spec.HalfLengthMeters;
        var hy = _spec.HalfWidthMeters;

        // 车心 → 障碍中心的间隔矢量，以及障碍的半宽半高。
        var cx = ((obstacle.Left + obstacle.Right) * 0.5d) - x;
        var cy = ((obstacle.Top + obstacle.Bottom) * 0.5d) - y;
        var ox = (obstacle.Right - obstacle.Left) * 0.5d;
        var oy = (obstacle.Bottom - obstacle.Top) * 0.5d;

        // 四条轴上的分离量（>0 表示该轴上两投影区间不重叠）。
        // 车体平移不改变自身投影半宽，所以这些值在时间上是常量，只有中心间隔变化。
        var gapF = Math.Abs((cx * fx) + (cy * fy)) - (hx + (ox * Math.Abs(fx)) + (oy * Math.Abs(fy)));
        var gapR = Math.Abs((cx * rx) + (cy * ry)) - (hy + (ox * Math.Abs(rx)) + (oy * Math.Abs(ry)));
        var gapX = Math.Abs(cx) - (ox + (hx * Math.Abs(fx)) + (hy * Math.Abs(rx)));
        var gapY = Math.Abs(cy) - (oy + (hx * Math.Abs(fy)) + (hy * Math.Abs(ry)));

        // 已接触 ⟺ 四条轴全部不分离。只要有一条轴分离，就说明尚未碰上，不算 0。
        if (gapF <= 0d && gapR <= 0d && gapX <= 0d && gapY <= 0d)
        {
            return 0d;
        }

        // 各轴分离量归零所需时间取最大：最后一条轴重叠的瞬间才是首次接触。
        var t = 0d;
        t = Math.Max(t, AxisTime(gapF, (ux * fx) + (uy * fy), (cx * fx) + (cy * fy)));
        t = Math.Max(t, AxisTime(gapR, (ux * rx) + (uy * ry), (cx * rx) + (cy * ry)));
        t = Math.Max(t, AxisTime(gapX, ux, cx));
        t = Math.Max(t, AxisTime(gapY, uy, cy));

        return t;

        // 单轴接触时间：分离量 gap 以「沿轴接近速率」递减至 0 所需时间。
        // offset 是中心间隔在该轴上的有符号投影。
        // 车心沿 u 平移，故轴上的有符号间隔演化为 d(t) = offset - t·(u·n)。
        //   offset > 0 → |d| 收缩需 (u·n) > 0，速率 = +(u·n)；
        //   offset < 0 → |d| 收缩需 (u·n) < 0，速率 = -(u·n)。
        // 符号弄反会把「远离」当成「靠拢」，解出完全错误的时间。
        static double AxisTime(double gap, double velocityOnAxis, double offset)
        {
            // 该轴已重叠：无需再靠近就已满足条件，贡献 0。
            // 【必须单独判】若当成「不靠近」返回 +∞，整个解会被污染成永不接触——
            // 而两矩形沿某个轴本就重叠是最常见的情形。
            if (gap <= 0d)
            {
                return 0d;
            }

            var closing = offset >= 0d ? velocityOnAxis : -velocityOnAxis;
            return closing > 0d ? gap / closing : double.PositiveInfinity;
        }
    }

    /// <summary>按地图尺寸懒分配「本帧已访问格」标记，每次调用前清零，消除每帧 HashSet 分配。</summary>
    private bool[] EnsureVisitedBuffer()
    {
        var needed = _grid.Columns * _grid.Rows;
        if (_visitedCells is null || _visitedCells.Length < needed)
        {
            _visitedCells = new bool[needed];
        }
        else
        {
            Array.Clear(_visitedCells, 0, needed);
        }

        return _visitedCells;
    }
}
