using Rcs.Core.Robots;

namespace Rcs.Core.Traffic;

/// <summary>
/// 交通调度效率度量：把「效率低」这句主观判断变成可比对的数字。
/// <para>
/// <b>为什么必须先做这一层？</b>重构的目标是「减少无谓停车、重规划、后退」，
/// 但在没有基线指标之前，任何改动都无法证明是改善还是恶化——
/// 观感不同不等于数字更好，数字更好不等于没有牺牲别处。
/// 因此每个阶段的验收都以这份统计的对比为准。
/// </para>
/// <para>
/// <b>只统计、不参与决策。</b>本类不做任何限速/仲裁，读它不会改变仿真行为，
/// 因此在正式运行中开启也不会影响结果（可复现性不受破坏）。
/// </para>
/// </summary>
public sealed class TrafficMetrics
{
    /// <summary>累计仿真步数。</summary>
    public long TotalSteps { get; private set; }

    /// <summary>各车累计「被压住」步数（该步决策给出了限速或停让）。</summary>
    private readonly Dictionary<int, long> _blockedSteps = new();

    /// <summary>
    /// 各车累计「协调器放行、车却零速」步数，按成因细分。
    /// <para>
    /// <b>为什么要单列这一项：</b>旧指标把所有「零速」都算进 blocker，
    /// 实测 8 车 60 s 有 <b>76.8%</b> 的停住步协调器根本没判阻塞（<c>reason == null</c>），
    /// 其中 <b>8739 步是「原地旋转中速度必然为 0」</b>——这是运动学事实，
    /// 不是调度缺陷。把它混进停车率会让「停车 15%」这类数字失去可解释性，
    /// 也无法判断改动是否真的有收益。
    /// </para>
    /// </summary>
    private readonly Dictionary<int, long> _nonTrafficIdleSteps = new();

    /// <summary>
    /// 各车累计「原地旋转中零速」步数。
    /// <para>
    /// 这是「运动学地板」子维度，<b>不是</b>三分中的第四项：旋转期间速度必然为 0，
    /// 若此刻又被判阻塞，会同时计入 stopped 与 rot（实测 rot 可达 idle+stopped 的相当比例，
    /// 差额正是「被调度卡住连转身都做不了」的步数，本身也是有价值的信号）。
    /// 因此不变量是 <c>rot ⊆ idle ∪ stopped</c>，而非 <c>rot ⊆ idle</c>。
    /// </para>
    /// </summary>
    private readonly Dictionary<int, long> _rotatingIdleSteps = new();

    /// <summary>
    /// 各车累计「零速、未旋转、且未被压住」步数——起步加速段/转向后重新对齐。
    /// <para>
    /// 早先这里统计的是「段已授权但零速」，实测恒等于 <c>idle</c> 全量
    /// （生产上所有车都开着段门控，判据恒真），对定位毫无区分力，因此换成本项。
    /// 本项是 <c>idle - rot</c> 的残差，用于确认运动学地板之外是否还有别的东西在拖时间。
    /// </para>
    /// </summary>
    private readonly Dictionary<int, long> _nonRotatingIdleSteps = new();

    /// <summary>各车累计「运动中」步数（速度 &gt; 0）。</summary>
    private readonly Dictionary<int, long> _movingSteps = new();

    /// <summary>
    /// 各车累计「零速且被协调器压住」步数。
    /// <para>
    /// 与 <see cref="_blockedSteps"/> 的区别：后者含「被限速但仍在动」的步，
    /// 前者只算真正停住的。优化目标是缩小 <b>这一个</b>，
    /// 因为「限速蠕行」并未造成时间损失（甚至更平滑）。
    /// 实测差值约 2345/6857 步（34%），即三分之一「被压住」实为无效判定。
    /// </para>
    /// </summary>
    private readonly Dictionary<int, long> _trafficStoppedSteps = new();

    /// <summary>记录各车上一步是否处于交通停滞状态，用于边沿检测统计冲突等待发生次数。</summary>
    private readonly Dictionary<int, bool> _wasTrafficStopped = new();

    /// <summary>
    /// 全队因交通管制被迫完全停滞（进入零速且被压住状态）的事件发生总次数。
    /// <para>
    /// <b>统计口径：</b>只有当车因交通冲突/管制从非停滞变为完全停滞时计 1 次，
    /// 连续停滞不重复计数，任务到达终点后的正常停驻与原地旋转不计入。
    /// </para>
    /// </summary>
    public int ConflictWaitEpisodesTotal { get; private set; }

    /// <summary>
    /// 各车停让原因直方图（原因文本 → 步数），<b>只统计真正零速的步</b>。
    /// <para>
    /// <b>这是「卡在哪一类原因」的唯一量化入口。</b>没有它，任何调度优化都只能靠猜——
    /// 实测表明停在「等待段授权」和停在「时空预约冲突」需要完全不同的解法，
    /// 不先量分布就动手，改动很容易落在占比不到 3% 的原因上而毫无收益。
    /// </para>
    /// <para>
    /// 刻意<b>不含</b>「被限速但仍在动」的步：那种步不损失时间，
    /// 混入后会让「让行冷却」这类以限速为主的原因虚高，误导优化方向。
    /// </para>
    /// </summary>
    private readonly Dictionary<string, long> _blockedReasons = new();

    /// <summary>零速但未被判阻塞的原因直方图，用于解释 blocked 与 stopped 的差额。</summary>
    private readonly Dictionary<string, long> _idleReasons = new();

    // ── 段授权瓶颈拆解（只读诊断，不参与任何裁决） ──────────────────────

    /// <summary>
    /// 各车「等待段授权」时<b>真正挡住它的那台车</b>的步数统计。
    /// <para>
    /// <b>为什么需要它：</b>「等待段授权」占停让总量的 40.2%（1824 步），是头号瓶颈，
    /// 但这个数字只说「它在等」，没说「等谁」。是等前车正常通过（合理排队）、
    /// 还是被后车贴住反锁（缺陷）？不拆开就只能凭猜做优化。
    /// 0 号键表示「无明确阻挡者」（例如段内全被静态障碍逻辑挡住或自己还没路径）。
    /// </para>
    /// </summary>
    private readonly Dictionary<int, long> _grantWaitVictimByBlocker = new();

    /// <summary>
    /// 段授权失败原因直方图（前缀在第几格被谁断掉）。
    /// <para>用于回答「为什么授不下去」：是 Held 冲突、物理占用还是他车当前格。</para>
    /// </summary>
    private readonly Dictionary<string, long> _grantDenyReasons = new();

    /// <summary>
    /// 每次「等待段授权」episode 的持续步数（结束时结算）。
    /// <para>
    /// 只留聚合值，不留明细：明细会把内存与输出撑爆，而优化决策只需要
    /// 「多数等待是几步就过（正常排队）还是几百步（真死锁）」这个分布形状。
    /// </para>
    /// </summary>
    private readonly List<int> _grantWaitEpisodes = new();

    /// <summary>各车当前「等待段授权」连续步数（用于结算 episode）。</summary>
    private readonly Dictionary<int, int> _grantWaitStreak = new();

    /// <summary>
    /// 等待段授权时，<b>阻挡者自身也在等待段授权</b>的步数（循环等待的直接证据）。
    /// <para>
    /// <b>为什么必须区分这一项：</b>「等 R02」有两种完全不同的含义——
    /// R02 正常行驶（我只是排队，会自然解开）与 R02 也在等别人（循环等待，永不自行解开）。
    /// 不分开就只能看到「等待很长」，无法判断该改段长度还是该加破环机制。
    /// </para>
    /// </summary>
    private long _grantWaitBlockerAlsoWaiting;

    /// <summary>等待段授权时，阻挡者<b>静止且自己也未被压住</b>的步数（对方白占着路）。</summary>
    private long _grantWaitBlockerIdle;

    /// <summary>各车累计完成任务数。</summary>
    private readonly Dictionary<int, int> _completedTasks = new();

    /// <summary>各车累计新建任务数。</summary>
    private readonly Dictionary<int, int> _dispatchedTasks = new();

    /// <summary>各车最长连续等待步数（饥饿诊断）。</summary>
    private readonly Dictionary<int, int> _maxWaitStreak = new();

    /// <summary>各车当前连续等待步数。</summary>
    private readonly Dictionary<int, int> _currentWaitStreak = new();

    /// <summary>重规划总次数。</summary>
    public int ReplanCount { get; private set; }

    /// <summary>让行后退总次数（重构目标：正常场景应为 0）。</summary>
    public int RetreatCount { get; private set; }

    /// <summary>压障解卡总次数。</summary>
    public int RescueCount { get; private set; }

    /// <summary>仲裁触发总次数（互等/饥饿/等待环）。</summary>
    public int ArbitrationCount { get; private set; }

    /// <summary>
    /// 运动段授权总次数。<b>这是「调度频率」的直接度量。</b>
    /// <para>
    /// 段越长，同样一趟活需要的授权次数越少；段太短则这个数字快速上升。
    /// 它与 <see cref="BlockedStepsTotal"/> 一起用于判断段长是否合适：
    /// 授权次数降下来但全队停车占比上升，说明段太长把走廊占死了。
    /// </para>
    /// </summary>
    public int SegmentGrantCount { get; private set; }

    /// <summary>全队累计被压住步数（各车 blocked 步数之和）。</summary>
    public long BlockedStepsTotal
    {
        get
        {
            long total = 0;
            foreach (var value in _blockedSteps.Values)
            {
                total += value;
            }

            return total;
        }
    }

    /// <summary>任务从派出到完成的累计时长（秒），用于算平均完成时间。</summary>
    private readonly Dictionary<int, double> _taskStartSeconds = new();

    /// <summary>累计完成任务耗时（秒）。</summary>
    private double _completedTaskSeconds;

    /// <summary>累计完成任务数（全部车合计）。</summary>
    private int _completedTaskTotal;

    /// <summary>本步被压住的车辆数（每步重置，供占用率统计）。</summary>
    public int BlockedRobotsThisStep { get; private set; }

    /// <summary>仿真实时秒数（按步长累加，非墙钟，保证可复现）。</summary>
    public double SimSeconds => TotalSteps * StepSecondsInternal;

    private double StepSecondsInternal { get; set; } = Robot.SimulationStepSeconds;

    /// <summary>开始一次新统计（清空全部累计值）。</summary>
    public void Reset(double stepSeconds)
    {
        StepSecondsInternal = stepSeconds > 0 ? stepSeconds : Robot.SimulationStepSeconds;

        TotalSteps = 0;
        ReplanCount = 0;
        RetreatCount = 0;
        RescueCount = 0;
        ArbitrationCount = 0;
        ConflictWaitEpisodesTotal = 0;
        BlockedRobotsThisStep = 0;
        _completedTaskSeconds = 0;
        _completedTaskTotal = 0;

        _blockedSteps.Clear();
        _movingSteps.Clear();
        _trafficStoppedSteps.Clear();
        _wasTrafficStopped.Clear();
        _blockedReasons.Clear();
        _idleReasons.Clear();
        _grantWaitVictimByBlocker.Clear();
        _grantDenyReasons.Clear();
        _grantWaitEpisodes.Clear();
        _grantWaitStreak.Clear();
        _grantWaitBlockerAlsoWaiting = 0;
        _grantWaitBlockerIdle = 0;
        _nonTrafficIdleSteps.Clear();
        _rotatingIdleSteps.Clear();
        _nonRotatingIdleSteps.Clear();
        _completedTasks.Clear();
        _dispatchedTasks.Clear();
        _maxWaitStreak.Clear();
        _currentWaitStreak.Clear();
        _taskStartSeconds.Clear();
    }

    /// <summary>
    /// 每步记录一次：由协调器在所有裁决完成之后调用。
    /// </summary>
    /// <param name="agent">被记录的机器人。</param>
    /// <param name="blocked">本步是否被压住（限速或停让）。</param>
    /// <remarks>
    /// <b>为什么要做互斥划分：</b>旧口径把「有速度上限」记为 blocked，但被限速的车可能仍在动，
    /// 于是 blocked 与 moving 会重复计数，逐车比例相加超过 100%（实测 R01 = 104.8%），
    /// 既无法解释也无法作为目标函数。这里改成按速度三分且互斥：
    /// <c>moving</c>（速度 &gt; 0）/ <c>trafficStopped</c>（零速且被压住）/ <c>idle</c>（零速且放行）。
    /// <c>blocked</c> 仍按旧口径保留，仅用于和历史基线对齐，不再作为优化目标。
    /// </remarks>
    public void RecordStep(TrafficAgent agent, bool blocked)
    {
        var id = agent.Robot.Id;
        var robot = agent.Robot;

        if (robot.IsStopped)
        {
            _wasTrafficStopped[id] = false;
            return;
        }

        // 旋转单独计数，不论是否被压住：这是运动学地板（转 90° 期间速度必然为 0），
        // 把它剥出来才能判断「停车率高」到底是不是调度的问题。
        if (robot.IsRotatingNow)
        {
            _rotatingIdleSteps[id] = Get(_rotatingIdleSteps, id) + 1;
        }

        // 三分互斥：moving / trafficStopped / idle，三者之和 ≈ 1。
        if (robot.CurrentSpeed > 1e-6)
        {
            _movingSteps[id] = Get(_movingSteps, id) + 1;
            _wasTrafficStopped[id] = false;
        }
        else if (blocked)
        {
            _trafficStoppedSteps[id] = Get(_trafficStoppedSteps, id) + 1;
            CountReason(agent.LastReason);

            if (!_wasTrafficStopped.TryGetValue(id, out var was) || !was)
            {
                _wasTrafficStopped[id] = true;
                ConflictWaitEpisodesTotal++;
            }
        }
        else
        {
            _wasTrafficStopped[id] = false;
            _nonTrafficIdleSteps[id] = Get(_nonTrafficIdleSteps, id) + 1;

            if (!robot.IsRotatingNow)
            {
                // 零速、不在旋转、也没被判阻塞：残差项（起步加速段/转向后重新对齐）。
                _nonRotatingIdleSteps[id] = Get(_nonRotatingIdleSteps, id) + 1;
            }

            if (agent.LastReason is { Length: > 0 } idleReason)
            {
                // 零速但未被判阻塞：多为决策给了限速但运动学上仍为零速（旋转/加速段）。
                // 单列统计用于解释「legacyBlocked - stopped」的差额去向。
                _idleReasons[idleReason] = GetIdleReason(idleReason) + 1;
            }
        }

        if (blocked)
        {
            _blockedSteps[id] = Get(_blockedSteps, id) + 1;

            var streak = Get(_currentWaitStreak, id) + 1;
            _currentWaitStreak[id] = streak;
            if (streak > Get(_maxWaitStreak, id))
            {
                _maxWaitStreak[id] = streak;
            }
        }
        else
        {
            _currentWaitStreak[id] = 0;
        }
    }

    /// <summary>
    /// 记录一次任务派发。由协调器在真正下发新目标时调用。
    /// </summary>
    /// <remarks>
    /// <b>为什么任务完成不在这里用 Arrived 上升沿识别：</b>实测发现 <c>Arrived</c> 只在一帧内为 true
    /// ——下一个仿真步的派题流程会立即给它发新目标并重建路径，<c>Arrived</c> 当帧就变回 false。
    /// 而 <see cref="RecordStep"/> 在派题之后执行，永远读不到那个瞬间，
    /// 导致基线里出现「实际完成 13 次却报 completed=0」的错数。
    /// 现在改为在派题时刻结算上一题，时机唯一且准确。
    /// </remarks>
    public void OnTaskDispatched(int robotId)
    {
        // 若上一个任务尚未结算（正常不应发生），先按当前时刻结算，避免丢统计。
        if (_taskStartSeconds.ContainsKey(robotId))
        {
            OnTaskCompleted(robotId);
        }

        _taskStartSeconds[robotId] = SimSeconds;
        _dispatchedTasks[robotId] = Get(_dispatchedTasks, robotId) + 1;
    }

    /// <summary>记录一次任务完成（由派题处在上一个任务结束时调用）。</summary>
    public void OnTaskCompleted(int robotId)
    {
        _completedTasks[robotId] = Get(_completedTasks, robotId) + 1;

        if (_taskStartSeconds.TryGetValue(robotId, out var startedAt))
        {
            _completedTaskSeconds += Math.Max(0, SimSeconds - startedAt);
            _completedTaskTotal++;
            _taskStartSeconds.Remove(robotId);
        }
    }

    /// <summary>提交本步的「被压住车辆数」并推进步计数。</summary>
    public void EndStep(int blockedRobots)
    {
        TotalSteps++;
        BlockedRobotsThisStep = blockedRobots;
    }

    /// <summary>记录一次重规划。</summary>
    public void OnReplan() => ReplanCount++;

    /// <summary>记录一次运动段授权。</summary>
    public void OnSegmentGrant() => SegmentGrantCount++;

    /// <summary>
    /// 记录一步「等待段授权」，并指明挡住它的车（0 = 无明确阻挡者）。
    /// <para>
    /// 由协调器在判定 <c>SegmentGateEnabled &amp;&amp; !IsSegmentGranted</c> 的分支调用。
    /// 只累加统计，不参与决策。
    /// </para>
    /// </summary>
    public void OnGrantWait(int robotId, int blockerRobotId)
    {
        _grantWaitVictimByBlocker[blockerRobotId] = Get(_grantWaitVictimByBlocker, blockerRobotId) + 1;

        var streak = Get(_grantWaitStreak, robotId) + 1;
        _grantWaitStreak[robotId] = streak;
    }

    /// <summary>
    /// 记录一步「等待段授权」的更深归因：阻挡者当时自身的状态。
    /// </summary>
    /// <param name="blockerWaitingGrant">阻挡者此刻也在等待段授权（循环等待）。</param>
    /// <param name="blockerIdle">阻挡者此刻零速但未被压住（白占着路）。</param>
    public void OnGrantWaitBlockerState(bool blockerWaitingGrant, bool blockerIdle)
    {
        if (blockerWaitingGrant)
        {
            _grantWaitBlockerAlsoWaiting++;
        }

        if (blockerIdle)
        {
            _grantWaitBlockerIdle++;
        }
    }

    /// <summary>等待段授权时阻挡者自身也在等待的步数（循环等待证据）。</summary>
    public long GrantWaitBlockerAlsoWaiting => _grantWaitBlockerAlsoWaiting;

    /// <summary>等待段授权时阻挡者静止且未被压住的步数（对方白占路）。</summary>
    public long GrantWaitBlockerIdle => _grantWaitBlockerIdle;

    /// <summary>
    /// 某车本步不再等待段授权：若有进行中的 episode 则结算其长度。
    /// </summary>
    public void EndGrantWait(int robotId)
    {
        if (_grantWaitStreak.TryGetValue(robotId, out var streak))
        {
            if (streak > 0)
            {
                _grantWaitEpisodes.Add(streak);
            }

            _grantWaitStreak.Remove(robotId);
        }
    }

    /// <summary>记录一次段授权失败（授不下去的格与原因类别）。</summary>
    public void OnGrantDeny(string reason)
    {
        var key = string.IsNullOrWhiteSpace(reason) ? "(未分类)" : reason;
        _grantDenyReasons[key] = GetGrantDeny(key) + 1;
    }

    /// <summary>「等待段授权」按阻挡者归因的步数（阻挡者编号 → 步数），降序。</summary>
    public IEnumerable<(int BlockerId, long Steps)> GrantWaitByBlocker
        => _grantWaitVictimByBlocker.OrderByDescending(kv => kv.Value)
            .Select(kv => (kv.Key, kv.Value));

    /// <summary>段授权失败原因直方图，降序。</summary>
    public IEnumerable<(string Reason, long Count)> GrantDenyReasons
        => _grantDenyReasons.OrderByDescending(kv => kv.Value)
            .Select(kv => (kv.Key, kv.Value));

    /// <summary>「等待段授权」episode 步数分布（已结算的完整等待段）。</summary>
    public IReadOnlyList<int> GrantWaitEpisodes => _grantWaitEpisodes;

    /// <summary>
    /// 「等待段授权」归因多行输出：按阻挡者给出步数与典型等待时长。
    /// <para>把「1824 步在等待」拆成「等谁 × 等多久」，才能判断是排队还是死锁。</para>
    /// </summary>
    public IEnumerable<string> GrantWaitLines(int top = 10)
    {
        var total = _grantWaitVictimByBlocker.Values.Sum();
        if (total == 0)
        {
            yield return "    （无段授权等待）";
            yield break;
        }

        foreach (var (blocker, steps) in GrantWaitByBlocker.Take(top))
        {
            var who = blocker == 0 ? "(无明确阻挡者/自身无路径)" : $"R{blocker:00}";
            yield return $"    {steps * 100.0 / total,5:F1}%  {steps,6}步  等 {who}";
        }
    }

    /// <summary>
    /// 「等待段授权」episode 时长分布摘要：总数、中位数、p90、最大。
    /// <para>
    /// 判读方法：中位数很小（几步）而 p90/最大值很大 → 多数是正常排队，
    /// 少数长尾是真死锁；中位数就很大 → 段长度或续授策略本身有问题。
    /// </para>
    /// </summary>
    public string GrantWaitEpisodeSummary()
    {
        if (_grantWaitEpisodes.Count == 0)
        {
            return "episodes=0";
        }

        var sorted = _grantWaitEpisodes.OrderBy(v => v).ToArray();
        var median = sorted[sorted.Length / 2];
        var p90 = sorted[(int)Math.Floor((sorted.Length - 1) * 0.9)];
        var mean = sorted.Average();
        return $"episodes={sorted.Length} mean={mean:F1} median={median} p90={p90} max={sorted[^1]}";
    }

    /// <summary>记录一次让行后退。</summary>
    public void OnRetreat() => RetreatCount++;

    /// <summary>记录一次压障解卡。</summary>
    public void OnRescue() => RescueCount++;

    /// <summary>记录一次仲裁。</summary>
    public void OnArbitration() => ArbitrationCount++;

    /// <summary>某台车的停车占比（被压住步数 / 总计步数），0~1。</summary>
    public double BlockedRatioOf(int robotId)
        => TotalSteps == 0 ? 0 : Get(_blockedSteps, robotId) / (double)TotalSteps;

    /// <summary>某台车的运动占比（运动中步数 / 总计步数），0~1。</summary>
    public double MovingRatioOf(int robotId)
        => TotalSteps == 0 ? 0 : Get(_movingSteps, robotId) / (double)TotalSteps;

    /// <summary>某台车「零速且被压住」占比，0~1。<b>这才是调度优化目标。</b></summary>
    public double TrafficStoppedRatioOf(int robotId)
        => TotalSteps == 0 ? 0 : Get(_trafficStoppedSteps, robotId) / (double)TotalSteps;

    /// <summary>全队「零速且被压住」占比，0~1。</summary>
    public double FleetTrafficStoppedRatio => RatioOf(_trafficStoppedSteps);

    /// <summary>全队运动占比（速度 &gt; 0），0~1。</summary>
    public double FleetMovingRatio => RatioOf(_movingSteps);

    /// <summary>某台车「协调器放行但零速」占比，0~1。</summary>
    public double NonTrafficIdleRatioOf(int robotId)
        => TotalSteps == 0 ? 0 : Get(_nonTrafficIdleSteps, robotId) / (double)TotalSteps;

    /// <summary>某台车「原地旋转中零速」占比，0~1。</summary>
    public double RotatingIdleRatioOf(int robotId)
        => TotalSteps == 0 ? 0 : Get(_rotatingIdleSteps, robotId) / (double)TotalSteps;

    /// <summary>某台车「零速、未旋转、未被压住」占比（起步加速残差），0~1。</summary>
    public double NonRotatingIdleRatioOf(int robotId)
        => TotalSteps == 0 ? 0 : Get(_nonRotatingIdleSteps, robotId) / (double)TotalSteps;

    /// <summary>某台车完成的任务数。</summary>
    public int CompletedTasksOf(int robotId) => Get(_completedTasks, robotId);

    /// <summary>某台车的最长连续等待步数。</summary>
    public int MaxWaitStreakOf(int robotId) => Get(_maxWaitStreak, robotId);

    /// <summary>全部车合计完成的任务数。</summary>
    public int CompletedTasksTotal => _completedTasks.Values.Sum();

    /// <summary>全部车合计派出的任务数。</summary>
    public int DispatchedTasksTotal => _dispatchedTasks.Values.Sum();

    /// <summary>平均任务完成时长（秒）；无完成任务时为 0。</summary>
    public double AverageTaskSeconds => _completedTaskTotal == 0 ? 0 : _completedTaskSeconds / _completedTaskTotal;

    /// <summary>
    /// 全队停车时间占比（各车被压住步数之和 / (车数 × 总步数)），0~1。
    /// <b>这是本方案最主要的效率指标</b>：重构目标就是让它显著下降。
    /// </summary>
    public double FleetBlockedRatio
    {
        get
        {
            var robots = _movingSteps.Count > _blockedSteps.Count ? _movingSteps.Count : _blockedSteps.Count;
            if (robots == 0 || TotalSteps == 0)
            {
                return 0;
            }

            var blockedSum = _blockedSteps.Values.Sum();
            return blockedSum / (double)(TotalSteps * robots);
        }
    }

    /// <summary>全队通过率（完成任务数 / 仿真秒），越高越好。</summary>
    public double ThroughputPerSecond => SimSeconds <= 0 ? 0 : CompletedTasksTotal / SimSeconds;

    /// <summary>
    /// 全队「协调器放行但零速」占比（非交通因素停车）。
    /// <para>
    /// 这一项与 <see cref="FleetBlockedRatio"/> 互补：
    /// 前者是<b>调度造成的</b>停车（可以优化），后者是<b>运动学/任务节奏</b>造成的停住
    /// （旋转、起步加速、待命）。两者相加近似总停住率，分开看才能判断优化是否打中了真问题。
    /// </para>
    /// </summary>
    public double FleetNonTrafficIdleRatio => RatioOf(_nonTrafficIdleSteps);

    /// <summary>全队「原地旋转中零速」占比（运动学地板，可能与其他停住项重叠）。</summary>
    public double FleetRotatingIdleRatio => RatioOf(_rotatingIdleSteps);

    /// <summary>全队「零速、未旋转、未被压住」占比（起步加速残差）。</summary>
    public double FleetNonRotatingIdleRatio => RatioOf(_nonRotatingIdleSteps);

    /// <summary>
    /// 全队「调度净停车」占比 = 被压住占比。
    /// <para>
    /// 刻意只算 <see cref="FleetBlockedRatio"/>，不掺非交通停住——
    /// 这个才是调度优化的唯一目标函数，避免用「旋转下降」冒充「调度变好」。
    /// </para>
    /// </summary>
    public double FleetTrafficBlockedRatio => FleetBlockedRatio;

    private double RatioOf(Dictionary<int, long> map)
    {
        var robots = _movingSteps.Count > _blockedSteps.Count ? _movingSteps.Count : _blockedSteps.Count;
        if (robots == 0 || TotalSteps == 0)
        {
            return 0;
        }

        return map.Values.Sum() / (double)(TotalSteps * robots);
    }

    /// <summary>停让原因直方图（原因 → 步数），按步数降序。仅含真正零速的步。</summary>
    public IEnumerable<(string Reason, long Steps)> BlockedReasons
        => _blockedReasons.OrderByDescending(kv => kv.Value).Select(kv => (kv.Key, kv.Value));

    /// <summary>零速但未被判阻塞的原因直方图，按步数降序。</summary>
    public IEnumerable<(string Reason, long Steps)> IdleReasons
        => _idleReasons.OrderByDescending(kv => kv.Value).Select(kv => (kv.Key, kv.Value));

    /// <summary>
    /// 停让原因分布的多行输出，附带各自占<b>真实零速步</b>的比例。
    /// <para>只输出前 <paramref name="top"/> 项，避免长尾把真正的头部原因淹掉。</para>
    /// </summary>
    public IEnumerable<string> ReasonLines(int top = 10)
    {
        var total = TrafficStoppedStepsTotal;
        if (total == 0)
        {
            yield return "    （无零速停让步）";
            yield break;
        }

        foreach (var (reason, steps) in BlockedReasons.Take(top))
        {
            yield return $"    {steps * 100.0 / total,5:F1}%  {steps,6}  {reason}";
        }
    }

    /// <summary>全队累计「零速且被压住」步数。</summary>
    public long TrafficStoppedStepsTotal => _trafficStoppedSteps.Values.Sum();

    /// <summary>全队累计交通停滞等待总时间（秒）。</summary>
    public double TrafficStoppedSecondsTotal => TrafficStoppedStepsTotal * StepSecondsInternal;

    private void CountReason(string? reason)
    {
        // 空原因 = 协调器没给理由（多为限速而非真实阻塞），单列一项避免被静默吞掉。
        var key = string.IsNullOrWhiteSpace(reason) ? "(空)" : reason!;
        _blockedReasons[key] = GetReason(key) + 1;
    }

    private long GetReason(string key)
        => _blockedReasons.TryGetValue(key, out var value) ? value : 0;

    private long GetIdleReason(string key)
        => _idleReasons.TryGetValue(key, out var value) ? value : 0;

    private long GetGrantDeny(string key)
        => _grantDenyReasons.TryGetValue(key, out var value) ? value : 0;

    /// <summary>
    /// 各车完成任务数的标准差：衡量公平性。
    /// 固定编号仲裁会让编号大的车系统性吃亏，表现为该值偏大。
    /// </summary>
    public double TaskCountStdDev
    {
        get
        {
            if (_completedTasks.Count == 0)
            {
                return 0;
            }

            var values = _completedTasks.Values.Select(v => (double)v).ToArray();
            var mean = values.Average();
            var variance = values.Select(v => (v - mean) * (v - mean)).Average();
            return Math.Sqrt(variance);
        }
    }

    /// <summary>生成本轮统计的单行摘要，供探针与日志输出。</summary>
    public string Summary()
        => $"steps={TotalSteps} sim={SimSeconds:F1}s "
            + $"stopped={FleetTrafficStoppedRatio:P1} moving={RatioOf(_movingSteps):P1} "
            + $"idle={FleetNonTrafficIdleRatio:P1} (rot={FleetRotatingIdleRatio:P1} "
            + $"accel={FleetNonRotatingIdleRatio:P1}) "
            + $"legacyBlocked={FleetBlockedRatio:P1} "
            + $"completed={CompletedTasksTotal} dispatched={DispatchedTasksTotal} "
            + $"avgTask={AverageTaskSeconds:F1}s throughput={ThroughputPerSecond:F3}/s "
            + $"replan={ReplanCount} retreat={RetreatCount} rescue={RescueCount} arb={ArbitrationCount} "
            + $"stddev={TaskCountStdDev:F2}";

    /// <summary>逐车明细，供探针输出对比表。</summary>
    public IEnumerable<string> PerRobotLines()
    {
        foreach (var id in _movingSteps.Keys
                     .Union(_blockedSteps.Keys)
                     .Union(_trafficStoppedSteps.Keys)
                     .Union(_nonTrafficIdleSteps.Keys)
                     .OrderBy(k => k))
        {
            yield return $"  R{id:00} moving={MovingRatioOf(id):P1} stopped={TrafficStoppedRatioOf(id):P1} "
                + $"idle={NonTrafficIdleRatioOf(id):P1} (rot={RotatingIdleRatioOf(id):P1} "
                + $"accel={NonRotatingIdleRatioOf(id):P1}) "
                + $"done={CompletedTasksOf(id)} maxWait={MaxWaitStreakOf(id)}";
        }
    }

    private static long Get(Dictionary<int, long> map, int key)
        => map.TryGetValue(key, out var value) ? value : 0;

    private static int Get(Dictionary<int, int> map, int key)
        => map.TryGetValue(key, out var value) ? value : 0;
}
