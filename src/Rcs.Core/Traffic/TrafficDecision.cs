using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;

namespace Rcs.Core.Traffic;

/// <summary>
/// 交通协调器对一台机器人本步的裁决：允许跑多快、要不要原地等待、要不要重新规划。
/// </summary>
/// <param name="SpeedCapMetersPerSecond">
/// 本步允许的速度上限（m/s）。机器人内部再与自身安全裁决取小——交通限速只收紧、不放宽。
/// </param>
/// <param name="MustReplan">true 表示当前路径已被他车预约占用，需要换一条路（或等待后重试）。</param>
/// <param name="Reason">限速/让行原因，供界面与诊断；无干预时为 null。</param>
/// <param name="RotationAllowed">
/// 旋转许可：false 表示本车扫掠区（外接圆）被他车占用，本步冻结旋转；null 表示不干预。
/// </param>
/// <param name="MustStopNow">
/// true 表示<b>必须立即停车</b>，不允许按减速度平滑逼近。
/// <para>
/// 只在一种情形为 true：两车车体在当前姿态下<b>已经不满足安全间隔</b>（真实贴合），
/// 此刻任何前进都是碰撞。它与「限速很低」是两回事——后者是几何冲突反解出的
/// 制动曲线值，必须按减速度平滑跟进，否则一个步内 1.5 m/s 归零
/// （等效 150 m/s²）就是「直行中途猛减速」的成因。
/// </para>
/// </param>
public readonly record struct TrafficDecision(
    double SpeedCapMetersPerSecond,
    bool MustReplan = false,
    string? Reason = null,
    bool? RotationAllowed = null,
    bool MustStopNow = false);

/// <summary>
/// 一台参与协调的机器人：本体 + 随机任务状态。协调器只经 <see cref="IRobot"/> 交互。
/// </summary>
public sealed class TrafficAgent
{
    public TrafficAgent(IRobot robot)
    {
        Robot = robot;
    }

    public IRobot Robot { get; }

    /// <summary>导致本车当前被限速、刹停或禁止旋转的直接阻挡者编号（0 表示无直接阻挡者）。</summary>
    public int BlockedByRobotId { get; set; }

    /// <summary>随机漫游是否启用（关闭后协调器仍保护它，但不给它派任务）。</summary>
    public bool RoamEnabled { get; set; }

    /// <summary>当前随机任务的目标格；null 表示暂无任务。</summary>
    public GridPoint? Goal { get; set; }

    /// <summary>上一个已完成的目标（避免下一题选它）。</summary>
    public GridPoint? LastGoal { get; set; }

    /// <summary>上上个已完成的目标（避免 A→B→A 往返）。</summary>
    public GridPoint? PrevGoal { get; set; }

    /// <summary>
    /// 工作流阶段（仓储存取货<b>四阶段</b>循环，与 <c>TrafficCoordinator</c> 的 <c>% 4</c> 推进一致）：
    /// <list type="number">
    ///   <item>0 —— 从工作台正中心直行驶出到工位出口（ExitWorkstation）；</item>
    ///   <item>1 —— 前往货架旁作业格取货（ToShelf）；</item>
    ///   <item>2 —— 运货直接前往工作台正下方格（ToBelowCenter）；</item>
    ///   <item>3 —— 从正下方格向北进工作台中心放货（ToCenter），放完回到阶段 0。</item>
    /// </list>
    /// </summary>
    public int WorkflowPhase { get; set; } = 0;

    /// <summary>机器人绑定的专属或当前服务的工作台编号（0 表示未分配，以出生所在工作台或就近分配为准）。</summary>
    public int AssignedWorkstationId { get; set; } = 0;

    /// <summary>
    /// 当前执行中的任务；null 表示无任务（或仅有外部显式导航目的地）。
    /// <para>
    /// 它是 <see cref="Goal"/> 的任务化视图：<see cref="Goal"/> 仍保留为唯一的目标格真源
    /// （派题、度量、UI 都以它为准），本字段只补充「任务类型 / 编号 / 起点」这类
    /// 原先无处存放的业务语义。分拣投递与货架回流后续直接读它即可。
    /// </para>
    /// </summary>
    public WarehouseTask? CurrentTask { get; set; }

    /// <summary>任务编号计数器：每派出一题自增 1（供日志与回流追踪）。</summary>
    public int TaskSerial { get; set; }

    /// <summary>
    /// 连续派题失败次数（回流重试计数）。
    /// <para>
    /// 派不出可达目标时本车原地不动、下一步重试，这就是最简单的「任务回流」：
    /// 任务没有丢，只是返回队列等待下一轮。计数用于诊断与后续接入策略化回流
    /// （例如超过阈值后换工位或降级为纯随机目标）。
    /// </para>
    /// </summary>
    public int TaskAssignRetries { get; set; }

    /// <summary>
    /// 当前这一轮「取货→送达」周期的起始仿真时刻（秒）；null 表示不在周期内。
    /// <para>
    /// <b>为什么不复用任务派发时刻：</b>五阶段里每一段都会重新派题，
    /// 若拿最近一段的派发时刻当起点，周期耗时会被算成「最后一段的耗时」，
    /// 严重低估。真正的周期起点是「驶出工位」那一步。
    /// </para>
    /// </summary>
    public double? CycleStartedAtSimSeconds { get; set; }

    /// <summary>连续等待步数（死锁/饥饿仲裁用）。</summary>
    public int WaitSteps { get; set; }

    /// <summary>连续压障步数（解卡诊断用）。</summary>
    public int StuckSteps { get; set; }

    /// <summary>
    /// 连续等待「动态冲突点路权」的步数（本车不是该格持有者）。
    /// <para>
    /// <b>为什么必须单独记一笔：</b>路口等待者与「下一格被物理压住」的等待者
    /// 在 <see cref="WaitSteps"/> 上完全一样，但仲裁的「谁挡我」判据不同——
    /// 路口持有者停在路口对面，并不占我的 <c>NextCell</c>，
    /// 于是 <see cref="TrafficCoordinator.ArbitrateDeadlocks"/> 的互等判据永远不成立。
    /// 没有这个计数器，路口等待就无处升级，只能死等到超时。
    /// </para>
    /// </summary>
    public int ConflictWaitSteps { get; set; }

    /// <summary>当前挡在路口上的持有者编号（0 表示本步不在等路口）。</summary>
    public int ConflictWaitOwnerId { get; set; }

    /// <summary>
    /// <b>对向错车的让行剩余步数</b>：>0 期间本车必须让对向车先完成
    /// 「绕开 → 转弯 → 驶离」，然后用完再继续直行。
    /// <para>
    /// <b>与 <see cref="YieldCooldownSteps"/> 分开记的原因：</b>两者时长语义不同。
    /// 普通让行只需等对方「直行通过」（<c>YieldSteps</c>）；对向错车要让对方完成
    /// 转弯+起步驶离，需要更长的窗口（<c>OncomingYieldSteps</c>）。
    /// 合用一个字段就只能取二者较大值，会让普通让行也变慢。
    /// </para>
    /// </summary>
    public int OncomingYieldSteps { get; set; }

    /// <summary>对向让行的对手编号（用于判断升级是否还是同一场冲突）。</summary>
    public int OncomingOpponentId { get; set; }

    /// <summary>
    /// <b>同向跟车的起步延迟剩余步数</b>：>0 期间后车不许出发，正在等前车拉开距离。
    /// <para>
    /// 这是<b>正常交通状态，不是阻塞</b>：跟车的等待应被视为「队列前进中」，
    /// 不能计入 <see cref="WaitSteps"/>，否则会误触发让行/重规划，
    /// 把「排队跟车」错误升级成「绕路」。
    /// </para>
    /// </summary>
    public int FollowLaunchDelaySteps { get; set; }

    /// <summary>正在跟随的前车编号（0 表示不在跟车）。</summary>
    public int FollowLeaderId { get; set; }

    /// <summary>
    /// 路口路权的停选冷却（步）：>0 期间不得再被选为路口持有者。
    /// <para>
    /// <b>为什么是冷却而不是让行/后退：</b>滞留的持有者并不是在窄廊里和人顶牛——
    /// 它是被更上游的拥堵/压障/旋转受阻卡住了。它只需要<b>让出路口</b>，
    /// 不需要后退（后退要丢路径、重新寻路，且会扫过更大面积）。
    /// 用冷却期把它从选举中排除，等待者即可通行，且不会在下步又被选回来。
    /// </para>
    /// </summary>
    public int ConflictYieldCooldownSteps { get; set; }

    /// <summary>让行冷却步数：>0 期间本车主动停让，把路权交给对方。</summary>
    public int YieldCooldownSteps { get; set; }

    /// <summary>本步是否被协调器限速/停让（供 UI 显示）。</summary>
    public string? LastReason { get; set; }

    /// <summary>让行后退是否仍在进行（退完由协调器复位并重新派题）。</summary>
    public bool RetreatPending { get; set; }

    /// <summary>
    /// <b>后退防抢锁：</b>本车当前正在等待哪台机器人（ID）后退让路。
    /// <para>
    /// <b>核心防抢机制：</b>当对手后退时，本车绝对不能因为对手腾出前方格位就一脚油门压上去，
    /// 否则两车相对距离不变，后退直接被抵消。只要该字段不为 0，本车强制在原地保持停等，
    /// 直到对方后退停稳并完成横向空地避让！
    /// </para>
    /// </summary>
    public int WaitRetreatOpponentId { get; set; }

    // ── 等待资历 / 重规划预算 / 饥饿保障（由协调器维护） ──────────────────

    /// <summary>
    /// 等待资历（步）：在争抢区累计被压住的步数，只有被预约排到/通过才清零。
    /// 与 <see cref="WaitSteps"/> 的区别：WaitSteps 一旦本步未被压就归零，
    /// 资历则跨「堵—松动—再堵」事件保留，预约仲裁据此让久等者优先。
    /// </summary>
    public int WaitTenureSteps { get; set; }

    /// <summary>距上次绕路重规划的步数；未重规划过为 int.MaxValue。</summary>
    public int ReplanCooldownSteps { get; set; } = int.MaxValue;

    /// <summary>连续两次绕路重规划之间至少间隔的步数（防抖）。</summary>
    public const int ReplanMinIntervalSteps = 150;

    /// <summary>本段等待 episode 内已重规划次数（成功绕路才计数）。</summary>
    public int ConsecutiveReplans { get; set; }

    /// <summary>
    /// 本轮让行的升级次数：0 表示只做过「纯停让」（保留路径），
    /// ≥1 表示纯停让没能解开、已升级为后退。
    /// <para>
    /// <b>为什么需要这个计数：</b>后退是兜底手段，不是首选。它要丢弃自动路径
    /// （退完得重新寻路），且后退过程中车体会扫过更大的面积，本身就可能制造新冲突。
    /// 只有在「光靠停让解不开」时才该付出这个代价。旧实现一上来就后退，
    /// 等于把最贵的手段当默认动作。
    /// </para>
    /// </summary>
    public int YieldEscalations { get; set; }

    /// <summary>上一次让行裁决的对手编号，用于判断「升级后是否还是同一场冲突」。</summary>
    public int LastYieldOpponentId { get; set; }

    /// <summary>
    /// 上一帧观察到本车所在的格，用于判定「是否真的往前走了一格」。
    /// <para>
    /// <b>为什么不能用速度当判据：</b>旧实现用 <c>CurrentSpeed &gt; 1e-6</c> 清零等待资历。
    /// 限速改为按减速度平滑逼近后，被压住的车会以极低速度缓慢爬行，
    /// 速度恒大于 0 却一步也没真正让出拥堵——资历被反复清零，
    /// 预约仲裁永远不给它路权，相向相遇就彻底死锁（实测 3 条协调用例失败）。
    /// 只有「所在格真的变了」才说明它获得了通行权。
    /// </para>
    /// </summary>
    public GridPoint? LastObservedCell { get; set; }

    /// <summary>连续重规划上限：超过后本段等待只等不绕，交给仲裁/死锁处理。</summary>
    public const int ReplanMaxPerEpisode = 3;

    /// <summary>等待饥饿保障步数：资历达到该值时强制把下一格预约给本车。</summary>
    public const int TenureGrantSteps = 450;

    // ── 运动段授权（确定性距离指令）──────────────────────────────────

    /// <summary>
    /// 本车当前<b>持有</b>的授权段区间上界（含）。-1 表示未持有任何段。
    /// <para>
    /// 「持有」的含义是：这期间段内全部格已在预约表里登记为本车占用，
    /// 其他车不得进入；只有当机器人<b>实际离开该段</b>
    /// （<see cref="IRobot.CompletedSegmentCount"/> 增加）时才释放。
    /// </para>
    /// <para>
    /// 它是段化的核心状态：授权与释放都以它为真源，不再每步重算。
    /// </para>
    /// </summary>
    public int HeldThroughSegment { get; set; } = -1;

    /// <summary>上一次看到的已完成段数量，用于检测「本车实际离开某段」的瞬间。</summary>
    public int LastCompletedSegmentCount { get; set; }

    /// <summary>
    /// 段授权成功次数（诊断用）。与 <see cref="TrafficMetrics.ReplanCount"/> 同一层级：
    /// 它衡量的是「调度频率」，段变长会显著降低它。
    /// </summary>
    public int SegmentGrantCount { get; set; }
}
