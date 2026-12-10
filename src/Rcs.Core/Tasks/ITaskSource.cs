// ═══════════════════════════════════════════════════════════════════
// 模块概述 · Tasks（任务派发）
// ═══════════════════════════════════════════════════════════════════
// 回答「这一台车下一步该去哪」。把原先内联在 TrafficCoordinator 里的随机派题
// 与仓储存取货动线抽成可替换的策略，与交通裁决彻底解耦：
//   · ITaskSource              派题契约：输入只读上下文，输出目标格与任务种类；
//   · TaskDispatchContext      派题上下文（当前格、阶段、上一/上上目标、绑定工位、同伴状态）；
//   · TaskDispatchResult       派题结果（目标格、工位编号、任务种类）；目标格可为 null（本轮派不出题）；
//   · TaskKind                 任务种类（漫游 / 驶出工位 / 取货 / 回程交付）；
//   · ShelfTopology            货架邻接格判定，分拣与回流逻辑复用的几何判据；
//   · WarehouseRoamTaskSource  当前唯一实现：36×24 仓储地图走五阶段动线，其他地图纯随机。
// 依赖方向：Tasks → Grid（含 WarehouseLayout）/ Pathfinding，不被 Traffic 反向依赖。
// <para>
// <b>本模块不持有任务队列</b>：派题是瞬时决策，派出的任务记录在
// <c>TrafficAgent.CurrentTask</c>，生命周期由交通协调器驱动。
// 未来接入「分拣任务 / 回流重试」只需实现新的 <see cref="ITaskSource"/>。
// </para>
// ═══════════════════════════════════════════════════════════════════

using Rcs.Core.Grid;
using Rcs.Core.Production;

namespace Rcs.Core.Tasks;

/// <summary>
/// 任务种类。
/// <para>
/// 目前只用于标记与度量，不参与任何决策；保留它是为了让「分拣投递」「货架回流」
/// 这类新业务在接入时有明确的分类位，而不必再改动 <see cref="ITaskSource"/> 的签名。
/// </para>
/// </summary>
public enum TaskKind
{
    /// <summary>通用随机目标（非仓储地图，或仓储地图上派不出货架格时的兜底）。</summary>
    Roam = 0,

    /// <summary>驶出工位：从工作台中心直行到正前方的驶出格。</summary>
    ExitWorkstation = 1,

    /// <summary>去货架取货：前往一个贴货架的作业格。</summary>
    ShelfPick = 2,

    /// <summary>回程交付：驶向工作台（入口缓冲格 / 正下方贴墙格 / 中心格）。</summary>
    ReturnDelivery = 3,
}

/// <summary>
/// 一台同伴机器人的任务状态快照（只读）。
/// <para>
/// 派题需要知道「别台车是否正冲着某个工位去」，以便就近交付时避开已承诺的工位。
/// 只暴露这三个字段而不用交出机器人本体，是为了让 Tasks 模块不依赖 Traffic 模块。
/// </para>
/// </summary>
public readonly record struct TaskPeerState(int RobotId, int WorkflowPhase, int AssignedWorkstationId);

/// <summary>
/// 一次派题的只读上下文。
/// </summary>
/// <param name="RobotId">本车编号。</param>
/// <param name="CurrentCell">本车当前所在格。</param>
/// <param name="Phase">本车当前工作流阶段（0..4）。</param>
/// <param name="LastGoal">上一个已完成的目标格，用于避免短期重访。</param>
/// <param name="PrevGoal">上上个已完成的目标格，用于避免 A→B→A 往返。</param>
/// <param name="AssignedWorkstationId">本车当前绑定的工作台编号（0 表示未绑定）。</param>
/// <param name="Peers">全部参与协调的机器人状态快照（含本车，取值与调用时刻一致）。</param>
/// <param name="SimSeconds">
/// 当前仿真时间（秒）。
/// <para>
/// <b>为什么派题上下文要带时间：</b>任务源需要计算「从派出到完成」的耗时。
/// 用墙钟会随机器负载漂移，用仿真时间才能得到可复现的产能数据。
/// </para>
/// </param>
/// <remarks>
/// <b>Peers 是协调器复用的缓冲区，只在本次调用期间有效。</b>实现不得把它存进字段
/// 或跨调用持有——固化引用会在下一台车派题时读到别人的数据。
/// </remarks>
public readonly record struct TaskDispatchContext(
    int RobotId,
    GridPoint CurrentCell,
    int Phase,
    GridPoint? LastGoal,
    GridPoint? PrevGoal,
    int AssignedWorkstationId,
    IReadOnlyList<TaskPeerState> Peers,
    double SimSeconds = 0);

/// <summary>
/// 一次派题的结果。
/// <para>
/// <b>为什么目标格可空、工位编号却总是有效：</b>原实现即使随机选不出可达目标，
/// 也已经把「本轮服务的工位」写进了车状态。保留这一语义，才能保证状态迁移
/// 与抽取前逐步一致——因此本类型不返回 null，而是用 <see cref="Goal"/> 是否为空区分成败。
/// </para>
/// </summary>
/// <param name="Goal">本轮目标格；null 表示本轮派不出可达目标，调用方应跳过。</param>
/// <param name="WorkstationId">本轮服务的工作台编号；非仓储地图上原样回传上下文中的值。</param>
/// <param name="Kind">任务种类。</param>
/// <param name="ExternalTaskId">
/// 业务单据号（外部系统下发时的唯一标识）；无业务单据时为 null。
/// <para>
/// <b>为什么必须带上它：</b>派题策略每步都可能被调用，同一个外部任务会被连续多次
/// 返回同一目标。协调器若拿不到单据号，就无法区分「新派了一张单」与「同一张单又问了
/// 一遍」，产能统计与重复派题检测都会失准。
/// </para>
/// </param>
public readonly record struct TaskDispatchResult(
    GridPoint? Goal,
    int WorkstationId,
    TaskKind Kind,
    string? ExternalTaskId = null)
{
    /// <summary>本轮是否真的派出了目标。</summary>
    public bool HasGoal => Goal is not null;
}

/// <summary>
/// 任务派发策略契约。
/// <para>
/// 交通协调器每步对「已经到达或尚无任务」的车调用一次，只关心「去哪」，
/// 不关心路径怎么走、路上怎么避让——那属于 Pathfinding 与 Traffic 的职责。
/// </para>
/// </summary>
public interface ITaskSource
{
    /// <summary>为给定上下文派发下一个目标（可能派不出题，见 <see cref="TaskDispatchResult.Goal"/>）。</summary>
    TaskDispatchResult TryAssign(in TaskDispatchContext context);
}

/// <summary>
/// 能把「已派出但寻路失败」的单据收回到待办队列的任务源。
/// <para>
/// <b>为什么单独成一个接口而不是塞进 <see cref="ITaskSource"/>：</b>并非每个任务源都持有
/// 队列（纯随机漫游就没有单据可回收），强制实现只会让它们写出空方法。协调器按<b>能力</b>
/// 探测，任务源按需声明——新增带队列的任务源实现本接口即自动获得寻路失败回收，
/// 不会像过去那样因为协调器写死了某个具体类型而静默失效。
/// </para>
/// </summary>
public interface IFailedTaskReclaimer
{
    /// <summary>
    /// 把该车手上那张寻路失败的单据放回待办队列，并解除与该车的绑定。
    /// <para>该车当前没有在途单据时应静默返回（幂等）。</para>
    /// </summary>
    void RequeueFailedTask(int robotId);
}

/// <summary>
/// 支持向产能接收端发射完成事件的任务源契约。
/// <para>
/// <b>架构解耦原则：</b>业务闭环（五阶段放货交付）的唯一事实源是任务源本身，
/// 不得把产能判定与交通交警（防撞、让行、死锁仲裁）混在一起。
/// 支持此接口的任务源在小车到达工位中心放货的一瞬间向 <see cref="IProductionSink"/>
/// 报告产出，与交通层彻底解耦。
/// </para>
/// </summary>
public interface IProductionSource
{
    /// <summary>产能事件接收端（通常由协调器或宿主挂接）。</summary>
    IProductionSink? ProductionSink { get; set; }
}
