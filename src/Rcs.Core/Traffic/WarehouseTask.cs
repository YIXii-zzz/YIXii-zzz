using Rcs.Core.Grid;
using Rcs.Core.Tasks;

namespace Rcs.Core.Traffic;

/// <summary>
/// 一条已派发的仓储任务（不可变）。
/// <para>
/// 这是「任务」第一次作为实体存在：重构前任务的全部语义只是一个 <c>GridPoint?</c>
/// 目标格，无编号、无类型、无起点。加上这三项之后，分拣投递、货架回流、
/// 任务追溯才有落脚点，而调度路径仍只读 <see cref="TargetCell"/>，行为不变。
/// </para>
/// </summary>
/// <param name="Id">任务编号（按派出顺序递增，仅用于追溯）。</param>
/// <param name="Kind">任务种类。</param>
/// <param name="TargetCell">目标格（与 <see cref="TrafficAgent.Goal"/> 同一值）。</param>
/// <param name="WorkstationId">本任务服务的工位编号（0 表示未绑定）。</param>
/// <param name="OriginCell">派题时本车所在格，即任务的起点。</param>
/// <param name="Attempt">本条任务被重复派出的次数（0 表示一次派成）。</param>
/// <param name="ExternalTaskId">
/// 业务单据号（外部系统下发时携带）；仿真随机派题或仓储循环派题时为 null。
/// <para>
/// <b>它决定产能算在哪一档：</b>有单据号说明是真实业务（计入业务产能），
/// 无单据号说明只是仿真循环（计入仿真产能）。两者不混算。
/// </para>
/// </param>
public sealed record WarehouseTask(
    int Id,
    TaskKind Kind,
    GridPoint TargetCell,
    int WorkstationId,
    GridPoint OriginCell,
    int Attempt,
    string? ExternalTaskId = null);
