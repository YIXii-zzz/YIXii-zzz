using Rcs.Core.Grid;

namespace Rcs.Core.Robots;

/// <summary>
/// <b>资源占用形状</b>：机器人在某格上的空间占用形态。
/// <para>
/// <b>为什么需要区分两种形态：</b>直行时车体是朝向前方的矩形，占用的是沿走廊的一条带；
/// 而原地转向时车体扫过整个外接圆，占用的是整格乃至邻格的圆盘区域。两者混用会导致
/// 要么过度保守（把直行也按圆盘算，走廊全占），要么漏判（把转向按矩形算，扫掠区没算）。
/// </para>
/// <para>
/// <b>与现有几何工具的关系：</b>本枚举不引入任何新几何数学。冲突判定直接分派到
/// <see cref="Traffic.FootprintGeometry"/> 的现有实现：
/// <see cref="Traffic.FootprintGeometry.IsClear"/>（矩形×矩形）与
/// <see cref="Traffic.FootprintGeometry.IsSweepClear"/>（圆盘×圆盘）。
/// </para>
/// </summary>
public enum FootprintKind
{
    /// <summary>直行：车体矩形按当前朝向摆放。</summary>
    Rect = 0,

    /// <summary>原地转向：车体扫过外接圆，占用按圆盘判定。</summary>
    Sweep = 1,
}

/// <summary>
/// 契约在单个格上的资源占用。
/// <para>
/// <b>为什么带上时间：</b>这是整个契约架构与旧「格级独占」的根本区别。
/// 旧 <c>SpaceTimeTable</c> 的 Held 条目虽然也有 <c>Start/End</c>，但那是每步重建的
/// <b>预测</b>；本类型的时间窗是<b>承诺</b>——签发后不再改变，除非契约进入终态。
/// 因此同格可以在不同时间段被不同机器人使用，这正是「最小必要预约」的实现基础。
/// </para>
/// </summary>
/// <param name="Cell">被占用的格。</param>
/// <param name="Kind">占用形状（直行矩形 / 转向扫掠）。</param>
/// <param name="EnterAt">预计车体进入该格的时刻（相对当前仿真步，秒）。</param>
/// <param name="LeaveAt">预计车体完全离开该格的时刻（秒）。</param>
/// <param name="EnterDistance">进入该格时的累计弧长（米），用于与实际进度对齐。</param>
public readonly record struct ContractFootprint(
    GridPoint Cell,
    FootprintKind Kind,
    double EnterAt,
    double LeaveAt,
    double EnterDistance)
{
    /// <summary>该格上的占用时长（秒）。</summary>
    public double DurationSeconds => Math.Max(0d, LeaveAt - EnterAt);
}

/// <summary>
/// 契约在单个格上<b>可被外界查询</b>的时间窗（已叠加安全裕量）。
/// <para>
/// <b>为什么与 <see cref="ContractFootprint"/> 分开：</b>前者是契约的<b>内部定义</b>
/// （预测的真实占用），后者是<b>对外承诺</b>（含裕量、可被其他契约查询）。
/// 混用会导致两种错误：用真实值对外承诺则裕量失效；用承诺值做自身进度判定则与实际脱节。
/// </para>
/// </summary>
/// <param name="Cell">被预约的格。</param>
/// <param name="WindowStart">承诺占用的起点（含提前裕量）。</param>
/// <param name="WindowEnd">承诺占用的终点（含延后裕量）。</param>
public readonly record struct ResourceWindow(
    GridPoint Cell,
    double WindowStart,
    double WindowEnd)
{
    /// <summary>两个时间窗是否重叠（同格前提下调用）。</summary>
    /// <remarks>
    /// 用严格不等号：首尾恰好相接（一个的 End == 另一个的 Start）视为<b>不重叠</b>。
    /// 理由是裕量已经两侧外扩过，恰好相接说明两车在裕量之外仍有一整个裕量的间隔。
    /// </remarks>
    public bool Overlaps(in ResourceWindow other)
        => WindowStart < other.WindowEnd && other.WindowStart < WindowEnd;
}

/// <summary>
/// 契约时间窗配置。
/// <para>
/// <b>取值依据（实测，见 <c>artifacts/phase-a-feasibility.txt</c>）：</b>
/// 无交通干预下，<c>PredictTimedPoses</c> 的预测到达时刻与实际到达时刻
/// 最大绝对偏差 0.226 s、最大相对偏差 3.8%，且预测<b>系统性偏晚</b>（实际更快），
/// 方向安全。因此 <see cref="LateMarginSeconds"/> 取 0.25 s 即可吸收模型自身误差。
/// </para>
/// <para>
/// <b>重要边界：</b>本裕量只覆盖<b>运动模型自身误差</b>，<b>不</b>覆盖停车等待。
/// 被交通阻塞导致的延迟由契约的 Overdue 状态处理，不得因此认为超时不可能发生。
/// </para>
/// </summary>
public sealed record ContractTimingOptions
{
    /// <summary>默认配置（实测校准值）。</summary>
    public static ContractTimingOptions Default { get; } = new();

    /// <summary>
    /// 提前裕量（秒）：把窗口起点向前扩张，防御「我比预测更早到」。
    /// <para>
    /// 实测预测偏晚，此值主要防御速度差与离散误差，取 0.10 s。
    /// </para>
    /// </summary>
    public double EarlyMarginSeconds { get; init; } = 0.10d;

    /// <summary>
    /// 延后裕量（秒）：把窗口终点向后扩张，防御「我比预测更晚离开」。
    /// <para>
    /// 实测最大绝对偏差 0.226 s，向上取整为 0.25 s。
    /// </para>
    /// </summary>
    public double LateMarginSeconds { get; init; } = 0.25d;

    /// <summary>
    /// 单个契约的最大运动时长（秒）。<b>这是契约切分的主约束。</b>
    /// <para>
    /// <b>为什么用时间而不是距离：</b>契约长度决定资源独占多久，而独占时长直接压低并发。
    /// 距离口径无法自适应速度——同样 2.2 m，直路 1.5 s、窄通道可能 4 s。
    /// 时间口径下，慢速区契约自动缩短，快速区自动延长。
    /// </para>
    /// <para>
    /// 取 3.0 s：直路上约 4.4 m（含加减速），比原固定段长 2.2 m 更长更连续。
    /// </para>
    /// </summary>
    public double MaxContractSeconds { get; init; } = 3.0d;

    /// <summary>
    /// 续签触发阈值（米）：已授权弧长领先当前弧长不足此值时，才申请下一份契约。
    /// <para>
    /// <b>为什么要这个阈值：</b>若每个仿真步都无条件申请，同一段会被重复申请成百上千次，
    /// 拒绝率被虚高到接近 100%，<see cref="ContractRegistry.RejectedCount"/> 就失去意义
    /// （阶段 B 验收要求拒绝率落在 5%~30%）。
    /// </para>
    /// <para>
    /// 取 1.2 m：约等于一个车身的长度，保证「下一份契约在当前位置之前就已拿到」，
    /// 不在契约边界上减速等待（这正是设计原则二「指令离散、运动连续」的要求）。
    /// </para>
    /// </summary>
    public double MinGrantAheadMeters { get; init; } = 1.2d;

    /// <summary>
    /// <b>续签前瞻距离（米）</b>：契约链至少要把通行权铺到「当前弧长 + 本值」。
    /// <para>
    /// <b>为什么需要前瞻而不只申请一份：</b>阶段 B 实测证明效率瓶颈是「契约链断开」
    /// ——63 次断链造成 90% 的等停。断开发生在「当前契约用完、下一份还没拿到」的瞬间，
    /// 车必须停下等待。前瞻足够远时，下一份契约在车到达边界之前就已签发完成，
    /// 边界处无需减速即可连续通过（设计原则二）。
    /// </para>
    /// <para>
    /// 取 2.2 m（约 4 格）：大于一个契约的典型长度（实测占 2.6~3.1 格），
    /// 保证任何时刻都有「当前 + 下一份」两份契约在手，足以跨越断链风险窗口。
    /// 值越大越平滑但越保守（提前占用资源），故不宜显著超过 2 个契约长度。
    /// </para>
    /// </summary>
    public double GrantHorizonMeters { get; init; } = 2.2d;

    /// <summary>
    /// 单台车同时持有的最大契约数上限，防止前瞻过大时无限续签。
    /// <para>超过此数即停止续签，等待已有契约执行消耗——这是资源占用的硬天花板。</para>
    /// </summary>
    public int MaxChainedContracts { get; init; } = 4;
}
