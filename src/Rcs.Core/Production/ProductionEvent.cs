using Rcs.Core.Tasks;

namespace Rcs.Core.Production;

/// <summary>
/// 一次产出的不可变事实。
/// <para>
/// <b>为什么同时带两套时间：</b>仿真时间是虚拟的（固定 10 ms 步长累加），墙钟时间
/// 是真实的。Server 无头运行时仿真通常快于实时，UI 在前台时又可能慢于实时——
/// 只用墙钟会让产能随机器负载漂移，只用仿真时间又无法回答「现实世界里多快」。
/// 因此两者都记，主指标用仿真时间（可复现），墙钟用于折算与加速比诊断。
/// </para>
/// </summary>
/// <param name="SimSeconds">仿真时间轴上的完成时刻（秒）。</param>
/// <param name="WallSeconds">墙钟时间轴上的完成时刻（秒，单调递增）。</param>
/// <param name="RobotId">完成该产出的机器人编号（0 表示无归属）。</param>
/// <param name="Source">产能口径来源。</param>
/// <param name="Kind">任务种类，用于分项统计。</param>
/// <param name="DurationSeconds">
/// 从开始执行到完成的耗时（秒）。<b>优先用仿真时间差</b>；调用方拿不到仿真差值时
/// 传墙钟差值，此时快照会把它标记为混合口径（见 <see cref="ProductionSnapshot"/>）。
/// </param>
/// <param name="ExternalTaskId">业务单据号（无业务单据时为 null）。</param>
public readonly record struct ProductionEvent(
    double SimSeconds,
    double WallSeconds,
    int RobotId,
    ProductionCycleSource Source,
    TaskKind Kind,
    double DurationSeconds,
    string? ExternalTaskId = null);
