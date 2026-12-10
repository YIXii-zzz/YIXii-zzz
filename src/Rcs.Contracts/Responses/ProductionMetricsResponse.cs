using Rcs.Contracts.Responses;

namespace Rcs.Contracts.Responses;

/// <summary>
/// 产能统计响应（WES / 运维看板消费）。
/// <para>
/// 字段口径：<see cref="TasksPerMinute"/> 是<b>全队合计</b>的每分钟完成件数，
/// 已经排除人工干预任务；<see cref="TimeSource"/> 说明分母用的是仿真时间还是墙钟时间
/// ——同一套代码在仿真加速运行时，两者会差好几倍，不标注就无法解释数据。
/// </para>
/// </summary>
public record ProductionMetricsResponse
{
    /// <summary>实时产能：每分钟完成件数（最近 60 仿真秒固定窗口）。</summary>
    public double TasksPerMinute { get; init; }

    /// <summary>累计平均产能：累计完成件数 × 60 / 系统累计运行秒数（启动后即可算）。</summary>
    public double CumulativeTasksPerMinute { get; init; }

    /// <summary>单机平均产能：窗口内完成件数 × 60 / 窗口内有效机器人累计投入秒数（件/台·分）。</summary>
    public double TasksPerMinutePerRobot { get; init; }

    /// <summary>
    /// 是否处于采样阶段（累计运行不足 60 秒）。
    /// <para>为 true 时 <see cref="TasksPerMinute"/> 必然为 0，前端应显示「采样中」而不是 0。</para>
    /// </summary>
    public bool IsSampling { get; init; }

    /// <summary>最近 60 秒窗口内的完成件数。</summary>
    public int CompletedInShortWindow { get; init; }

    /// <summary>累计完成件数。</summary>
    public int TotalCompleted { get; init; }

    /// <summary>最近 60 秒窗口内的周期中位数（p50，秒）；无样本时为 0。</summary>
    public double WindowP50CycleSeconds { get; init; }

    /// <summary>最近 60 秒窗口内的周期 p90（秒）；无样本时为 0。</summary>
    public double WindowP90CycleSeconds { get; init; }

    /// <summary>最近 60 秒窗口内的周期样本数（与累计样本数严格区分）。</summary>
    public int WindowSampleCount { get; init; }

    /// <summary>窗口样本是否充足（≥ 5）；不足时前端应显示「样本不足」。</summary>
    public bool HasEnoughWindowSamples { get; init; }

    /// <summary>累计样本数（全生命周期）。</summary>
    public int TotalSampleCount { get; init; }

    /// <summary>累计平均周期耗时（秒）。</summary>
    public double AverageCycleSeconds { get; init; }

    /// <summary>当前运行中的机器人数量（未停机）。</summary>
    public int ActiveRobotCount { get; init; }

    /// <summary>已注册机器人总数。</summary>
    public int RegisteredRobotCount { get; init; }

    /// <summary>累计机器人有效投入时间（台·秒）。</summary>
    public double TotalRobotSeconds { get; init; }

    /// <summary>最近 60 秒窗口内机器人投入时间（台·秒）。</summary>
    public double WindowRobotSeconds { get; init; }

    /// <summary>累计交通管制停滞时间（秒）。</summary>
    public double TrafficStoppedSeconds { get; init; }

    /// <summary>冲突等待发生次数。</summary>
    public int TrafficConflictWaitCount { get; init; }

    /// <summary>死锁与等待环强制仲裁次数。</summary>
    public int ArbitrationCount { get; init; }

    /// <summary>业务单据样本数（WES 工单）。</summary>
    public int BusinessSamples { get; init; }

    /// <summary>仿真循环样本数（无业务单据时的取送一圈）。</summary>
    public int SimulatedSamples { get; init; }

    /// <summary>主导口径来源：Business / Simulated。</summary>
    public string DominantSource { get; init; } = "Business";

    /// <summary>分母时间基准：Simulation（默认）或 Wall。</summary>
    public string TimeSource { get; init; } = "Simulation";

    /// <summary>仿真加速比（仿真流逝时间 / 墙钟流逝时间）；&gt;1 表示仿真快于实时。</summary>
    public double SimulationSpeedup { get; init; }

    /// <summary>累计仿真运行时长（秒），即产能分母。</summary>
    public double SimulationSeconds { get; init; }

    /// <summary>累计墙钟运行时长（秒）。</summary>
    public double WallSeconds { get; init; }

    /// <summary>统计生成时刻（UTC）。</summary>
    public DateTime GeneratedAtUtc { get; init; } = DateTime.UtcNow;
}
