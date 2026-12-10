namespace Rcs.Core.Production;

/// <summary>
/// 产能与调度效率统计的不可变只读快照。
/// <para>
/// <b>设计约束：</b>
/// <list type="bullet">
///   <item><b>不可变（Immutable Record）</b>：整体构造、整体发布、整体读取，UI 刷新无锁并发读取无撕裂；</item>
///   <item><b>口径区分明确</b>：区分实时（近 60 秒固定窗口）、累计（启动至今）、单机（按投入时间加权）；</item>
///   <item><b>严格区分样本与件数</b>：周期统计（P50/P90）只看近 60 秒样本，不足时标明 <see cref="HasEnoughWindowSamples"/> 为 false；</item>
///   <item><b>时间基准统一</b>：所有产能与周期的分母均严格基于仿真时间（秒），杜绝机器负载抖动。</item>
/// </list>
/// </para>
/// </summary>
/// <param name="GeneratedAtSimSeconds">快照生成时刻（仿真秒）。</param>
/// <param name="GeneratedAtWallSeconds">快照生成时刻（墙钟秒，单调递增）。</param>
/// <param name="ElapsedSimSeconds">系统累计仿真运行时间（秒）。</param>
/// <param name="IsSampling">运行时间是否不足 60 秒（不足 60 秒时为 true，实时产能应提示「采样中」）。</param>
/// <param name="TasksPerMinute">实时产能（任务/分钟）：基于最近 60 秒固定窗口；不足 60 秒时为 0。</param>
/// <param name="CumulativeTasksPerMinute">累计平均产能（任务/分钟）：累计完成任务数 × 60 / 系统累计运行时间（秒）。</param>
/// <param name="TasksPerMinutePerRobot">单机平均产能（任务/台·分钟）：窗口内完成任务数 × 60 / 窗口内有效机器人累计投入时间（秒）。</param>
/// <param name="CompletedInShortWindow">最近 60 秒窗口内实际完成的任务件数。</param>
/// <param name="TotalCompleted">系统启动至今累计完成的任务总数。</param>
/// <param name="WindowSampleCount">最近 60 秒内完成任务的周期样本数。</param>
/// <param name="HasEnoughWindowSamples">窗口内样本是否充足（&gt;= 5）；不足时周期展示应显示「样本不足」。</param>
/// <param name="WindowP50CycleSeconds">最近 60 秒窗口内周期中位数（P50，秒）。</param>
/// <param name="WindowP90CycleSeconds">最近 60 秒窗口内周期 90 分位数（P90，秒）。</param>
/// <param name="WindowAverageCycleSeconds">最近 60 秒窗口内任务周期平均耗时（秒）。</param>
/// <param name="TotalSampleCount">系统启动至今累计记录的周期样本总数。</param>
/// <param name="AverageCycleSeconds">系统启动至今累计平均周期耗时（秒）。</param>
/// <param name="ActiveRobotCount">当前正在运行的机器人数量（未停止锁定）。</param>
/// <param name="RegisteredRobotCount">已注册机器人总数。</param>
/// <param name="TotalRobotSeconds">累计机器人有效投入时间（机器人·秒）。</param>
/// <param name="WindowRobotSeconds">最近 60 秒窗口内有效机器人累计投入时间（机器人·秒）。</param>
/// <param name="TrafficStoppedSeconds">累计交通管制停滞时间（秒，排除旋转调头与待命）。</param>
/// <param name="TrafficConflictWaitCount">冲突等待发生次数（小车因交通管制被迫完全停滞的发生次数）。</param>
/// <param name="ArbitrationCount">死锁与等待环强制仲裁触发总次数。</param>
/// <param name="BusinessSamples">业务单据样本数（WES 工单）。</param>
/// <param name="SimulatedSamples">仿真循环样本数（五阶段取送动线）。</param>
/// <param name="SimulationSpeedup">仿真加速比（仿真流逝时间 / 墙钟流逝时间）。</param>
/// <param name="DominantSource">当前主导口径来源（业务 / 仿真）。</param>
public sealed record ProductionSnapshot(
    double GeneratedAtSimSeconds,
    double GeneratedAtWallSeconds,
    double ElapsedSimSeconds,
    bool IsSampling,
    double TasksPerMinute,
    double CumulativeTasksPerMinute,
    double TasksPerMinutePerRobot,
    int CompletedInShortWindow,
    int TotalCompleted,
    int WindowSampleCount,
    bool HasEnoughWindowSamples,
    double WindowP50CycleSeconds,
    double WindowP90CycleSeconds,
    double WindowAverageCycleSeconds,
    int TotalSampleCount,
    double AverageCycleSeconds,
    int ActiveRobotCount,
    int RegisteredRobotCount,
    double TotalRobotSeconds,
    double WindowRobotSeconds,
    double TrafficStoppedSeconds,
    int TrafficConflictWaitCount,
    int ArbitrationCount,
    int BusinessSamples,
    int SimulatedSamples,
    double SimulationSpeedup,
    ProductionCycleSource DominantSource)
{
    /// <summary>样本数门槛：窗口内样本达到该值才计算 P50/P90，否则显示「样本不足」。</summary>
    public const int MinimumSamplesForConclusion = 5;

    /// <summary>固定滑动窗口时长（秒）。</summary>
    public const double WindowDurationSeconds = 60.0;

    /// <summary>空快照：未开始统计或已复位。</summary>
    public static ProductionSnapshot Empty { get; } = new(
        GeneratedAtSimSeconds: 0,
        GeneratedAtWallSeconds: 0,
        ElapsedSimSeconds: 0,
        IsSampling: true,
        TasksPerMinute: 0,
        CumulativeTasksPerMinute: 0,
        TasksPerMinutePerRobot: 0,
        CompletedInShortWindow: 0,
        TotalCompleted: 0,
        WindowSampleCount: 0,
        HasEnoughWindowSamples: false,
        WindowP50CycleSeconds: 0,
        WindowP90CycleSeconds: 0,
        WindowAverageCycleSeconds: 0,
        TotalSampleCount: 0,
        AverageCycleSeconds: 0,
        ActiveRobotCount: 0,
        RegisteredRobotCount: 0,
        TotalRobotSeconds: 0,
        WindowRobotSeconds: 0,
        TrafficStoppedSeconds: 0,
        TrafficConflictWaitCount: 0,
        ArbitrationCount: 0,
        BusinessSamples: 0,
        SimulatedSamples: 0,
        SimulationSpeedup: 0,
        DominantSource: ProductionCycleSource.Business);

    /// <summary>旧代码兼容属性：样本是否充足。</summary>
    public bool HasEnoughSamples => HasEnoughWindowSamples;

    /// <summary>旧代码兼容属性：累计样本数。</summary>
    public int SampleCount => TotalSampleCount;

    /// <summary>旧代码兼容属性：平滑产能（兼容旧 REST 接口）。</summary>
    public double TasksPerMinuteSmooth => TasksPerMinute;

    /// <summary>旧代码兼容属性：中位周期。</summary>
    public double MedianCycleSeconds => WindowP50CycleSeconds > 0 ? WindowP50CycleSeconds : AverageCycleSeconds;

    /// <summary>旧代码兼容属性：P90 周期。</summary>
    public double P90CycleSeconds => WindowP90CycleSeconds > 0 ? WindowP90CycleSeconds : AverageCycleSeconds;

    /// <summary>单机平均产能别名（每台车每分钟完成件数）。</summary>
    public double PerRobotTasksPerMinute => TasksPerMinutePerRobot;

    /// <summary>窗口周期中位数别名（P50）。</summary>
    public double WindowMedianCycleSeconds => WindowP50CycleSeconds;

    /// <summary>冲突等待发生次数别名。</summary>
    public int ConflictWaitCount => TrafficConflictWaitCount;

    /// <summary>最近 60 秒窗口样本不足（少于 5 件），UI 周期指标应显示「样本不足」。</summary>
    public bool WindowInsufficientSamples => !HasEnoughWindowSamples;
}
