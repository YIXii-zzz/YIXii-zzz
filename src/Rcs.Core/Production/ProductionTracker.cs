namespace Rcs.Core.Production;

/// <summary>
/// 产能统计门面：聚合 <see cref="ProductionEvent"/>，按需产出 <see cref="ProductionSnapshot"/>。
/// <para>
/// <b>两种口径各自独立统计。</b>业务单据（WES 工单）与仿真循环（货架取送一圈）的
/// 事件在内部各有一份窗口与直方图，互不混算——否则会得到一个既不是业务产能、
/// 也不是仿真产能的第三种数字。调用方按需选择要读哪一份。
/// </para>
/// <para>
/// <b>线程安全。</b>埋点来自仿真线程，读取来自 UI 线程与 HTTP 请求线程，
/// 因此所有入口统一走一把细粒度锁。<see cref="OnCycleCompleted"/> 的临界区
/// 只有几次数组自增，锁竞争代价远低于一次寻路。
/// </para>
/// <para>
/// <b>时间基准由调用方提供。</b>本类不自己读时钟：仿真时间是虚拟的，
/// 只能由推进仿真的一方（交通协调器 / 引擎）告知，否则读墙钟会让产能
/// 随机器负载漂移。
/// </para>
/// </summary>
public sealed class ProductionTracker : IProductionSink
{
    private readonly object _sync = new();

    /// <summary>两个口径各一套窗口计数（1 秒 1 桶，环形容量 600 秒）。</summary>
    private readonly WindowedTally _businessWindow = new();
    private readonly WindowedTally _simulatedWindow = new();

    /// <summary>两个口径各一套累计周期直方图（覆盖全生命周期）。</summary>
    private readonly ProductionHistogram _businessHistogram = new();
    private readonly ProductionHistogram _simulatedHistogram = new();

    /// <summary>最近 60 秒窗口内的周期样本明细，用于精确计算近 60 秒的 P50/P90。</summary>
    private readonly List<(double SimSeconds, double DurationSeconds)> _businessWindowSamples = new();
    private readonly List<(double SimSeconds, double DurationSeconds)> _simulatedWindowSamples = new();

    /// <summary>当前仿真时间（秒），由 <see cref="Tick"/> 或事件推进。</summary>
    private double _simSeconds;

    /// <summary>当前墙钟时间（秒，单调）。</summary>
    private double _wallSeconds;

    /// <summary>统计起始时刻（仿真秒）；null 表示尚未开始。</summary>
    private double? _startSimSeconds;

    /// <summary>统计起始时刻（墙钟秒）。</summary>
    private double? _startWallSeconds;

    /// <summary>两个窗口各自的最新秒戳。</summary>
    private long _businessNewestSecond;
    private long _simulatedNewestSecond;

    /// <summary>业务单据累计完成数。</summary>
    private int _businessTotal;

    /// <summary>仿真循环累计完成数。</summary>
    private int _simulatedTotal;

    /// <summary>累计机器人有效投入时间（机器人·秒）。</summary>
    private double _totalRobotSeconds;

    /// <summary>瞬时运行机器人数量（未停机）。</summary>
    private int _activeRobots;

    /// <summary>瞬时已注册机器人总数。</summary>
    private int _registeredRobots;

    /// <summary>累计交通停滞时间（秒）。</summary>
    private double _trafficStoppedSeconds;

    /// <summary>冲突等待发生次数（次）。</summary>
    private int _trafficConflictWaitCount;

    /// <summary>死锁与循环等待强制仲裁次数（次）。</summary>
    private int _arbitrationCount;

    /// <summary>
    /// 推进统计时钟，并累加当前步内的机器人运行投入时间。
    /// </summary>
    /// <param name="simSeconds">当前仿真秒。</param>
    /// <param name="wallSeconds">当前墙钟秒。</param>
    /// <param name="activeRobots">当前处于运行状态（未停机）的机器人数量。</param>
    /// <param name="registeredRobots">已注册的机器人总数量。</param>
    /// <param name="trafficStoppedSeconds">交通管制累计停滞总时间（秒）。</param>
    /// <param name="conflictWaitCount">冲突等待发生总次数。</param>
    /// <param name="arbitrationCount">死锁强制仲裁总次数。</param>
    public void Tick(
        double simSeconds,
        double wallSeconds,
        int activeRobots = 0,
        int registeredRobots = 0,
        double trafficStoppedSeconds = 0,
        int conflictWaitCount = 0,
        int arbitrationCount = 0)
    {
        lock (_sync)
        {
            if (simSeconds > _simSeconds)
            {
                var deltaSim = simSeconds - _simSeconds;
                if (activeRobots > 0)
                {
                    var robotSeconds = activeRobots * deltaSim;
                    _businessWindow.AddRobotTime(simSeconds, robotSeconds, ref _businessNewestSecond);
                    _simulatedWindow.AddRobotTime(simSeconds, robotSeconds, ref _simulatedNewestSecond);
                    _totalRobotSeconds += robotSeconds;
                }

                _simSeconds = simSeconds;
            }

            if (wallSeconds > _wallSeconds)
            {
                _wallSeconds = wallSeconds;
            }

            _activeRobots = activeRobots;
            _registeredRobots = registeredRobots;
            _trafficStoppedSeconds = trafficStoppedSeconds;
            _trafficConflictWaitCount = conflictWaitCount;
            _arbitrationCount = arbitrationCount;

            _startSimSeconds ??= simSeconds;
            _startWallSeconds ??= wallSeconds;
        }
    }

    /// <inheritdoc />
    public void OnCycleCompleted(in ProductionEvent @event)
    {
        lock (_sync)
        {
            // 事件本身也是一次时钟推进（防止调用方忘记 Tick 时窗口停在原地）。
            if (@event.SimSeconds > _simSeconds)
            {
                _simSeconds = @event.SimSeconds;
            }

            if (@event.WallSeconds > _wallSeconds)
            {
                _wallSeconds = @event.WallSeconds;
            }

            _startSimSeconds ??= @event.SimSeconds;
            _startWallSeconds ??= @event.WallSeconds;

            if (@event.Source == ProductionCycleSource.Business)
            {
                _businessWindow.Add(
                    @event.SimSeconds, ProductionCycleSource.Business, @event.DurationSeconds, ref _businessNewestSecond);
                _businessHistogram.Add(@event.DurationSeconds);
                _businessTotal++;

                if (@event.DurationSeconds > 0)
                {
                    _businessWindowSamples.Add((@event.SimSeconds, @event.DurationSeconds));
                }
            }
            else
            {
                _simulatedWindow.Add(
                    @event.SimSeconds, ProductionCycleSource.Simulated, @event.DurationSeconds, ref _simulatedNewestSecond);
                _simulatedHistogram.Add(@event.DurationSeconds);
                _simulatedTotal++;

                if (@event.DurationSeconds > 0)
                {
                    _simulatedWindowSamples.Add((@event.SimSeconds, @event.DurationSeconds));
                }
            }
        }
    }

    /// <summary>
    /// 生成指定口径的不可变统计快照。
    /// </summary>
    /// <param name="source">要读取的口径（业务 / 仿真）。</param>
    public ProductionSnapshot Snapshot(ProductionCycleSource source)
    {
        lock (_sync)
        {
            var window = source == ProductionCycleSource.Business ? _businessWindow : _simulatedWindow;
            var histogram = source == ProductionCycleSource.Business ? _businessHistogram : _simulatedHistogram;
            var windowSamples = source == ProductionCycleSource.Business ? _businessWindowSamples : _simulatedWindowSamples;
            var newestSecond = source == ProductionCycleSource.Business ? _businessNewestSecond : _simulatedNewestSecond;
            var totalCompleted = source == ProductionCycleSource.Business ? _businessTotal : _simulatedTotal;

            var elapsedSim = _startSimSeconds is { } startSim ? Math.Max(0d, _simSeconds - startSim) : 0d;
            var elapsedWall = _startWallSeconds is { } startWall ? Math.Max(0d, _wallSeconds - startWall) : 0d;

            // 1. 统计近 60 秒滑动窗口内的完成件数与有效机器人投入时间
            var (shortBusiness, shortSimulated, _, windowRobotSeconds) = window.Sum(newestSecond, 60);
            var completedIn60s = source == ProductionCycleSource.Business ? shortBusiness : shortSimulated;

            // 2. 采样状态判定：系统累计运行时间不足 60 秒时不显示外推数值
            var isSampling = elapsedSim < ProductionSnapshot.WindowDurationSeconds;

            // 3. 实时产能：达到 60 秒后固定使用 60 秒分母，不足 60 秒为 0（UI 显示「采样中」）
            var tasksPerMinute = isSampling ? 0d : (completedIn60s * 60.0 / ProductionSnapshot.WindowDurationSeconds);

            // 4. 累计平均产能：从启动后即可计算（累计完成数 * 60 / 系统累计运行秒数）
            var cumulativeTasksPerMinute = elapsedSim > 0d ? (totalCompleted * 60.0 / elapsedSim) : 0d;

            // 5. 单机平均产能：窗口内完成任务数 * 60 / 窗口内有效机器人的累计投入时间（秒）
            var perRobotTasksPerMinute = windowRobotSeconds > 0d ? (completedIn60s * 60.0 / windowRobotSeconds) : 0d;

            // 6. 清理窗口外的历史耗时样本，并计算最近 60 秒窗口内的 P50/P90 真实分位数
            //
            // 【边界必须与分桶口径严格对齐】窗口桶的判定是 oldest = newestSecond - 60 + 1，
            // 即保留整秒 [newest-59, newest]。若这里改用 _simSeconds - 60，第 60 秒的样本
            // 会在 t=120 时被判定"仍在窗口内"（因为 60 < 60 为 false），
            // 于是出现「件数 0 但样本 1」的自相矛盾读数。
            // 两者都按整秒 floor 后对齐，才能保证件数与样本永远描述同一段时间。
            var newestWholeSecond = (long)Math.Floor(_simSeconds);
            var oldestKeptSecond = newestWholeSecond - (long)ProductionSnapshot.WindowDurationSeconds + 1;
            windowSamples.RemoveAll(s => (long)Math.Floor(s.SimSeconds) < oldestKeptSecond);

            var windowSampleCount = windowSamples.Count;
            var hasEnoughWindowSamples = windowSampleCount >= ProductionSnapshot.MinimumSamplesForConclusion;
            double windowP50 = 0d;
            double windowP90 = 0d;
            double windowAvg = 0d;

            if (windowSampleCount > 0)
            {
                var durations = new double[windowSampleCount];
                var sum = 0d;
                for (var i = 0; i < windowSampleCount; i++)
                {
                    durations[i] = windowSamples[i].DurationSeconds;
                    sum += durations[i];
                }

                windowAvg = sum / windowSampleCount;

                if (hasEnoughWindowSamples)
                {
                    Array.Sort(durations);
                    windowP50 = ComputeQuantile(durations, 0.5);
                    windowP90 = ComputeQuantile(durations, 0.9);
                }
            }

            var speedup = elapsedWall > 1e-9 ? elapsedSim / elapsedWall : 0d;

            return new ProductionSnapshot(
                GeneratedAtSimSeconds: _simSeconds,
                GeneratedAtWallSeconds: _wallSeconds,
                ElapsedSimSeconds: elapsedSim,
                IsSampling: isSampling,
                TasksPerMinute: tasksPerMinute,
                CumulativeTasksPerMinute: cumulativeTasksPerMinute,
                TasksPerMinutePerRobot: perRobotTasksPerMinute,
                CompletedInShortWindow: completedIn60s,
                TotalCompleted: totalCompleted,
                WindowSampleCount: windowSampleCount,
                HasEnoughWindowSamples: hasEnoughWindowSamples,
                WindowP50CycleSeconds: windowP50,
                WindowP90CycleSeconds: windowP90,
                WindowAverageCycleSeconds: windowAvg,
                TotalSampleCount: histogram.Count,
                AverageCycleSeconds: histogram.AverageSeconds,
                ActiveRobotCount: _activeRobots,
                RegisteredRobotCount: _registeredRobots,
                TotalRobotSeconds: _totalRobotSeconds,
                WindowRobotSeconds: windowRobotSeconds,
                TrafficStoppedSeconds: _trafficStoppedSeconds,
                TrafficConflictWaitCount: _trafficConflictWaitCount,
                ArbitrationCount: _arbitrationCount,
                BusinessSamples: _businessTotal,
                SimulatedSamples: _simulatedTotal,
                SimulationSpeedup: speedup,
                DominantSource: _simulatedTotal > _businessTotal
                    ? ProductionCycleSource.Simulated
                    : (_businessTotal > _simulatedTotal ? ProductionCycleSource.Business : source));
        }
    }

    /// <summary>复位全部统计数据（停止/换图时调用；暂停不调用）。</summary>
    public void Reset()
    {
        lock (_sync)
        {
            _businessWindow.Clear(ref _businessNewestSecond);
            _simulatedWindow.Clear(ref _simulatedNewestSecond);
            _businessHistogram.Clear();
            _simulatedHistogram.Clear();
            _businessWindowSamples.Clear();
            _simulatedWindowSamples.Clear();
            _businessTotal = 0;
            _simulatedTotal = 0;
            _totalRobotSeconds = 0;
            _simSeconds = 0;
            _wallSeconds = 0;
            _startSimSeconds = null;
            _startWallSeconds = null;
            _activeRobots = 0;
            _registeredRobots = 0;
            _trafficStoppedSeconds = 0;
            _trafficConflictWaitCount = 0;
            _arbitrationCount = 0;
        }
    }

    private static double ComputeQuantile(double[] sorted, double q)
    {
        if (sorted.Length == 0) return 0d;
        if (sorted.Length == 1) return sorted[0];
        var rank = q * (sorted.Length - 1);
        var low = (int)Math.Floor(rank);
        var high = (int)Math.Ceiling(rank);
        if (low == high) return sorted[low];
        var weight = rank - low;
        return sorted[low] * (1d - weight) + sorted[high] * weight;
    }
}
