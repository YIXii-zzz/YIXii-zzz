using Rcs.Core.Production;
using Rcs.Core.Tasks;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// 产能统计模块（Production）的单元测试。
/// <para>
/// 这些用例全部基于<b>可手工验算的算例</b>：给定若干条带时刻的事件，
/// 断言窗口计数、产能、分位数与预期一致。这样测试失败时能直接指出是
/// 「窗口边界」「分母」还是「分桶」出了问题，而不是只报一个数字对不上。
/// </para>
/// </summary>
public sealed class ProductionTrackerTests
{
    /// <summary>构造一条业务口径事件。</summary>
    private static ProductionEvent Business(double simSeconds, double durationSeconds, int robotId = 1)
        => new(simSeconds, simSeconds, robotId, ProductionCycleSource.Business, TaskKind.ShelfPick, durationSeconds, "T-1");

    /// <summary>构造一条仿真口径事件。</summary>
    private static ProductionEvent Simulated(double simSeconds, double durationSeconds, int robotId = 1)
        => new(simSeconds, simSeconds, robotId, ProductionCycleSource.Simulated, TaskKind.ShelfPick, durationSeconds);

    // ── 窗口与产能 ──────────────────────────────────────────────────

    [Fact]
    public void 六十秒窗口内十件应折算为每分钟十件()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 2, registeredRobots: 2);

        // 时钟从第 0 秒推进到第 60 秒，并完成 10 件。
        for (var i = 0; i < 10; i++)
        {
            tracker.Tick(i + 1, i + 1, activeRobots: 2, registeredRobots: 2);
            tracker.OnCycleCompleted(Business(i + 1, 1.0));
        }

        tracker.Tick(60, 60, activeRobots: 2, registeredRobots: 2);

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 分母固定取 60 秒，分子是窗口内 10 件 → 10 件/分钟。
        Assert.False(snapshot.IsSampling);
        Assert.Equal(10, snapshot.CompletedInShortWindow);
        Assert.Equal(10d, snapshot.TasksPerMinute, 3);
        // 累计产能：10 * 60 / 60 = 10 件/分
        Assert.Equal(10d, snapshot.CumulativeTasksPerMinute, 3);
    }

    [Fact]
    public void 超过六十秒窗口的完成件不应计入短窗口()
    {
        var tracker = new ProductionTracker();

        // 第 0..5 秒 5 件
        for (var i = 0; i < 5; i++)
        {
            tracker.Tick(i, i, activeRobots: 1, registeredRobots: 1);
            tracker.OnCycleCompleted(Business(i, 1.0));
        }

        // 第 70..74 秒再 5 件
        for (var i = 0; i < 5; i++)
        {
            tracker.Tick(70 + i, 70 + i, activeRobots: 1, registeredRobots: 1);
            tracker.OnCycleCompleted(Business(70 + i, 1.0));
        }

        tracker.Tick(75, 75, activeRobots: 1, registeredRobots: 1);

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 最新秒是 74，60 秒窗口 = 15..74，因此只有后 5 件在窗内。
        Assert.Equal(5, snapshot.CompletedInShortWindow);
        Assert.Equal(5d, snapshot.TasksPerMinute, 3);

        // 累计总计仍是 10——窗口只影响「最近多少」，不影响「一共完成了几件」。
        Assert.Equal(10, snapshot.TotalCompleted);

        // 累计平均产能：10 * 60 / 75 = 8 件/分钟
        Assert.Equal(8d, snapshot.CumulativeTasksPerMinute, 3);
    }

    [Fact]
    public void 启动初期处于采样阶段且不进行小样本外推()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 3, registeredRobots: 3);

        // 第 0..2 秒每秒 1 件，时钟推进到第 3 秒。
        for (var i = 0; i < 3; i++)
        {
            tracker.Tick(i + 1, i + 1, activeRobots: 3, registeredRobots: 3);
            tracker.OnCycleCompleted(Business(i + 1, 1.0));
        }

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 系统运行 3 秒 < 60 秒：处于采样阶段，实时产能不应虚高外推到 60 件/分，而应为 0 且标注采样中
        Assert.True(snapshot.IsSampling);
        Assert.Equal(3, snapshot.CompletedInShortWindow);
        Assert.Equal(0d, snapshot.TasksPerMinute);

        // 累计平均产能启动即可计算：3 件 * 60 / 3 秒 = 60 件/分钟
        Assert.Equal(60d, snapshot.CumulativeTasksPerMinute, 3);
    }

    [Fact]
    public void 单机平均产能严格按机器人投入时间连续积分计算()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 2, registeredRobots: 2);

        // 前 30 秒：2 台有效参与车，期间完成了 3 件
        for (var sec = 1; sec <= 30; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 2, registeredRobots: 2);
        }
        for (var i = 0; i < 3; i++)
        {
            tracker.OnCycleCompleted(Business(25, 5.0));
        }

        // 后 30 秒：新增并投入 4 台车，期间完成了 6 件
        for (var sec = 31; sec <= 60; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 4, registeredRobots: 4);
        }
        for (var i = 0; i < 6; i++)
        {
            tracker.OnCycleCompleted(Business(55, 5.0));
        }

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 窗口内完成件数 = 3 + 6 = 9 件
        Assert.Equal(9, snapshot.CompletedInShortWindow);
        // 全队实时产能 = 9 件/分钟
        Assert.Equal(9d, snapshot.TasksPerMinute, 3);

        // 60 秒内机器人累计投入时间 = 30s * 2 + 30s * 4 = 180 台·秒
        Assert.Equal(180d, snapshot.WindowRobotSeconds, 1);
        // 单机平均产能 = 9 件 * 60 / 180 台·秒 = 3.0 件/分/台
        Assert.Equal(3.0d, snapshot.PerRobotTasksPerMinute, 3);
    }

    [Fact]
    public void 窗口周期分位数基于最近六十秒样本且少于五件显示样本不足()
    {
        var tracker = new ProductionTracker();

        // 第 10 秒完成 4 件，时钟推进到第 60 秒
        for (var i = 0; i < 4; i++)
        {
            tracker.Tick(10, 10, activeRobots: 2, registeredRobots: 2);
            tracker.OnCycleCompleted(Business(10, 20.0 + i));
        }
        tracker.Tick(60, 60, activeRobots: 2, registeredRobots: 2);

        var snapshot4 = tracker.Snapshot(ProductionCycleSource.Business);
        Assert.Equal(4, snapshot4.WindowSampleCount);
        Assert.True(snapshot4.WindowInsufficientSamples);
        Assert.False(snapshot4.HasEnoughWindowSamples);

        // 再完成 6 件（耗时分别为 10, 20, 30, 40, 50, 60 秒），共 10 件
        tracker.Reset();
        var durations = new double[] { 10, 20, 30, 40, 50, 60, 70, 80, 90, 100 };
        for (var i = 0; i < durations.Length; i++)
        {
            tracker.Tick(30, 30, activeRobots: 2, registeredRobots: 2);
            tracker.OnCycleCompleted(Business(30, durations[i]));
        }
        tracker.Tick(60, 60, activeRobots: 2, registeredRobots: 2);

        var snapshot10 = tracker.Snapshot(ProductionCycleSource.Business);
        Assert.Equal(10, snapshot10.WindowSampleCount);
        Assert.False(snapshot10.WindowInsufficientSamples);
        Assert.True(snapshot10.HasEnoughWindowSamples);

        // 10 个样本排序后: 10, 20, 30, 40, 50, 60, 70, 80, 90, 100
        // P50 = 55 秒，P90 = 91 秒 (0.9 * 9 = 8.1 索引插值: 90 + 0.1 * 10 = 91)
        Assert.Equal(55d, snapshot10.WindowMedianCycleSeconds, 2);
        Assert.Equal(91d, snapshot10.WindowP90CycleSeconds, 2);
    }

    [Fact]
    public void 交通统计指标在快照中准确传递()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(
            simSeconds: 120,
            wallSeconds: 100,
            activeRobots: 4,
            registeredRobots: 5,
            trafficStoppedSeconds: 45.5,
            conflictWaitCount: 12,
            arbitrationCount: 3);

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);
        Assert.Equal(4, snapshot.ActiveRobotCount);
        Assert.Equal(5, snapshot.RegisteredRobotCount);
        Assert.Equal(45.5, snapshot.TrafficStoppedSeconds, 2);
        Assert.Equal(12, snapshot.ConflictWaitCount);
        Assert.Equal(3, snapshot.ArbitrationCount);
    }

    [Fact]
    public void 两种口径互不混算()
    {
        var tracker = new ProductionTracker();

        for (var i = 0; i < 4; i++)
        {
            tracker.OnCycleCompleted(Business(i, 2.0));
        }

        for (var i = 0; i < 7; i++)
        {
            tracker.OnCycleCompleted(Simulated(i, 3.0));
        }

        tracker.Tick(30, 30);

        var business = tracker.Snapshot(ProductionCycleSource.Business);
        var simulated = tracker.Snapshot(ProductionCycleSource.Simulated);

        Assert.Equal(4, business.CompletedInShortWindow);
        Assert.Equal(7, simulated.CompletedInShortWindow);

        // 累计总数各自独立。
        Assert.Equal(4, business.TotalCompleted);
        Assert.Equal(7, simulated.TotalCompleted);

        // 样本计数同时暴露两种口径（供 UI 标注来源）。
        Assert.Equal(4, business.BusinessSamples);
        Assert.Equal(7, business.SimulatedSamples);
        Assert.Equal(ProductionCycleSource.Simulated, business.DominantSource);
    }

    // ── 周期分位 ────────────────────────────────────────────────────

    [Fact]
    public void 均匀周期样本的中位数应接近中心值()
    {
        var tracker = new ProductionTracker();

        // 10 个样本：1,2,...,10 秒。中位数应落在 5~7 秒之间（对数桶上界）。
        for (var i = 1; i <= 10; i++)
        {
            tracker.OnCycleCompleted(Business(i, i));
        }

        tracker.Tick(10, 10);
        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 精确均值可直接验算：55/10 = 5.5。
        Assert.Equal(5.5, snapshot.AverageCycleSeconds, 6);

        // 中位数是对数桶上界，允许上偏，但必须落在合理区间内。
        Assert.InRange(snapshot.MedianCycleSeconds, 5.0, 8.0);

        // p90 同样取桶上界：桶宽约 19%，因此允许上偏到 10 × 1.19 ≈ 11.9。
        // 这是刻意的保守估计——高估周期等于低估产能，不会让人过度乐观。
        Assert.True(
            snapshot.P90CycleSeconds >= snapshot.MedianCycleSeconds,
            $"p90({snapshot.P90CycleSeconds}) 应不低于中位数({snapshot.MedianCycleSeconds})");
        Assert.True(
            snapshot.P90CycleSeconds <= 12.0,
            $"p90({snapshot.P90CycleSeconds}) 超出对数桶上界的合理范围");
    }

    [Fact]
    public void 无可信样本时不得给出结论()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(100, 100);

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        Assert.Equal(0, snapshot.SampleCount);
        Assert.Equal(0d, snapshot.TasksPerMinute);
        Assert.Equal(0d, snapshot.AverageCycleSeconds);
        Assert.False(snapshot.HasEnoughSamples);
    }

    [Fact]
    public void 四件样本仍属样本不足()
    {
        var tracker = new ProductionTracker();
        for (var i = 0; i < 4; i++)
        {
            tracker.OnCycleCompleted(Business(i, 1.0));
        }

        tracker.Tick(10, 10);
        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 阈值是 5：4 件不足以支撑产能结论，UI 应提示「样本不足」。
        Assert.False(snapshot.HasEnoughSamples);
    }

    // ── 窗口回绕 ────────────────────────────────────────────────────

    [Fact]
    public void 环形缓冲回绕后读数仍正确()
    {
        var tracker = new ProductionTracker();

        // 跨过 600 秒容量：每 10 秒 1 件，跑到第 700 秒共 70 件。
        for (var i = 0; i < 70; i++)
        {
            tracker.OnCycleCompleted(Business(i * 10, 1.0));
        }

        tracker.Tick(700, 700);
        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 60 秒窗口 = 641..700，应包含 650,660,670,680,690,700 六件。
        Assert.Equal(6, snapshot.CompletedInShortWindow);

        // 累计总数不受窗口回绕影响。
        Assert.Equal(70, snapshot.TotalCompleted);
    }

    [Fact]
    public void 超出容量窗口的过期事件应被丢弃()
    {
        var tracker = new WindowedTally(capacitySeconds: 10);

        long newest = 0;
        // 先喂一条第 0 秒的事件，再把时间推到第 100 秒。
        tracker.Add(0, ProductionCycleSource.Business, 1.0, ref newest);
        tracker.Add(100, ProductionCycleSource.Business, 1.0, ref newest);

        var (business, _, _, _) = tracker.Sum(newest);

        // 第 0 秒的事件早已出窗，只剩第 100 秒那件。
        Assert.Equal(1, business);
    }

    // ── 加速比与复位 ────────────────────────────────────────────────

    [Fact]
    public void 仿真时间快于墙钟时加速比应大于一()
    {
        var tracker = new ProductionTracker();

        // 仿真走 100 秒，墙钟只过 25 秒 → 加速比 4。
        tracker.Tick(0, 0);
        tracker.Tick(100, 25);

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        Assert.Equal(4d, snapshot.SimulationSpeedup, 6);
    }

    [Fact]
    public void 复位后应清空全部累计值()
    {
        var tracker = new ProductionTracker();

        for (var i = 0; i < 20; i++)
        {
            tracker.OnCycleCompleted(Business(i, 2.0));
        }

        tracker.Tick(30, 30);
        Assert.Equal(20, tracker.Snapshot(ProductionCycleSource.Business).TotalCompleted);

        tracker.Reset();

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);
        Assert.Equal(0, snapshot.TotalCompleted);
        Assert.Equal(0, snapshot.SampleCount);
        Assert.Equal(0d, snapshot.TasksPerMinute);
        Assert.False(snapshot.HasEnoughSamples);
    }

    [Fact]
    public void 复位后重新计时不应继承旧的时间基准()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(1000, 1000);

        tracker.Reset();
        tracker.Tick(0, 0);
        tracker.OnCycleCompleted(Business(0, 1.0));
        tracker.Tick(10, 10);

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 10 秒处于采样阶段，实时产能不应外推虚高
        Assert.True(snapshot.IsSampling);
        Assert.Equal(1, snapshot.CompletedInShortWindow);
        Assert.Equal(0d, snapshot.TasksPerMinute);
        // 累计平均产能：1 件 * 60 / 10 秒 = 6 件/分
        Assert.Equal(6d, snapshot.CumulativeTasksPerMinute, 3);
    }

    // ── 直线图 ──────────────────────────────────────────────────────

    [Fact]
    public void 直方图在极端值下不抛异常()
    {
        var histogram = new ProductionHistogram();

        histogram.Add(0);
        histogram.Add(-1);
        histogram.Add(double.NaN);
        histogram.Add(double.PositiveInfinity);

        Assert.Equal(0, histogram.Count);

        // 极小与极大值应能正常记录且不越界。
        histogram.Add(0.001);
        histogram.Add(100000);
        Assert.Equal(2, histogram.Count);

        Assert.True(histogram.Percentile(0.5) > 0);
    }

    // ── 采样边界与窗口滑出 ──────────────────────────────────────────

    [Theory]
    [InlineData(10)]
    [InlineData(30)]
    [InlineData(59)]
    public void 运行不足六十秒时一律处于采样阶段且实时产能为零(int elapsedSeconds)
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 4, registeredRobots: 4);

        // 每 5 秒完成 1 件，保证窗口内确实有产出（否则测不出"有数据但不外推"这条约束）。
        var completed = 0;
        for (var sec = 1; sec <= elapsedSeconds; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 4, registeredRobots: 4);
            if (sec % 5 == 0)
            {
                tracker.OnCycleCompleted(Business(sec, 20.0));
                completed++;
            }
        }

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        Assert.True(snapshot.IsSampling, $"{elapsedSeconds} 秒时应处于采样阶段");
        Assert.Equal(0d, snapshot.TasksPerMinute);

        // 窗口内确实有件数，只是不外推——证明"零产能"不是因为没数据。
        Assert.Equal(completed, snapshot.CompletedInShortWindow);
        Assert.True(completed > 0, "用例前提：窗口内应有完成件");

        // 累计平均产能不受采样阶段影响，始终可算。
        Assert.True(snapshot.CumulativeTasksPerMinute > 0);
    }

    [Fact]
    public void 恰好六十秒时退出采样阶段并按固定窗口计算实时产能()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 4, registeredRobots: 4);

        // 第 1..60 秒每秒 1 件，共 60 件。
        for (var sec = 1; sec <= 60; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 4, registeredRobots: 4);
            tracker.OnCycleCompleted(Business(sec, 20.0));
        }

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        Assert.False(snapshot.IsSampling, "满 60 秒后应退出采样阶段");

        // 60 秒窗口内 60 件 → 60 件/分（1 件/秒）。
        Assert.Equal(60, snapshot.CompletedInShortWindow);
        Assert.Equal(60d, snapshot.TasksPerMinute, 3);

        // 累计平均同口径：60 件 × 60 / 60 秒 = 60 件/分。
        Assert.Equal(60d, snapshot.CumulativeTasksPerMinute, 3);
    }

    [Fact]
    public void 连续运行后旧任务滑出窗口实时产能随之下降至零()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 4, registeredRobots: 4);

        // 第 1..60 秒：每秒 1 件，共 60 件。
        for (var sec = 1; sec <= 60; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 4, registeredRobots: 4);
            tracker.OnCycleCompleted(Business(sec, 20.0));
        }

        Assert.Equal(60d, tracker.Snapshot(ProductionCycleSource.Business).TasksPerMinute, 3);

        // 之后 60 秒完全没有新任务完成：时间推进到第 120 秒。
        for (var sec = 61; sec <= 120; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 4, registeredRobots: 4);
        }

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 实时产能必须降为 0（旧任务全部滑出窗口）。
        Assert.Equal(0, snapshot.CompletedInShortWindow);
        Assert.Equal(0d, snapshot.TasksPerMinute);

        // 但累计完成数不受窗口影响，仍是 60 件。
        Assert.Equal(60, snapshot.TotalCompleted);

        // 累计平均产能按 120 秒摊薄：60 × 60 / 120 = 30 件/分。
        Assert.Equal(30d, snapshot.CumulativeTasksPerMinute, 3);

        // 周期样本也必须随窗口滑出（不能拿历史样本冒充近期周期）。
        Assert.Equal(0, snapshot.WindowSampleCount);
        Assert.False(snapshot.HasEnoughWindowSamples);
    }

    // ── 机器人动态增删与停启 ────────────────────────────────────────

    [Fact]
    public void 机器人停止期间不计入投入时间重启后继续累计()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 2, registeredRobots: 2);

        // 第 1..20 秒：2 台全跑。
        for (var sec = 1; sec <= 20; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 2, registeredRobots: 2);
        }

        // 第 21..40 秒：其中 1 台停止（active=1，registered 仍为 2）。
        for (var sec = 21; sec <= 40; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 1, registeredRobots: 2);
        }

        var afterStop = tracker.Snapshot(ProductionCycleSource.Business);

        // 20 秒 × 2 台 + 20 秒 × 1 台 = 60 台·秒。
        Assert.Equal(60d, afterStop.TotalRobotSeconds, 1);
        Assert.Equal(1, afterStop.ActiveRobotCount);
        Assert.Equal(2, afterStop.RegisteredRobotCount);

        // 第 41..60 秒：停掉的那台重新启动，恢复 2 台。
        for (var sec = 41; sec <= 60; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 2, registeredRobots: 2);
        }

        var afterRestart = tracker.Snapshot(ProductionCycleSource.Business);

        // 再累计 20 秒 × 2 台 = 40 台·秒，总计 100 台·秒。
        Assert.Equal(100d, afterRestart.TotalRobotSeconds, 1);
        Assert.Equal(2, afterRestart.ActiveRobotCount);
    }

    [Fact]
    public void 机器人删除后其历史投入时间不得丢失()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 4, registeredRobots: 4);

        // 第 1..30 秒：4 台全跑 → 120 台·秒。
        for (var sec = 1; sec <= 30; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 4, registeredRobots: 4);
        }

        // 删除 2 台：注册数从 4 减到 2，活跃数从 4 减到 2。
        for (var sec = 31; sec <= 60; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 2, registeredRobots: 2);
        }

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 30×4 + 30×2 = 180 台·秒：已删除的 2 台在前 30 秒的投入必须保留，
        // 不能因为"它们不在了"就把这段历史抹掉。
        Assert.Equal(180d, snapshot.TotalRobotSeconds, 1);
        Assert.Equal(2, snapshot.RegisteredRobotCount);

        // 窗口内投入时间同样要保留：最近 60 秒内 30×4 + 30×2 = 180。
        Assert.Equal(180d, snapshot.WindowRobotSeconds, 1);
    }

    [Fact]
    public void 单机平均产能在机器人数量变化时按投入时间加权而非台数平均()
    {
        var tracker = new ProductionTracker();
        tracker.Tick(0, 0, activeRobots: 2, registeredRobots: 2);

        // 第 1..60 秒：2 台车跑满全程 → 120 台·秒。
        for (var sec = 1; sec <= 60; sec++)
        {
            tracker.Tick(sec, sec, activeRobots: 2, registeredRobots: 2);
        }

        // 窗口内完成 6 件。
        for (var i = 0; i < 6; i++)
        {
            tracker.OnCycleCompleted(Business(50, 10.0));
        }

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 全队实时产能 = 6 件/分；单机 = 6 × 60 / 120 = 3.0 件/分/台。
        Assert.Equal(6d, snapshot.TasksPerMinute, 3);
        Assert.Equal(3d, snapshot.PerRobotTasksPerMinute, 3);

        // 若错误地按"当前台数"做分母（6×60/2/60），会得到 3.0 但语义完全不同；
        // 这里用"中途减半"场景区分两种算法。
        var tracker2 = new ProductionTracker();
        tracker2.Tick(0, 0, activeRobots: 4, registeredRobots: 4);
        for (var sec = 1; sec <= 30; sec++)
        {
            tracker2.Tick(sec, sec, activeRobots: 4, registeredRobots: 4);
        }

        for (var sec = 31; sec <= 60; sec++)
        {
            tracker2.Tick(sec, sec, activeRobots: 1, registeredRobots: 1);
        }

        for (var i = 0; i < 6; i++)
        {
            tracker2.OnCycleCompleted(Business(50, 10.0));
        }

        var snapshot2 = tracker2.Snapshot(ProductionCycleSource.Business);

        // 投入时间 = 30×4 + 30×1 = 150 台·秒，单机 = 6×60/150 = 2.4。
        // 若按"当前 1 台"平均会得到 6.0，差异显著——本断言即为此设。
        Assert.Equal(150d, snapshot2.WindowRobotSeconds, 1);
        Assert.Equal(2.4d, snapshot2.PerRobotTasksPerMinute, 3);
    }
}
