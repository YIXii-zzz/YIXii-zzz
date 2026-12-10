namespace Rcs.Core.Production;

/// <summary>
/// 按仿真秒分桶的滑动窗口计数器。
/// <para>
/// <b>为什么不用 <c>Queue&lt;double&gt;</c> 存全部时刻：</b>产能窗口需要随时读出
/// 「最近 N 秒完成了几件」，若把每个完成时刻都存进队列，内存随时间线性增长，
/// 且每次求和都是 O(件数)。1 秒一个桶后，写入退化为数组下标自增（O(1)），
/// 求和固定为 O(桶数)，内存完全恒定。
/// </para>
/// <para>
/// <b>为什么桶身份要带编号而不是直接覆盖：</b>环形数组会被复用，
/// 若只按下标存储，600 秒前的旧值会在回绕后被误当成新值。每个桶记住自己
/// 属于哪一秒，求和时只累加落在窗口内的桶，过期桶自然被排除。
/// </para>
/// <para>
/// <b>线程约束：</b>本类不是线程安全的，由 <see cref="ProductionTracker"/> 用锁统一保护。
/// </para>
/// </summary>
public sealed class WindowedTally
{
    /// <summary>每个桶记的是哪一秒（-1 表示空桶）。</summary>
    private readonly long[] _bucketSeconds;

    /// <summary>该秒内的业务单据完成数。</summary>
    private readonly int[] _businessCount;

    /// <summary>该秒内的仿真循环完成数。</summary>
    private readonly int[] _simulatedCount;

    /// <summary>该秒内完成的周期耗时之和（秒）。</summary>
    private readonly double[] _durationSum;

    /// <summary>该秒内所有有效参与运行的机器人累计投入时间之和（机器人·秒）。</summary>
    private readonly double[] _robotSeconds;

    /// <summary>窗口长度（秒），等于桶数。</summary>
    public int CapacitySeconds { get; }

    /// <summary>
    /// 创建窗口计数器。
    /// </summary>
    /// <param name="capacitySeconds">窗口长度（秒）；必须为正。默认 600 秒 = 10 分钟。</param>
    public WindowedTally(int capacitySeconds = 600)
    {
        if (capacitySeconds <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(capacitySeconds), capacitySeconds, "窗口长度必须为正。");
        }

        CapacitySeconds = capacitySeconds;
        _bucketSeconds = new long[capacitySeconds];
        _businessCount = new int[capacitySeconds];
        _simulatedCount = new int[capacitySeconds];
        _durationSum = new double[capacitySeconds];
        _robotSeconds = new double[capacitySeconds];

        Array.Fill(_bucketSeconds, -1L);
    }

    private int EnsureSlot(long second, ref long newestSecond)
    {
        if (second > newestSecond)
        {
            newestSecond = second;
        }

        if (newestSecond - second >= CapacitySeconds)
        {
            return -1;
        }

        var slot = (int)(second % CapacitySeconds);
        if (_bucketSeconds[slot] != second)
        {
            _bucketSeconds[slot] = second;
            _businessCount[slot] = 0;
            _simulatedCount[slot] = 0;
            _durationSum[slot] = 0;
            _robotSeconds[slot] = 0;
        }

        return slot;
    }

    /// <summary>
    /// 记录一次产出。超出窗口的过期事件会被忽略（窗口只保留最近 N 秒）。
    /// </summary>
    /// <param name="simSeconds">完成时刻（仿真秒）。</param>
    /// <param name="source">口径来源。</param>
    /// <param name="durationSeconds">该次产出耗时（秒）。</param>
    /// <param name="newestSecond">当前已见过的最新秒（由调用方维护，避免本类重复扫描）。</param>
    public void Add(double simSeconds, ProductionCycleSource source, double durationSeconds, ref long newestSecond)
    {
        var second = (long)Math.Floor(simSeconds);
        if (second < 0)
        {
            second = 0;
        }

        var slot = EnsureSlot(second, ref newestSecond);
        if (slot < 0)
        {
            return;
        }

        if (source == ProductionCycleSource.Business)
        {
            _businessCount[slot]++;
        }
        else
        {
            _simulatedCount[slot]++;
        }

        if (durationSeconds > 0)
        {
            _durationSum[slot] += durationSeconds;
        }
    }

    /// <summary>
    /// 累加某仿真步内有效运行机器人的投入时间（机器人·秒）。
    /// </summary>
    /// <param name="simSeconds">当前仿真秒。</param>
    /// <param name="robotSeconds">本次推进产生的机器人投入秒数（活跃车数 × dt）。</param>
    /// <param name="newestSecond">最新秒引用。</param>
    public void AddRobotTime(double simSeconds, double robotSeconds, ref long newestSecond)
    {
        if (robotSeconds <= 0)
        {
            return;
        }

        var second = (long)Math.Floor(simSeconds);
        if (second < 0)
        {
            second = 0;
        }

        var slot = EnsureSlot(second, ref newestSecond);
        if (slot >= 0)
        {
            _robotSeconds[slot] += robotSeconds;
        }
    }

    /// <summary>
    /// 统计窗口内的合计值。
    /// </summary>
    /// <param name="newestSecond">当前最新秒。</param>
    /// <param name="windowSeconds">
    /// 只统计最近这么多秒；null 表示整个容量窗口。传入值大于容量时按容量截断。
    /// </param>
    /// <returns>业务完成数、仿真完成数、耗时之和（秒）、累计有效机器人投入时间（机器人·秒）。</returns>
    public (int Business, int Simulated, double DurationSum, double RobotSeconds) Sum(long newestSecond, int? windowSeconds = null)
    {
        var business = 0;
        var simulated = 0;
        var duration = 0d;
        var robotSeconds = 0d;

        var effective = windowSeconds is { } requested
            ? Math.Clamp(requested, 1, CapacitySeconds)
            : CapacitySeconds;

        var oldest = newestSecond - effective + 1;

        for (var slot = 0; slot < CapacitySeconds; slot++)
        {
            var second = _bucketSeconds[slot];
            if (second < oldest || second > newestSecond)
            {
                continue;
            }

            business += _businessCount[slot];
            simulated += _simulatedCount[slot];
            duration += _durationSum[slot];
            robotSeconds += _robotSeconds[slot];
        }

        return (business, simulated, duration, robotSeconds);
    }

    /// <summary>清空全部桶并把窗口时间基准归零。</summary>
    public void Clear(ref long newestSecond)
    {
        Array.Fill(_bucketSeconds, -1L);
        Array.Clear(_businessCount);
        Array.Clear(_simulatedCount);
        Array.Clear(_durationSum);
        Array.Clear(_robotSeconds);
        newestSecond = 0;
    }
}
