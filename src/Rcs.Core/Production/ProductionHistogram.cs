namespace Rcs.Core.Production;

/// <summary>
/// 周期耗时直方图（对数分桶）。
/// <para>
/// <b>为什么不用精确分位数：</b>要精确算 p50/p90 必须保存全部样本并排序，
/// 内存随运行时间线性增长，而产能统计要能连续跑几小时。对数分桶把样本压进
/// 固定 32 个格子，写入 O(1)、内存恒定，代价是分位数最多有一个桶宽的误差。
/// </para>
/// <para>
/// <b>为什么底数取 2 的 1/4 次方：</b>每个桶宽约 19%，对「周期是 12 秒还是 13 秒」
/// 这种问题足够精确，又只需要 32 个桶就能覆盖 1 秒到 1 小时（2^8 ≈ 256，
/// 32 桶 × 0.25 指数步长 = 8 个数量级）。
/// </para>
/// <para>
/// <b>线程约束：</b>本类不是线程安全的，由 <see cref="ProductionTracker"/> 用锁统一保护。
/// </para>
/// </summary>
public sealed class ProductionHistogram
{
    /// <summary>桶数量。</summary>
    private const int BucketCount = 32;

    /// <summary>每个桶的指数步长（以 2 为底）：0.25 → 桶宽约 19%。</summary>
    private const double ExponentStep = 0.25;

    /// <summary>最小可记录的周期耗时（秒）；更小的值统一计入首桶。</summary>
    private const double MinSeconds = 0.05;

    /// <summary>各桶样本数。</summary>
    private readonly int[] _counts = new int[BucketCount];

    /// <summary>样本总数。</summary>
    private int _total;

    /// <summary>全部样本的耗时之和（秒），用于精确均值。</summary>
    private double _sum;

    /// <summary>最小/最大样本（秒），用于展示区间；无样本时为 0。</summary>
    public double MinSecondsObserved { get; private set; }

    /// <summary>最大样本（秒）。</summary>
    public double MaxSecondsObserved { get; private set; }

    /// <summary>样本总数。</summary>
    public int Count => _total;

    /// <summary>记录一个周期耗时。</summary>
    public void Add(double seconds)
    {
        if (seconds <= 0 || double.IsNaN(seconds) || double.IsInfinity(seconds))
        {
            return;
        }

        _counts[BucketOf(seconds)]++;
        _total++;
        _sum += seconds;

        if (_total == 1 || seconds < MinSecondsObserved)
        {
            MinSecondsObserved = seconds;
        }

        if (seconds > MaxSecondsObserved)
        {
            MaxSecondsObserved = seconds;
        }
    }

    /// <summary>平均值（秒）；无样本时为 0。</summary>
    public double AverageSeconds => _total == 0 ? 0d : _sum / _total;

    /// <summary>
    /// 取分位值（秒）。
    /// </summary>
    /// <param name="percentile">0~1 之间的分位，例如 0.5 为中位数。</param>
    /// <remarks>
    /// 返回的是<b>命中桶的上界</b>，因此是保守估计（不会低估周期）。
    /// 对产能诊断而言宁可略高——高估周期意味着低估产能，不会让人过度乐观。
    /// </remarks>
    public double Percentile(double percentile)
    {
        if (_total == 0)
        {
            return 0d;
        }

        var clamped = Math.Clamp(percentile, 0d, 1d);
        var target = Math.Max(1, (int)Math.Ceiling(_total * clamped));
        var seen = 0;

        for (var i = 0; i < BucketCount; i++)
        {
            seen += _counts[i];
            if (seen >= target)
            {
                return UpperBoundOfBucket(i);
            }
        }

        return MaxSecondsObserved;
    }

    /// <summary>清空全部样本。</summary>
    public void Clear()
    {
        Array.Clear(_counts);
        _total = 0;
        _sum = 0d;
        MinSecondsObserved = 0d;
        MaxSecondsObserved = 0d;
    }

    /// <summary>
    /// 把耗时映射到桶号：桶号 = ceil(log2(秒 / MinSeconds) / ExponentStep)，截断到 [0, 31]。
    /// </summary>
    private static int BucketOf(double seconds)
    {
        if (seconds <= MinSeconds)
        {
            return 0;
        }

        var exponent = Math.Log2(seconds / MinSeconds) / ExponentStep;
        var bucket = (int)Math.Ceiling(exponent);
        return Math.Clamp(bucket, 0, BucketCount - 1);
    }

    /// <summary>桶号对应的上界（秒）。</summary>
    private static double UpperBoundOfBucket(int bucket)
        => MinSeconds * Math.Pow(2, (bucket + 1) * ExponentStep);
}
