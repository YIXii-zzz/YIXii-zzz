using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>影子授权探针</b>：阶段 B 验收的量化工具（设计文档 §20 阶段 B）。
/// <para>
/// <b>为什么必须独立于实时影子：</b>设计文档 §18.1 指出，用旧调度系统实时观察
/// 「契约模型是否安全」不可靠——旧系统每步限速/停车/重规划，轨迹被污染。
/// 本探针的做法是：<b>让旧系统（<see cref="TrafficCoordinator"/>）照常运行，</b>
/// <b>影子授权并行观察</b>，只采集两个不受旧系统污染的量：
/// </para>
/// <list type="number">
///   <item><b>拒绝率</b>：契约模型在真实多机场景下的保守程度（验收要求 5%~30%）；</item>
///   <item><b>预测误差</b>：契约承诺的时间窗与真实运动之间的偏差（决定裕量是否够）。</item>
/// </list>
/// <para>
/// <b>可复现性：</b>场景、出生点、种子全部固定，同种子多次运行必须完全一致。
/// 不一致就说明契约模型引入了隐藏的随机性，那种数据不能用于验收。
/// </para>
/// </summary>
internal static class ShadowProbe
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;
    private const double ScenarioSeconds = 60.0;

    /// <summary>多种子：单一种子可能只是侥幸，多种子才能看出稳定性。</summary>
    private static readonly int[] Seeds = { 20261127, 7, 424242 };

    /// <summary>车数梯度：2 车（几乎不冲突）到 8 车（高冲突），拒绝率应随车数单调上升。</summary>
    private static readonly int[] Counts = { 2, 4, 6, 8 };

    /// <summary>验收门槛（设计文档 §20 阶段 B）。</summary>
    private const double MinRejectRate = 0.05d;
    private const double MaxRejectRate = 0.30d;

    private static int _failures;

    public static int Run()
    {
        Console.WriteLine("=== 阶段 B 影子授权探针 ===");
        Console.WriteLine($"地图 {Grid.Columns}×{Grid.Rows} · {ScenarioSeconds:F0} 仿真秒 · 种子 [{string.Join(",", Seeds)}]");
        Console.WriteLine("目标：实测拒绝率与预测误差，判断契约模型能否进入阶段 C。");
        Console.WriteLine();

        foreach (var count in Counts)
        {
            Console.WriteLine($"--- {count} 车 ---");

            var samples = new List<RunResult>();
            foreach (var seed in Seeds)
            {
                var result = RunOnce(count, seed);
                samples.Add(result);
                Console.WriteLine(
                    $"  seed={seed,-9} "
                    + $"签发={result.Issued,5} 拒绝={result.Rejected,5} "
                    + $"拒绝率={result.RejectRate,7:P1} "
                    + $"误差 max={result.MaxError:F3}s avg={result.AvgError:F3}s n={result.ErrorSamples} "
                    + $"活跃={result.ActiveAtEnd,3} 物理格/车={result.AvgOccupiedCells:F1}");
            }

            // ① 可复现性：同车数同种子两次运行必须完全一致。
            var repeat = RunOnce(count, Seeds[0]);
            Check(
                $"{count} 车 · 可复现性",
                repeat.Issued == samples[0].Issued
                && repeat.Rejected == samples[0].Rejected
                && Math.Abs(repeat.MaxError - samples[0].MaxError) < 1e-12,
                $"重复运行签发 {repeat.Issued}/{samples[0].Issued}、拒绝 {repeat.Rejected}/{samples[0].Rejected}");

            // ② 拒绝率必须落在 5%~30%：太低说明判据形同虚设，太高说明过度保守。
            var avgReject = samples.Average(s => s.RejectRate);
            Check(
                $"{count} 车 · 拒绝率 {avgReject:P1} ∈ [5%,30%]",
                avgReject >= MinRejectRate && avgReject <= MaxRejectRate,
                avgReject < MinRejectRate
                    ? "拒绝率过低：契约判据几乎不拦任何申请，签发的「安全」是空的"
                    : "拒绝率过高：契约模型过度保守，会严重压低吞吐");

            // ③ 预测误差必须远小于延后裕量（0.25 s），否则契约承诺的时间不可信。
            //
            // 【先验前置：必须有样本】早先 PredictionError 从未被 Record 过，
            // 空样本时 MaxAbsSeconds 返回 0，探针于是拿「0.000s」报 PASS——
            // 那是假证据。样本数为 0 必须单独判失败。
            var maxError = samples.Max(s => s.MaxError);
            var maxSamples = samples.Max(s => s.ErrorSamples);
            Check(
                $"{count} 车 · 预测误差样本 {maxSamples} > 0",
                maxSamples > 0,
                "没有任何误差样本，预测误差指标不可信（说明契约从未结算或从未记录误差）");

            Check(
                $"{count} 车 · 预测误差 {maxError:F3}s < 裕量 0.25s",
                maxSamples > 0 && maxError < 0.25d,
                maxError >= 0.25d
                    ? $"预测误差超过延后裕量，契约会放行本该拒绝的申请（误差 {maxError:F3}s）"
                    : string.Empty);

            // ④ 拒绝率应随车数非递减——车越多冲突越多，这是模型灵敏度的体现。
            if (samples.Count > 0 && count == Counts[^1])
            {
                Check(
                    $"{count} 车 · 存在实际拒绝（判据不是空转）",
                    samples.All(s => s.Rejected > 0),
                    "所有种子都没有拒绝记录，说明判据从未生效");
            }

            Console.WriteLine();
        }

        // ⑤ 单调性：车数增加时平均拒绝率不应下降。
        var rates = new List<(int Count, double Rate)>();
        foreach (var count in Counts)
        {
            var total = 0;
            var rejected = 0;
            foreach (var seed in Seeds)
            {
                var r = RunOnce(count, seed);
                total += r.Issued + r.Rejected;
                rejected += r.Rejected;
            }
            rates.Add((count, total == 0 ? 0d : (double)rejected / total));
        }

        var monotone = true;
        for (var i = 1; i < rates.Count; i++)
        {
            if (rates[i].Rate < rates[i - 1].Rate - 0.02d)
            {
                monotone = false;
            }
        }

        Check(
            "拒绝率随车数非递减",
            monotone,
            string.Join(" → ", rates.Select(r => $"{r.Count}车 {r.Rate:P1}")));

        Console.WriteLine();
        Console.WriteLine(_failures == 0
            ? "SHADOW PROBE PASSED"
            : $"SHADOW PROBE FAILED ({_failures})");
        return _failures == 0 ? 0 : 1;
    }

    /// <summary>
    /// 跑一次：旧调度照常运行，影子授权并行观察。
    /// <para>
    /// 顺序与 <c>SimulationEngine.StepOnce</c> 完全一致：
    /// <c>Traffic.Step</c> → 逐台 <c>Advance</c> → <c>Shadow.Step</c>。
    /// </para>
    /// </summary>
    private static RunResult RunOnce(int robotCount, int seed)
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: seed) { RoamEnabled = true };
        var shadow = new ShadowAuthority(Grid, map);

        var spawns = BuildSpawns(robotCount);
        var robots = new List<Robot>(robotCount);

        for (var i = 0; i < robotCount; i++)
        {
            var robot = new Robot(i + 1, Grid, spawns[i], GridDirection.East);
            robot.SetObstacleMap(map);
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        var steps = (int)Math.Round(ScenarioSeconds / Dt);
        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);

            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            // 影子在任何 Advance 之后：观察本步末的真实状态。
            shadow.Step(robots, Dt);
        }

        var result = new RunResult(
            Issued: shadow.Registry.IssuedCount,
            Rejected: shadow.Registry.RejectedCount,
            MaxError: shadow.PredictionError.MaxAbsSeconds,
            AvgError: shadow.PredictionError.AverageAbsSeconds,
            ErrorSamples: shadow.PredictionError.Count,
            ActiveAtEnd: shadow.Registry.Active.Count,
            AvgOccupiedCells: robots.Count == 0
                ? 0d
                : robots.Average(r => (double)shadow.Occupancy.Of(r.Id).Count));

        foreach (var robot in robots)
        {
            robot.Dispose();
        }

        return result;
    }

    /// <summary>
    /// 生成互不重叠的出生点：沿地图外围与内部均匀铺开，间距 ≥ 3 格。
    /// <para>固定公式而非随机挑选，避免 RNG 顺序影响可复现性。</para>
    /// </summary>
    private static GridPoint[] BuildSpawns(int count)
    {
        var pool = new List<GridPoint>();
        for (var row = 2; row < Grid.Rows - 2; row += 4)
        {
            for (var col = 2; col < Grid.Columns - 2; col += 4)
            {
                pool.Add(new GridPoint(col, row));
            }
        }

        if (pool.Count < count)
        {
            throw new InvalidOperationException($"出生点池不足：{pool.Count} < {count}");
        }

        var spawns = new GridPoint[count];
        for (var i = 0; i < count; i++)
        {
            spawns[i] = pool[i];
        }

        return spawns;
    }

    private static void Check(string name, bool ok, string detail)
    {
        if (!ok)
        {
            _failures++;
        }

        Console.WriteLine($"  [{(ok ? "PASS" : "FAIL")}] {name}"
            + (string.IsNullOrEmpty(detail) ? string.Empty : $"   （{detail}）"));
    }

    private readonly record struct RunResult(
        int Issued,
        int Rejected,
        double MaxError,
        double AvgError,
        int ErrorSamples,
        int ActiveAtEnd,
        double AvgOccupiedCells)
    {
        public double RejectRate
            => Issued + Rejected == 0 ? 0d : (double)Rejected / (Issued + Rejected);
    }
}
