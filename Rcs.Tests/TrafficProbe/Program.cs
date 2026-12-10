using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 交通调度效率基线探针：用固定场景 + 固定种子跑固定时长，输出可横向比对的指标。
/// <para>
/// <b>存在的理由：</b>「效率较低」是主观判断。没有基线数字就无法证明任何重构是改善，
/// 也无法发现「这处改好了、那处变差了」的相互抵消。因此每个阶段都跑同一个场景，
/// 用同一批指标对比，并把结果留档在 artifacts/ 下。
/// </para>
/// <para>
/// <b>为什么不用真实时间做种子？</b>那样每次结果都不同，无法比对。
/// 场景、机器人初始位姿、随机种子全部固定，同种子两次运行的差异必须为 0。
/// </para>
/// </summary>
internal static class Program
{
    /// <summary>30×30 默认地图，与单测和 UI 一致。</summary>
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>标准场景时长（仿真秒）。60 秒足以让 8 车各跑完若干任务。</summary>
    private const double ScenarioSeconds = 60.0;

    /// <summary>标准场景车数。</summary>
    private const int RobotCount = 8;

    /// <summary>固定种子：任何改动后都跑同一场，结果才可比。</summary>
    private const int Seed = 20261127;

    private static int Main(string[] args)
    {
        // 临时诊断入口：只在显式传 diagnose-seg 时跑，不影响常规探针。
        if (args.Length > 0 && args[0] == "diagnose-seg")
        {
            SegmentDiag.Run();
            return 0;
        }

        // 阶段 A 前置离线验证（设计文档 v2 §23）：零风险，不改生产代码。
        if (args.Length > 0 && args[0] == "feasibility")
        {
            FeasibilityProbe.Run();
            return 0;
        }

        // 阶段 B 验收：影子授权的拒绝率与预测误差（设计文档 §20 阶段 B）。
        if (args.Length > 0 && args[0] == "shadow")
        {
            return ShadowProbe.Run();
        }

        // 阶段 B 支柱一：离线轨迹重放（设计文档 §18.2）——消除旧系统观测污染的唯一正解。
        if (args.Length > 0 && args[0] == "replay")
        {
            return ReplayProbe.Run();
        }

        if (args.Length > 0 && args[0] == "replay-diag")
        {
            ReplayDiag.Run();
            return 0;
        }

        // 契约长度对照实验：MaxContractSeconds 3.0s vs 1.5s（只做对照，不改默认值）。
        if (args.Length > 0 && args[0] == "contract-length")
        {
            return ContractLengthExperiment.Run();
        }

        if (args.Length > 0 && args[0] == "chain-diag")
        {
            ChainDiag.Run();
            return 0;
        }

        // 阶段 C：契约链续签对照（单契约基线 vs 续签 vs 旧 Traffic）。
        if (args.Length > 0 && args[0] == "chain")
        {
            return ChainProbe.Run();
        }

        // 几何安全专项诊断：车体重叠根因（真实碰撞 vs 统计误差）。
        if (args.Length > 0 && args[0] == "geom-diag")
        {
            return GeomDiag.Run();
        }

        // 连续性诊断：同向多段走走停停 & 过度保守停车重规划。
        if (args.Length > 0 && args[0] == "continuity-diag")
        {
            return ContinuityDiag.Run();
        }

        // 单车契约生命周期追踪：回答「为何契约列表为空仍在行驶」。
        if (args.Length > 0 && args[0] == "lease-trace")
        {
            return LeaseTrace.Run();
        }

        // 最小区分实验：断链后车为何仍在走（授权门控 vs 结算滞后）。
        if (args.Length > 0 && args[0] == "gate-probe")
        {
            return GateProbe.Run();
        }

        // 交通拥堵形态与根因量化对比分析。
        if (args.Length > 0 && args[0] == "congestion-analysis")
        {
            return CongestionProbe.Run();
        }

        // 路径规划异常转弯（阶梯状折线 / 狗腿形绕行）专项诊断。
        if (args.Length > 0 && args[0] == "path-diag")
        {
            return PathDiag.Run();
        }

        if (args.Length > 0 && args[0] == "gate-diag")
        {
            GateDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "stop-diag")
        {
            StopDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "seg-diag")
        {
            SegDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "tw-diag")
        {
            TimeWindowDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "junction-diag")
        {
            JunctionDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "conflict-diag")
        {
            ConflictDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "dyn-diag")
        {
            DynDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "cross90")
        {
            Cross90Diag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "cycle3")
        {
            Cycle3Diag.Run();
            return 0;
        }

        // 对向错车 / 同向跟车机制行为诊断。
        if (args.Length > 0 && args[0] == "onfollow")
        {
            OncomingFollowDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "ontrace")
        {
            OncomingTrace.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "ws-diag")
        {
            WorkstationSpawnDiag.Run();
            return 0;
        }

        // 工作台出生格的可旋转性逐格体检（添加机器人报「无空闲工作台」的根因）。
        if (args.Length > 0 && args[0] == "ws-spawn-diag")
        {
            WsSpawnDiag.Run();
            return 0;
        }

        // 真实运行中复算 PickSpawnCell 四道判据，定位是哪一条判死工作台。
        if (args.Length > 0 && args[0] == "ws-block-diag")
        {
            WsSpawnBlockDiag.Run(
                args.Length > 1 ? int.Parse(args[1]) : 120,
                args.Length > 2 ? int.Parse(args[2]) : 16,
                args.Length > 3 ? int.Parse(args[3]) : 7);
            return 0;
        }

        // 两车同时进入同一格的几何真相（十字交汇 / 相向直行）。
        if (args.Length > 0 && args[0] == "same-cell-diag")
        {
            SameCellDiag.Run();
            return 0;
        }

        // 车体重叠（互相碾压）诊断：生产配置下多车漫游中逐步核验车体相交。
        if (args.Length > 0 && args[0] == "overlap-diag")
        {
            OverlapDiag.Run(
                args.Length > 1 ? int.Parse(args[1]) : 120,
                args.Length > 2 ? int.Parse(args[2]) : 16,
                args.Length > 3 ? int.Parse(args[3]) : 7);
            return 0;
        }

        // 判据口径核对：IsClear 与 Distance 在真实相交位姿下是否一致。
        if (args.Length > 0 && args[0] == "guard-probe")
        {
            GuardProbeDiag.Run();
            return 0;
        }

        // 工作台出口 → 货架的真实路径形态（单向流开/关对比）。
        if (args.Length > 0 && args[0] == "flow-diag")
        {
            PathShapeDiag.Run();
            return 0;
        }

        // UI 等价场景诊断：36×24 货架仓 + 单向流 + 五阶段工作流。
        // 用法：ui-diag [秒数] [车数] [种子] [oneway:0|1]
        if (args.Length > 0 && args[0] == "ui-diag")
        {
            var seconds = args.Length > 1 && int.TryParse(args[1], out var s) ? s : 120;
            var count = args.Length > 2 && int.TryParse(args[2], out var c) ? c : 2;
            var seed = args.Length > 3 && int.TryParse(args[3], out var sd) ? sd : 7;
            var oneWay = args.Length <= 4 || args[4] != "0";
            UiLikeDiag.Run(seconds, count, seed, oneWay);
            return 0;
        }

        // 回工作台路径诊断：确认回程是否与驶出格冲突。
        if (args.Length > 0 && args[0] == "return-diag")
        {
            ReturnPathDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "cap-diag")
        {
            CapDiag.Run();
            return 0;
        }

        if (args.Length > 0 && args[0] == "safe-diag")
        {
            SafeSpeedDiag.Run();
            return 0;
        }

        var runs = args.Length > 0 && int.TryParse(args[0], out var n) ? Math.Max(1, n) : 3;

        Console.WriteLine("=== 交通调度效率基线 ===");
        Console.WriteLine($"场景：{RobotCount} 车 · {Grid.Columns}×{Grid.Rows} 地图 · {ScenarioSeconds:F0} 仿真秒 · seed={Seed}");
        Console.WriteLine();

        var results = new List<TrafficMetrics>();
        for (var i = 0; i < runs; i++)
        {
            var metrics = RunScenario();
            results.Add(metrics);

            Console.WriteLine($"--- 第 {i + 1} 次 ---");
            Console.WriteLine(metrics.Summary());
            foreach (var line in metrics.PerRobotLines())
            {
                Console.WriteLine(line);
            }

            Console.WriteLine("  停让原因分布（占真实零速停让步）：");
            foreach (var line in metrics.ReasonLines())
            {
                Console.WriteLine(line);
            }

            Console.WriteLine("  零速但未被判阻塞的原因分布：");
            var idleShown = 0;
            foreach (var line in metrics.IdleReasons.Take(5))
            {
                Console.WriteLine($"    {line.Steps,6}  {line.Reason}");
                idleShown++;
            }

            if (idleShown == 0)
            {
                Console.WriteLine("    （无）");
            }

            Console.WriteLine();
            Console.WriteLine("  ── 段授权瓶颈拆解 ──");
            Console.WriteLine($"  等待 episode：{metrics.GrantWaitEpisodeSummary()}");
            Console.WriteLine("  等待归因（等谁）：");
            foreach (var line in metrics.GrantWaitLines())
            {
                Console.WriteLine(line);
            }

            Console.WriteLine("  授权失败原因（为什么授不下去）：");
            var denyShown = 0;
            foreach (var (reason, count) in metrics.GrantDenyReasons.Take(6))
            {
                Console.WriteLine($"    {count,6}  {reason}");
                denyShown++;
            }

            if (denyShown == 0)
            {
                Console.WriteLine("    （无拒绝）");
            }

            var grantWaitTotal = metrics.GrantWaitByBlocker.Sum(x => x.Steps);
            if (grantWaitTotal > 0)
            {
                // 关键判读：对方也在等 = 循环等待（永不自行解开）；对方白占路 = 路权空转。
                Console.WriteLine(
                    $"  阻挡者状态：自身也在等段授权 {metrics.GrantWaitBlockerAlsoWaiting}/{grantWaitTotal} "
                    + $"({metrics.GrantWaitBlockerAlsoWaiting * 100.0 / grantWaitTotal:F1}%)  "
                    + $"静止且未受压 {metrics.GrantWaitBlockerIdle}/{grantWaitTotal} "
                    + $"({metrics.GrantWaitBlockerIdle * 100.0 / grantWaitTotal:F1}%)");
            }

            Console.WriteLine();
        }

        // 可复现性校验：同种子多次运行必须完全一致，否则后续对比全部失去意义。
        var reproducible = results.All(r =>
            r.TotalSteps == results[0].TotalSteps
            && r.CompletedTasksTotal == results[0].CompletedTasksTotal
            && r.ReplanCount == results[0].ReplanCount
            && r.RetreatCount == results[0].RetreatCount
            && Math.Abs(r.FleetBlockedRatio - results[0].FleetBlockedRatio) < 1e-12);

        Console.WriteLine(reproducible
            ? $"[PASS] 可复现：{runs} 次运行结果完全一致"
            : $"[FAIL] 不可复现：{runs} 次运行结果不一致，后续对比无意义");

        if (!reproducible)
        {
            return 1;
        }

        Console.WriteLine();
        Console.WriteLine("=== 基线指标（后续阶段以此为对比基准）===");
        var baseline = results[0];
        Console.WriteLine($"  全队停车占比      {baseline.FleetBlockedRatio:P2}");
        Console.WriteLine($"  任务完成数        {baseline.CompletedTasksTotal}");
        Console.WriteLine($"  派发任务数        {baseline.DispatchedTasksTotal}");
        Console.WriteLine($"  平均任务时长      {baseline.AverageTaskSeconds:F2} s");
        Console.WriteLine($"  吞吐量            {baseline.ThroughputPerSecond:F4} 任务/秒");
        Console.WriteLine($"  重规划次数        {baseline.ReplanCount}");
        Console.WriteLine($"  让行后退次数      {baseline.RetreatCount}");
        Console.WriteLine($"  压障解卡次数      {baseline.RescueCount}");
        Console.WriteLine($"  仲裁次数          {baseline.ArbitrationCount}");
        Console.WriteLine($"  完成数标准差      {baseline.TaskCountStdDev:F3}");
        Console.WriteLine();
        Console.WriteLine("TRAFFIC PROBE DONE");
        return 0;
    }

    /// <summary>
    /// 跑一次标准场景：8 车按固定出生点铺开，全部启用随机漫游，
    /// 逐帧推进（交通裁决 → 逐台 Advance），与引擎的帧序完全一致。
    /// </summary>
    private static TrafficMetrics RunScenario()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: Seed) { RoamEnabled = true };

        // 出生点固定：沿地图四角与边中取 8 个互不重叠的可通行格，
        // 保证每次运行的初始条件相同。用固定数组而非随机挑选，避免 RNG 顺序影响。
        var spawns = new[]
        {
            new GridPoint(2, 2), new GridPoint(15, 2), new GridPoint(27, 2),
            new GridPoint(2, 15), new GridPoint(27, 15),
            new GridPoint(2, 27), new GridPoint(15, 27), new GridPoint(27, 27),
        };

        var robots = new List<Robot>(RobotCount);
        for (var i = 0; i < RobotCount; i++)
        {
            var start = spawns[i % spawns.Length];
            // 不显式指定寻路器：本探针要量的是<b>库层默认值</b>本身。
            // 早先在这里钉死几何 A*，于是探针量的一直不是生产默认路径，
            // 指标与真实待遇脱节（转弯、旋转扫掠停车都被系统性放大）。
            var robot = new Robot(i + 1, Grid, start, GridDirection.East);
            robot.SetObstacleMap(map);
            robots.Add(robot);

            traffic.Register(robot).RoamEnabled = true;
        }

        var steps = (int)Math.Round(ScenarioSeconds / Dt);
        for (var step = 0; step < steps; step++)
        {
            // 与 SimulationEngine.StepOnce 同一顺序：先协调裁决，再按编号升序推进。
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }
        }

        var metrics = traffic.Metrics;
        foreach (var robot in robots)
        {
            robot.Dispose();
        }

        return metrics;
    }
}
