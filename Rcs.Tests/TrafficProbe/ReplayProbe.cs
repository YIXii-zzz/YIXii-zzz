using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>离线重放探针</b>：阶段 B 支柱一（设计文档 §18.2）。
/// <para>
/// <b>为什么不能用实时影子（§18.1 的致命缺陷）：</b>影子模式下机器人的实际轨迹是
/// <b>被旧系统 <c>Evaluate</c> 限速/停车后的轨迹</b>。拿这种轨迹验证「新系统不施限速时
/// 会怎样」是循环论证：旧系统把车速压低了 → 碰撞没发生 → <c>TryIssue</c> 看起来都对；
/// 一旦移除旧系统，真实轨迹更快更激进，直接超出影子观测范围。
/// </para>
/// <para>
/// <b>本探针的做法（消除观测污染）：</b>让每台车<b>单独</b>跑完整场景（不挂任何交通
/// 协调，无任何限速/停车/重规划），录制它每步的真实位姿与当时会申请的契约。
/// 然后把这些<b>无干预轨迹</b>按时间轴叠在一起，离线逐时间点调用
/// <see cref="TrafficAuthority.TryIssue"/> 判定。
/// </para>
/// <para>
/// <b>核心问题（支柱一）：</b>若契约模型当时放行了，那两台车<b>真的</b>会同时压占同一格吗？
/// 只要存在一次「放行了且真会撞」，契约模型就不安全，不得进入阶段 C。
/// </para>
/// </summary>
internal static class ReplayProbe
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;
    private const double ScenarioSeconds = 40.0;

    private static readonly int[] Seeds = { 20261127, 7, 424242 };

    /// <summary>车数梯度：冲突密度递增。</summary>
    private static readonly int[] Counts = { 2, 4, 6, 8 };

    /// <summary>阶段 B 验收门槛（设计文档 §20）。</summary>
    private const double MinRejectRate = 0.05d;
    private const double MaxRejectRate = 0.30d;

    private static int _failures;

    /// <summary>拒绝原因分布（跨全部场景累加，用于定位保守来源）。</summary>
    private static readonly Dictionary<RejectReason, int> _reasonCounts = new();

    /// <summary>物理占用拒绝中，对方<b>没有任何契约</b>的次数。</summary>
    private static int _occNoContract;

    /// <summary>物理占用拒绝中，对方有契约但未覆盖该格的次数。</summary>
    private static int _occHasContract;

    public static int Run()
    {
        Console.WriteLine("=== 阶段 B 离线重放探针（支柱一）===");
        Console.WriteLine($"地图 {Grid.Columns}×{Grid.Rows} · {ScenarioSeconds:F0} 仿真秒 · 种子 [{string.Join(",", Seeds)}]");
        Console.WriteLine("轨迹无旧系统干预（每车单独跑），离线判定 TryIssue。");
        Console.WriteLine();

        foreach (var count in Counts)
        {
            Console.WriteLine($"--- {count} 车 ---");

            var samples = new List<ReplayResult>();
            foreach (var seed in Seeds)
            {
                var result = RunOnce(count, seed);
                samples.Add(result);
                Console.WriteLine(
                    $"  seed={seed,-9} "
                    + $"签发={result.Issued,4} 拒绝={result.Rejected,4} "
                    + $"拒绝率={result.RejectRate,7:P1} "
                    + $"真实冲突放行={result.MissedRisks,4} "
                    + $"契约格数={result.FootprintCells,5}");
            }

            // ① 可复现性：轨迹录制与判定都无随机性，同种子必须完全一致。
            var repeat = RunOnce(count, Seeds[0]);
            Check(
                $"{count} 车 · 可复现性",
                repeat.Issued == samples[0].Issued
                && repeat.Rejected == samples[0].Rejected
                && repeat.MissedRisks == samples[0].MissedRisks,
                $"重复运行 签发 {repeat.Issued}/{samples[0].Issued}、拒绝 {repeat.Rejected}/{samples[0].Rejected}");

            // ② 【支柱一核心】漏拒必须为 0。
            // 可证伪形式：不存在「TryIssue 放行 + 真实轨迹同格冲突」的组合。
            // 只要出现一次，契约模型就不安全，不得进入阶段 C。
            var missed = samples.Sum(s => s.MissedRisks);
            Check(
                $"{count} 车 · 漏拒 {missed} = 0",
                missed == 0,
                missed > 0
                    ? $"有 {missed} 次真实几何冲突被 TryIssue 放行——契约模型不安全"
                    : string.Empty);

            // ③ 判据必须真的在拦东西（否则「漏拒 0」是因为什么都没检查）。
            var totalRejects = samples.Sum(s => s.Rejected);
            Check(
                $"{count} 车 · 判据不是空转（拒绝总数 {totalRejects} > 0）",
                totalRejects > 0,
                "所有种子都没有拒绝记录，说明判据从未生效，漏拒 0 无意义");

            // ④ 拒绝率区间。
            var avgReject = samples.Average(s => s.RejectRate);
            Check(
                $"{count} 车 · 拒绝率 {avgReject:P1} ∈ [5%,30%]",
                avgReject >= MinRejectRate && avgReject <= MaxRejectRate,
                avgReject < MinRejectRate
                    ? "拒绝率过低：判据几乎不拦任何申请，签发的「安全」是空的"
                    : "拒绝率过高：契约模型过度保守，会严重压低吞吐");

            Console.WriteLine();
        }

        Console.WriteLine("=== 拒绝原因分布（定位保守来源）===");
        foreach (var (reason, count) in _reasonCounts.OrderByDescending(kv => kv.Value))
        {
            Console.WriteLine($"  {reason,-22} {count,6}");
        }

        Console.WriteLine($"  其中物理占用：对方无契约 {_occNoContract}、"
            + $"对方有契约但未覆盖 {_occHasContract}");

        Console.WriteLine();
        Console.WriteLine(_failures == 0
            ? "REPLAY PROBE PASSED"
            : $"REPLAY PROBE FAILED ({_failures})");
        return _failures == 0 ? 0 : 1;
    }

    /// <summary>
    /// 一次重放：先逐台<b>单独</b>录制无干预轨迹，再离线按时间轴对齐判定。
    /// </summary>
    private static ReplayResult RunOnce(int robotCount, int seed)
    {
        var map = GridObstacleMap.From(Grid);
        var spawns = BuildSpawns(robotCount);
        var steps = (int)Math.Round(ScenarioSeconds / Dt);

        // ── 阶段 1：逐台单独录制。每台车是一个完全独立的仿真世界，
        //            没有其他车、没有交通协调，因此轨迹是「理想执行」。──
        var tracks = new List<Frame[]>(robotCount);
        for (var i = 0; i < robotCount; i++)
        {
            tracks.Add(RecordSingle(map, i + 1, spawns[i], seed + (i * 7919), steps));
        }

        // ── 阶段 2：离线判定。沿途把已签发的契约登记到注册表，
        //            使 TryIssue 的时间窗判据有真实对手。──
        var registry = new ContractRegistry(Grid);
        var occupancy = new PhysicalOccupancy(Grid);
        var authority = new TrafficAuthority(Grid, map, registry, occupancy);

        var issued = 0;
        var rejected = 0;
        var missed = 0;
        var cells = 0;

        for (var step = 0; step < steps; step++)
        {
            // 每步先用全部车的真实位姿刷新物理占用（这是事实，不是预测）。
            for (var i = 0; i < robotCount; i++)
            {
                occupancy.Update(tracks[i][step]);
            }

            // 结算已完成契约。
            for (var i = 0; i < robotCount; i++)
            {
                registry.SettleCompleted(tracks[i][step]);
            }

            for (var i = 0; i < robotCount; i++)
            {
                var frame = tracks[i][step];
                if (frame.Contract is null)
                {
                    continue;
                }

                // 【去重语义：有活跃契约覆盖当前弧长就不申请】
                //
                // 早先用「已授权弧长领先当前弧长 > MinGrantAheadMeters」做去重，
                // 结果每步都申请。原因是契约切分规则 1 规定「拐角必然断开」，
                // 而现实路径几乎每 1~2 格就拐一次弯，于是契约长度常只有 0.55~1.1 m，
                // 永远小于 1.2 m 的阈值。这不是契约模型的缺陷，是去重条件和切分规则不匹配。
                //
                // 正确语义与设计文档的「契约链」一致：只要还有未完成的契约覆盖着
                // 当前位置，通行权就是连续的，不需要再申请；契约完成的那一刻才续签。
                //
                // 【必须传 frame.Id 而非数组下标 i】注册表用机器人编号（1 起）登记契约，
                // 传下标会让「车 1（下标 0）」永远查不到自己的契约而每步重复申请。
                if (HasCoveringContract(registry, frame.Id, frame.DistanceAlongMeters))
                {
                    continue;
                }

                var decision = authority.TryIssue(frame, frame.Contract, step * Dt);

                if (decision.Granted)
                {
                    issued++;
                    cells += frame.Contract.Cells.Count;
                }
                else
                {
                    rejected++;
                    _reasonCounts[decision.Reason] = _reasonCounts.GetValueOrDefault(decision.Reason) + 1;

                    // 【诊断：物理占用拒绝里，对方到底有没有契约】
                    // 这决定「WillVacateBefore」是判据缺陷还是场景限制。
                    if (decision.Reason == RejectReason.PhysicallyOccupied)
                    {
                        var holder = decision.BlockingRobotId;
                        var held = registry.OfRobot(holder);
                        if (held.Count == 0)
                        {
                            _occNoContract++;
                        }
                        else
                        {
                            _occHasContract++;
                        }
                    }
                }
            }

            // 【支柱一核心判定：签名的安全承诺】
            //
            // 设计文档 §18.2 的问法是「若签发，两车实际轨迹是否碰撞」。但只有
            // 「双方都持有覆盖该格的已签契约」才算契约模型的失职——若一方根本没有
            // 授权（阶段 B 影子模式不接管运动，这是常态），那不属于「签名不安全」，
            // 而是旧系统仍在指挥，本架构尚未生效。
            //
            // 判定：本步真实同格的两车里，若双方都存在一份「已签发、覆盖该格、
            // 且完成时刻未到」的契约，则签名放行了本应拒绝的冲突 → 漏拒。
            missed += CountSignedViolations(registry, tracks, robotCount, step, steps);
        }

        return new ReplayResult(issued, rejected, missed, cells);
    }

    /// <summary>
    /// 统计本步「双方都已授权却真实同格」的次数。
    /// <para>
    /// <b>为什么这才是漏拒的正确判据（实测修正）：</b>早先只要「他车经过本车契约内的格」
    /// 就记漏拒，但诊断样本显示本车早已离开该格（如本车在 (15,14)、他车后来到 (15,15)），
    /// 两车从未同时同格——那是先后经过，不是碰撞。更关键的是，那种判据把
    /// 「一方被拒绝、另一方放行」也记成漏拒，而拒绝本身正是契约模型在正常工作。
    /// </para>
    /// <para>
    /// 真正的安全违规必须是：<b>两台车都拿到了覆盖同一格的契约，然后真的同时到了那里</b>。
    /// 这在契约语义下不可能发生，除非时间窗预测失准或 <c>TryIssue</c> 有缺陷。
    /// </para>
    /// </summary>
    private static int CountSignedViolations(
        ContractRegistry registry, List<Frame[]> tracks, int robotCount, int step, int steps)
    {
        var violations = 0;

        for (var a = 0; a < robotCount; a++)
        {
            var cellA = tracks[a][step].Snapshot.CellOf(Grid.CellMeters);

            for (var b = a + 1; b < robotCount; b++)
            {
                var cellB = tracks[b][step].Snapshot.CellOf(Grid.CellMeters);
                if (cellA != cellB)
                {
                    continue;
                }

                // 真实同格：双方是否都持有一份覆盖该格、尚未完成的契约？
                if (HoldsContractFor(registry, tracks[a][step].Id, cellA)
                    && HoldsContractFor(registry, tracks[b][step].Id, cellB))
                {
                    violations++;
                    if (violations <= 3)
                    {
                        Console.WriteLine(
                            $"    [漏拒样本] step={step} "
                            + $"车{tracks[a][step].Id} 与 车{tracks[b][step].Id} "
                            + $"同时同格 ({cellA.Column},{cellA.Row})，且双方契约均覆盖该格");
                    }
                }
            }
        }

        return violations;
    }

    /// <summary>该车是否持有覆盖指定格、且尚未走完的契约。</summary>
    private static bool HoldsContractFor(ContractRegistry registry, int robotId, GridPoint cell)
    {
        foreach (var active in registry.OfRobot(robotId))
        {
            if (active.Contract.Cells.Contains(cell))
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// 该车是否已有未完成的契约覆盖当前弧长（契约链未断）。
    /// <para>
    /// 用契约终点与当前弧长比较：<c>EndMeters &gt; along</c> 表示契约还有未走的弧长，
    /// 此时不得重复申请——否则同一段会被申请成百上千次。
    /// </para>
    /// </summary>
    private static bool HasCoveringContract(ContractRegistry registry, int robotId, double along)
    {
        foreach (var active in registry.OfRobot(robotId))
        {
            if (active.Contract.EndMeters > along + 1e-6d)
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>
    /// 单独录制一台车的无干预轨迹：只挂自身寻路，不挂任何交通协调。
    /// <para>
    /// 每步同时录制「当时会申请的契约」——契约必须按当时的真实路径预测生成，
    /// 事后补算无法复原（路径早已被后续目标覆盖）。
    /// </para>
    /// </summary>
    private static Frame[] RecordSingle(
        GridObstacleMap map, int id, GridPoint spawn, int seed, int steps)
    {
        var random = new Random(seed);
        var robot = new Robot(id, Grid, spawn, GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();

        var builder = new MotionContractBuilder(Grid);
        var frames = new Frame[steps];

        for (var step = 0; step < steps; step++)
        {
            // 空闲了就派新目标——种子驱动，可复现。
            if (robot.RemainingRouteMeters <= 1e-6d)
            {
                var goal = new GridPoint(
                    random.Next(2, Grid.Columns - 2),
                    random.Next(2, Grid.Rows - 2));
                robot.NavigateTo(goal);
            }

            var contract = builder.BuildFirst(robot);

            frames[step] = new Frame(
                id,
                robot.Snapshot,
                robot.PhysicalSpec,
                robot.DistanceAlongMeters,
                contract);

            // 【必须推进】早先这里漏了 Advance，机器人永远停在出生点，
            // 于是「无干预轨迹」是一条静止的点，拒绝率恒 0、漏拒恒 0——
            // 全部指标都是假象。轨迹录制必须与引擎同序：先取状态，再推进。
            robot.Advance(Dt);
        }

        robot.Dispose();
        return frames;
    }

    private static GridPoint[] BuildSpawns(int count)
    {
        var pool = new List<GridPoint>();
        for (var row = 3; row < Grid.Rows - 3; row += 5)
        {
            for (var col = 3; col < Grid.Columns - 3; col += 5)
            {
                pool.Add(new GridPoint(col, row));
            }
        }

        if (pool.Count < count)
        {
            throw new InvalidOperationException($"出生点池不足：{pool.Count} < {count}");
        }

        return pool.Take(count).ToArray();
    }

    /// <summary>
    /// 支柱一判定：<b>同一时刻</b>是否真的有两车压同一格。
    /// <para>
    /// <b>为什么不能只看「契约格被他人占用」（实测修正）：</b>早先的实现判定
    /// 「本车契约覆盖的某个格，在未来窗口内被他车压过」。这在时间上是不对等的——
    /// 实测样本显示「本车当时格=(15,14)、他车压格=(15,15)」，即本车早已离开该格，
    /// 他车只是后来经过，<b>两车从未同时出现在同一格</b>，根本不是碰撞。
    /// 那种判据会把「先后经过」误报成「相撞」，让漏拒数虚高。
    /// </para>
    /// <para>
    /// <b>正确判据与设计文档 §18.2 一致：</b>「若签发，两车<b>实际轨迹</b>是否碰撞」。
    /// 碰撞的定义必须是<b>同时同格</b>。这也让本判定成为契约模型的真正考验：
    /// 若两车真会同时同格，双方的契约必然都覆盖该格、时间窗必然重叠，
    /// <c>TryIssue</c> 就必须拒绝其中一方；漏掉了才说明时间窗预测失准。
    /// </para>
    /// </summary>
    private static bool HasRealConflict(
        MotionContract contract, int step, List<Frame[]> tracks, int selfIndex, int steps,
        out string detail)
    {
        detail = string.Empty;

        // 判定范围取契约本身的承诺时长，外加 2 步吸收离散误差。
        var windowSteps = (int)Math.Ceiling(contract.EstimatedSeconds / Dt) + 2;
        var end = Math.Min(step + windowSteps, steps - 1);

        for (var s = step; s <= end; s++)
        {
            var selfCell = tracks[selfIndex][s].Snapshot.CellOf(Grid.CellMeters);

            for (var other = 0; other < tracks.Count; other++)
            {
                if (other == selfIndex)
                {
                    continue;
                }

                var otherCell = tracks[other][s].Snapshot.CellOf(Grid.CellMeters);
                if (otherCell == selfCell)
                {
                    detail = $"同时同格 ({selfCell.Column},{selfCell.Row}) "
                        + $"在他车={tracks[other][s].Id} 的第 {s - step} 步 "
                        + $"({(s - step) * Dt:F2}s) 与本车重合";
                    return true;
                }
            }
        }

        return false;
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

    /// <summary>
    /// 一帧录制：完整实现 <see cref="IRobotPoseSource"/>，因此可直接参与
    /// <see cref="TrafficAuthority.TryIssue"/> 与 <see cref="PhysicalOccupancy.Update"/>。
    /// <para>
    /// <b>为什么不复制一份判定逻辑：</b>若重放侧自己实现冲突判定，就等于用另一份代码
    /// 验证当前代码，验证失去意义。这里复用同一套 API，只换数据来源。
    /// </para>
    /// </summary>
    private sealed class Frame : IRobotPoseSource
    {
        public Frame(
            int id,
            RobotSnapshot snapshot,
            RobotPhysicalSpec spec,
            double distanceAlong,
            MotionContract? contract)
        {
            Id = id;
            Snapshot = snapshot;
            PhysicalSpec = spec;
            DistanceAlongMeters = distanceAlong;
            Contract = contract;
        }

        public int Id { get; }

        public RobotSnapshot Snapshot { get; }

        public RobotPhysicalSpec PhysicalSpec { get; }

        public double DistanceAlongMeters { get; }

        /// <summary>本帧当时会申请的契约；无可用路径时为 null。</summary>
        public MotionContract? Contract { get; }
    }

    private readonly record struct ReplayResult(
        int Issued,
        int Rejected,
        int MissedRisks,
        int FootprintCells)
    {
        public double RejectRate
            => Issued + Rejected == 0 ? 0d : (double)Rejected / (Issued + Rejected);
    }
}
