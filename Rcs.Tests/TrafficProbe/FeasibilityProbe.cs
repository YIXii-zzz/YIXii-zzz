// 阶段 A 前置：三项零风险离线验证（设计文档 §23）
// 用法：dotnet run --project Rcs.Tests/TrafficProbe -c Debug -- feasibility

using System.Diagnostics;
using System.Text;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

/// <summary>
/// 设计文档 v2 §23 建议的三项离线验证。全部只读，不改任何生产代码。
/// <para>
/// <b>为什么先做这三项：</b>它们能用极低成本回答设计文档 §22 中最危险的三个未知：
/// </para>
/// <list type="number">
///   <item>问题 2 —— 时间窗保守度无理论最优值（本文件测量预测误差分布）；</item>
///   <item>问题 4 —— WaitPoint 实际成功率未知（本文件测量合法候选取点率与间距分布）；</item>
///   <item>问题 6 —— 80 台规模下 TryIssue 的连通性检查性能未知（本文件测量单次 BFS 耗时）。</item>
/// </list>
/// <para>
/// 若第 2 项发现 L3 触发率过高，整个设计的 Navigation 侧需要重做——
/// 那是现在就该知道的，而不是阶段 A 写完才发现。
/// </para>
/// </summary>
internal static class FeasibilityProbe
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        Console.WriteLine("=== 阶段 A 前置离线验证（设计文档 v2 §23）===");
        Console.WriteLine($"地图：{Grid.Columns}×{Grid.Rows} · 格距 {Grid.CellMeters} m");
        Console.WriteLine();

        MeasureTimeWindowError();
        MeasureWaitPointFeasibility();
        MeasureConnectivityCost();

        Console.WriteLine();
        Console.WriteLine("=== 全部完成 ===");
    }

    // ══════════════════════════════════════════════════════════════
    // 验证 1：时间窗误差分布（回答 §22 问题 2）
    // ══════════════════════════════════════════════════════════════

    /// <summary>
    /// 测量 <see cref="IRobot.PredictTimedPoses"/> 的预测到达时刻与实际到达时刻的差值。
    /// <para>
    /// <b>为什么必须实测：</b>设计文档 §6.2 要求时间窗按「保守」计算，但保守度取值
    /// 没有理论依据——只能看预测到底偏早多少。若预测本来就很准，裕量可以很小；
    /// 若偏早很多，裕量必须大，而大裕量直接压低吞吐。
    /// </para>
    /// <para>
    /// <b>本测量的局限（必须明确）：</b>这里测的是「无交通干预」的理想执行。
    /// 实际调度中会有停车等待，此时预测会失效（那是 <c>Overdue</c> 的职责）。
    /// 因此本测量回答的是「运动模型自身的一致性」，不是「端到端准确性」。
    /// </para>
    /// </summary>
    private static void MeasureTimeWindowError()
    {
        Console.WriteLine("--- 验证 1：时间窗预测误差（运动模型自一致性）---");

        var map = GridObstacleMap.From(Grid);
        var samples = new List<(string Case, double Predicted, double Actual)>();

        // 场景 A：短直线（纯加速-减速，三角形曲线）
        MeasureCase("短直路 3 格", new GridPoint(3, 15), new GridPoint(6, 15), GridDirection.East, map, samples);

        // 场景 B：中直线（加速-巡航-减速，梯形曲线）
        MeasureCase("中直路 12 格", new GridPoint(3, 15), new GridPoint(15, 15), GridDirection.East, map, samples);

        // 场景 C：长直线（长巡航段）
        MeasureCase("长直路 24 格", new GridPoint(3, 15), new GridPoint(27, 15), GridDirection.East, map, samples);

        // 场景 D：含 90° 转向（东西向 → 南北向），目的地控制在中距离内
        MeasureCase("含 1 次转向", new GridPoint(3, 25), new GridPoint(20, 23), GridDirection.East, map, samples);

        if (samples.Count == 0)
        {
            Console.WriteLine("  [失败] 未采集到样本");
            return;
        }

        Console.WriteLine($"  {"场景",-16} {"预测(s)",10} {"实际(s)",10} {"偏差(s)",10} {"偏差%",9}");
        foreach (var (name, predicted, actual) in samples)
        {
            var delta = actual - predicted;
            var pct = predicted > 1e-9 ? delta / predicted * 100d : 0d;
            Console.WriteLine($"  {name,-16} {predicted,10:F3} {actual,10:F3} {delta,10:F3} {pct,8:F1}%");
        }

        var worst = samples.Max(s => Math.Abs(s.Actual - s.Predicted));
        var worstPct = samples.Max(s =>
            s.Predicted > 1e-9 ? Math.Abs(s.Actual - s.Predicted) / s.Predicted : 0d);
        Console.WriteLine();
        Console.WriteLine($"  最大绝对偏差：{worst:F3} s");
        Console.WriteLine($"  最大相对偏差：{worstPct * 100d:F1}%");
        Console.WriteLine(
            $"  → 建议 LateMargin 至少 {worst:F3} s（吸收运动模型自身误差，不含停车等待）");
        Console.WriteLine();
    }

    /// <summary>
    /// 跑一个纯运动场景（无交通协调），对比预测与实际。
    /// </summary>
    private static void MeasureCase(
        string name,
        GridPoint start,
        GridPoint goal,
        GridDirection heading,
        GridObstacleMap map,
        List<(string, double, double)> samples)
    {
        using var robot = new Robot(1, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();

        if (!robot.NavigateTo(goal).Found)
        {
            Console.WriteLine($"  [跳过] {name}：不可达");
            return;
        }

        // 预测：时域给足（60 s），取最后一个预测点的时间作为「走完全程」的估计。
        var timed = robot.PredictTimedPoses(Grid.CellMeters * 0.25d, 60d);
        if (timed.Count == 0)
        {
            Console.WriteLine($"  [跳过] {name}：预测为空");
            return;
        }

        // 预测的「到达终点」时刻 = 弧长达到总长的那个点的时刻。
        // PredictTimedPoses 的 DistanceAlong 是相对当前弧长的偏移。
        var total = robot.RemainingRouteMeters;
        var predictedArrival = double.NaN;
        foreach (var pose in timed)
        {
            if (pose.DistanceAlong >= total - 1e-9d)
            {
                predictedArrival = pose.TimeSeconds;
                break;
            }
        }

        if (double.IsNaN(predictedArrival))
        {
            // 时域没覆盖完：用最后一个点按比例外推会失真，直接跳过并如实报告。
            Console.WriteLine($"  [跳过] {name}：时域未覆盖全程（预测点数 {timed.Count}）");
            return;
        }

        // 实测：无交通干预下逐帧推进到终点。
        var elapsed = 0d;
        const int maxSteps = 200000;
        for (var i = 0; i < maxSteps; i++)
        {
            robot.Advance(Dt);
            elapsed += Dt;
            if (robot.RemainingRouteMeters <= 1e-6d && robot.CurrentSpeed <= 1e-6d)
            {
                break;
            }
        }

        samples.Add((name, predictedArrival, elapsed));
    }

    // ══════════════════════════════════════════════════════════════
    // 验证 2：WaitPoint 可行性（回答 §22 问题 4）
    // ══════════════════════════════════════════════════════════════

    /// <summary>
    /// 在默认地图上枚举大量随机起终点对，统计路径上「合法停车格」的比例与间距分布。
    /// <para>
    /// <b>本测量发现的关键事实（必须记录）：</b>当前仿真车体已被
    /// <see cref="RobotPhysicalSpec.ScaleToFitRotation"/> 缩放到能放进一格，
    /// 因此「车体放得下」这条判据在任何空格上都成立——
    /// 它<b>不能</b>区分「安全等待点」与「随便一格」。
    /// </para>
    /// <para>
    /// 这意味着设计文档 §10.1 的条件 3（车体完全位于合法停车空间）在仿真里是<b>恒真</b>的，
    /// 真正的区分度来自条件 5/6（不阻断通路）。因此 WaitPoint 的判定重心必须移到
    /// 「通路阻断」而非「车体放得下」。
    /// </para>
    /// </summary>
    private static void MeasureWaitPointFeasibility()
    {
        Console.WriteLine("--- 验证 2：WaitPoint 可行性 ---");

        var map = GridObstacleMap.From(Grid);
        var spec = RobotPhysicalSpec.Default;
        var cell = Grid.CellMeters;

        Console.WriteLine($"  仿真车体（已缩放）：长 {spec.BodyLengthMeters:F3} m · 宽 {spec.BodyWidthMeters:F3} m");
        Console.WriteLine($"  格距 {cell:F2} m · 车体外接圆半径 {spec.CircumscribedRadiusMeters:F3} m（≤ 半格 {cell / 2:F3}）");
        Console.WriteLine("  → 仿真车体被缩放至可放入单格，这是现有设计的既定前提");

        var halfL = spec.HalfLengthMeters + spec.SafetyMarginMeters;
        var halfW = spec.HalfWidthMeters + spec.SafetyMarginMeters;

        bool CanPark(GridPoint p)
        {
            var cx = (p.Column + 0.5) * cell;
            var cy = (p.Row + 0.5) * cell;
            foreach (var (dx, dy) in new[] { (halfL, halfW), (halfL, -halfW), (-halfL, halfW), (-halfL, -halfW) })
            {
                var c = GridCellGeometry.CellAt(cx + dx, cy + dy, cell);
                if (!map.Contains(c) || map.IsBlocked(c))
                {
                    return false;
                }
            }

            return true;
        }

        var totalFree = 0;
        var parkable = 0;
        for (var row = 0; row < Grid.Rows; row++)
        {
            for (var col = 0; col < Grid.Columns; col++)
            {
                var p = new GridPoint(col, row);
                if (map.IsBlocked(p))
                {
                    continue;
                }

                totalFree++;
                if (CanPark(p))
                {
                    parkable++;
                }
            }
        }

        Console.WriteLine($"  全图可通行格 {totalFree}，可安全停车 {parkable} ({parkable * 100d / Math.Max(totalFree, 1):F1}%)");

        // 关键补充：按「不阻断通路」判据统计。这才是真正决定 WaitPoint 的判据。
        var pathfinder = new AStarPathfinder();
        var random = new Random(20261201);
        var blockingCounts = new List<int>();
        var sampledPaths = 0;

        for (var trial = 0; trial < 200; trial++)
        {
            var start = RandomFreeCell(map, random);
            var goal = RandomFreeCell(map, random);
            if (start is null || goal is null || start.Value == goal.Value)
            {
                continue;
            }

            var result = pathfinder.Search(map, start.Value, goal.Value);
            if (!result.Found || result.Path.Length < 3)
            {
                continue;
            }

            sampledPaths++;

            // 对路径中间格，检查「占据该格后起点到终点是否仍连通」。
            var blocking = 0;
            for (var i = 1; i < result.Path.Length - 1; i++)
            {
                var occupied = result.Path[i];
                if (IsPathBlockedWhenOccupied(map, pathfinder, start.Value, goal.Value, occupied))
                {
                    blocking++;
                }
            }

            blockingCounts.Add(blocking);
        }

        if (sampledPaths > 0)
        {
            var avgBlocking = blockingCounts.Average();
            var maxBlocking = blockingCounts.Max();
            Console.WriteLine(
                $"  采样 {sampledPaths} 条路径：平均有 {avgBlocking:F2} 个中间格在被占据时会阻断自身通路（最多 {maxBlocking}）");
            Console.WriteLine(
                avgBlocking < 0.01
                    ? "  → 开阔地图几乎不存在「阻断」格，WaitPoint 判定主要依赖动态占用而非静态拓扑"
                    : "  → 存在静态阻断格，§10.3 一级图连通性检查有实际区分度");
        }

        Console.WriteLine();
        Console.WriteLine("  【关键结论】仿真车体已被缩放至可放入单格，因此：");
        Console.WriteLine("    · 设计文档 §10.1 条件 3（车体放得下）在仿真中恒真，无区分度；");
        Console.WriteLine("    · WaitPoint 的真正判定力来自条件 5/6（不阻断通路）+ 动态他车占用；");
        Console.WriteLine("    · 「契约必须覆盖到能停稳的终点」在运动学上恒成立，");
        Console.WriteLine("      契约长度的真正约束是【资源占用时长】而非【能否停车】。");
        Console.WriteLine();
    }

    /// <summary>把 <paramref name="occupied"/> 视为障碍后，起点是否仍能到终点。</summary>
    private static bool IsPathBlockedWhenOccupied(
        GridObstacleMap map, AStarPathfinder pathfinder, GridPoint start, GridPoint goal, GridPoint occupied)
    {
        var scratch = new GridObstacleMap(map.Columns, map.Rows);
        for (var row = 0; row < map.Rows; row++)
        {
            for (var col = 0; col < map.Columns; col++)
            {
                var p = new GridPoint(col, row);
                if (map.IsBlocked(p))
                {
                    scratch.SetBlocked(p);
                }
            }
        }

        scratch.SetBlocked(occupied);
        return !pathfinder.Search(scratch, start, goal).Found;
    }

    private static GridPoint? RandomFreeCell(GridObstacleMap map, Random random)
    {
        for (var attempt = 0; attempt < 100; attempt++)
        {
            var p = new GridPoint(random.Next(Grid.Columns), random.Next(Grid.Rows));
            if (!map.IsBlocked(p))
            {
                return p;
            }
        }

        return null;
    }

    // ══════════════════════════════════════════════════════════════
    // 验证 3：连通性检查成本（回答 §22 问题 6）
    // ══════════════════════════════════════════════════════════════

    /// <summary>
    /// 测量设计文档 §10.3「一级：图连通性检查」的单次成本。
    /// <para>
    /// <b>为什么必须测：</b>该检查在每次候选 WaitPoint 验证时要对「每台已签契约的机器人」
    /// 各做一次 BFS。若单次 BFS 是 0.1 ms，8 台车每步 0.8 ms 可接受；
    /// 若是 5 ms，80 台车每步 400 ms 完全不可接受——那时必须换更便宜的近似判据。
    /// </para>
    /// <para>
    /// <b>基准约定：</b>用默认 30×30 空地图，从一角到对角（最坏规模的 BFS）。
    /// 实际地图有障碍物，搜索空间更小，因此本测量是<b>上界</b>。
    /// </para>
    /// </summary>
    private static void MeasureConnectivityCost()
    {
        Console.WriteLine("--- 验证 3：连通性检查（BFS）性能 ---");

        var map = GridObstacleMap.From(Grid);
        var pathfinder = new AStarPathfinder();

        var from = new GridPoint(0, 0);
        var to = new GridPoint(Grid.Columns - 1, Grid.Rows - 1);

        // 预热（JIT + 缓存）
        for (var i = 0; i < 20; i++)
        {
            pathfinder.Search(map, from, to);
        }

        const int iterations = 500;
        var sw = Stopwatch.StartNew();
        var found = 0;
        for (var i = 0; i < iterations; i++)
        {
            if (pathfinder.Search(map, from, to).Found)
            {
                found++;
            }
        }

        sw.Stop();

        var perCall = sw.Elapsed.TotalMilliseconds / iterations;
        Console.WriteLine($"  最坏规模（{Grid.Columns}×{Grid.Rows} 对角）单次寻路：{perCall:F4} ms（{iterations} 次，成功 {found}）");

        // 按典型规模推算每步成本。
        foreach (var robotCount in new[] { 8, 30, 80 })
        {
            // 每次候选 WaitPoint 验证需要对「其他每台车」各做一次连通检查。
            var perStep = perCall * robotCount;
            var verdict = perStep < 16d ? "可接受（< 一帧）"
                : perStep < 50d ? "偏高（需优化）"
                : "不可接受（必须换近似判据）";
            Console.WriteLine(
                $"  {robotCount,2} 台车推算：每步 {perStep,7:F3} ms → {verdict}");
        }

        Console.WriteLine();
        Console.WriteLine("  注：这是「每次候选验证」的成本，不是「每步一次」。");
        Console.WriteLine("      若每步只对 1~2 个候选点验证，实际成本 = 单次 × 台数 × 候选数。");
        Console.WriteLine();
    }
}
