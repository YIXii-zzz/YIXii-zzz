using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>几何安全专项诊断</b>：定位「两车车体重叠」的真实发生点及其成因。
/// <para>
/// <b>要回答的问题：</b>多车探针里最近中心距 0.000 m 到底是
/// ①真实车体碰撞（矩形相交），还是 ②统计口径误差（比如把重派单瞬移算成距离）。
/// 只有先分清这两者，后续修复才有意义——否则可能修一个不存在的问题。
/// </para>
/// <para>
/// <b>为什么必须记录契约与占用：</b>重叠若发生在「双方都持有覆盖该格的合法契约」时，
/// 说明缺口在<b>签发判据</b>；若发生在「一方根本没有契约」时，说明缺口在
/// <b>执行层缺少几何兜底</b>。两者的修复位置完全不同，不能靠猜。
/// </para>
/// </summary>
internal static class GeomDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    private static readonly int[] Seeds = { 20261127, 7, 424242, 11, 90210 };
    private static readonly int[] Counts = { 2, 4, 6, 8 };

    public enum CollisionCategory
    {
        /// <summary>碰撞时至少一方没有任何活跃契约（契约完全消失 / 断链后继续滑行）</summary>
        AtLeastOneNoContracts = 0,

        /// <summary>双方均有活跃契约，但至少一方的契约未覆盖当前所在格 / 当前运动段</summary>
        BothHaveContractsButNotCoveringCurrent = 1,

        /// <summary>双方均有活跃契约且均覆盖当前物理占用格（真时间窗冲突 / 签发重叠）</summary>
        BothHaveActiveContractsCoveringCurrent = 2,
    }

    public static int Run()
    {
        Console.WriteLine("=== 几何安全专项诊断：车体重叠根因与契约细粒度追踪 ===");
        Console.WriteLine($"地图 {Grid.Columns}×{Grid.Rows} 格距 {Grid.CellMeters} m · 步长 {Dt} s");
        Console.WriteLine();

        var spec = RobotPhysicalSpec.Default;
        Console.WriteLine("车体规格（由 PhysicalSpec 反解，格距 0.55 m）：");
        Console.WriteLine($"  车体 {spec.BodyLengthMeters:F4} × {spec.BodyWidthMeters:F4} m");
        Console.WriteLine($"  外接圆半径 {spec.CircumscribedRadiusMeters:F4} m · 安全边距 {spec.SafetyMarginMeters:F4} m");
        Console.WriteLine($"  两车「矩形不相交」要求车体距离 > {spec.SafetyMarginMeters * 2:F4} m");
        Console.WriteLine($"  两车「外接圆不相交」要求中心距 > {spec.CircumscribedRadiusMeters * 2:F4} m");
        Console.WriteLine();

        var categoryCounts = new Dictionary<CollisionCategory, int>
        {
            [CollisionCategory.AtLeastOneNoContracts] = 0,
            [CollisionCategory.BothHaveContractsButNotCoveringCurrent] = 0,
            [CollisionCategory.BothHaveActiveContractsCoveringCurrent] = 0,
        };

        var totalContact = 0;
        var totalMargin = 0;
        var totalTeleport = 0;
        var totalMinDist = double.PositiveInfinity;

        foreach (var count in Counts)
        {
            Console.WriteLine($"--- {count} 车 ---");

            var minDist = double.PositiveInfinity;
            var minDistPair = (A: 0, B: 0, Step: -1);
            var contactEvents = new List<ContactEvent>();
            var marginEvents = new List<ContactEvent>();
            var teleports = 0;
            var stepsWatched = 0;

            foreach (var seed in Seeds)
            {
                var map = GridObstacleMap.From(Grid);
                var spawns = BuildSpawns(count);
                var random = new Random(seed);
                var chain = new ContractChainExtender(Grid, map);

                var robots = new List<Robot>(count);
                for (var i = 0; i < count; i++)
                {
                    var robot = new Robot(i + 1, Grid, spawns[i], GridDirection.East);
                    robot.SetObstacleMap(map);
                    robot.Pathfinder = new AStarPathfinder();
                    robot.NavigateTo(new GridPoint(
                        random.Next(2, Grid.Columns - 2), random.Next(2, Grid.Rows - 2)));
                    robots.Add(robot);
                }

                chain.Step(robots, Dt);
                foreach (var robot in robots)
                {
                    robot.SegmentGateEnabled = true;
                }

                var prevAlong = new double[count];
                for (var i = 0; i < count; i++)
                {
                    prevAlong[i] = robots[i].DistanceAlongMeters;
                }

                var steps = (int)Math.Round(20.0 / Dt);
                for (var step = 0; step < steps; step++)
                {
                    for (var i = 0; i < robots.Count; i++)
                    {
                        robots[i].Advance(Dt);
                    }

                    chain.Step(robots, Dt);
                    stepsWatched++;

                    // 弧长倒退 → 重派单或换路导致的瞬移，属于统计口径问题。
                    for (var i = 0; i < robots.Count; i++)
                    {
                        if (robots[i].DistanceAlongMeters < prevAlong[i] - 1e-6d)
                        {
                            teleports++;
                        }

                        prevAlong[i] = robots[i].DistanceAlongMeters;
                    }

                    for (var i = 0; i < robots.Count; i++)
                    {
                        for (var j = i + 1; j < robots.Count; j++)
                        {
                            var a = robots[i].Snapshot;
                            var b = robots[j].Snapshot;
                            var dx = (double)a.XMeters - b.XMeters;
                            var dy = (double)a.YMeters - b.YMeters;
                            var d = Math.Sqrt((dx * dx) + (dy * dy));

                            if (d < minDist)
                            {
                                minDist = d;
                                minDistPair = (robots[i].Id, robots[j].Id, step);
                            }

                            var pa = new System.Drawing.PointF((float)a.XMeters, (float)a.YMeters);
                            var pb = new System.Drawing.PointF((float)b.XMeters, (float)b.YMeters);

                            var rectDistance = FootprintGeometry.Distance(
                                pa, robots[i].PhysicalSpec.HalfLengthMeters,
                                robots[i].PhysicalSpec.HalfWidthMeters, a.HeadingRadians,
                                pb, robots[j].PhysicalSpec.HalfLengthMeters,
                                robots[j].PhysicalSpec.HalfWidthMeters, b.HeadingRadians);

                            if (rectDistance <= 1e-9d)
                            {
                                var cat = Classify(robots[i], robots[j], chain.Registry);
                                categoryCounts[cat]++;

                                if (contactEvents.Count < 10)
                                {
                                    contactEvents.Add(Capture(
                                        robots[i], robots[j], step, seed, d, rectDistance,
                                        chain.Registry, robots, cat, chain.NowSeconds));
                                }
                            }
                            else if (!FootprintGeometry.IsClear(
                                pa, robots[i].PhysicalSpec, a.HeadingRadians,
                                pb, robots[j].PhysicalSpec, b.HeadingRadians))
                            {
                                if (marginEvents.Count < 4)
                                {
                                    var cat = Classify(robots[i], robots[j], chain.Registry);
                                    marginEvents.Add(Capture(
                                        robots[i], robots[j], step, seed, d, rectDistance,
                                        chain.Registry, robots, cat, chain.NowSeconds));
                                }
                            }
                        }
                    }
                }

                foreach (var robot in robots)
                {
                    robot.Dispose();
                }
            }

            totalContact += contactEvents.Count;
            totalMargin += marginEvents.Count;
            totalTeleport += teleports;
            if (minDist < totalMinDist)
            {
                totalMinDist = minDist;
            }

            var pairText = minDistPair.Step < 0
                ? "无"
                : $"R{minDistPair.A:00}/R{minDistPair.B:00} @ step {minDistPair.Step}";

            Console.WriteLine(
                $"  最近中心距 {minDist:F4} m（{pairText}）"
                + $" · 矩形相交样本 {contactEvents.Count} · 边距不足样本 {marginEvents.Count}"
                + $" · 弧长倒退 {teleports} 次");

            foreach (var e in contactEvents)
            {
                Print(e);
            }

            Console.WriteLine();
        }

        Console.WriteLine("=== 碰撞分类汇总 ===");
        Console.WriteLine($"  全场景矩形相交总触发数：{categoryCounts.Values.Sum()}");
        Console.WriteLine($"  【类别 1】至少一方契约数 == 0 (契约完全消失 / 断链后滑行)：{categoryCounts[CollisionCategory.AtLeastOneNoContracts]}");
        Console.WriteLine($"  【类别 2】双方均有契约，但未覆盖当前位置 / 当前段：{categoryCounts[CollisionCategory.BothHaveContractsButNotCoveringCurrent]}");
        Console.WriteLine($"  【类别 3】双方均有契约且覆盖当前格 (真时间窗/资源分配冲突)：{categoryCounts[CollisionCategory.BothHaveActiveContractsCoveringCurrent]}");
        Console.WriteLine($"  全场景最近中心距：{totalMinDist:F4} m");
        Console.WriteLine();
        Console.WriteLine("GEOM DIAG DONE");
        return 0;
    }

    private static CollisionCategory Classify(Robot a, Robot b, ContractRegistry registry)
    {
        var heldA = registry.OfRobot(a.Id);
        var heldB = registry.OfRobot(b.Id);

        if (heldA.Count == 0 || heldB.Count == 0)
        {
            return CollisionCategory.AtLeastOneNoContracts;
        }

        var aCoversSelf = heldA.Any(ac => ac.Contract.Cells.Contains(a.CurrentCell));
        var bCoversSelf = heldB.Any(bc => bc.Contract.Cells.Contains(b.CurrentCell));

        if (!aCoversSelf || !bCoversSelf)
        {
            return CollisionCategory.BothHaveContractsButNotCoveringCurrent;
        }

        return CollisionCategory.BothHaveActiveContractsCoveringCurrent;
    }

    private static ContactEvent Capture(
        Robot a, Robot b, int step, int seed, double centerDistance, double rectDistance,
        ContractRegistry registry, IReadOnlyList<Robot> all, CollisionCategory cat, double nowSeconds)
    {
        var heldA = registry.OfRobot(a.Id);
        var heldB = registry.OfRobot(b.Id);

        return new ContactEvent(
            Step: step,
            Seed: seed,
            NowSeconds: nowSeconds,
            Category: cat,
            CenterDistance: centerDistance,
            RectDistance: rectDistance,
            AId: a.Id,
            AAlong: a.DistanceAlongMeters,
            ACell: a.CurrentCell,
            AX: a.Snapshot.XMeters,
            AY: a.Snapshot.YMeters,
            AHeadingDeg: a.Snapshot.HeadingRadians * 180d / Math.PI,
            APhase: a.Phase.ToString(),
            ASegIndex: a.CurrentSegment?.Index ?? -1,
            ASegRange: a.CurrentSegment is { } sa ? $"[{sa.StartMeters:F2},{sa.EndMeters:F2})" : "none",
            AGranted: a.GrantedThroughSegment,
            AGrantedByChain: registry.GrantedThroughSegment(a.Id, a.DistanceAlongMeters, a.Segments),
            AContractDetail: DescribeDetailedContracts(heldA, a.CurrentCell, nowSeconds),
            BId: b.Id,
            BAlong: b.DistanceAlongMeters,
            BCell: b.CurrentCell,
            BX: b.Snapshot.XMeters,
            BY: b.Snapshot.YMeters,
            BHeadingDeg: b.Snapshot.HeadingRadians * 180d / Math.PI,
            BPhase: b.Phase.ToString(),
            BSegIndex: b.CurrentSegment?.Index ?? -1,
            BSegRange: b.CurrentSegment is { } sb ? $"[{sb.StartMeters:F2},{sb.EndMeters:F2})" : "none",
            BGranted: b.GrantedThroughSegment,
            BGrantedByChain: registry.GrantedThroughSegment(b.Id, b.DistanceAlongMeters, b.Segments),
            BContractDetail: DescribeDetailedContracts(heldB, b.CurrentCell, nowSeconds),
            SharedCell: a.CurrentCell == b.CurrentCell ? $"{a.CurrentCell}" : $"否 ({a.CurrentCell} vs {b.CurrentCell})",
            BOccupiedByA: HasContractCovering(registry, a.Id, b.CurrentCell),
            AOccupiedByB: HasContractCovering(registry, b.Id, a.CurrentCell));
    }

    private static void Print(ContactEvent e)
    {
        Console.WriteLine(
            $"    [step {e.Step} seed {e.Seed} t={e.NowSeconds:F2}s] R{e.AId:00} vs R{e.BId:00} [{e.Category}]"
            + $" 中心距 {e.CenterDistance:F4} 矩形距 {e.RectDistance:F4}");
        Console.WriteLine(
            $"      R{e.AId:00}: ({e.AX:F3},{e.AY:F3}) 格{e.ACell} 航向{e.AHeadingDeg:F1}° 弧长{e.AAlong:F3}"
            + $" 阶段={e.APhase} 当前段={e.ASegIndex}{e.ASegRange} 段授权={e.AGranted} (链={e.AGrantedByChain})");
        Console.WriteLine($"        契约与时间窗: {e.AContractDetail}");
        Console.WriteLine(
            $"      R{e.BId:00}: ({e.BX:F3},{e.BY:F3}) 格{e.BCell} 航向{e.BHeadingDeg:F1}° 弧长{e.BAlong:F3}"
            + $" 阶段={e.BPhase} 当前段={e.BSegIndex}{e.BSegRange} 段授权={e.BGranted} (链={e.BGrantedByChain})");
        Console.WriteLine($"        契约与时间窗: {e.BContractDetail}");
        Console.WriteLine(
            $"      同处一格: {e.SharedCell} · R{e.AId:00}契约盖B格={e.BOccupiedByA} · R{e.BId:00}契约盖A格={e.AOccupiedByB}");
    }

    private static string DescribeDetailedContracts(
        IReadOnlyList<ActiveContract> held, GridPoint currentCell, double nowSeconds)
    {
        if (held.Count == 0)
        {
            return "无活跃契约 (Count=0)";
        }

        var list = new List<string>();
        foreach (var a in held)
        {
            var coversCurrent = a.Contract.Cells.Contains(currentCell);
            var winForCurrent = a.Windows.FirstOrDefault(w => w.Cell == currentCell);
            var winText = coversCurrent
                ? $"[占当前格 窗={winForCurrent.WindowStart - nowSeconds:+0.00;-0.00}s~{winForCurrent.WindowEnd - nowSeconds:+0.00;-0.00}s]"
                : "[未占当前格]";

            list.Add($"c{a.ContractId}({a.Contract.StartMeters:F2}~{a.Contract.EndMeters:F2}m,{a.Contract.Cells.Count}格){winText}");
        }

        return $"{held.Count}份: " + string.Join(" | ", list);
    }

    private static bool HasContractCovering(
        ContractRegistry registry, int robotId, GridPoint cell)
        => registry.OfRobot(robotId).Any(a => a.Contract.Cells.Contains(cell));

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

        return pool.Take(count).ToArray();
    }

    private readonly record struct ContactEvent(
        int Step,
        int Seed,
        double NowSeconds,
        CollisionCategory Category,
        double CenterDistance,
        double RectDistance,
        int AId,
        double AAlong,
        GridPoint ACell,
        double AX,
        double AY,
        double AHeadingDeg,
        string APhase,
        int ASegIndex,
        string ASegRange,
        int AGranted,
        int AGrantedByChain,
        string AContractDetail,
        int BId,
        double BAlong,
        GridPoint BCell,
        double BX,
        double BY,
        double BHeadingDeg,
        string BPhase,
        int BSegIndex,
        string BSegRange,
        int BGranted,
        int BGrantedByChain,
        string BContractDetail,
        string SharedCell,
        bool BOccupiedByA,
        bool AOccupiedByB);
}
