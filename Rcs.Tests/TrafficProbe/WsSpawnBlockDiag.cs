using Rcs.Core.Grid;
using Rcs.Core.Navigation;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 诊断「点击添加机器人报无空闲工作台」：在真实 16 车运行中逐步复算
/// 与 <c>MainForm.PickSpawnCell</c> 同口径的四道判据，定位是哪一条把工作台判成占用。
/// <para>只读诊断，不参与生产逻辑。</para>
/// </summary>
internal static class WsSpawnBlockDiag
{
    private static readonly double Dt = Robot.SimulationStepSeconds;

    /// <summary>
    /// 复现用户截图：R01 在 (17,4)、R02 在 (6,9) 一带，四个工作台全部空着，
    /// 此时点击「添加机器人」应当能成功在某个工位中心出生。
    /// </summary>
    private static void RunScreenshotScenario()
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = BuildShelfWarehouseMap();
        var spec = RobotPhysicalSpec.ForGrid(grid);
        var policy = new ClearancePolicy(map, grid, spec);

        Console.WriteLine("=== 复现截图场景：两台车都在货架区，4 个工作台全空 ===");

        // 用户截图里的两台车位置（近似）。
        var busies = new[] { new GridPoint(17, 4), new GridPoint(6, 9) };

        foreach (var ws in WarehouseLayout.Workstations)
        {
            var center = ws.CenterCell;

            var centerOccupied = busies.Any(c => ws.Contains(c) || c == ws.ExitCell);

            // 旧判据：投影是否压到工位/出口格（用含边距的包围盒复算）
            var projectionHit = false;
            foreach (var pos in busies)
            {
                var center2 = GridCellGeometry.CenterOf(pos, grid.CellMeters);
                var halfL = spec.HalfLengthMeters + spec.SafetyMarginMeters;
                var halfW = spec.HalfWidthMeters + spec.SafetyMarginMeters;
                var minCol = (int)Math.Floor((center2.X - halfL) / grid.CellMeters);
                var maxCol = (int)Math.Floor((center2.X + halfL) / grid.CellMeters);
                var minRow = (int)Math.Floor((center2.Y - halfW) / grid.CellMeters);
                var maxRow = (int)Math.Floor((center2.Y + halfW) / grid.CellMeters);

                for (var row = minRow; row <= maxRow && !projectionHit; row++)
                {
                    for (var col = minCol; col <= maxCol; col++)
                    {
                        var cell = new GridPoint(col, row);
                        if (ws.Contains(cell) || cell == ws.ExitCell)
                        {
                            projectionHit = true;
                            break;
                        }
                    }
                }
            }

            var geometryOk = !map.IsBlocked(center) && policy.CanRotateInPlace(center);

            Console.WriteLine($"WS{ws.Id} 中心=({center.Column},{center.Row}) "
                + $"中心占用={centerOccupied} 投影命中={projectionHit} 几何可用={geometryOk} "
                + $"=> 可用={(!centerOccupied && geometryOk)}");
        }

        Console.WriteLine();
    }

    public static void Run(int seconds = 120, int robotCount = 16, int seed = 7)
    {
        // 复现用户截图的具体场景：2 台车都在货架/走廊区，无一在工位附近。
        RunScreenshotScenario();

        var grid = new GridDefinition(36, 24, 0.55);
        var map = BuildShelfWarehouseMap();
        var spec = RobotPhysicalSpec.ForGrid(grid);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(grid, map, seed: seed)
        {
            RoamEnabled = true,
            OneWayFlowEnabled = false,
            MetricsEnabled = true,
        };
        engine.Traffic = traffic;

        var robots = new List<Robot>();
        var starts = new[]
        {
            new GridPoint(0, 3), new GridPoint(0, 9), new GridPoint(0, 15), new GridPoint(0, 21),
        };

        // 16 台，每 4 台共享一个工位起点（模拟真实多车），其余按代理格分散。
        for (var i = 0; i < robotCount; i++)
        {
            var start = i < starts.Length ? starts[i] : FindFreeCell(map, grid, robots, spec, i);
            if (start is null)
            {
                continue;
            }

            var robot = new Robot(i + 1, grid, start.Value, GridDirection.East)
            {
                Pathfinder = new AStarPathfinder(),
            };
            robot.SetObstacleMap(map);
            engine.Register(robot);
            traffic.Register(robot).RoamEnabled = true;
            robots.Add(robot);
        }

        Console.WriteLine($"场景：{robots.Count} 车 · 36×24 · {seconds}s · seed={seed}");
        Console.WriteLine();

        var steps = (int)(seconds / Dt);
        var blockedCount = new int[5];   // 按首条命中的判据归类
        var samples = 0;
        var intentSources = new Dictionary<string, int>();
        var occupancySources = new Dictionary<string, int>();

        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            // 每 10 步采样一次判定
            if (i % 10 != 0)
            {
                continue;
            }

            samples++;
            var used = new HashSet<GridPoint>(robots.Select(r => r.CurrentCell));
            var freeCount = CountFreeWorkstations(traffic, map, grid, spec, robots, used, out var why, occupancySources);

            if (freeCount == 0)
            {
                for (var k = 0; k < why.Length; k++)
                {
                    blockedCount[k] += why[k];
                }

                // 记录「意图占用」的具体来源，定位是哪一格/哪个目标造成的误判。
                // 这里刻意同时输出两项：
                //   · 旧判据（只看目标格，不看阶段）——用于对照历史数据；
                //   · 新判据（阶段 + 绑定台 + 目标格）——修复后的真实占用来源。
                foreach (var ws in WarehouseLayout.Workstations)
                {
                    foreach (var agent in traffic.Agents)
                    {
                        if (agent.Robot.Arrived || agent.Robot.IsStopped || agent.Goal is not { } g)
                        {
                            continue;
                        }

                        if (!ws.OwnsTargetCell(g))
                        {
                            continue;
                        }

                        var kind = g == ws.CenterCell ? "Center"
                            : g == ws.ExitCell ? "Exit"
                            : g == ws.BelowEntranceCell ? "BelowEntrance"
                            : g == ws.BelowCenterCell ? "BelowCenter"
                            : "Contains";

                        var isNewIntent = agent.WorkflowPhase is (2 or 3 or 4)
                            && agent.AssignedWorkstationId == ws.Id;

                        var prefix = isNewIntent ? "新判据" : "旧误判";
                        var key = $"{prefix} WS{ws.Id}/{kind} phase={agent.WorkflowPhase}";
                        intentSources[key] = intentSources.TryGetValue(key, out var v) ? v + 1 : 1;
                    }
                }
            }
        }

        Console.WriteLine($"采样 {samples} 次（每 10 步）。四次判据各自把 4 个工作台判成占用的次数：");
        Console.WriteLine($"  ① 物理占用（车在工位/出口格）      : {blockedCount[1]}");
        Console.WriteLine($"  ② used 集合（含 ExitCell）          : {blockedCount[2]}");
        Console.WriteLine($"  ③ 意图占用（导航目的地指向工位）    : {blockedCount[3]}");
        Console.WriteLine($"  ④ 几何（blocked 或不能原地旋转）    : {blockedCount[4]}");
        Console.WriteLine();
        Console.WriteLine("「意图占用」的具体来源（工作台/目标格种类 → 次数）：");
        foreach (var (key, count) in intentSources.OrderByDescending(kv => kv.Value))
        {
            Console.WriteLine($"  {count,6}  {key}");
        }

        Console.WriteLine();
        Console.WriteLine("「物理占用」的具体来源（工位内部 vs 出口格）：");
        foreach (var (key, count) in occupancySources.OrderByDescending(kv => kv.Value))
        {
            Console.WriteLine($"  {count,6}  {key}");
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    /// <summary>按 MainForm.PickSpawnCell 的四道判据逐台复算，返回可用工作台数。</summary>
    private static int CountFreeWorkstations(
        TrafficCoordinator traffic,
        GridObstacleMap map,
        GridDefinition grid,
        RobotPhysicalSpec spec,
        List<Robot> robots,
        HashSet<GridPoint> used,
        out int[] why,
        Dictionary<string, int> occupancySources)
    {
        var policy = new ClearancePolicy(map, grid, spec);
        why = new int[5];
        var free = 0;

        foreach (var ws in WarehouseLayout.Workstations)
        {
            var center = ws.CenterCell;

            // ① 物理占用（与 MainForm 同口径：只看车中心，不看投影）
            var occupied = false;
            foreach (var r in robots)
            {
                if (ws.Contains(r.CurrentCell) || r.CurrentCell == ws.ExitCell)
                {
                    occupied = true;
                    break;
                }
            }

            if (occupied)
            {
                why[1]++;

                // 细分①：是「车在工位内部」还是「车在出口格（列 1 主干道）」。
                var inCenter = robots.Any(r => ws.Contains(r.CurrentCell));
                var inExit = robots.Any(r => r.CurrentCell == ws.ExitCell);
                var projCenter = robots.Any(r => traffic.Occupancy.Of(r.Id).Any(c => ws.Contains(c)));
                var projExit = robots.Any(r => traffic.Occupancy.Of(r.Id).Any(c => c == ws.ExitCell));
                var tag = inCenter || projCenter ? "工位内部" : "出口格";

                // 记录「只在投影里命中」时的真实位姿，验证是否车体伸入。
                var projOnlyDetail = string.Empty;
                if (!inCenter && projCenter)
                {
                    var culprit = robots.FirstOrDefault(r =>
                        traffic.Occupancy.Of(r.Id).Any(c => ws.Contains(c)));
                    if (culprit is not null)
                    {
                        var snap = culprit.Snapshot;
                        projOnlyDetail = $" pos=({snap.XMeters:F3},{snap.YMeters:F3}) hdg={snap.HeadingRadians * 180 / Math.PI:F0}";
                    }
                }

                var key = $"WS{ws.Id}/{tag}{projOnlyDetail}";
                occupancySources[key] = occupancySources.TryGetValue(key, out var ov) ? ov + 1 : 1;

                continue;
            }

            // ② used 集合
            if (used.Contains(ws.ExitCell))
            {
                why[2]++;
                continue;
            }

            var inUsed = false;
            for (var r = ws.StartRow; r <= ws.EndRow; r++)
            {
                for (var c = ws.StartColumn; c <= ws.EndColumn; c++)
                {
                    if (used.Contains(new GridPoint(c, r)))
                    {
                        inUsed = true;
                        break;
                    }
                }

                if (inUsed)
                {
                    break;
                }
            }

            if (inUsed)
            {
                why[2]++;
                continue;
            }

            // ③ 意图占用
            if (IsClaimedByIncoming(traffic, robots, ws))
            {
                why[3]++;
                continue;
            }

            // ④ 几何
            if (map.IsBlocked(center) || !policy.CanRotateInPlace(center))
            {
                why[4]++;
                continue;
            }

            free++;
        }

        return free;
    }

    private static bool IsClaimedByIncoming(
        TrafficCoordinator traffic,
        List<Robot> robots,
        WorkstationZone ws)
    {
        // 与 MainForm.IsWorkstationClaimedByIncomingRobot 同口径：
        // 只有「回程交付阶段 + 绑定本台 + 目标在作业范围」才算意图。
        foreach (var agent in traffic.Agents)
        {
            if (agent.Robot.Arrived || agent.Robot.IsStopped)
            {
                continue;
            }

            if (agent.WorkflowPhase is not (2 or 3 or 4))
            {
                continue;
            }

            if (agent.AssignedWorkstationId != ws.Id)
            {
                continue;
            }

            if (agent.Goal is { } goal && ws.OwnsTargetCell(goal))
            {
                return true;
            }
        }

        // 兜底：只认工位内部格，避免主干道格误判。
        foreach (var robot in robots)
        {
            if (robot.Arrived || robot.IsStopped)
            {
                continue;
            }

            if (robot.NavigationDestination is { } destination && ws.Contains(destination))
            {
                return true;
            }
        }

        return false;
    }

    private static GridPoint? FindFreeCell(
        GridObstacleMap map,
        GridDefinition grid,
        List<Robot> robots,
        RobotPhysicalSpec spec,
        int salt)
    {
        var policy = new ClearancePolicy(map, grid, spec);
        for (var attempt = 0; attempt < 400; attempt++)
        {
            var col = 1 + ((attempt * 7 + salt * 13) % (grid.Columns - 2));
            var row = 1 + ((attempt * 11 + salt * 5) % (grid.Rows - 2));
            var pt = new GridPoint(col, row);
            if (map.IsBlocked(pt) || !policy.CanRotateInPlace(pt))
            {
                continue;
            }

            if (robots.Any(r => r.CurrentCell == pt))
            {
                continue;
            }

            return pt;
        }

        return null;
    }

    private static GridObstacleMap BuildShelfWarehouseMap()
    {
        var map = new GridObstacleMap(36, 24);

        int[][] colBlocks =
        {
            new[] { 10, 14 },
            new[] { 17, 21 },
            new[] { 24, 28 },
            new[] { 31, 34 },
        };
        int[][] shelfPairs =
        {
            new[] { 2, 3 },
            new[] { 7, 8 },
            new[] { 12, 13 },
            new[] { 17, 18 },
            new[] { 21, 22 },
        };

        foreach (var cb in colBlocks)
        {
            foreach (var sp in shelfPairs)
            {
                map.FillRect(cb[0], sp[0], cb[1], sp[1]);
            }
        }

        return map;
    }
}
