using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>UI 等价场景零速诊断</b>：完全复刻 Rcs.UI 的运行条件，定位「交通层放行、车却零速」。
/// <para>
/// <b>为什么要专门做这个探针：</b>此前的 <c>Program.cs</c> 基线跑的是 30×30 空地图 +
/// 8 台车 + 固定种子 + 纯随机派题；而 UI 实际是 36×24 货架仓 + 单向流开启 +
/// <b>无种子</b> + 五阶段仓储工作流。两者派题语义与拓扑完全不同——
/// 这解释了为什么探针长期全绿而 UI 里天天卡死。探针与现场不同构，测出来的绿灯毫无意义。
/// </para>
/// </summary>
internal static class UiLikeDiag
{
    private static readonly double Dt = Robot.SimulationStepSeconds;

    public static void Run(int seconds, int robotCount, int seed, bool oneWay = true)
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = BuildShelfWarehouseMap();

        var wsSource = new Rcs.Core.Tasks.WesWorkflowTaskSource(grid, map) { RoamAllowed = true };
        var wsDeliveryCounts = new Dictionary<int, int>();

        var traffic = new TrafficCoordinator(grid, map, seed: seed)
        {
            RoamEnabled = true,
            OneWayFlowEnabled = oneWay,
            MetricsEnabled = true,
            TaskSource = wsSource,
        };

        var robots = SpawnRobots(grid, map, robotCount, traffic);
        var steps = (int)Math.Round(seconds / Dt);

        // 按「零速成因」分类统计：这是本探针的核心产出。
        var zeroPhases = new Dictionary<string, int>();
        var zeroReasons = new Dictionary<string, int>();
        var zeroTotal = 0;
        var zeroWithoutPath = 0;
        var zeroInManualMode = 0;
        var zeroNoDestination = 0;

        // 「卡住超过 1 秒」的行车记录：这些才是人眼看得见的卡顿。
        var stuckEpisodes = new List<(int RobotId, int StartStep, int Length, string Why)>();
        var stuckSince = new Dictionary<int, (int Step, string Why)>();

        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            if (step >= 740 && step <= 770)
            {
                var r4 = robots.First(r => r.Id == 4);
                var r5 = robots.First(r => r.Id == 5);
                var r7 = robots.First(r => r.Id == 7);
                var a4 = traffic.Agents.First(a => a.Robot.Id == 4);
                var a5 = traffic.Agents.First(a => a.Robot.Id == 5);
                var a7 = traffic.Agents.First(a => a.Robot.Id == 7);
                Console.WriteLine($"[step {step}] R04: pos=({r4.CurrentCell.Column},{r4.CurrentCell.Row}) v={r4.CurrentSpeed:F3} w={a4.WaitSteps} c={a4.YieldCooldownSteps} esc={a4.YieldEscalations} r={a4.LastReason}");
                Console.WriteLine($"         R05: pos=({r5.CurrentCell.Column},{r5.CurrentCell.Row}) v={r5.CurrentSpeed:F3} w={a5.WaitSteps} c={a5.YieldCooldownSteps} esc={a5.YieldEscalations} r={a5.LastReason}");
                Console.WriteLine($"         R07: pos=({r7.CurrentCell.Column},{r7.CurrentCell.Row}) v={r7.CurrentSpeed:F3} w={a7.WaitSteps} c={a7.YieldCooldownSteps} esc={a7.YieldEscalations} r={a7.LastReason}");
                if (!string.IsNullOrEmpty(traffic.LastArbitration))
                {
                    Console.WriteLine($"         arb: {traffic.LastArbitration}");
                }
            }

            foreach (var agent in traffic.Agents)
            {
                var robot = agent.Robot;
                if (robot.Arrived
                    || robot.CurrentSpeed > 1e-6
                    || robot.IsRotatingNow)
                {
                    stuckSince.Remove(robot.Id);
                    continue;
                }

                zeroTotal++;

                var phaseKey = robot.Phase.ToString();
                zeroPhases[phaseKey] = zeroPhases.GetValueOrDefault(phaseKey) + 1;

                // 记录「零速时车是否真的有可执行路径」——这是区分
                // 「被交通按住」与「根本没有路径可走」的唯一判据。
                if (robot.RemainingRouteMeters <= 1e-6)
                {
                    zeroWithoutPath++;
                }

                if (robot.Mode == RobotMode.Manual)
                {
                    zeroInManualMode++;
                }

                if (robot.NavigationDestination is null)
                {
                    zeroNoDestination++;
                }

                var reasonKey = string.IsNullOrEmpty(agent.LastReason) ? "(空)" : agent.LastReason!;
                var cut = reasonKey.IndexOf(" R", StringComparison.Ordinal);
                if (cut > 0)
                {
                    reasonKey = reasonKey[..cut] + " R**";
                }

                zeroReasons[reasonKey] = zeroReasons.GetValueOrDefault(reasonKey) + 1;

                if (!stuckSince.ContainsKey(robot.Id))
                {
                    stuckSince[robot.Id] = (step, $"{phaseKey}/{reasonKey}");
                }
            }

            // 结算「已经卡了超过 1 秒」的 episode
            var finished = new List<int>();
            foreach (var (id, info) in stuckSince)
            {
                var len = step - info.Step;
                if (len < 100)
                {
                    continue;
                }

                var robot = robots.First(r => r.Id == id);
                if (robot.CurrentSpeed > 1e-6 || robot.IsRotatingNow || robot.Arrived)
                {
                    stuckEpisodes.Add((id, info.Step, len, info.Why));
                    finished.Add(id);
                }
            }

            foreach (var id in finished)
            {
                stuckSince.Remove(id);
            }
        }

        // 收尾：仍在卡的车也算 episode
        foreach (var (id, info) in stuckSince)
        {
            stuckEpisodes.Add((id, info.Step, steps - info.Step, info.Why));
        }

        Console.WriteLine($"场景：{robotCount} 车 · {grid.Columns}×{grid.Rows} 货架仓 · {seconds} 秒 · seed={seed}");
        Console.WriteLine($"全程零速样本={zeroTotal}");
        Console.WriteLine(
            $"  ▸ 无剩余路径={zeroWithoutPath} ({Pct(zeroWithoutPath, zeroTotal)})\n"
            + $"  ▸ Mode=Manual={zeroInManualMode} ({Pct(zeroInManualMode, zeroTotal)})\n"
            + $"  ▸ 无导航目的地={zeroNoDestination} ({Pct(zeroNoDestination, zeroTotal)})");

        Console.WriteLine("零速时的运动阶段（CruisePhase）：");
        foreach (var (phase, count) in zeroPhases.OrderByDescending(kv => kv.Value))
        {
            Console.WriteLine($"  {count,7}  {Pct(count, zeroTotal),7}  {phase}");
        }

        Console.WriteLine("零速时的交通判据（LastReason）：");
        foreach (var (reason, count) in zeroReasons.OrderByDescending(kv => kv.Value).Take(12))
        {
            Console.WriteLine($"  {count,7}  {Pct(count, zeroTotal),7}  {reason}");
        }

        Console.WriteLine($"卡顿 episode（≥1 秒）：{stuckEpisodes.Count} 次");
        var worst = stuckEpisodes.OrderByDescending(e => e.Length).Take(10).ToList();
        foreach (var (id, start, len, why) in worst)
        {
            var r = robots.First(x => x.Id == id);
            var ag = traffic.Agents.First(x => x.Robot.Id == id);
            Console.WriteLine($"  R{id:00}  起于 step {start,6}  长 {len,6} 步（{len * Dt,5:F1} s）  pos=({r.CurrentCell.Column},{r.CurrentCell.Row}) dir={Robot.DirectionFromRadians(r.Snapshot.HeadingRadians)} goal=({r.NavigationDestination?.Column},{r.NavigationDestination?.Row}) wait={ag.WaitSteps} tenure={ag.WaitTenureSteps} yld={ag.YieldEscalations}  {why}");
        }

        Console.WriteLine("工作台交付单数分布（WS 1~8）：");
        foreach (var ws in Rcs.Core.Grid.WarehouseLayout.Workstations)
        {
            var count = wsSource.WorkstationCompletedCounts.GetValueOrDefault(ws.Id, 0);
            var side = ws.IsRightSide ? "右" : "左";
            Console.WriteLine($"  WS{ws.Id} ({side}侧 @ {ws.CenterCell}): {count} 单");
        }

        Console.WriteLine("汇总：" + traffic.Metrics.Summary());

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    private static string Pct(int part, int total)
        => total == 0 ? "-" : $"{part * 100.0 / total:F1}%";

    /// <summary>与 <c>MainForm.CreateDefaultShelfWarehouseMap</c> 完全一致的 36×24 货架仓。</summary>
    private static GridObstacleMap BuildShelfWarehouseMap()
    {
        var map = new GridObstacleMap(36, 24);

        int[][] colBlocks =
        [
            [6, 9],
            [13, 16],
            [20, 23],
            [27, 30],
        ];

        int[][] shelfPairs =
        [
            [3, 4],
            [7, 8],
            [11, 12],
            [15, 16],
            [19, 20],
        ];

        foreach (var cb in colBlocks)
        {
            foreach (var sp in shelfPairs)
            {
                map.FillRect(cb[0], sp[0], cb[1], sp[1]);
            }
        }

        return map;
    }

    /// <summary>
    /// 按 UI 的投放规则生成机器人：优先可原地旋转的空闲格，尽量分散。
    /// </summary>
    private static List<Robot> SpawnRobots(
        GridDefinition grid, GridObstacleMap map, int count, TrafficCoordinator traffic)
    {
        var spec = RobotPhysicalSpec.ForGrid(grid);
        var policy = new Rcs.Core.Navigation.ClearancePolicy(map, grid, spec);

        var pool = new List<GridPoint>();
        for (var row = 0; row < grid.Rows; row++)
        {
            for (var col = 0; col < grid.Columns; col++)
            {
                var cell = new GridPoint(col, row);
                if (!map.IsBlocked(cell) && policy.CanRotateInPlace(cell))
                {
                    pool.Add(cell);
                }
            }
        }

        var robots = new List<Robot>(count);
        for (var i = 0; i < count; i++)
        {
            var cell = pool[i * pool.Count / Math.Max(count, 1)];
            var robot = new Robot(i + 1, grid, cell, GridDirection.East);
            robot.SetObstacleMap(map);
            robots.Add(robot);

            // 与 UI 一致：RoamEnabled 逐台开启，协调器负责派五阶段工作流。
            traffic.Register(robot).RoamEnabled = true;
        }

        return robots;
    }
}
