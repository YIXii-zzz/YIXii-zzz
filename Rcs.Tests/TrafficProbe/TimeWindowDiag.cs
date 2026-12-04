using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 时间窗冲突判定的量化诊断：回答「冲突到底发生在多远之外」。
/// <para>
/// <b>要证的疑问：</b>肉眼观察两车相距六七格（3.5 m 以上）时仍被判冲突并重规划。
/// 若冲突判定的<b>触发距离</b>普遍落在 1~2 格内，说明判定正常、观感是减速造成的错觉；
/// 若大量落在 3 格以外，说明判定本身有缺陷。
/// </para>
/// <para>
/// 做法：不复用协调器内部状态，改为在外部逐帧调用同一套公开 API，
/// 对每个车对统计「据称冲突时，我的冲突点离我多远」。
/// </para>
/// </summary>
internal static class TimeWindowDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        // 场景 A：两车远处正交行驶（相距 7 格），验证是否被误判为路口冲突。
        Console.WriteLine("=== 场景 A：相距 7 格正交行驶（不该有任何冲突）===");
        RunPair(
            new GridPoint(5, 15), GridDirection.East,
            new GridPoint(12, 22), GridDirection.North,
            new GridPoint(25, 15), new GridPoint(12, 5));

        Console.WriteLine();
        Console.WriteLine("=== 场景 B：同向跟车相距 7 格（不该冲突）===");
        RunPair(
            new GridPoint(5, 15), GridDirection.East,
            new GridPoint(12, 15), GridDirection.East,
            new GridPoint(25, 15), new GridPoint(25, 15));

        Console.WriteLine();
        Console.WriteLine("=== 场景 C：全队 8 车漫游，统计冲突触发距离分布 ===");
        RunFleet();
    }

    private static void RunPair(
        GridPoint aStart, GridDirection aDir,
        GridPoint bStart, GridDirection bDir,
        GridPoint aGoal, GridPoint bGoal)
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 11) { RoamEnabled = false };

        using var ra = new Robot(1, Grid, aStart, aDir);
        using var rb = new Robot(2, Grid, bStart, bDir);
        ra.SetObstacleMap(map);
        rb.SetObstacleMap(map);
        ra.Pathfinder = new AStarPathfinder();
        rb.Pathfinder = new AStarPathfinder();

        traffic.Register(ra);
        traffic.Register(rb);
        ra.NavigateTo(aGoal);
        rb.NavigateTo(bGoal);

        var agentA = traffic.Agents.First(x => x.Robot.Id == 1);
        var agentB = traffic.Agents.First(x => x.Robot.Id == 2);

        var reasons = new Dictionary<string, int>();
        var minGapCells = double.MaxValue;

        for (var step = 0; step < 600; step++)
        {
            traffic.Step(Dt);

            var gap = Math.Abs(ra.CurrentCell.Column - rb.CurrentCell.Column)
                + Math.Abs(ra.CurrentCell.Row - rb.CurrentCell.Row);
            if (gap < minGapCells)
            {
                minGapCells = gap;
            }

            foreach (var (id, reason) in new[] { (1, agentA.LastReason), (2, agentB.LastReason) })
            {
                if (reason is null)
                {
                    continue;
                }

                var key = $"{reason}";
                reasons[key] = reasons.GetValueOrDefault(key) + 1;
            }

            ra.Advance(Dt);
            rb.Advance(Dt);
        }

        Console.WriteLine($"  最近曼哈顿格距：{minGapCells:F0}（初始 14）");
        Console.WriteLine($"  原因分布：{(reasons.Count == 0 ? "（全程无任何限速/停让）" : string.Empty)}");
        foreach (var (k, n) in reasons.OrderByDescending(x => x.Value))
        {
            Console.WriteLine($"    {n,5}  {k}");
        }
    }

    private static void RunFleet()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261127) { RoamEnabled = true };

        var spawns = new[]
        {
            new GridPoint(2, 2), new GridPoint(15, 2), new GridPoint(27, 2),
            new GridPoint(2, 15), new GridPoint(27, 15),
            new GridPoint(2, 27), new GridPoint(15, 27), new GridPoint(27, 27),
        };

        var robots = new List<Robot>();
        for (var i = 0; i < spawns.Length; i++)
        {
            var robot = new Robot(i + 1, Grid, spawns[i], GridDirection.East);
            robot.SetObstacleMap(map);
            robot.Pathfinder = new AStarPathfinder();
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        // 统计「稳态距离」：冲突被判定时，我离冲突点还有多少米 / 对方离我多少格。
        var buckets = new SortedDictionary<int, int>();
        for (var step = 0; step < 3000; step++)
        {
            traffic.Step(Dt);

            foreach (var agent in traffic.Agents)
            {
                if (agent.LastReason is not { } r || !r.Contains('R'))
                {
                    continue;
                }

                // 用「到最近他车的中心距」近似冲突距离——粗但足以分辨量级。
                var me = agent.Robot.Snapshot;
                var best = double.MaxValue;
                foreach (var other in traffic.Agents)
                {
                    if (ReferenceEquals(other, agent))
                    {
                        continue;
                    }

                    var o = other.Robot.Snapshot;
                    var d = Math.Sqrt(Math.Pow(me.XMeters - o.XMeters, 2) + Math.Pow(me.YMeters - o.YMeters, 2));
                    if (d < best)
                    {
                        best = d;
                    }
                }

                if (best == double.MaxValue)
                {
                    continue;
                }

                // 按「格」归档（1 格 = 0.55 m）。
                var cells = (int)Math.Round(best / Grid.CellMeters);
                buckets[cells] = buckets.GetValueOrDefault(cells) + 1;
            }

            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }
        }

        var total = buckets.Values.Sum();
        Console.WriteLine($"  冲突判定时「与最近他车距离」分布（总 {total} 次）：");
        foreach (var (cells, n) in buckets)
        {
            var pct = total == 0 ? 0 : n * 100.0 / total;
            var bar = new string('#', (int)Math.Round(pct / 2));
            Console.WriteLine($"    {cells,4} 格  {n,7}  {pct,5:F1}%  {bar}");
        }

        // 关键判读：3 格以外的冲突判定占比。
        var far = buckets.Where(kv => kv.Key >= 3).Sum(kv => kv.Value);
        if (total > 0)
        {
            Console.WriteLine($"  >> 距离 ≥3 格仍判冲突：{far} 次（{far * 100.0 / total:F1}%）");
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }
}
