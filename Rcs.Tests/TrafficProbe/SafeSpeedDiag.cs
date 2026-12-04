using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 验证「冲突记录但无减速」的根因假设：
/// <c>SpeedLimitForConflict</c> 返回的安全速度高于车辆最大速度，因此 cap 实际不起作用，
/// 但代码仍然把 <c>reason</c> 写上、并置 <c>conflictFound</c> 提前 break。
/// <para>
/// 判据：冲突发生时计算 sqrt(2·a·当前车体间距)，若它 &gt; MaxSpeed(1.5)，
/// 则这条冲突<b>无论如何都不可能要求我减速</b>，属于纯噪声。
/// </para>
/// </summary>
internal static class SafeSpeedDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    public static void Run()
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

        var maxSpeed = Robot.DefaultMaxSpeed;
        var accel = Robot.DefaultAcceleration;

        var total = 0;
        var aboveMax = 0;      // 算出来的安全速度 >= 最大速度 → 纯噪声
        var belowMax = 0;
        var gapHistogram = new SortedDictionary<int, int>();

        for (var step = 0; step < 3000; step++)
        {
            traffic.Step(Dt);

            foreach (var agent in traffic.Agents)
            {
                if (agent.LastReason is not { } r || !r.Contains('R'))
                {
                    continue;
                }

                // 找这个原因指向的对手。
                var opponent = traffic.Agents.FirstOrDefault(a =>
                    !ReferenceEquals(a, agent) && r.Contains($"R{a.Robot.Id:00}"));
                if (opponent is null)
                {
                    continue;
                }

                var me = agent.Robot.Snapshot;
                var other = opponent.Robot.Snapshot;

                // 车体表面间距（扣双方安全边距）——与协调器 myGap 同一口径的近似。
                var centerDist = Math.Sqrt(
                    Math.Pow(me.XMeters - other.XMeters, 2) + Math.Pow(me.YMeters - other.YMeters, 2));
                var gap = centerDist
                    - agent.Robot.PhysicalSpec.CircumscribedRadiusMeters
                    - opponent.Robot.PhysicalSpec.CircumscribedRadiusMeters
                    - agent.Robot.PhysicalSpec.SafetyMarginMeters
                    - opponent.Robot.PhysicalSpec.SafetyMarginMeters;

                total++;
                var safe = gap <= 0 ? 0 : Math.Sqrt(2d * accel * gap) - (accel * Dt);
                if (safe >= maxSpeed)
                {
                    aboveMax++;
                }
                else
                {
                    belowMax++;
                }

                var cells = (int)Math.Round(Math.Max(0, gap) / Grid.CellMeters);
                gapHistogram[cells] = gapHistogram.GetValueOrDefault(cells) + 1;
            }

            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }
        }

        Console.WriteLine($"冲突记录总数：{total}");
        Console.WriteLine($"  安全速度 ≥ MaxSpeed(1.5)：{aboveMax} ({aboveMax * 100.0 / Math.Max(1, total):F1}%)  ← 纯噪声，不可能减速");
        Console.WriteLine($"  安全速度 <  MaxSpeed    ：{belowMax} ({belowMax * 100.0 / Math.Max(1, total):F1}%)  ← 真实约束");
        Console.WriteLine();
        Console.WriteLine($"MaxSpeed={maxSpeed} m/s，Accel={accel} m/s²，制动距离=v²/2a={maxSpeed * maxSpeed / (2 * accel):F3} m"
            + $"（{maxSpeed * maxSpeed / (2 * accel) / Grid.CellMeters:F2} 格）");
        Console.WriteLine("冲突时两车车体间距（格）：");
        foreach (var (cells, n) in gapHistogram)
        {
            Console.WriteLine($"  {cells,4} 格  {n,6}");
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }
}
