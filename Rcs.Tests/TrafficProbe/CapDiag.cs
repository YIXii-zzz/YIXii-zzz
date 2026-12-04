using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 时间窗冲突的「是否真的减速」量化诊断。
/// <para>
/// <b>为什么必须区分记录原因与实际减速：</b><c>LastReason</c> 只表示某条判据命中了，
/// 但限速可能远高于当前车速（例如给 cap=1.4 m/s 而车正以 0.3 m/s 蠕行），
/// 那种情况下车根本不会减速。只看原因计数会严重高估问题规模。
/// 这里用<b>实际速度变化</b>判定：把「有原因的步」分成真的减速、匀速、加速三类。
/// </para>
/// </summary>
internal static class CapDiag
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

        var reasonOnly = 0;
        var slowedHard = 0;
        var slowedMild = 0;
        var notSlowed = 0;
        var accelerated = 0;

        var prevSpeed = new Dictionary<int, double>();
        var decelHistogram = new SortedDictionary<int, int>();

        for (var step = 0; step < 3000; step++)
        {
            traffic.Step(Dt);

            foreach (var agent in traffic.Agents)
            {
                var id = agent.Robot.Id;
                var speed = agent.Robot.CurrentSpeed;
                var before = prevSpeed.TryGetValue(id, out var p) ? p : speed;
                prevSpeed[id] = speed;

                if (agent.LastReason is null)
                {
                    continue;
                }

                reasonOnly++;

                // 判断是否真在减速：交限制动的减速度远大于常规加速度。
                var decel = before - speed;
                var normalAccel = Robot.DefaultAcceleration * Dt;

                if (decel > normalAccel * 2d)
                {
                    slowedHard++;
                }
                else if (decel > normalAccel * 0.5d)
                {
                    slowedMild++;
                }
                else if (decel < -normalAccel * 0.5d)
                {
                    accelerated++;
                }
                else
                {
                    notSlowed++;
                }

                // 每 0.25 m/s 一档
                var bucket = (int)Math.Round(decel / 0.25);
                decelHistogram[bucket] = decelHistogram.GetValueOrDefault(bucket) + 1;
            }

            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }
        }

        Console.WriteLine($"有原因记录的步数：{reasonOnly}");
        Console.WriteLine($"  明显减速（>2 倍正常加速度）：{slowedHard} ({slowedHard * 100.0 / Math.Max(1, reasonOnly):F1}%)");
        Console.WriteLine($"  轻微减速：{slowedMild} ({slowedMild * 100.0 / Math.Max(1, reasonOnly):F1}%)");
        Console.WriteLine($"  基本匀速（没受影响）：{notSlowed} ({notSlowed * 100.0 / Math.Max(1, reasonOnly):F1}%)");
        Console.WriteLine($"  反而在加速：{accelerated} ({accelerated * 100.0 / Math.Max(1, reasonOnly):F1}%)");
        Console.WriteLine();
        Console.WriteLine("单步减速度分布（m/s 每步；正常加速度 = "
            + $"{Robot.DefaultAcceleration * Dt:F4}）：");
        foreach (var (b, n) in decelHistogram)
        {
            Console.WriteLine($"  {b * 0.25,6:F2} m/s  {n,6}");
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }
}
