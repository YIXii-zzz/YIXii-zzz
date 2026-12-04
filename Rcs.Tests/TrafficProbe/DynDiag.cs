using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 动态冲突点诊断：在标准 8 车漫游场景下统计冲突点是否真的产生、
/// 以及「有路权却零速」的样本来自哪一条判据。
/// </summary>
internal static class DynDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;
    private const double ScenarioSeconds = 60.0;
    private const int RobotCount = 8;
    private const int Seed = 20261127;

    public static void Run()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: Seed) { RoamEnabled = true };

        var spawns = new[]
        {
            new GridPoint(2, 2), new GridPoint(15, 2), new GridPoint(27, 2),
            new GridPoint(2, 15), new GridPoint(27, 15),
            new GridPoint(2, 27), new GridPoint(15, 27), new GridPoint(27, 27),
        };

        var robots = new List<Robot>(RobotCount);
        for (var i = 0; i < RobotCount; i++)
        {
            var robot = new Robot(i + 1, Grid, spawns[i % spawns.Length], GridDirection.East);
            robot.SetObstacleMap(map);
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        var steps = (int)Math.Round(ScenarioSeconds / Dt);
        var conflictSteps = 0;
        var maxConflicts = 0;
        var ownerSteps = 0;
        var waiterSteps = 0;

        // 「零速」样本按 LastReason 归类：这才是找出新增停车来自哪条判据的唯一办法。
        var zeroReasons = new Dictionary<string, int>();
        var zeroTotal = 0;

        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);

            if (traffic.DynamicConflictCount > 0)
            {
                conflictSteps++;
                maxConflicts = Math.Max(maxConflicts, traffic.DynamicConflictCount);
            }

            foreach (var agent in traffic.Agents)
            {
                var reason = agent.LastReason ?? "(空)";
                if (!agent.Robot.Arrived && agent.Robot.CurrentSpeed <= 1e-6 && !agent.Robot.IsRotatingNow)
                {
                    zeroTotal++;
                    var key = reason.Length == 0 ? "(空)" : reason;
                    // 归并：去掉具体车号，只看判据种类。
                    var idx = key.IndexOf(" R");
                    if (idx > 0)
                    {
                        key = key[..idx] + " R**";
                    }

                    zeroReasons[key] = zeroReasons.GetValueOrDefault(key) + 1;

                    if (reason.Contains("路口"))
                    {
                        waiterSteps++;
                    }
                }

                if (reason.Contains("路口") && agent.Robot.CurrentSpeed > 1.0)
                {
                    ownerSteps++;
                }
            }

            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }
        }

        Console.WriteLine($"动态冲突点：出现步数={conflictSteps}/{steps} 峰值={maxConflicts}");
        Console.WriteLine($"路口等待（零速）样本={waiterSteps}  路口持有者高速通过样本={ownerSteps}");
        Console.WriteLine($"零速样本合计={zeroTotal}，按判据归类：");
        foreach (var (reason, count) in zeroReasons.OrderByDescending(kv => kv.Value))
        {
            Console.WriteLine($"  {count,6}  {reason}");
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }
}
