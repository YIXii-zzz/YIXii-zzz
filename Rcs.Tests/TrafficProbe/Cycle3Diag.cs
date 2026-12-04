using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>三车循环等待诊断：定位环为何解不开。</summary>
internal static class Cycle3Diag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private static readonly double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 17);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(14, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(16, 15), GridDirection.South, map);
        var r3 = NewRobot(3, new GridPoint(16, 13), GridDirection.West, map);
        var robots = new[] { r1, r2, r3 };
        foreach (var robot in robots)
        {
            engine.Register(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        traffic.RoamEnabled = true;
        r1.NavigateTo(new GridPoint(20, 15));
        r2.NavigateTo(new GridPoint(16, 25));
        r3.NavigateTo(new GridPoint(5, 13));

        var steps = (int)(90d / Dt);
        for (var step = 0; step < steps; step++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            if (step % 500 == 0)
            {
                Console.WriteLine($"step={step}");
                foreach (var agent in traffic.Agents)
                {
                    var r = agent.Robot;
                    Console.WriteLine(
                        $"  R{r.Id:00} cell={r.CurrentCell} v={r.CurrentSpeed:F3} "
                        + $"granted={r.IsSegmentGranted} through={r.GrantedThroughSegment} "
                        + $"wait={agent.WaitSteps} escal={agent.YieldEscalations} "
                        + $"confWait={agent.ConflictWaitSteps}/{agent.ConflictWaitOwnerId} "
                        + $"confCd={agent.ConflictYieldCooldownSteps} "
                        + $"cool={agent.YieldCooldownSteps} retreat={agent.RetreatPending} "
                        + $"reason={agent.LastReason ?? "空"}");
                }
            }
        }

        // 末段 10 秒（与单测同一段）
        Console.WriteLine();
        Console.WriteLine("=== 末段 10 秒 ===");
        var tailSteps = (int)(10d / Dt);
        var moved = new bool[robots.Length];
        for (var i = 0; i < tailSteps; i++)
        {
            traffic.Step(Dt);
            for (var k = 0; k < robots.Length; k++)
            {
                robots[k].Advance(Dt);
                moved[k] |= robots[k].CurrentSpeed > 0.01;
            }
        }

        for (var k = 0; k < robots.Length; k++)
        {
            var agent = traffic.Agents.First(a => a.Robot.Id == robots[k].Id);
            var r = robots[k];
            var seg = r.CurrentSegment;
            var segText = seg is { } s
                ? $"seg={s.Index} end={s.EndMeters:F4} toEnd={(s.EndMeters - r.DistanceAlongMeters):E3}"
                : "-";
            Console.WriteLine(
                $"  R{r.Id:00} moved={moved[k]} cell={r.CurrentCell} v={r.CurrentSpeed:F3} "
                + $"stopped={r.IsStopped} reason={agent.LastReason ?? "空"} granted={r.IsSegmentGranted} through={r.GrantedThroughSegment} "
                + $"{segText} segCount={r.Segments.Count} rem={r.RemainingRouteMeters:F2} phase={r.Phase} rot={r.IsRotatingNow}");
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }
    }

    private static Robot NewRobot(int id, GridPoint cell, GridDirection dir, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, cell, dir);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }
}
