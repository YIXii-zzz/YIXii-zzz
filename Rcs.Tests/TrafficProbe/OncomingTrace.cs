using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

internal static class OncomingTrace
{
    private const double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.From(grid);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(grid, map, seed: 5) { RoamEnabled = true };
        engine.Traffic = traffic;

        var r1 = new Robot(1, grid, new GridPoint(8, 15), GridDirection.East) { Pathfinder = new AStarPathfinder() };
        r1.SetObstacleMap(map);
        var r2 = new Robot(2, grid, new GridPoint(20, 15), GridDirection.West) { Pathfinder = new AStarPathfinder() };
        r2.SetObstacleMap(map);

        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;
        Console.WriteLine($"R01 NavigateTo(20,15) = {r1.NavigateTo(new GridPoint(20, 15)).Found}");
        Console.WriteLine($"R02 NavigateTo(8,15)  = {r2.NavigateTo(new GridPoint(8, 15)).Found}");
        Console.WriteLine($"R01 目的地 = {r1.NavigationDestination?.ToString() ?? "-"}");
        Console.WriteLine($"R02 目的地 = {r2.NavigationDestination?.ToString() ?? "-"}");

        for (var i = 0; i < 4000; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            if (i % 100 == 0)
            {
                var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
                var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
                Console.WriteLine(
                    $"step={i,5} R01({r1.CurrentCell.Column,2},{r1.CurrentCell.Row,2}) v={r1.CurrentSpeed:F2} on={a1.OncomingOpponentId} oc={a1.OncomingYieldSteps,3} yc={a1.YieldCooldownSteps,3} wait={a1.WaitSteps,4} reason={a1.LastReason}");
                Console.WriteLine(
                    $"           R02({r2.CurrentCell.Column,2},{r2.CurrentCell.Row,2}) v={r2.CurrentSpeed:F2} on={a2.OncomingOpponentId} oc={a2.OncomingYieldSteps,3} yc={a2.YieldCooldownSteps,3} wait={a2.WaitSteps,4} reason={a2.LastReason}");
            }

            if (r1.NavigationDestination is null && r2.NavigationDestination is null)
            {
                Console.WriteLine($"双方到达于 step={i}（目的地已清空）");
                return;
            }
        }

        Console.WriteLine("60 s 内未双双到达");
    }
}
