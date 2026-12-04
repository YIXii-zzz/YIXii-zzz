using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>临时诊断：停止续签后车为何仍不停下。</summary>
internal static class StopDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    public static void Run()
    {
        var map = GridObstacleMap.From(Grid);
        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 2.2d,
            GrantHorizonMeters = 0.2d,
            MaxChainedContracts = 1,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        robot.NavigateTo(new GridPoint(27, 15));

        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

        Console.WriteLine($"首份契约数={chain.Registry.OfRobot(robot.Id).Count}");
        foreach (var a in chain.Registry.OfRobot(robot.Id))
        {
            Console.WriteLine($"  c{a.ContractId} [{a.Contract.StartMeters:F3}, {a.Contract.EndMeters:F3})");
        }

        robot.SegmentGateEnabled = true;
        chain.GrantEnabled = false;

        Console.WriteLine();
        Console.WriteLine("step  along   limit   granted stopped arrived speed");
        for (var step = 0; step < 900; step++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

            var along = robot.DistanceAlongMeters;
            var limit = chain.Registry.GrantedThroughMeters(robot.Id, along);
            var limitText = double.IsNegativeInfinity(limit) ? "  -inf" : $"{limit,6:F2}";

            if (step % 5 == 0 || robot.IsStopped || robot.Arrived)
            {
                Console.WriteLine(
                    $"{step,4} {along,6:F3} {limitText} "
                    + $"{robot.GrantedThroughSegment,7} {robot.IsStopped,7} "
                    + $"{robot.Arrived,7} {robot.Snapshot.SpeedMetersPerSecond,6:F2}");
            }

            if (robot.Arrived)
            {
                Console.WriteLine("已到达终点");
                break;
            }
        }

        robot.Dispose();
    }
}
