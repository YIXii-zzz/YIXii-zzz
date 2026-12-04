using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>临时诊断：契约授权上界、段授权上界与真实运动三者是否对齐。</summary>
internal static class GateDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    public static void Run()
    {
        var map = GridObstacleMap.From(Grid);
        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 2.2d,
            MaxChainedContracts = 8,
        };
        var chain = new ContractChainExtender(Grid, map, options);

        var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        robot.NavigateTo(new GridPoint(27, 15));

        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        robot.SegmentGateEnabled = true;

        Console.WriteLine("段列表（前 8 段）：");
        for (var i = 0; i < Math.Min(8, robot.Segments.Count); i++)
        {
            var s = robot.Segments[i];
            Console.WriteLine($"  seg{i} [{s.StartMeters:F3}, {s.EndMeters:F3}) turn={s.EndsInTurn}");
        }

        Console.WriteLine();
        Console.WriteLine("契约列表（前 8 份）：");
        foreach (var a in chain.Registry.OfRobot(robot.Id).Take(8))
        {
            Console.WriteLine(
                $"  c{a.ContractId} [{a.Contract.StartMeters:F3}, "
                + $"{a.Contract.EndMeters:F3}) 格数={a.Contract.Cells.Count}");
        }

        Console.WriteLine();
        Console.WriteLine("step  along   limit   granted stopped speed   stalled");
        var lastAlong = robot.DistanceAlongMeters; var stalled = 0; var moved = 0;

        for (var step = 0; step < 1300; step++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

            var along = robot.DistanceAlongMeters;
            var limit = chain.Registry.GrantedThroughMeters(robot.Id, along);
            var limitText = double.IsNegativeInfinity(limit) ? "  -inf" : $"{limit,6:F2}";
            var speed = robot.Snapshot.SpeedMetersPerSecond;
            var isStalled = speed <= 1e-6d && !robot.Arrived;

            if (isStalled) stalled++; else moved++;

            if (step % 40 == 0 || robot.Arrived)
            {
                Console.WriteLine(
                    $"{step,4} {along,6:F3} {limitText} "
                    + $"{robot.GrantedThroughSegment,7} {robot.IsStopped,7} {speed,6:F2} "
                    + $"{isStalled,7}   arr={robot.Arrived}");
            }

            lastAlong = along;

            if (robot.Arrived)
            {
                Console.WriteLine($"已到达：moved={moved} stalled={stalled}");
                break;
            }
        }

        Console.WriteLine($"汇总：moved={moved} stalled={stalled} ratio={(double)stalled / Math.Max(1, moved + stalled):P1}");

        robot.Dispose();
    }
}
