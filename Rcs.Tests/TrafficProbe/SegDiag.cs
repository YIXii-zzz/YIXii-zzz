using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>临时诊断：GrantedThroughSegment 的逐段判定过程。</summary>
internal static class SegDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    public static void Run()
    {
        var map = GridObstacleMap.From(Grid);
        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 2.2d,
            MaxChainedContracts = 6,
        };

        var chain = new ContractChainExtender(Grid, map, options);
        chain.Diagnostics = (id, along2, chainEnd, target, start, len) =>
            Console.WriteLine(
                $"  [续签] id={id} along={along2:F3} chainEnd={chainEnd:F3} "
                + $"target={target:F3} start={start:F3} len={len:F3}");

        var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        robot.NavigateTo(new GridPoint(27, 15));

        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

        var along = robot.DistanceAlongMeters;
        var limit = chain.Registry.GrantedThroughMeters(robot.Id, along);

        Console.WriteLine($"along={along:F3} 连续授权上界={limit:F3}");
        Console.WriteLine("契约：");
        foreach (var a in chain.Registry.OfRobot(robot.Id).OrderBy(x => x.Contract.StartMeters))
        {
            Console.WriteLine($"  [{a.Contract.StartMeters:F3}, {a.Contract.EndMeters:F3})");
        }

        Console.WriteLine("段（判定逐段）：");
        var segs = robot.Segments;
        for (var i = 0; i < Math.Min(8, segs.Count); i++)
        {
            var s = segs[i];
            var skipped = s.EndMeters <= along + 1e-6d;
            var over = s.EndMeters > limit + 1e-6d;
            Console.WriteLine(
                $"  seg{i} [{s.StartMeters:F3}, {s.EndMeters:F3}) "
                + $"已走过={skipped} 越过上界={over}");
        }

        Console.WriteLine($"GrantedThroughSegment = {chain.Registry.GrantedThroughSegment(robot.Id, along, segs)}");

        Console.WriteLine();
        Console.WriteLine("拒绝原因分布：");
        foreach (var (r, n) in chain.RejectReasons)
        {
            Console.WriteLine($"  {r} {n}");
        }

        var stats = chain.PerRobot.GetValueOrDefault(robot.Id);
        if (stats is not null)
        {
            Console.WriteLine(
                $"签发={stats.Granted} 拒绝={stats.Rejected} 末次拒因={stats.LastRejectReason}");
        }

        robot.Dispose();
    }
}
