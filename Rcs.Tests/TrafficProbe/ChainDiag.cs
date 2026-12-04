using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>临时诊断：单契约基线与续签的链长差异到底在哪。</summary>
internal static class ChainDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    public static void Run()
    {
        var map = GridObstacleMap.From(Grid);

        Console.WriteLine("=== 续签 vs 单契约基线：逐配置链长观测 ===");
        Console.WriteLine("配置                                   签发 拒绝 观测步 断链步 断链率 平均覆盖 最大覆盖");

        Probe(map, "续签 horizon=2.2 上限=4 上限秒=0.5", new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 2.2d,
            MaxChainedContracts = 4,
        });

        Probe(map, "单契约 horizon=0.2 上限=1 上限秒=0.5", new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 0.2d,
            MaxChainedContracts = 1,
        });

        Probe(map, "单契约 horizon=0.2 上限=1 上限秒=3.0", new ContractTimingOptions
        {
            MaxContractSeconds = 3.0d,
            GrantHorizonMeters = 0.2d,
            MaxChainedContracts = 1,
        });
    }

    private static void Probe(GridObstacleMap map, string label, ContractTimingOptions options)
    {
        var chain = new ContractChainExtender(Grid, map, options);

        var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        robot.NavigateTo(new GridPoint(25, 15));

        for (var i = 0; i < 600; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        }

        var s = chain.Stats;
        var maxCover = 0d;
        foreach (var (_, r) in chain.PerRobot)
        {
            maxCover = Math.Max(maxCover, r.MaxCoverMeters);
        }

        Console.WriteLine(
            $"{label,-42} {chain.Registry.IssuedCount,4} {chain.Registry.RejectedCount,4} "
            + $"{s.StepsObserved,6} {s.BrokenSteps,6} {s.BrokenRatio,6:P1} "
            + $"{s.AverageCoverMeters,8:F2} {maxCover,8:F2}");

        robot.Dispose();
    }
}
