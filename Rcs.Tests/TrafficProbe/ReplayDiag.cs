using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>临时诊断：单台车录制阶段到底发生了什么（不改生产代码）。</summary>
internal static class ReplayDiag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    public static void Run()
    {
        var map = GridObstacleMap.From(Grid);
        var robot = new Robot(1, Grid, new GridPoint(3, 3), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        var builder = new MotionContractBuilder(Grid);

        robot.NavigateTo(new GridPoint(25, 3));

        Console.WriteLine("step  along   rem    cell        cStart cEnd  cLen  cells active");
        for (var step = 0; step < 12; step++)
        {
            var contract = builder.BuildFirst(robot);
            var c = contract is null
                ? "      null"
                : $"{contract.StartMeters,6:F2} {contract.EndMeters,6:F2} {contract.LengthMeters,5:F2} {contract.Cells.Count,5}";

            Console.WriteLine(
                $"{step,4}  {robot.DistanceAlongMeters,6:F2} {robot.RemainingRouteMeters,6:F2} "
                + $"({robot.CurrentCell.Column,2},{robot.CurrentCell.Row,2})  {c}");

            robot.Advance(Robot.SimulationStepSeconds);
        }

        robot.Dispose();
    }
}
