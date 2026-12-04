using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 诊断复现：前车从工作台驶出到 (1,3) 并左转朝北，后车在工作台 (0,3) 出生准备直行，
/// 观察前车为何被卡住。
/// </summary>
internal static class WorkstationSpawnDiag
{
    private const double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = new GridObstacleMap(36, 24);
        // 货架区域
        map.FillRect(10, 2, 14, 3);
        map.FillRect(10, 8, 14, 3);
        map.FillRect(10, 14, 14, 3);
        map.FillRect(10, 20, 14, 3);

        var traffic = new TrafficCoordinator(grid, map, seed: 7)
        {
            RoamEnabled = true,
            OneWayFlowEnabled = true,
        };

        var ws = WarehouseLayout.Workstations[0]; // CenterCell=(0,3), ExitCell=(1,3)
        Console.WriteLine($"工作台: Center={ws.CenterCell}, Exit={ws.ExitCell}");

        // 1. 前车 R01 从 CenterCell (0, 3) 出发
        var r1 = new Robot(1, grid, ws.CenterCell, GridDirection.East)
        {
            Pathfinder = new AStarPathfinder(),
        };
        r1.SetObstacleMap(map);
        var a1 = traffic.Register(r1);
        a1.RoamEnabled = true;

        var robots = new List<Robot> { r1 };

        // 步进让 R01 开始行进到 (1, 3)
        Console.WriteLine("--- R01 开始驶出工作台 ---");
        var r1LeftTurned = false;
        Robot? r2 = null;
        TrafficAgent? a2 = null;

        for (var step = 0; step < 2000; step++)
        {
            traffic.Step(Dt);
            foreach (var r in robots)
            {
                r.Advance(Dt);
            }

            // 当 R01 到达 (1, 3) 且开始左转（或已转向朝北）
            var headingDeg = r1.Snapshot.HeadingRadians * 180.0 / Math.PI;
            if (!r1LeftTurned && r1.CurrentCell == ws.ExitCell)
            {
                // 当车头开始向上/转弯时，生成后车 R02
                if (r2 is null)
                {
                    Console.WriteLine($"[step={step}] R01 到达 ExitCell，朝向={headingDeg:F1}°，开始生成后车 R02...");
                    r2 = new Robot(2, grid, ws.CenterCell, GridDirection.East)
                    {
                        Pathfinder = new AStarPathfinder(),
                    };
                    r2.SetObstacleMap(map);
                    robots.Add(r2);
                    a2 = traffic.Register(r2);
                    a2.RoamEnabled = true;
                    r1LeftTurned = true;
                }
            }

            if (step % 10 == 0 && r2 is not null)
            {
                var h1 = r1.Snapshot.HeadingRadians * 180.0 / Math.PI;
                var h2 = r2.Snapshot.HeadingRadians * 180.0 / Math.PI;
                Console.WriteLine(
                    $"step={step,4} R01({r1.Snapshot.XMeters:F3},{r1.Snapshot.YMeters:F3}) v={r1.CurrentSpeed:F2} h={h1,5:F0}° rotFz={r1.IsRotationFrozen} cap={r1.TrafficSpeedCap?.ToString("F2") ?? "inf"} reason=[{a1.LastReason}] wait={a1.WaitSteps} arb=[{traffic.LastArbitration}]");
                Console.WriteLine(
                    $"          R02({r2.Snapshot.XMeters:F3},{r2.Snapshot.YMeters:F3}) v={r2.CurrentSpeed:F2} h={h2,5:F0}° rotFz={r2.IsRotationFrozen} cap={r2.TrafficSpeedCap?.ToString("F2") ?? "inf"} reason=[{a2?.LastReason}] wait={a2?.WaitSteps}");
            }

            if (r2 is not null && step > 600)
            {
                break;
            }
        }
    }
}
