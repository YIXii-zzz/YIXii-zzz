using Rcs.Core.Grid;
using Rcs.Core.Navigation;
using Rcs.Core.Robots;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 诊断：工作台中心格能否原地旋转、以及「为什么添加机器人报无空闲工作台」。
/// <para>只读诊断，不参与生产逻辑。</para>
/// </summary>
internal static class WsSpawnDiag
{
    public static void Run()
    {
        var grid = new GridDefinition(36, 24, 0.55);
        var map = BuildShelfWarehouseMap();
        var spec = RobotPhysicalSpec.ForGrid(grid);
        var policy = new ClearancePolicy(map, grid, spec);

        Console.WriteLine($"车体: 长={spec.BodyLengthMeters:F4}m 宽={spec.BodyWidthMeters:F4}m");
        Console.WriteLine($"外接圆={spec.CircumscribedRadiusMeters:F4}m 边距={spec.SafetyMarginMeters:F3}m");
        Console.WriteLine($"格宽={grid.CellMeters:F3}m 半格={grid.CellMeters / 2d:F4}m");
        Console.WriteLine($"旋转需净空={spec.CircumscribedRadiusMeters + spec.SafetyMarginMeters:F4}m");
        Console.WriteLine();

        foreach (var ws in WarehouseLayout.Workstations)
        {
            var center = ws.CenterCell;
            var clearance = policy.RotationClearance(center);
            Console.WriteLine($"WS{ws.Id} 中心=({center.Column},{center.Row}) "
                + $"blocked={map.IsBlocked(center)} "
                + $"净空={clearance:F4}m "
                + $"CanRotate={policy.CanRotateInPlace(center)}");
            Console.WriteLine($"     ExitCell=({ws.ExitCell.Column},{ws.ExitCell.Row}) "
                + $"blocked={map.IsBlocked(ws.ExitCell)} CanRotate={policy.CanRotateInPlace(ws.ExitCell)}");
            Console.WriteLine($"     BelowEntrance=({ws.BelowEntranceCell.Column},{ws.BelowEntranceCell.Row}) "
                + $"CanRotate={policy.CanRotateInPlace(ws.BelowEntranceCell)}");
            Console.WriteLine($"     BelowCenter=({ws.BelowCenterCell.Column},{ws.BelowCenterCell.Row}) "
                + $"CanRotate={policy.CanRotateInPlace(ws.BelowCenterCell)}");
        }
    }

    private static GridObstacleMap BuildShelfWarehouseMap()
    {
        var map = new GridObstacleMap(36, 24);

        int[][] colBlocks =
        {
            new[] { 10, 14 },
            new[] { 17, 21 },
            new[] { 24, 28 },
            new[] { 31, 34 },
        };
        int[][] shelfPairs =
        {
            new[] { 2, 3 },
            new[] { 7, 8 },
            new[] { 12, 13 },
            new[] { 17, 18 },
            new[] { 21, 22 },
        };

        foreach (var cb in colBlocks)
        {
            foreach (var sp in shelfPairs)
            {
                map.FillRect(cb[0], sp[0], cb[1], sp[1]);
            }
        }

        return map;
    }
}
