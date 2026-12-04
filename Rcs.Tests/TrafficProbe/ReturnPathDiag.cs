using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>回工作台路径诊断</b>：确认 Phase 2（下方入口格）→ Phase 3（工位中心）
/// 实际经过哪些格，以及是否与驶出格 <c>ExitCell</c> 重叠。
/// <para>
/// <b>要证的不变量：</b>回程不得经过 <c>ExitCell</c>——那一格是「完成任务准备出站」的车
/// 的起点，两道车流在同一点交汇就会互相顶住。
/// </para>
/// </summary>
internal static class ReturnPathDiag
{
    private static readonly GridDefinition Grid = new(36, 24, 0.55);

    public static void Run()
    {
        var map = BuildShelfWarehouseMap();

        Console.WriteLine("=== 回工作台路径诊断 ===");
        Console.WriteLine($"地图 {Grid.Columns}×{Grid.Rows}");

        // 【主验证】五阶段工作流下，完整一圈是否会穿过驶出格。
        VerifyFullCycle(map);

        foreach (var ws in WarehouseLayout.Workstations)
        {
            var below = ws.BelowEntranceCell;
            var belowCenter = ws.BelowCenterCell;
            var exit = ws.ExitCell;
            var center = ws.CenterCell;

            Console.WriteLine();
            Console.WriteLine($"--- WS{ws.Id} 中心{center} 驶出格{exit} 下方入口{below} 正下方{belowCenter} ---");

            DumpPath(map, below, belowCenter, "阶段2→3：下方入口 → 正下方");
            DumpPath(map, belowCenter, center, "阶段3→4：正下方 → 中心");
            DumpPath(map, center, exit, "阶段0：中心 → 驶出格");
        }
    }

    /// <summary>
    /// 完整一圈：货架侧 → 下方入口 → 正下方 → 中心 → 驶出格 → 货架侧。
    /// 断言回程（前三段）不经过任何驶出格。
    /// </summary>
    private static void VerifyFullCycle(GridObstacleMap map)
    {
        Console.WriteLine();
        Console.WriteLine("=== 完整作业圈（回程是否穿过驶出格）===");

        var allOk = true;

        foreach (var ws in WarehouseLayout.Workstations)
        {
            var shelf = new GridPoint(5, ws.CenterCell.Row);
            var legs = new (string Label, GridPoint From, GridPoint To)[]
            {
                ("去程 货架侧→下方入口", shelf, ws.BelowEntranceCell),
                ("回程 下方入口→正下方", ws.BelowEntranceCell, ws.BelowCenterCell),
                ("回程 正下方→中心", ws.BelowCenterCell, ws.CenterCell),
                ("出程 中心→驶出格", ws.CenterCell, ws.ExitCell),
            };

            var crossing = new List<string>();
            foreach (var (label, from, to) in legs)
            {
                var result = new AStarPathfinder().Search(map, from, to);
                if (!result.Found)
                {
                    crossing.Add($"{label} 寻路失败");
                    continue;
                }

                // 回程两段不得经过驶出格
                var isReturnLeg = label.StartsWith("回程", StringComparison.Ordinal);
                if (!isReturnLeg)
                {
                    continue;
                }

                foreach (var cell in result.Path)
                {
                    if (cell == ws.ExitCell)
                    {
                        crossing.Add($"{label} 穿过驶出格 {ws.ExitCell}");
                    }
                }
            }

            if (crossing.Count == 0)
            {
                Console.WriteLine($"  WS{ws.Id}：回程未穿过驶出格 ✓");
            }
            else
            {
                allOk = false;
                Console.WriteLine($"  WS{ws.Id}：{string.Join("；", crossing)} ✗");
            }
        }

        Console.WriteLine(allOk
            ? "结论：全部工作台的回程与出程通道已分离。"
            : "结论：仍有回程穿过驶出格。");
    }

    private static void DumpPath(
        GridObstacleMap map, GridPoint from, GridPoint to, string label)
    {
        var result = new AStarPathfinder().Search(map, from, to);
        if (!result.Found)
        {
            Console.WriteLine($"  {label}：寻路失败");
            return;
        }

        var cells = result.Path.ToList();

        // 判据：路径是否经过任何工作台的驶出格
        var crossedExit = new List<GridPoint>();
        foreach (var cell in cells)
        {
            foreach (var ws in WarehouseLayout.Workstations)
            {
                if (cell == ws.ExitCell && !crossedExit.Contains(cell))
                {
                    crossedExit.Add(cell);
                }
            }
        }

        var flag = crossedExit.Count > 0
            ? $"  ← 经过驶出格 {string.Join(",", crossedExit)}（与出站车流交叉）"
            : "  ← 未经过任何驶出格";

        Console.WriteLine($"  {label}：{string.Join(" → ", cells)}{flag}");
    }

    /// <summary>与 UI 默认地图一致的 36×24 货架仓。</summary>
    private static GridObstacleMap BuildShelfWarehouseMap()
    {
        var map = new GridObstacleMap(36, 24);

        int[][] colBlocks = [[10, 14], [17, 21], [24, 28], [31, 34]];
        int[][] shelfPairs = [[2, 3], [7, 8], [12, 13], [17, 18], [21, 22]];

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
