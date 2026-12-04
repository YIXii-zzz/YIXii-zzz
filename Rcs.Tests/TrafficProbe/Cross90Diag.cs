using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>90° 夹角路口场景复现</b>：两车朝向垂直、贴邻格，必须一方直接通过、一方停车等待后通过。
/// <para>
/// 复现用户截图的四种相对位置（对角 / 正交邻格 / 同格行 / 同格列），
/// 逐车打印每步的 LastReason，定位「双方都被判停」到底出自哪条判据。
/// </para>
/// </summary>
internal static class Cross90Diag
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private static readonly double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        Console.WriteLine("=== 90° 夹角路口复现 ===");

        // 场景 1：对角邻格，橙车东行、蓝车南行 → 交汇格 = (11,15)
        //   橙 (10,15)E 蓝 (11,14)S
        Run("对角邻格 · 东×南", new GridPoint(10, 15), GridDirection.East, new GridPoint(11, 14), GridDirection.South,
            new GridPoint(20, 15), new GridPoint(11, 20));

        // 场景 2：正交邻格，橙车东行、蓝车南行
        //   橙 (10,15)E 蓝 (11,15)S
        Run("正交邻格 · 东×南", new GridPoint(10, 15), GridDirection.East, new GridPoint(11, 15), GridDirection.South,
            new GridPoint(20, 15), new GridPoint(11, 20));

        // 场景 3：对角邻格，橙车东行、蓝车北行
        Run("对角邻格 · 东×北", new GridPoint(10, 15), GridDirection.East, new GridPoint(11, 14), GridDirection.North,
            new GridPoint(20, 15), new GridPoint(11, 5));

        // 场景 4：正交邻格，橙车东行、蓝车北行
        Run("正交邻格 · 东×北", new GridPoint(10, 15), GridDirection.East, new GridPoint(11, 15), GridDirection.North,
            new GridPoint(20, 15), new GridPoint(11, 5));
    }

    private static void Run(
        string name, GridPoint cellA, GridDirection dirA, GridPoint cellB, GridDirection dirB,
        GridPoint goalA, GridPoint goalB)
    {
        Console.WriteLine();
        Console.WriteLine($"--- {name} : R01@{cellA}{dirA} R02@{cellB}{dirB} ---");

        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 5) { RoamEnabled = false };

        var r1 = NewRobot(1, cellA, dirA, map);
        var r2 = NewRobot(2, cellB, dirB, map);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;

        if (!r1.NavigateTo(goalA).Found || !r2.NavigateTo(goalB).Found)
        {
            Console.WriteLine("  寻路失败，跳过");
            r1.Dispose();
            r2.Dispose();
            return;
        }

        var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
        var a2 = traffic.Agents.First(a => a.Robot.Id == 2);

        var bothStoppedSteps = 0;
        var r1MinCruise = double.MaxValue;
        var r2MinCruise = double.MaxValue;
        var r1ArrivedAt = -1;
        var r2ArrivedAt = -1;
        string? firstBothStopped = null;

        for (var step = 0; step < 1200; step++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            if (r1.Arrived && r1ArrivedAt < 0) { r1ArrivedAt = step; }
            if (r2.Arrived && r2ArrivedAt < 0) { r2ArrivedAt = step; }

            // 巡航段最低速：到达前、已离开起点格。
            if (!r1.Arrived && r1.RemainingRouteMeters > Grid.CellMeters)
            {
                r1MinCruise = Math.Min(r1MinCruise, r1.CurrentSpeed);
            }

            if (!r2.Arrived && r2.RemainingRouteMeters > Grid.CellMeters)
            {
                r2MinCruise = Math.Min(r2MinCruise, r2.CurrentSpeed);
            }

            var bothStopped = !r1.Arrived && !r2.Arrived
                && r1.CurrentSpeed <= 1e-6 && r2.CurrentSpeed <= 1e-6;
            if (bothStopped)
            {
                bothStoppedSteps++;
                firstBothStopped ??=
                    $"step={step} R01[{r1.CurrentCell} {a1.LastReason ?? "空"}] R02[{r2.CurrentCell} {a2.LastReason ?? "空"}]";
            }

            // R01 在「reason=空」却零速时的完整内部状态：这是 39% 黑箱的唯一入口。
            if (step is 200 or 400 or 600)
            {
                Console.WriteLine(
                    $"    step={step} R01: v={r1.CurrentSpeed:F4} rot={r1.IsRotatingNow} "
                    + $"gate={r1.SegmentGateEnabled} granted={r1.IsSegmentGranted} through={r1.GrantedThroughSegment} "
                    + $"seg={(r1.CurrentSegment?.Index.ToString() ?? "-")}/{r1.Segments.Count} "
                    + $"rem={r1.RemainingRouteMeters:F2} phase={r1.Phase} reason={a1.LastReason ?? "空"} "
                    + $"escal={a1.YieldEscalations} cooldown={a1.YieldCooldownSteps} retreat={a1.RetreatPending}");
            }

            if (r1.Arrived && r2.Arrived)
            {
                break;
            }
        }

        Console.WriteLine($"  双方同时零速步数={bothStoppedSteps}");
        if (firstBothStopped is not null)
        {
            Console.WriteLine($"  首次同时零速：{firstBothStopped}");
        }

        Console.WriteLine(
            $"  巡航最低速 R01={(r1MinCruise == double.MaxValue ? -1 : r1MinCruise):F3} "
            + $"R02={(r2MinCruise == double.MaxValue ? -1 : r2MinCruise):F3}  最高速={r1.MaxSpeed:F2}");

        var a1Final = traffic.Agents.First(a => a.Robot.Id == 1);
        var a2Final = traffic.Agents.First(a => a.Robot.Id == 2);
        Console.WriteLine(
            $"  到达：R01={r1.Arrived}({r1ArrivedAt}步) R02={r2.Arrived}({r2ArrivedAt}步)  "
            + $"R01末reason={a1Final.LastReason ?? "空"} R02末reason={a2Final.LastReason ?? "空"}");

        r1.Dispose();
        r2.Dispose();
    }

    private static Robot NewRobot(int id, GridPoint cell, GridDirection dir, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, cell, dir);
        robot.SetObstacleMap(map);
        return robot;
    }
}
