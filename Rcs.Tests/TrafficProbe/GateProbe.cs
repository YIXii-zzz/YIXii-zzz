using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>最小区分实验</b>：契约链断裂后，车继续前进的距离由谁决定？
/// <para>
/// <b>背景：</b>lease-trace 显示 step 564 契约数已归零（链尾 -inf），
/// 但车仍以 0.92 m/s 前进 0.274 m 才在段末停住。需要区分两种解释：
/// </para>
/// <list type="number">
///   <item><b>解释 A（授权门控太松）：</b>门控判据是
///         <c>_activeSegmentIndex &lt;= _grantedThroughSegment</c>，
///         只要当前段编号 ≤ 授权上界就整段放行，与契约是否仍存在无关。
///         此时 <c>GrantSegmentThrough</c> 是否收缩都无济于事——
///         因为收缩的下限保护会把当前段留住。</item>
///   <item><b>解释 B（契约结算滞后）：</b>契约仍在，只是本步尚未结算，
///         车的运动是合法的。</item>
/// </list>
/// <para>
/// <b>判别方法：</b>在断链瞬间直接查询「当前段是否被任何活跃契约的格覆盖」。
/// 若答案是否，则车正在走一段<b>没有任何契约支撑</b>的路 → 解释 A 成立。
/// </para>
/// </summary>
internal static class GateProbe
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    public static int Run()
    {
        Console.WriteLine("=== 最小区分实验：断链后车为何仍在走 ===");
        Console.WriteLine();

        var map = GridObstacleMap.From(Grid);
        var chain = new ContractChainExtender(Grid, map);

        using var robot = new Robot(1, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new Rcs.Core.Pathfinding.AStarPathfinder();
        robot.NavigateTo(new GridPoint(27, 15));

        chain.Step(new IRobot[] { robot }, Dt);
        robot.SegmentGateEnabled = true;

        var found = 0;

        for (var step = 0; step < 1200; step++)
        {
            robot.Advance(Dt);
            chain.Step(new IRobot[] { robot }, Dt);

            var held = chain.Registry.OfRobot(robot.Id);
            var hasAnyContract = held.Count > 0;

            if (hasAnyContract)
            {
                continue;
            }

            // 无任何契约的时刻：检查当前段是否被契约覆盖（必然否），
            // 以及车是否仍在移动。
            var speed = robot.Snapshot.SpeedMetersPerSecond;
            if (speed <= 1e-6d)
            {
                continue;
            }

            var seg = robot.CurrentSegment;
            var segIndex = seg?.Index ?? -1;

            if (found < 8)
            {
                found++;
                Console.WriteLine(
                    $"step {step,4}: 契约数=0 但速度={speed:F3} m/s"
                    + $" 弧长={robot.DistanceAlongMeters:F3}"
                    + $" 当前段={segIndex} 段范围=[{seg?.StartMeters:F3},{seg?.EndMeters:F3})"
                    + $" 段授权={robot.GrantedThroughSegment}");
                Console.WriteLine(
                    $"          门控判据 IsSegmentGranted="
                    + $"{robot.IsSegmentGranted}"
                    + $"（判据：段号 {segIndex} <= 授权上界 {robot.GrantedThroughSegment}）");

                if (seg is { } s)
                {
                    var covered = s.Cells
                        .Count(c => held.Any(a => a.Contract.Cells.Contains(c)));
                    Console.WriteLine(
                        $"          当前段 {s.Cells.Count} 格中有 {covered} 格被活跃契约覆盖"
                        + $"（活跃契约数 {held.Count}）");
                }
            }

            if (found >= 8)
            {
                break;
            }
        }

        Console.WriteLine();
        if (found == 0)
        {
            Console.WriteLine("结论：断链时车总是立即停住 → 解释 B（契约结算滞后）或门控有效。");
        }
        else
        {
            Console.WriteLine(
                "结论：断链后车仍在移动（见上），且当前段未被任何契约覆盖 "
                + "→ 段门控只看段号不看契约，" + "「已授权」在契约消失后依然成立" + "。");
        }

        Console.WriteLine();
        Console.WriteLine("GATE PROBE DONE");
        return 0;
    }
}
