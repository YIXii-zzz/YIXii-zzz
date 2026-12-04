using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// <b>单车契约生命周期追踪</b>：回答「为什么某台车会处于『契约列表为空』仍在行驶」。
/// <para>
/// <b>定位目标：</b>geom-diag 显示碰撞对的一方总是「契约: 无」，而另一方持有契约。
/// 需要区分三种可能：
/// </para>
/// <list type="number">
///   <item><b>签发失败：</b>续签一直被拒（物理占用 / 时间窗 / 阻挡承诺路线），链从未铺出；</item>
///   <item><b>提前结算：</b>契约被 <c>SettleCompleted</c> 移除，但车还在该契约覆盖的格上；</item>
///   <item><b>路径重置：</b>换路后弧长归零，旧契约的弧长区间与新路径完全错位。</item>
/// </list>
/// <para>
/// 判据：逐步打印「持有契约数、链尾弧长、当前弧长、段授权、续签拒绝原因」，
/// 观察契约数从 &gt;0 变 0 的那一步发生了什么。
/// </para>
/// </summary>
internal static class LeaseTrace
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    public static int Run()
    {
        Console.WriteLine("=== 单车契约生命周期追踪 ===");
        Console.WriteLine();

        var map = GridObstacleMap.From(Grid);
        var spawns = BuildSpawns(4);
        var random = new Random(424242);
        var chain = new ContractChainExtender(Grid, map);

        var robots = new List<Robot>();
        for (var i = 0; i < 4; i++)
        {
            var robot = new Robot(i + 1, Grid, spawns[i], GridDirection.East);
            robot.SetObstacleMap(map);
            robot.Pathfinder = new AStarPathfinder();
            robot.NavigateTo(new GridPoint(
                random.Next(2, Grid.Columns - 2), random.Next(2, Grid.Rows - 2)));
            robots.Add(robot);
        }

        chain.Step(robots, Dt);
        foreach (var robot in robots)
        {
            robot.SegmentGateEnabled = true;
        }

        var target = robots.First(r => r.Id == 4);
        var prevContractCount = -1;
        var prevSegments = target.Segments.Count;

        Console.WriteLine("step | R04 契约数 链尾弧长 当前弧长 段授权 当前段 速度 段数 | 链统计(签发/拒绝/末拒因)");
        Console.WriteLine("-----+--------------------------------------------------------+----------------------------");

        for (var step = 0; step < 1000; step++)
        {
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            chain.Step(robots, Dt);

            var held = chain.Registry.OfRobot(target.Id);
            var count = held.Count;
            var chainEnd = held.Count == 0
                ? double.NegativeInfinity
                : held.Max(a => a.Contract.EndMeters);
            var along = target.DistanceAlongMeters;
            var segIndex = target.CurrentSegment?.Index ?? -1;
            var segCount = target.Segments.Count;

            // 只在关键变化时打印：契约数变化、段数变化（换路）、或契约归零后每步。
            var interesting = count != prevContractCount
                || segCount != prevSegments
                || (count == 0 && step % 20 == 0)
                || (step % 100 == 0);

            if (interesting)
            {
                var chainEndText = double.IsNegativeInfinity(chainEnd)
                    ? "   -inf"
                    : $"{chainEnd,7:F2}";
                var reason = chain.RejectReasons.Count == 0
                    ? "无"
                    : string.Join(",", chain.RejectReasons.Select(kv => $"{kv.Key}={kv.Value}"));

                Console.WriteLine(
                    $"{step,4} | {count,9} {chainEndText} {along,8:F3} "
                    + $"{target.GrantedThroughSegment,6} {segIndex,6} "
                    + $"{target.Snapshot.SpeedMetersPerSecond,6:F2} {segCount,4} "
                    + $"| 签发{chain.Registry.IssuedCount} 拒{chain.Registry.RejectedCount} {reason}");
            }

            prevContractCount = count;
            prevSegments = segCount;
        }

        foreach (var robot in robots)
        {
            robot.Dispose();
        }

        Console.WriteLine();
        Console.WriteLine("LEASE TRACE DONE");
        return 0;
    }

    private static GridPoint[] BuildSpawns(int count)
    {
        var pool = new List<GridPoint>();
        for (var row = 3; row < Grid.Rows - 3; row += 5)
        {
            for (var col = 3; col < Grid.Columns - 3; col += 5)
            {
                pool.Add(new GridPoint(col, row));
            }
        }

        return pool.Take(count).ToArray();
    }
}
