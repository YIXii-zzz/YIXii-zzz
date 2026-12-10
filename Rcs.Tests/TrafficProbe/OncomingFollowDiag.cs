using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Traffic.Probe;

/// <summary>
/// 验证「对向错车」与「同向跟车」两个机制的真实行为。
/// <para>
/// 输出的是<b>事件计数</b>而不是效率指标：这两个机制的正确性在于
/// 「该让的时候让了、该跟的时候跟了、且后者没有重规划绕路」，
/// 单看 stopped 百分比无法区分「机制生效」与「机制根本没触发」。
/// </para>
/// </summary>
internal static class OncomingFollowDiag
{
    private const double Dt = Robot.SimulationStepSeconds;

    public static void Run()
    {
        RunFollowing();
        Console.WriteLine();
        RunFollowingTurn();
        Console.WriteLine();
        RunOncoming();
    }

    /// <summary>
    /// 同向跟车 + 前车转弯：这是用户实际抱怨的场景。
    /// <para>
    /// 场景：R02 紧跟 R01 同向东行，R01 前方需要右转（东 → 南）。
    /// R01 必须先减速、停车、原地转 90°（1.5 s）、再起步驶离；
    /// 这段时间 R02 必须<b>原地等住</b>，而不是判定冲突去重规划绕路。
    /// </para>
    /// <para>期望：R02 重规划次数 = 0，且等待结束后两车都能到达。</para>
    /// </summary>
    private static void RunFollowingTurn()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.From(grid);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(grid, map, seed: 5) { RoamEnabled = false };
        engine.Traffic = traffic;

        // R01 在东行走廊上，离转弯点 2 格；R02 紧跟在 R01 后方约 1 格。
        var r1 = NewRobot(1, new GridPoint(12, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(10, 15), GridDirection.East, map);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;

        // R01 目标在南侧 → 必须在 (14,15) 附近右转朝南；R02 继续东行。
        r1.NavigateTo(new GridPoint(14, 22));
        r2.NavigateTo(new GridPoint(26, 15));

        var replans = 0;
        var followWaitFrames = 0;
        var minCenterDistance = double.PositiveInfinity;

        var steps = (int)(40d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            var a2 = traffic.Agents.First(a => a.Robot.Id == 2);

            // 跟车停等机制已按吞吐优先原则回滚（见 TrafficCoordinator 跟车分支注释），
            // 这里改测「识别为跟车且零速」的步数，作为回滚后仍可能出现的排队等待度量。
            if (a2.FollowLeaderId == 1 && r2.CurrentSpeed <= 0.05d)
            {
                followWaitFrames++;
            }

            replans = Math.Max(replans, a2.ConsecutiveReplans);

            var dx = r1.Snapshot.XMeters - r2.Snapshot.XMeters;
            var dy = r1.Snapshot.YMeters - r2.Snapshot.YMeters;
            minCenterDistance = Math.Min(minCenterDistance, Math.Sqrt((dx * dx) + (dy * dy)));
        }

        Console.WriteLine("【同向跟车 + 前车转弯】R01 前方右转（东→南），R02 紧跟同向东行 40 s");
        Console.WriteLine($"  R02 跟车零速步数 = {followWaitFrames}（{followWaitFrames * 100.0 / steps:F1}%）");
        Console.WriteLine($"  R02 连续重规划次数 = {replans}（期望 0：应等前车转完，不绕路）");
        Console.WriteLine($"  两车最小中心距 = {minCenterDistance:F3} m（须 > 0.336 m 车长，否则贴脸）");
        Console.WriteLine($"  R01 到达 = {r1.Arrived}，R02 到达 = {r2.Arrived}");
        Console.WriteLine($"  仲裁次数 = {traffic.Metrics.ArbitrationCount}，重规划 = {traffic.Metrics.ReplanCount}");
    }

    /// <summary>
    /// 同向跟车：两车同车道、同方向、前后相邻。
    /// 期望：后车不重规划绕路，且能跟随前车前进（不是永久卡住）。
    /// </summary>
    private static void RunFollowing()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.From(grid);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(grid, map, seed: 3) { RoamEnabled = false };
        engine.Traffic = traffic;

        // 同一条水平走廊，R02 在 R01 正后方两格，目标同为向东。
        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(8, 15), GridDirection.East, map);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;

        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(24, 15));

        var followerReplans = 0;
        var followFrames = 0;
        var bothMoved = 0;
        var r2LastCell = r2.CurrentCell;

        var steps = (int)(30d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
            if (a2.FollowLeaderId == 1)
            {
                followFrames++;
            }

            if (r2.CurrentCell != r2LastCell)
            {
                r2LastCell = r2.CurrentCell;
            }

            if (r1.CurrentSpeed > 0.05 && r2.CurrentSpeed > 0.05)
            {
                bothMoved++;
            }
        }

        followerReplans = traffic.Agents.First(a => a.Robot.Id == 2).ConsecutiveReplans;

        Console.WriteLine("【同向跟车】R02 跟在 R01 后方 2 格，同向东行 30 s");
        Console.WriteLine($"  R02 识别为跟车的步数 = {followFrames}（{followFrames * 100.0 / steps:F1}%）");
        Console.WriteLine($"  两车同时在动的步数 = {bothMoved}（{bothMoved * 100.0 / steps:F1}%）");
        Console.WriteLine($"  R02 连续重规划次数 = {followerReplans}（期望 0：跟车不该触发绕路）");
        Console.WriteLine($"  R01 到达 = {r1.Arrived}，R02 到达 = {r2.Arrived}");
    }

    /// <summary>
    /// 对向错车：两车在开阔区相向而行，两侧有大量空地。
    /// 期望：一方绕开或停让，两车最终都能通过，不发生碰撞。
    /// </summary>
    private static void RunOncoming()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.From(grid);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(grid, map, seed: 5) { RoamEnabled = true };
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(8, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(20, 15), GridDirection.West, map);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        r1.NavigateTo(new GridPoint(20, 15));
        r2.NavigateTo(new GridPoint(8, 15));

        var oncomingFrames = 0;
        var minDistance = double.MaxValue;
        var r1Arrived = false;
        var r2Arrived = false;

        var steps = (int)(60d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            r1Arrived |= r1.Arrived || r1.CurrentCell == new GridPoint(20, 15);
            r2Arrived |= r2.Arrived || r2.CurrentCell == new GridPoint(8, 15);

            var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
            var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
            if (a1.OncomingOpponentId == 2 || a2.OncomingOpponentId == 1)
            {
                oncomingFrames++;
            }

            var dx = r1.Snapshot.XMeters - r2.Snapshot.XMeters;
            var dy = r1.Snapshot.YMeters - r2.Snapshot.YMeters;
            minDistance = Math.Min(minDistance, Math.Sqrt((dx * dx) + (dy * dy)));
        }

        Console.WriteLine("【对向错车】R01 东行 / R02 西行，同一走廊相向 60 s");
        Console.WriteLine($"  对向冲突触发步数 = {oncomingFrames}（{oncomingFrames * 100.0 / steps:F1}%）");
        Console.WriteLine($"  两车最小中心距 = {minDistance:F3} m（车长 0.336 m，须 > 车宽 0.262 m 才算不贴）");
        Console.WriteLine($"  R01 到达 = {r1Arrived}，R02 到达 = {r2Arrived}");
        Console.WriteLine($"  仲裁次数 = {traffic.Metrics.ArbitrationCount}，重规划 = {traffic.Metrics.ReplanCount}");
    }

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, GridDefinition.Default, start, heading)
        {
            Pathfinder = new AStarPathfinder(),
        };
        robot.SetObstacleMap(map);
        return robot;
    }
}
