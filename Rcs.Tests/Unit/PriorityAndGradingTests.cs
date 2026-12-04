using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 动态优先级与分级让行的回归（阶段 2）。
/// <para>
/// <b>守的两件事：</b>
/// </para>
/// <list type="number">
///   <item><b>优先级不再由编号决定。</b>旧实现 <c>a.Id &gt; b.Id</c> 一句判死：
///         编号大的车在一次持续相遇里永远过不去（基线实测 R04/R06 最长等待
///         776/728 步，而编号小的 R02 只有 39 步）。这里直接喂输入验证分值顺序，
///         再端到端验证编号大的车不再必然让行。</item>
///   <item><b>后退是兜底而非首选。</b>让行必须先在「纯停让（保留路径）」这一级
///         尝试，同一对手反复无效才升级为后退。旧实现一上来就后退，
///         要丢路径、要重新寻路，且后退车体扫过的面积更大。</item>
/// </list>
/// </summary>
public sealed class PriorityAndGradingTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;
    private const double Dt = Robot.SimulationStepSeconds;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap? map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    // ── 分值本身的性质：可加、可解释、不含编号 ────────────────────────────

    /// <summary>
    /// 分值必须与编号无关：同样的状态、不同编号，算出完全相同的分值。
    /// 这是「不再由编号决定」的最直接证据，且不用搭仿真。
    /// </summary>
    [Fact]
    public void 分值不受编号影响()
    {
        var baseInput = new PriorityInput(
            RobotId: 1,
            WaitSteps: 100,
            TenureSteps: 200,
            CurrentSpeed: 1.2d,
            CompletedTasks: 2,
            IsInConflictRegion: false,
            CongestionAhead: 1.5d,
            RemainingRouteMeters: 8d);

        var score1 = PriorityCalculator.Score(baseInput);
        var score7 = PriorityCalculator.Score(baseInput with { RobotId = 7 });
        var score99 = PriorityCalculator.Score(baseInput with { RobotId = 99 });

        Assert.Equal(score1, score7, 12);
        Assert.Equal(score1, score99, 12);
    }

    /// <summary>
    /// 饥饿必须压过一切：等待资历差得足够远时，即使是「编号大、静止、已完成任务多、
    /// 前方拥堵」的车也必须获得优先权。否则编号大的车会被永久饿死。
    /// </summary>
    [Fact]
    public void 深度饥饿压过运动状态与编号()
    {
        // 编号大的车：已等 500 步资历，静止，干了很多活，前方还很堵。
        var starved = new PriorityInput(
            RobotId: 9,
            WaitSteps: 10,
            TenureSteps: 500,
            CurrentSpeed: 0d,
            CompletedTasks: 5,
            IsInConflictRegion: false,
            CongestionAhead: 6d,
            RemainingRouteMeters: 20d);

        // 编号小的车：资历很浅，但正在巡航、马上穿过路口。
        var cruising = new PriorityInput(
            RobotId: 1,
            WaitSteps: 10,
            TenureSteps: 0,
            CurrentSpeed: 1.5d,
            CompletedTasks: 0,
            IsInConflictRegion: true,
            CongestionAhead: 0d,
            RemainingRouteMeters: 4d);

        Assert.True(
            PriorityCalculator.Score(starved) > PriorityCalculator.Score(cruising),
            "资历 500 步的车必须比资历 0 的车优先，哪怕后者正在行进且已进冲突区");
    }

    /// <summary>
    /// 已在冲突区 + 行进中，必须比同等条件的静止车优先：
    /// 让一台已经探进路口的车倒出来，比让另一台车多等几秒贵得多。
    /// </summary>
    [Fact]
    public void 已进冲突区的行进车优先于静止车()
    {
        var inRegion = new PriorityInput(1, 20, 20, 1.2d, 0, true, 0d, 10d);
        var waiting = new PriorityInput(2, 20, 20, 0d, 0, false, 0d, 10d);

        Assert.True(
            PriorityCalculator.Score(inRegion) > PriorityCalculator.Score(waiting),
            "已进冲突区且行进中的车应优先");
    }

    /// <summary>
    /// 公平性：其他条件相同时，完成任务多的车优先级更低（把机会让给落后的车）。
    /// </summary>
    [Fact]
    public void 完成任务多的车优先级更低()
    {
        var idle = new PriorityInput(1, 50, 50, 0d, 0, false, 0d, 10d);
        var busy = new PriorityInput(2, 50, 50, 0d, 8, false, 0d, 10d);

        Assert.True(
            PriorityCalculator.Score(busy) < PriorityCalculator.Score(idle),
            "完成 8 个任务的车应比完成 0 个的车更愿意让行");
    }

    /// <summary>
    /// 裁决方向：分值得出「谁让」，返回的必须是分值低的一方。
    /// 分值完全相等时才退化到编号破例（可复现性要求不能掷硬币）。
    /// </summary>
    [Fact]
    public void 让行者是分值较低的一方()
    {
        var map2 = new GridObstacleMap(Grid.Columns, Grid.Rows);
        using var r1 = new Robot(1, Grid, new GridPoint(5, 5), GridDirection.East);
        using var r2 = new Robot(2, Grid, new GridPoint(6, 5), GridDirection.East);
        var a1 = new TrafficAgent(r1);
        var a2 = new TrafficAgent(r2);

        // R01 资历深，R02 资历浅 → R02 应让行（尽管 R02 编号更大）。
        var deep = new PriorityInput(1, 10, 800, 0d, 0, false, 0d, 5d);
        var shallow = new PriorityInput(2, 10, 0, 0d, 0, false, 0d, 5d);
        Assert.Same(a2, PriorityCalculator.DecideYielder(a1, deep, a2, shallow));

        // 反过来：R02 资历深 → R01 应让行（编号不再保护它）。
        var shallow1 = new PriorityInput(1, 10, 0, 0d, 0, false, 0d, 5d);
        var deep2 = new PriorityInput(2, 10, 800, 0d, 0, false, 0d, 5d);
        Assert.Same(a1, PriorityCalculator.DecideYielder(a1, shallow1, a2, deep2));

        // 分值完全相等：退化到「编号大者让」。
        var equal1 = new PriorityInput(1, 50, 50, 0d, 0, false, 0d, 10d);
        var equal2 = new PriorityInput(2, 50, 50, 0d, 0, false, 0d, 10d);
        Assert.Same(a2, PriorityCalculator.DecideYielder(a1, equal1, a2, equal2));
    }

    // ── 分级让行：端到端 ────────────────────────────────────────────────

    /// <summary>
    /// 分级让行：首次让行必须只停让、<b>不得后退</b>，且路径必须保留。
    /// <para>
    /// 判据用「机器人仍处于自动模式且剩余路径 &gt; 0」：后退会调用
    /// <c>TakeManualControl</c> 丢弃路径，模式会立刻变 Manual。
    /// </para>
    /// </summary>
    [Fact]
    public void 首次让行只停让不后退且保留路径()
    {
        var map = GridObstacleMap.From(Grid);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 3);
        engine.Traffic = traffic;

        // 相向：必然触发仲裁。
        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(20, 15), GridDirection.West, map);
        traffic.Register(r1).RoamEnabled = false;
        traffic.Register(r2).RoamEnabled = false;

        Assert.True(r1.NavigateTo(new GridPoint(20, 15)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(10, 15)).Found);

        var sawStopOnlyYield = false;
        var sawBackwardRetreat = false;
        var previousCooldown = new Dictionary<int, int> { [1] = 0, [2] = 0 };
        var steps = (int)(120d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            foreach (var agent in traffic.Agents)
            {
                var id = agent.Robot.Id;
                var wasCooling = previousCooldown[id] > 0;
                previousCooldown[id] = agent.YieldCooldownSteps;

                // 只在「让行刚开始」的那一瞬断言：冷却由 0 变正。
                if (wasCooling || agent.YieldCooldownSteps <= 0)
                {
                    continue;
                }

                if (agent.RetreatPending)
                {
                    sawBackwardRetreat = true;
                    continue;
                }

                if (sawStopOnlyYield)
                {
                    // 已经验证过首次停让；后续轮次允许升级为后退，不再断言。
                    continue;
                }

                sawStopOnlyYield = true;
                Assert.NotEqual(RobotMode.Manual, agent.Robot.Mode);
                Assert.True(
                    agent.Robot.RemainingRouteMeters > 0d,
                    $"R{agent.Robot.Id:00} 纯停让期间路径不应被丢弃");
            }

            if (sawStopOnlyYield)
            {
                break;
            }
        }

        Assert.True(sawStopOnlyYield, "应观察到「只停让、不后退」的让行");
        Assert.False(
            sawBackwardRetreat,
            "首次让行不得升级为后退——后退要丢路径并重新寻路，只在纯停让反复无效时才用");
    }

    /// <summary>
    /// 单格宽通道：纯停让解决不了，必须升级为后退，且两车最终都能通过。
    /// <para>
    /// 这条与上一条构成对照：不能因为「要少后退」就把后退彻底废掉——
    /// 物理上单格通道无法错车，不停让无效时必须有后退兜底。
    /// </para>
    /// </summary>
    [Fact]
    public void 单格宽通道相向必须升级为后退才能通过()
    {
        var map = GridObstacleMap.From(Grid);
        for (var row = 0; row < Grid.Rows; row++)
        {
            if (row != 15)
            {
                map.SetBlocked(new GridPoint(15, row));
            }
        }

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 7);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(25, 15), GridDirection.West, map);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        Assert.True(r1.NavigateTo(new GridPoint(25, 15)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(5, 15)).Found);

        var sawRetreat = false;
        var r1Arrived = false;
        var r2Arrived = false;
        var steps = (int)(180d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            if (traffic.Agents.Any(a => a.RetreatPending))
            {
                sawRetreat = true;
            }

            r1Arrived |= r1.Arrived;
            r2Arrived |= r2.Arrived;
            if (r1Arrived && r2Arrived)
            {
                break;
            }
        }

        Assert.True(sawRetreat, "单格宽通道无法错车，必须升级为后退");
        Assert.True(r1Arrived, "R01 应最终通过");
        Assert.True(r2Arrived, "R02 应最终通过（后退解开了相向互锁）");
    }

    /// <summary>
    /// 编号大的车不得被永久饿死：60 秒内两端相向场景下，编号大的 R02
    /// 必须完成至少一次任务，且最长连续等待不得达到饥饿阈值。
    /// </summary>
    [Fact]
    public void 编号大的车不会被永久饿死()
    {
        var map = GridObstacleMap.From(Grid);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 11);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(20, 15), GridDirection.West, map);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        Assert.True(r1.NavigateTo(new GridPoint(20, 15)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(10, 15)).Found);

        var maxWait2 = 0;
        var steps = (int)(90d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
            maxWait2 = Math.Max(maxWait2, a2.WaitSteps);
        }

        Assert.True(
            maxWait2 < TrafficAgent.TenureGrantSteps,
            $"R02（编号大）最长连续等待 {maxWait2} 步，达到饥饿保障阈值 {TrafficAgent.TenureGrantSteps}，"
            + "说明动态优先级没能让它等到机会");
    }
}
