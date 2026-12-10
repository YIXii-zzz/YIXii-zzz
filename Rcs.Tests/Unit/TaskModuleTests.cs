using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// Task 模块（任务派发）的回归测试。
/// <para>
/// 核心不变量：把派题逻辑从 <c>TrafficCoordinator</c> 抽到 <see cref="ITaskSource"/>
/// <b>不得改变任何派题结果</b>。下面的黄金序列是在抽取前用同一固定种子抓取的真实输出，
/// 逐行钉死；任何算法改动都会在这里立刻暴露。
/// </para>
/// </summary>
public sealed class TaskModuleTests
{
    private static readonly GridDefinition Grid = new(36, 24, 0.55);

    /// <summary>与 UI 默认仓储地图一致的货架布局。</summary>
    private static GridObstacleMap BuildDefaultShelfMap()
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

    /// <summary>
    /// 抽取前用 seed=20261207、3 台车、8000 步抓取的派题序列（格式：R{车号} phase={阶段} goal={列},{行} ws={工位}）。
    /// </summary>
    private static readonly string[] GoldenSequence =
    {
        "R1 phase=1 goal=1,3 ws=1",
        "R2 phase=1 goal=1,9 ws=2",
        "R3 phase=1 goal=1,15 ws=3",
        "R1 phase=2 goal=13,6 ws=1",
        "R2 phase=2 goal=13,11 ws=2",
        "R3 phase=2 goal=12,14 ws=3",
        "R3 phase=3 goal=1,16 ws=3",
        "R2 phase=3 goal=1,10 ws=2",
        "R1 phase=3 goal=1,4 ws=1",
        "R3 phase=4 goal=0,16 ws=3",
        "R2 phase=4 goal=0,10 ws=2",
        "R3 phase=0 goal=0,15 ws=3",
        "R2 phase=0 goal=0,9 ws=2",
        "R1 phase=4 goal=0,4 ws=1",
        "R3 phase=1 goal=1,15 ws=3",
        "R1 phase=0 goal=0,3 ws=1",
        "R2 phase=1 goal=1,9 ws=2",
        "R3 phase=2 goal=34,20 ws=3",
        "R1 phase=1 goal=1,3 ws=1",
        "R2 phase=2 goal=15,12 ws=2",
        "R1 phase=2 goal=33,19 ws=1",
        "R2 phase=3 goal=1,10 ws=2",
        "R3 phase=3 goal=1,22 ws=4",
        "R2 phase=4 goal=0,10 ws=2",
        "R2 phase=0 goal=0,9 ws=2",
        "R1 phase=3 goal=1,16 ws=3",
        "R2 phase=1 goal=1,9 ws=2",
        "R2 phase=2 goal=19,20 ws=2",
        "R3 phase=4 goal=0,22 ws=4",
        "R3 phase=0 goal=0,21 ws=4",
        "R3 phase=1 goal=1,21 ws=4",
        "R3 phase=2 goal=35,12 ws=4",
        "R1 phase=4 goal=0,16 ws=3",
        "R2 phase=3 goal=1,22 ws=4",
        "R1 phase=0 goal=0,15 ws=3",
        "R1 phase=1 goal=1,15 ws=3",
        "R1 phase=2 goal=26,16 ws=3",
    };

    private static List<(Robot Robot, TrafficAgent Agent)> BuildFleet(TrafficCoordinator traffic, GridObstacleMap map, int count)
    {
        var robots = new List<(Robot, TrafficAgent)>();
        for (var i = 0; i < count; i++)
        {
            var ws = WarehouseLayout.Workstations[i];
            var robot = new Robot(i + 1, Grid, ws.CenterCell, GridDirection.East);
            robot.SetObstacleMap(map);
            var agent = traffic.Register(robot);
            agent.RoamEnabled = true;
            robots.Add((robot, agent));
        }

        return robots;
    }

    /// <summary>把仿真推进指定步数，返回「每次目标发生变化」的记录行。</summary>
    private static List<string> RunAndCapture(
        TrafficCoordinator traffic,
        List<(Robot Robot, TrafficAgent Agent)> robots,
        int steps)
    {
        var lines = new List<string>();
        var lastGoal = new Dictionary<int, GridPoint?>();

        for (var step = 0; step < steps; step++)
        {
            traffic.Step(0.01);

            foreach (var (robot, agent) in robots)
            {
                if (agent.Goal is not { } goal)
                {
                    continue;
                }

                if (lastGoal.TryGetValue(robot.Id, out var previous) && previous == goal)
                {
                    continue;
                }

                lastGoal[robot.Id] = goal;
                lines.Add($"R{robot.Id} phase={agent.WorkflowPhase} goal={goal.Column},{goal.Row} ws={agent.AssignedWorkstationId}");
            }

            foreach (var (robot, _) in robots)
            {
                robot.Advance(0.01);
            }
        }

        return lines;
    }

    [Fact]
    public void 派题序列与抽取Task模块前逐位一致()
    {
        var map = BuildDefaultShelfMap();
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261207) { RoamEnabled = true };
        var robots = BuildFleet(traffic, map, 3);

        var actual = RunAndCapture(traffic, robots, 8000);

        Assert.Equal(GoldenSequence.Length, actual.Count);
        for (var i = 0; i < GoldenSequence.Length; i++)
        {
            Assert.Equal(GoldenSequence[i], actual[i]);
        }
    }

    [Fact]
    public void 每台车首题都是驶出自己工位且任务实体记录完整()
    {
        var map = BuildDefaultShelfMap();
        var traffic = new TrafficCoordinator(Grid, map, seed: 7) { RoamEnabled = true };
        var robots = BuildFleet(traffic, map, 3);

        traffic.Step(0.01);

        foreach (var (robot, agent) in robots)
        {
            var ws = WarehouseLayout.Workstations[robot.Id - 1];

            Assert.Equal(ws.ExitCell, agent.Goal);
            Assert.Equal(TaskKind.ExitWorkstation, agent.CurrentTask?.Kind);
            Assert.Equal(ws.Id, agent.CurrentTask?.WorkstationId);
            Assert.Equal(ws.CenterCell, agent.CurrentTask?.OriginCell);
            Assert.Equal(ws.ExitCell, agent.CurrentTask?.TargetCell);
            Assert.True(agent.CurrentTask!.Id > 0, "任务应有编号");
            Assert.Equal(0, agent.TaskAssignRetries);
        }
    }

    [Fact]
    public void 任务编号按派出顺序单调递增()
    {
        var map = BuildDefaultShelfMap();
        var traffic = new TrafficCoordinator(Grid, map, seed: 7) { RoamEnabled = true };
        var robots = BuildFleet(traffic, map, 2);

        traffic.Step(0.01);

        // 编号是每车独立的派出序号（不是全局唯一 ID）：首题应都是 1。
        foreach (var (_, agent) in robots)
        {
            Assert.Equal(1, agent.CurrentTask!.Id);
            Assert.Equal(1, agent.TaskSerial);
        }

        // 跑一段后，每台车的编号应随派出次数单调增长，且等于当前派出总数。
        for (var step = 0; step < 4000; step++)
        {
            traffic.Step(0.01);
            foreach (var (robot, _) in robots)
            {
                robot.Advance(0.01);
            }
        }

        var serials = robots.Select(r => r.Agent.TaskSerial).ToList();
        Assert.All(serials, s => Assert.True(s > 1, $"任务编号应随派出累加，实际 {s}"));
        Assert.All(robots, r => Assert.Equal(r.Agent.TaskSerial, r.Agent.CurrentTask!.Id));
    }

    [Fact]
    public void 五阶段各自派出的任务种类符合语义()
    {
        var map = BuildDefaultShelfMap();
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261207) { RoamEnabled = true };
        var robots = BuildFleet(traffic, map, 1);
        var ws = WarehouseLayout.Workstations[0];

        var kinds = new List<(int Phase, TaskKind Kind, GridPoint Target)>();
        var lastGoal = default(GridPoint?);

        for (var step = 0; step < 8000; step++)
        {
            traffic.Step(0.01);
            var agent = robots[0].Agent;
            if (agent.Goal is { } goal && lastGoal != goal)
            {
                lastGoal = goal;
                kinds.Add((agent.WorkflowPhase, agent.CurrentTask!.Kind, goal));
            }

            robots[0].Robot.Advance(0.01);
        }

        Assert.Contains(kinds, k => k.Kind == TaskKind.ExitWorkstation && k.Target == ws.ExitCell);
        Assert.Contains(kinds, k => k.Kind == TaskKind.ShelfPick);
        Assert.Contains(kinds, k => k.Kind == TaskKind.ReturnDelivery && WarehouseLayout.Workstations.Any(w => w.CenterCell == k.Target));

        // 取货任务必须落在货架区（列 ≥ 9），不能被派到工作台一侧。
        foreach (var (phase, kind, target) in kinds)
        {
            if (kind != TaskKind.ShelfPick)
            {
                continue;
            }

            Assert.True(target.Column >= 9, $"阶段 {phase} 的取货任务落在非货架区 {target}");
        }
    }

    [Fact]
    public void 派不出可达目标时任务不丢失并累计回流重试次数()
    {
        // 3×3 全空地，机器人在中心：随机目标里剔除当前/上次/上上次后仍可选，
        // 因此先验证正常路径不产生重试；再用「地图全封死」制造必然派不出题。
        var plateau = new GridObstacleMap(3, 3);
        var traffic = new TrafficCoordinator(new GridDefinition(3, 3, 1.0), plateau, seed: 3) { RoamEnabled = true };
        var robot = new Robot(1, new GridDefinition(3, 3, 1.0), new GridPoint(1, 1), GridDirection.East);
        robot.SetObstacleMap(plateau);
        var agent = traffic.Register(robot);
        agent.RoamEnabled = true;

        for (var step = 0; step < 5; step++)
        {
            traffic.Step(0.01);
        }

        // 小地图上随机目标可达，不应有回流重试。
        Assert.Equal(0, agent.TaskAssignRetries);
        Assert.NotNull(agent.Goal);

        // 全封死地图：除当前格外无任何可达格 → 派题必然失败。
        var sealedMap = new GridObstacleMap(3, 3);
        for (var col = 0; col < 3; col++)
        {
            for (var row = 0; row < 3; row++)
            {
                if (col != 1 || row != 1)
                {
                    sealedMap.SetBlocked(new GridPoint(col, row));
                }
            }
        }

        var sealedTraffic = new TrafficCoordinator(new GridDefinition(3, 3, 1.0), sealedMap, seed: 3) { RoamEnabled = true };
        var sealedRobot = new Robot(1, new GridDefinition(3, 3, 1.0), new GridPoint(1, 1), GridDirection.East);
        sealedRobot.SetObstacleMap(sealedMap);
        var sealedAgent = sealedTraffic.Register(sealedRobot);
        sealedAgent.RoamEnabled = true;

        for (var step = 0; step < 5; step++)
        {
            sealedTraffic.Step(0.01);
        }

        // 回流语义：任务未派出、目标为空、重试计数累加，而不是静默丢弃。
        Assert.Null(sealedAgent.Goal);
        Assert.Null(sealedAgent.CurrentTask);
        Assert.True(sealedAgent.TaskAssignRetries >= 5, $"回流重试计数应逐步累加，实际 {sealedAgent.TaskAssignRetries}");
    }

    [Fact]
    public void 派题策略可替换且不影响交通裁决()
    {
        var map = BuildDefaultShelfMap();
        var traffic = new TrafficCoordinator(Grid, map, seed: 11) { RoamEnabled = true };
        var fixedSource = new FixedGoalTaskSource(new GridPoint(20, 10));
        traffic.TaskSource = fixedSource;

        var robots = BuildFleet(traffic, map, 1);

        traffic.Step(0.01);
        Assert.Equal(new GridPoint(20, 10), robots[0].Agent.Goal);
        Assert.Equal(1, fixedSource.Calls);

        // 到达后仍由同一策略派题（策略是「去哪」的唯一来源）。
        for (var step = 0; step < 4000; step++)
        {
            traffic.Step(0.01);
            robots[0].Robot.Advance(0.01);
        }

        Assert.True(fixedSource.Calls > 1, "到达后应再次调用派题策略");
    }

    /// <summary>固定目标策略：验证 <see cref="ITaskSource"/> 可插拔。</summary>
    private sealed class FixedGoalTaskSource : ITaskSource
    {
        private readonly GridPoint _goal;

        public FixedGoalTaskSource(GridPoint goal) => _goal = goal;

        public int Calls { get; private set; }

        public TaskDispatchResult TryAssign(in TaskDispatchContext context)
        {
            Calls++;
            return new TaskDispatchResult(_goal, context.AssignedWorkstationId, TaskKind.Roam);
        }
    }

    [Fact]
    public void 货架邻接判定不得把地图边界误判为货架()
    {
        var map = new GridObstacleMap(10, 10);
        map.FillRect(4, 4, 5, 5);

        // 真正贴着货架的作业格。
        Assert.True(ShelfTopology.IsShelfAdjacent(map, new GridPoint(3, 4)));
        Assert.True(ShelfTopology.IsShelfAdjacent(map, new GridPoint(4, 3)));
        Assert.True(ShelfTopology.IsShelfAdjacent(map, new GridPoint(6, 5)));

        // 空地中心：四周无货架。
        Assert.False(ShelfTopology.IsShelfAdjacent(map, new GridPoint(1, 1)));

        // 地图边界：IsBlocked 对越界格返回 true，但越界不是货架，不得算作邻接。
        Assert.False(ShelfTopology.IsShelfAdjacent(map, new GridPoint(9, 9)));
        Assert.False(ShelfTopology.IsShelfAdjacent(map, new GridPoint(0, 0)));
        Assert.False(ShelfTopology.IsShelfAdjacent(map, new GridPoint(9, 0)));
        Assert.False(ShelfTopology.IsShelfAdjacent(map, new GridPoint(0, 9)));
    }

    [Fact]
    public void 非仓储地图退化为纯随机派题且保留工位绑定()
    {
        var map = new GridObstacleMap(30, 30);
        var grid = new GridDefinition(30, 30, 0.55);
        var traffic = new TrafficCoordinator(grid, map, seed: 5) { RoamEnabled = true };
        var robot = new Robot(1, grid, new GridPoint(2, 2), GridDirection.East);
        robot.SetObstacleMap(map);
        var agent = traffic.Register(robot);
        agent.RoamEnabled = true;
        agent.AssignedWorkstationId = 2;

        traffic.Step(0.01);

        Assert.Equal(TaskKind.Roam, agent.CurrentTask?.Kind);

        // 非仓储地图不得改动工位绑定（抽取前该分支原样回传）。
        Assert.Equal(2, agent.AssignedWorkstationId);
    }
}
