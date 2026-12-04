using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;
using Xunit;

namespace Rcs.Core.Tests;

public sealed class WorkstationWorkflowTests
{
    private static readonly GridDefinition Grid = new(36, 24, 0.55);

    [Fact]
    public void 工作台区域定义与正中心判定正确()
    {
        Assert.Equal(4, WarehouseLayout.Workstations.Length);

        // 工作台已缩为「靠墙列 0 的中间一格」：WS1 只有 (0,3) 这一格。
        var ws1 = WarehouseLayout.Workstations[0];
        Assert.Equal(new GridPoint(0, 3), ws1.CenterCell);
        Assert.True(ws1.Contains(new GridPoint(0, 3)));
        Assert.False(ws1.Contains(new GridPoint(1, 3)));
        Assert.False(ws1.Contains(new GridPoint(0, 2)));

        // 驶出格与下方入口缓冲格都落在工位右侧的通道上。
        Assert.Equal(new GridPoint(1, 3), ws1.ExitCell);
        Assert.Equal(new GridPoint(1, 4), ws1.BelowEntranceCell);
        Assert.False(WarehouseLayout.IsWorkstationCell(new GridPoint(1, 4)));
    }

    /// <summary>
    /// 工位作业范围必须同时覆盖「工位自身」与「驶出格 / 下方入口缓冲格」。
    /// <para>
    /// <b>钉住的缺陷：</b>回车放货是两段式（先到下方入口格，再拐进中心格）。
    /// 若出生点判定只看工位内部格，车停在入口格时会被判成「工位空闲」，
    /// 于是新车正好生成在中心格，两车迎面贴死。
    /// </para>
    /// </summary>
    [Fact]
    public void 工位作业范围应覆盖驶出格与下方入口缓冲格()
    {
        var ws1 = WarehouseLayout.Workstations[0];

        Assert.True(ws1.OwnsTargetCell(ws1.CenterCell), "工位中心属于本工位作业范围");
        Assert.True(ws1.OwnsTargetCell(ws1.ExitCell), "驶出格属于本工位作业范围");
        Assert.True(ws1.OwnsTargetCell(ws1.BelowEntranceCell), "下方入口缓冲格属于本工位作业范围");

        // 别的工位的格不能被算进本工位。
        var ws2 = WarehouseLayout.Workstations[1];
        Assert.False(ws1.OwnsTargetCell(ws2.CenterCell));
        Assert.False(ws1.OwnsTargetCell(ws2.ExitCell));
        Assert.False(ws1.OwnsTargetCell(ws2.BelowEntranceCell));

        // 主干道上的普通格不属于任何工位作业范围。
        Assert.False(ws1.OwnsTargetCell(new GridPoint(5, 10)));
    }

    [Fact]
    public void 默认仓储地图上机器人遵循去货架与回工作台放货的双程工作流()
    {
        var map = new GridObstacleMap(36, 24);
        // 模拟货架障碍（与默认地图一致：货架从列 10 开始）
        map.FillRect(10, 2, 14, 3);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 42) { RoamEnabled = true };
        engine.Traffic = traffic;

        // 机器人从工作台 1 正中心出发
        var ws1 = WarehouseLayout.Workstations[0];
        var r1 = new Robot(1, Grid, ws1.CenterCell, GridDirection.East);
        r1.SetObstacleMap(map);
        engine.Register(r1);
        var agent = traffic.Register(r1);
        agent.RoamEnabled = true;

        // 步进 1 步触发初始任务分发
        traffic.Step(0.01);

        // 阶段 0：出生在工位中心必须先直行驶出到工位出口，而不是直接冲向货架。
        // 工位内部只够直进直出，若第一题就是远处货架，寻路会在工位内转向卡死。
        Assert.NotNull(agent.Goal);
        Assert.Equal(ws1.ExitCell, agent.Goal);
        Assert.Equal(1, agent.WorkflowPhase);

        // 驶出工位
        for (var step = 0; step < 2000 && !r1.Arrived; step++)
        {
            traffic.Step(0.01);
            r1.Advance(0.01);
        }
        Assert.True(r1.Arrived, "应已直行驶出工位到出口格");

        traffic.Step(0.01);

        // 阶段 1：随机货架旁作业格（货架最短列号已右移到 10，作业格紧贴货架）
        Assert.NotNull(agent.Goal);
        Assert.True(agent.Goal.Value.Column >= 9, "驶出工位后的任务应前往货架区域");
        Assert.Equal(2, agent.WorkflowPhase);

        // 模拟到达货架：向前推进走完这段路径
        for (var step = 0; step < 4000 && !r1.Arrived; step++)
        {
            traffic.Step(0.01);
            r1.Advance(0.01);
        }
        Assert.True(r1.Arrived, "应已到达货架目标");

        traffic.Step(0.01);

        // 阶段 2：前往工作台下方入口缓冲格 (1, 4)
        Assert.Equal(ws1.BelowEntranceCell, agent.Goal);
        Assert.Equal(3, agent.WorkflowPhase);

        // 模拟到达工作台下方
        for (var step = 0; step < 4000 && !r1.Arrived; step++)
        {
            traffic.Step(0.01);
            r1.Advance(0.01);
        }
        Assert.True(r1.Arrived, "应已到达工作台下方缓冲格");

        traffic.Step(0.01);

        // 阶段 3：沿墙下移到工作台正下方贴墙格 (0, 4)。
        // 这一站的作用是把回程从驶出格 (1, 3) 上挪开——出程车从 (0,3) 驶向 (1,3)，
        // 若回程也走 (1,4) → (1,3) → (0,3)，两台车在同一条单格通道上迎面顶死。
        Assert.Equal(ws1.BelowCenterCell, agent.Goal);
        Assert.Equal(4, agent.WorkflowPhase);

        for (var step = 0; step < 4000 && !r1.Arrived; step++)
        {
            traffic.Step(0.01);
            r1.Advance(0.01);
        }
        Assert.True(r1.Arrived, "应已到达工作台正下方贴墙格");

        traffic.Step(0.01);

        // 阶段 4：纵向进工作台作业格 (0, 3) 放货，随后重置为阶段 0 准备下一轮
        Assert.Equal(ws1.CenterCell, agent.Goal);
        Assert.Equal(0, agent.WorkflowPhase);
    }

    /// <summary>
    /// 验证：每台机器人在各自工作台出生后，必须从各自工作台的出口（门口）出发，
    /// 绝不能全部跑到第 1 个工作台门口！到达各自门口后直接分配货架任务。
    /// </summary>
    [Fact]
    public void 各机器人出生在不同工作台应直接从各自工作台门口出发()
    {
        var map = new GridObstacleMap(36, 24);
        map.FillRect(10, 2, 14, 3);
        map.FillRect(10, 8, 14, 3);
        map.FillRect(10, 14, 14, 3);
        map.FillRect(10, 20, 14, 3);

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 42) { RoamEnabled = true };
        engine.Traffic = traffic;

        var workstations = WarehouseLayout.Workstations;
        Assert.Equal(4, workstations.Length);

        var robots = new List<(Robot Robot, TrafficAgent Agent, WorkstationZone Ws)>();

        for (var i = 0; i < workstations.Length; i++)
        {
            var ws = workstations[i];
            var robot = new Robot(i + 1, Grid, ws.CenterCell, GridDirection.East);
            robot.SetObstacleMap(map);
            engine.Register(robot);
            var agent = traffic.Register(robot);
            agent.RoamEnabled = true;
            robots.Add((robot, agent, ws));
        }

        // 步进 1 步触发初始任务分发（阶段 0）
        traffic.Step(0.01);

        // 核心断言：每台车出生后的第一目标，必须是自己工位的 ExitCell，而不是工作台 1 的出口！
        foreach (var (robot, agent, ws) in robots)
        {
            Assert.NotNull(agent.Goal);
            Assert.Equal(ws.ExitCell, agent.Goal.Value);
            Assert.Equal(ws.Id, agent.AssignedWorkstationId);
            Assert.Equal(1, agent.WorkflowPhase);
        }

        // 推进让所有车驶出各自工位到达各自门口（一旦全员到达出口即停止推进）
        for (var step = 0; step < 2000; step++)
        {
            traffic.Step(0.01);
            var allAtExit = true;
            foreach (var (robot, agent, ws) in robots)
            {
                robot.Advance(0.01);
                if (robot.CurrentCell != ws.ExitCell || !robot.Arrived)
                {
                    allAtExit = false;
                }
            }

            if (allAtExit)
            {
                break;
            }
        }

        // 步进 1 步触发阶段 1 派题
        traffic.Step(0.01);

        // 核心断言：每台车从各自门口出来后，下一题直接分发货架作业目标，而不是再去别的工作台
        foreach (var (robot, agent, ws) in robots)
        {
            Assert.NotNull(agent.Goal);
            Assert.True(agent.Goal.Value.Column >= 9, $"R{robot.Id:00} 到达自己工位门口后，应直接分配货架任务，当前目标为 {agent.Goal.Value}");
            Assert.Equal(2, agent.WorkflowPhase);
        }
    }
}
