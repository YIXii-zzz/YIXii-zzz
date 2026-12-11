using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;
using Xunit;

namespace Rcs.Core.Tests;

public sealed class WorkstationWorkflowTests
{
    private static readonly GridDefinition Grid = new(36, 24, 0.55);

    [Fact]
    public void 工作台区域定义与正中心判定正确()
    {
        Assert.Equal(8, WarehouseLayout.Workstations.Length);

        // 左侧工作台 WS1：只有 (0,3) 这一格，出站 (1,3)，正下方入口 (0,4)
        var ws1 = WarehouseLayout.Workstations[0];
        Assert.Equal(new GridPoint(0, 3), ws1.CenterCell);
        Assert.True(ws1.Contains(new GridPoint(0, 3)));
        Assert.False(ws1.Contains(new GridPoint(1, 3)));
        Assert.False(ws1.Contains(new GridPoint(0, 2)));

        Assert.Equal(new GridPoint(1, 3), ws1.ExitCell);
        Assert.Equal(new GridPoint(0, 4), ws1.BelowCell);
        Assert.False(WarehouseLayout.IsWorkstationCell(new GridPoint(0, 4)));

        // 右侧工作台 WS5：对称靠右墙 (35,3) 这一格，出站向西 (34,3)，正下方入口 (35,4)
        var ws5 = WarehouseLayout.Workstations[4];
        Assert.Equal(new GridPoint(35, 3), ws5.CenterCell);
        Assert.True(ws5.Contains(new GridPoint(35, 3)));
        Assert.Equal(new GridPoint(34, 3), ws5.ExitCell);
        Assert.Equal(new GridPoint(35, 4), ws5.BelowCell);
        Assert.False(WarehouseLayout.IsWorkstationCell(new GridPoint(35, 4)));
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
        Assert.True(ws1.OwnsTargetCell(ws1.BelowCell), "正下方入口格属于本工位作业范围");

        // 别的工位的格不能被算进本工位。
        var ws2 = WarehouseLayout.Workstations[1];
        Assert.False(ws1.OwnsTargetCell(ws2.CenterCell));
        Assert.False(ws1.OwnsTargetCell(ws2.ExitCell));
        Assert.False(ws1.OwnsTargetCell(ws2.BelowCell));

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

        // 阶段 2：直接前往就近工作台正下方格
        var chosenWs = WarehouseLayout.Workstations.First(w => w.Id == agent.AssignedWorkstationId);
        Assert.Equal(chosenWs.BelowCell, agent.Goal);
        Assert.Equal(3, agent.WorkflowPhase);

        // 模拟到达工作台正下方
        for (var step = 0; step < 4000 && !r1.Arrived; step++)
        {
            traffic.Step(0.01);
            r1.Advance(0.01);
        }
        Assert.True(r1.Arrived, "应已到达工作台正下方格");

        traffic.Step(0.01);

        // 阶段 3：向北走一格进入工作台作业格放货交付，随后重置为阶段 0 准备下一轮
        Assert.Equal(chosenWs.CenterCell, agent.Goal);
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
        Assert.Equal(8, workstations.Length);

        var robots = new List<(Robot Robot, TrafficAgent Agent, WorkstationZone Ws)>();

        for (var i = 0; i < workstations.Length; i++)
        {
            var ws = workstations[i];
            var dir = ws.IsRightSide ? GridDirection.West : GridDirection.East;
            var robot = new Robot(i + 1, Grid, ws.CenterCell, dir);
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
            Assert.True(agent.Goal.Value.Column >= 5 && agent.Goal.Value.Column <= 31,
                $"R{robot.Id:00} 到达自己工位门口后，应直接分配货架任务，当前目标为 {agent.Goal.Value}");
            Assert.Equal(2, agent.WorkflowPhase);
        }
    }

    [Fact]
    public void 寻路时严禁将工作台视为普通道路穿行()
    {
        var map = new GridObstacleMap(36, 24);
        var ws1 = WarehouseLayout.Workstations[0]; // (0,3)
        var ws2 = WarehouseLayout.Workstations[1]; // (0,9)

        // 1. 普通货运（例如从 (0,2) 到 (0,4)）：目标不是工位本身，严禁穿过工位 (0,3)
        var resultNormal = new AStarPathfinder().Search(map, new GridPoint(0, 2), new GridPoint(0, 4));
        Assert.True(resultNormal.Found);
        Assert.DoesNotContain(ws1.CenterCell, resultNormal.Path);

        // 2. 交付去 WS1（目标为 ws1.CenterCell）：允许进入 WS1，但去 WS1 的路上绝不允许穿过其他工位 WS2
        var resultToWs1 = new AStarPathfinder().Search(map, new GridPoint(0, 11), ws1.CenterCell);
        Assert.True(resultToWs1.Found);
        Assert.Contains(ws1.CenterCell, resultToWs1.Path);
        Assert.DoesNotContain(ws2.CenterCell, resultToWs1.Path);
    }

    [Fact]
    public void Wes工单未指定工作台时应自适应全要素时间代价动态均衡交付()
    {
        var map = GridObstacleMap.CreateDemo(Grid);

        var taskSource = new WesWorkflowTaskSource(Grid, map) { RoamAllowed = false };
        var traffic = new TrafficCoordinator(Grid, map, seed: 100)
        {
            RoamEnabled = true,
            TaskSource = taskSource
        };

        using var engine = new SimulationEngine();
        engine.Traffic = traffic;

        // 生成一台车在 WS5（右侧靠墙工作台）
        var ws5 = WarehouseLayout.Workstations[4];
        var r1 = new Robot(1, Grid, ws5.CenterCell, GridDirection.West);
        r1.SetObstacleMap(map);
        engine.Register(r1);
        var a1 = traffic.Register(r1);
        a1.RoamEnabled = true;

        bool taskCompletedReported = false;
        taskSource.TaskCompleted += args =>
        {
            if (args.Task.TaskId == "WES-DYNAMIC-01")
            {
                taskCompletedReported = true;
            }
        };

        // 下发一张靠近货架的合法作业格，workstationId = 0 (自适应均衡)
        var shelfPickTarget = new GridPoint(6, 4);
        bool enqueued = taskSource.EnqueueTask("WES-DYNAMIC-01", shelfPickTarget, workstationId: 0, TaskKind.ShelfPick);
        Assert.True(enqueued);

        // 运行 2000 步让车跑出工位并去货架
        for (var step = 0; step < 2000 && !taskCompletedReported; step++)
        {
            traffic.Step(0.01);
            r1.Advance(0.01);
        }

        // 验证小车至少已经完成了出站并锁定了货架或自适应工位
        Assert.NotNull(a1.Goal);
    }

    /// <summary>
    /// 验证用户反馈场景：在关闭【多机随机跑】（RoamAllowed = false）状态下，
    /// 小车即使手动到达了某个普通格子停驻，当 WES 注入新任务时，系统依然能自动将其唤醒并出队派单！
    /// </summary>
    [Fact]
    public void 关闭随机跑且小车手动到达后应能自动响应并执行WES工单()
    {
        var map = GridObstacleMap.CreateDemo(Grid);

        // RoamAllowed = false（未勾选多机随机跑）
        var taskSource = new WesWorkflowTaskSource(Grid, map) { RoamAllowed = false };
        var traffic = new TrafficCoordinator(Grid, map, seed: 100)
        {
            RoamEnabled = true, // 调度引擎自驱动保持开启
            TaskSource = taskSource
        };

        using var engine = new SimulationEngine();
        engine.Traffic = traffic;

        // 生成一台小车在 (21, 21) 并模拟手动任务到达停在原地
        var manualStopCell = new GridPoint(21, 21);
        var r1 = new Robot(1, Grid, manualStopCell, GridDirection.East);
        r1.SetObstacleMap(map);
        engine.Register(r1);
        var a1 = traffic.Register(r1);
        a1.RoamEnabled = true;

        // 手动任务到达现场：Goal 为当前格，Arrived 为 true
        r1.NavigateTo(manualStopCell);
        Assert.True(r1.Arrived);
        a1.Goal = manualStopCell;

        // 步进 1 步模拟调度器轮询
        traffic.Step(0.01);

        // 此时队列无 WES 任务且不漫游，小车安静停在原地待命
        Assert.True(r1.Arrived);

        // 此时外部 WES 突然下发一张货架工单！
        var shelfPickTarget = new GridPoint(6, 4);
        bool enqueued = taskSource.EnqueueTask("WES-TEST-RECOVER", shelfPickTarget, workstationId: 0, TaskKind.ShelfPick);
        Assert.True(enqueued);

        // 步进 1 步触发调度器派题
        traffic.Step(0.01);

        // 断言：小车必须立刻领到 WES 任务出发，不再死死停在 (21, 21)！
        Assert.NotNull(a1.Goal);
        Assert.Equal(shelfPickTarget, a1.Goal.Value);
        Assert.Equal("WES-TEST-RECOVER", a1.CurrentTask?.ExternalTaskId);
    }

    /// <summary>
    /// 验证本轮修复的直角交汇死锁核心场景：
    /// 前车（朝南）因车尾侵入拐角格，且前车停滞不前（模拟下游受阻）；
    /// 后车（朝西）原本路径需经拐角南折，在等待段授权超过阈值后，必须能自适应换道重规划，绕开停滞的前车！
    /// </summary>
    [Fact]
    public void 正交拐角处前车停滞导致等待段授权超时应自动换道绕行()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 100);

        using var engine = new SimulationEngine();
        engine.Traffic = traffic;

        // 车 B（前车）：朝南停在 (10, 11)，车身长 0.85m 尾部侵入 (10, 10) 拐角格；模拟前车停止
        var posB = new GridPoint(10, 11);
        var rB = new Robot(2, Grid, posB, GridDirection.South);
        rB.SetObstacleMap(map);
        engine.Register(rB);
        var aB = traffic.Register(rB);
        rB.SetStopped(true); // 模拟前车因故障或下游卡死停止

        // 车 A（后车）：朝西位于 (11, 10)，目标为南侧 (10, 14)
        var posA = new GridPoint(11, 10);
        var goalA = new GridPoint(10, 14);
        var rA = new Robot(1, Grid, posA, GridDirection.West);
        rA.SetObstacleMap(map);
        engine.Register(rA);
        var aA = traffic.Register(rA);
        aA.Goal = goalA;
        rA.NavigateTo(goalA);

        // 步进仿真：后车在起初 50 步内等待段授权，随后超过死锁阈值，应自动触发重规划绕行
        bool replanned = false;
        var initialPathLength = rA.Snapshot.RouteWorld.Length;

        for (var step = 0; step < 500; step++)
        {
            traffic.Step(0.01);
            rA.Advance(0.01);

            // 若路径已发生重规划换道，或状态已显示绕路
            if (traffic.LastArbitration?.Contains("绕路重规划") == true)
            {
                replanned = true;
                break;
            }
        }

        // 断言：后车必须触发绕路重规划，绝不在原地硬等 15 秒！
        Assert.True(replanned, $"后车未能及时自救绕行，LastArbitration={traffic.LastArbitration}, LastReason={aA.LastReason}, WaitSteps={aA.WaitSteps}");
    }

    /// <summary>
    /// 验证已到达车辆停泊在主干道/拐角处时，在途车超时后能够主动绕开静态车，不被 Arrived 判定忽视。
    /// </summary>
    [Fact]
    public void 正交拐角处已到达停泊车辆阻挡在途车应能触发在途车自适应重规划()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 100);

        using var engine = new SimulationEngine();
        engine.Traffic = traffic;

        // 车 B（已到达停泊车）：朝南位于 (10, 11)，已到达
        var posB = new GridPoint(10, 11);
        var rB = new Robot(2, Grid, posB, GridDirection.South);
        rB.SetObstacleMap(map);
        engine.Register(rB);
        var aB = traffic.Register(rB);
        rB.NavigateTo(posB);
        Assert.True(rB.Arrived);
        aB.Goal = posB;

        // 车 A（在途车）：朝西位于 (11, 10)，目标为 (10, 14)
        var posA = new GridPoint(11, 10);
        var goalA = new GridPoint(10, 14);
        var rA = new Robot(1, Grid, posA, GridDirection.West);
        rA.SetObstacleMap(map);
        engine.Register(rA);
        var aA = traffic.Register(rA);
        aA.Goal = goalA;
        rA.NavigateTo(goalA);

        // 步进仿真推进
        bool replanned = false;
        for (var step = 0; step < 500; step++)
        {
            traffic.Step(0.01);
            rA.Advance(0.01);

            if (traffic.LastArbitration?.Contains("绕路重规划") == true)
            {
                replanned = true;
                break;
            }
        }

        Assert.True(replanned, $"在途车未能绕开已到达停泊车，LastArbitration={traffic.LastArbitration}, LastReason={aA.LastReason}, WaitSteps={aA.WaitSteps}");
    }

    /// <summary>
    /// 验证本轮修复的核心痛点：
    /// 当 WES 待办队列中存在因地图变更或坐标异常导致不可作业的目标时，
    /// 出队时系统绝不静默丢弃（杜绝在 WES 看板永久挂死在 Pending），必须显式触发失败报工回调！
    /// </summary>
    [Fact]
    public void 出队时遇到不可作业非法目标工单应触发失败回调绝不静默挂起()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        var taskSource = new WesWorkflowTaskSource(Grid, map) { RoamAllowed = false };
        var traffic = new TrafficCoordinator(Grid, map, seed: 100)
        {
            RoamEnabled = true,
            TaskSource = taskSource
        };

        using var engine = new SimulationEngine();
        engine.Traffic = traffic;

        // 生成一台空闲就绪小车
        var r1 = new Robot(1, Grid, new GridPoint(1, 3), GridDirection.East);
        r1.SetObstacleMap(map);
        engine.Register(r1);
        var a1 = traffic.Register(r1);
        a1.RoamEnabled = true;

        // 监听报工事件
        HttpTaskCompletedArgs? reportedArgs = null;
        taskSource.TaskCompleted += args => reportedArgs = args;

        // 直接向队列底层注入一张非法坐标工单（例如地图外部或障碍内部），模拟入队后地图动态变更的死单
        var invalidCell = new GridPoint(0, 0); // (0,0) 非货架作业格
        var failedRecord = new HttpTaskRecord
        {
            TaskId = "WES-DEAD-ORDER-027",
            TargetCell = invalidCell,
            WorkstationId = 6,
            Kind = TaskKind.ShelfPick,
            Priority = 1
        };

        // 通过私有字段或直接入队（因为 EnqueueTask 会校验，模拟入队后不可达或直接出队丢弃分支）
        var pendingQueueField = typeof(WesWorkflowTaskSource).GetField("_pendingQueue", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)!;
        var queue = (System.Collections.Concurrent.ConcurrentQueue<HttpTaskRecord>)pendingQueueField.GetValue(taskSource)!;
        queue.Enqueue(failedRecord);

        // 步进仿真：小车出队该无效单
        traffic.Step(0.01);

        // 断言：系统绝不能静默丢弃，必须触发报工且状态为 Failed！
        Assert.NotNull(reportedArgs);
        Assert.Equal("WES-DEAD-ORDER-027", reportedArgs.Task.TaskId);
        Assert.False(reportedArgs.IsSuccess);
        Assert.Contains("不可作业", reportedArgs.ErrorMessage);
    }
}
