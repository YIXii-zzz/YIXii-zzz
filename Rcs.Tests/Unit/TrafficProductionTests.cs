using Rcs.Core.Grid;
using Rcs.Core.Production;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// 协调器侧产能埋点的测试。
/// <para>
/// 重点钉住三件事：
/// <list type="number">
///   <item>仿真时间累加与度量开关解耦（否则关掉度量后产能分母变 0）；</item>
///   <item>只有「回程交付到工位中心格」才计一次产出（否则五阶段会把产能吹成 5 倍）；</item>
///   <item>外部显式任务（人工点地图）不计入仿真产能。</item>
/// </list>
/// </para>
/// </summary>
public sealed class TrafficProductionTests
{
    private static readonly GridDefinition Grid = new(36, 24, 0.55);

    /// <summary>与 UI 默认仓储地图一致的货架布局。</summary>
    private static GridObstacleMap BuildShelfMap()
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
        foreach (var colBlock in colBlocks)
        {
            foreach (var shelfPair in shelfPairs)
            {
                map.FillRect(colBlock[0], shelfPair[0], colBlock[1], shelfPair[1]);
            }
        }

        return map;
    }

    private static (TrafficCoordinator Traffic, Robot Robot, TrafficAgent Agent) BuildSingle(
        int seed = 4242, bool metricsEnabled = true)
    {
        var map = BuildShelfMap();
        var traffic = new TrafficCoordinator(Grid, map, seed: seed)
        {
            RoamEnabled = true,
            MetricsEnabled = metricsEnabled,
        };

        var ws = WarehouseLayout.Workstations[0];
        var robot = new Robot(1, Grid, ws.CenterCell, GridDirection.East);
        robot.SetObstacleMap(map);
        var agent = traffic.Register(robot);
        agent.RoamEnabled = true;

        return (traffic, robot, agent);
    }

    [Fact]
    public void 仿真时间与度量开关解耦()
    {
        var (traffic, _, _) = BuildSingle(metricsEnabled: false);

        for (var i = 0; i < 100; i++)
        {
            traffic.Step(0.01);
        }

        // 关掉度量后 TrafficMetrics 的 SimSeconds 会停在 0，
        // 但协调器的 SimSeconds 必须照常累加——这是产能分母的唯一来源。
        Assert.Equal(1.0, traffic.SimSeconds, 6);
        Assert.Equal(0, traffic.Metrics.TotalSteps);
    }

    [Fact]
    public void 仿真时间按步长精确累加()
    {
        var (traffic, _, _) = BuildSingle();
        var dt = Robot.SimulationStepSeconds;

        for (var i = 0; i < 500; i++)
        {
            traffic.Step(dt);
        }

        Assert.Equal(500 * dt, traffic.SimSeconds, 6);
    }

    [Fact]
    public void 跑完一整轮之后仿真产能应记一次产出()
    {
        var (traffic, robot, agent) = BuildSingle(seed: 20261207);

        var ws = WarehouseLayout.Workstations[0];

        // 跑到「进中心格放货」完成，再走一步触发派新题（结算点在此）。
        RunUntilCenterDelivered(traffic, robot, agent, ws.CenterCell);

        var snapshot = traffic.Production.Snapshot(ProductionCycleSource.Simulated);

        Assert.Equal(1, snapshot.TotalCompleted);
        Assert.Equal(0, snapshot.BusinessSamples);

        // 周期耗时必须是正数（从驶出工位到回到中心格）。
        Assert.True(snapshot.AverageCycleSeconds > 0, "周期耗时应为正数");
    }

    [Fact]
    public void 只有回程交付到中心格才计产出而不是每段都计()
    {
        var (traffic, robot, agent) = BuildSingle(seed: 20261207);
        var ws = WarehouseLayout.Workstations[0];

        // 只跑到「去货架」这一段完成（此时已完成 2 段：驶出 + 取货）。
        var guard = 0;
        while (guard++ < 6000 && agent.CurrentTask?.Kind != TaskKind.ShelfPick)
        {
            traffic.Step(0.01);
            robot.Advance(0.01);
        }

        // 再多推进几步让取货段结算。
        for (var i = 0; i < 50; i++)
        {
            traffic.Step(0.01);
            robot.Advance(0.01);
        }

        var snapshot = traffic.Production.Snapshot(ProductionCycleSource.Simulated);

        // 已完成的段数至少 2，但产能周期数必须仍是 0——五阶段不是五个任务。
        Assert.True(agent.TaskSerial >= 2, $"应已派出至少 2 段，实际 {agent.TaskSerial}");
        Assert.Equal(0, snapshot.TotalCompleted);

        // 跑完回程后才会变成 1。
        RunUntilCenterDelivered(traffic, robot, agent, ws.CenterCell);
        Assert.Equal(1, traffic.Production.Snapshot(ProductionCycleSource.Simulated).TotalCompleted);
    }

    [Fact]
    public void 人工显式导航不计入仿真产能()
    {
        var (traffic, robot, agent) = BuildSingle(seed: 20261207);

        // 关闭随机派题，模拟「人来点地图」的单车场景。
        traffic.RoamEnabled = false;
        agent.RoamEnabled = false;

        // 直接把车开去一个普通格（显式 NavigateTo 走的是 explicitGoal 分支）。
        var target = new GridPoint(20, 10);
        Assert.True(robot.NavigateTo(target).Found);

        for (var i = 0; i < 4000; i++)
        {
            traffic.Step(0.01);
            robot.Advance(0.01);
        }

        var snapshot = traffic.Production.Snapshot(ProductionCycleSource.Simulated);

        // 人工任务跑完也不得记为产能。
        Assert.Equal(0, snapshot.TotalCompleted);
        Assert.Equal(0, snapshot.SampleCount);
    }

    [Fact]
    public void 外部接收端能收到仿真产能事件()
    {
        var (traffic, robot, agent) = BuildSingle(seed: 20261207);
        var sink = new RecordingSink();
        traffic.ProductionSink = sink;

        var ws = WarehouseLayout.Workstations[0];
        RunUntilCenterDelivered(traffic, robot, agent, ws.CenterCell);

        Assert.Single(sink.Events);
        Assert.Equal(ProductionCycleSource.Simulated, sink.Events[0].Source);
        Assert.Equal(1, sink.Events[0].RobotId);
        Assert.Null(sink.Events[0].ExternalTaskId);
    }

    [Fact]
    public void 复位后产能统计归零但仿真时间继续走()
    {
        var (traffic, _, _) = BuildSingle();

        for (var i = 0; i < 100; i++)
        {
            traffic.Step(0.01);
        }

        var before = traffic.SimSeconds;
        Assert.True(before > 0);

        traffic.ResetState();

        // 引擎时间轴不清零（否则下一步的周期起点会算错），但产能统计清零。
        Assert.Equal(before, traffic.SimSeconds, 6);
        Assert.Equal(0, traffic.Production.Snapshot(ProductionCycleSource.Simulated).TotalCompleted);

        traffic.Step(0.01);
        Assert.True(traffic.SimSeconds > before);
    }

    [Fact]
    public void 未设置外部接收端时内部统计器仍然累计()
    {
        var (traffic, robot, agent) = BuildSingle(seed: 20261207);

        // 故意不设置 ProductionSink。
        Assert.Null(traffic.ProductionSink);

        var ws = WarehouseLayout.Workstations[0];
        RunUntilCenterDelivered(traffic, robot, agent, ws.CenterCell);

        // UI 直接读 Production 属性即可，不需要额外订阅。
        Assert.Equal(1, traffic.Production.Snapshot(ProductionCycleSource.Simulated).TotalCompleted);
    }

    [Fact]
    public void 单张Wes工单跑完后即使无新单原地待命也必须完成业务产能结算()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map) { RoamAllowed = false };
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261207)
        {
            RoamEnabled = true,
            TaskSource = source,
        };

        var ws = WarehouseLayout.Workstations[0];
        var robot = new Robot(1, Grid, ws.CenterCell, GridDirection.East);
        robot.SetObstacleMap(map);
        var agent = traffic.Register(robot);
        agent.RoamEnabled = true;

        // 下发一张有效的货架取货工单（取货后送回工位 1）
        var pickTarget = new GridPoint(10, 4);
        var enqueued = source.EnqueueTask("WES-TEST-001", pickTarget, workstationId: ws.Id, kind: TaskKind.ShelfPick);
        Assert.True(enqueued, "工单应成功入队");

        // 推进仿真，让机器人走完五阶段回到工位中心。
        // 由于队列无新单且 RoamAllowed=false，机器人停在工位中心待命（Goal=null）
        for (var step = 0; step < 10000; step++)
        {
            traffic.Step(0.01);
            robot.Advance(0.01);

            var biz = traffic.Production.Snapshot(ProductionCycleSource.Business);
            if (biz.TotalCompleted >= 1)
            {
                break;
            }
        }

        var snapshot = traffic.Production.Snapshot(ProductionCycleSource.Business);
        Assert.True(robot.CurrentCell == ws.CenterCell, $"机器人应回到工位中心，实际在 {robot.CurrentCell}");
        Assert.Equal(1, snapshot.TotalCompleted);
        Assert.True(snapshot.AverageCycleSeconds > 0, "业务工单耗时应准确计算");
    }

    [Fact]
    public void Wes任务源自主漫游跑完一整轮同样记录仿真产能()
    {
        var map = BuildShelfMap();
        var source = new WesWorkflowTaskSource(Grid, map) { RoamAllowed = true };
        var traffic = new TrafficCoordinator(Grid, map, seed: 20261207)
        {
            RoamEnabled = true,
            TaskSource = source,
        };

        var ws = WarehouseLayout.Workstations[0];
        var robot = new Robot(1, Grid, ws.CenterCell, GridDirection.East);
        robot.SetObstacleMap(map);
        var agent = traffic.Register(robot);
        agent.RoamEnabled = true;

        RunUntilCenterDelivered(traffic, robot, agent, ws.CenterCell);

        var snapshot = traffic.Production.Snapshot(ProductionCycleSource.Simulated);
        Assert.Equal(1, snapshot.TotalCompleted);
        Assert.True(snapshot.AverageCycleSeconds > 0, "漫游周期耗时应为正数");
    }

    /// <summary>
    /// 推进仿真直至完成至少一次仿真口径的产能周期。
    /// <para>
    /// <b>为什么用产能计数而不是 <c>Robot.Arrived</c> 判定：</b><c>Arrived</c> 只在
    /// 到达后、下一题派出前的那一瞬为真——而派题与结算发生在同一个 <c>Step</c> 内，
    /// 外部循环根本观察不到那个窗口。直接读产能计数是唯一可靠的观测点。
    /// </para>
    /// </summary>
    private static void RunUntilCenterDelivered(
        TrafficCoordinator traffic, Robot robot, TrafficAgent agent, GridPoint centerCell)
    {
        _ = agent;
        _ = centerCell;

        const int maxSteps = 40000;
        var before = traffic.Production.Snapshot(ProductionCycleSource.Simulated).TotalCompleted;

        for (var step = 0; step < maxSteps; step++)
        {
            traffic.Step(0.01);
            robot.Advance(0.01);

            if (traffic.Production.Snapshot(ProductionCycleSource.Simulated).TotalCompleted > before)
            {
                return;
            }
        }

        Assert.Fail($"在 {maxSteps} 步内未完成一次完整的取送周期");
    }

    private sealed class RecordingSink : IProductionSink
    {
        public List<ProductionEvent> Events { get; } = new();

        public void OnCycleCompleted(in ProductionEvent @event) => Events.Add(@event);
    }
}
