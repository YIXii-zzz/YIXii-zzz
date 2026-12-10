using Rcs.Contracts.Enums;
using Rcs.Core.Production;
using Rcs.Core.Tasks;
using Rcs.Server.Services;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// 业务产能桥接（Server 侧）的单元测试。
/// <para>
/// 桥接器的价值在于「把完成事件翻译成产能事件」这一步，因此这里不需要真跑仿真：
/// 直接构造任务源、统计器与可控时钟，验证翻译后的时间、来源、单据号是否正确。
/// </para>
/// </summary>
public sealed class ProductionCycleBridgeTests
{
    /// <summary>完成一次业务单据（不经过机器人），触发 TaskCompleted 事件。</summary>
    private static void CompleteTask(
        HttpQueueTaskSource source,string taskId,double simulatedDurationSeconds)
    {
        // 用真实派题路径把任务分配出去，再靠一次「已到目标格」的派题触发完成判定。
        var target = new Rcs.Core.Grid.GridPoint(3, 3);

        source.EnqueueTask(taskId, target, workstationId: 1, TaskKind.ShelfPick);

        // 第一次派题：从待办队列取出并开始执行（记录仿真起点）。
        var first = source.TryAssign(new TaskDispatchContext(
            RobotId: 1,
            CurrentCell: new Rcs.Core.Grid.GridPoint(1, 1),
            Phase: 0,
            LastGoal: null,
            PrevGoal: null,
            AssignedWorkstationId: 0,
            Peers: Array.Empty<TaskPeerState>(),
            SimSeconds: 10d));

        Assert.Equal(target, first.Goal);

        // 第二次派题：机器人已在该格 → 判定完成，仿真耗时 = 差值与期望一致。
        var second = source.TryAssign(new TaskDispatchContext(
            RobotId: 1,
            CurrentCell: target,
            Phase: 0,
            LastGoal: null,
            PrevGoal: null,
            AssignedWorkstationId: 0,
            Peers: Array.Empty<TaskPeerState>(),
            SimSeconds: 10d + simulatedDurationSeconds));

        // 完成后该车无后续任务，返回 null 目标。
        Assert.Null(second.Goal);
    }

    [Fact]
    public void 业务完成事件应被记录为业务口径产能()
    {
        var source = new HttpQueueTaskSource();
        var tracker = new ProductionTracker();

        double simSeconds = 0;
        using var bridge = new ProductionCycleBridge(source, tracker, () => (simSeconds, simSeconds));

        source.EnqueueTask("WES-1", new Rcs.Core.Grid.GridPoint(3, 3), 1, TaskKind.ShelfPick);
        source.TryAssign(new TaskDispatchContext(
            1, new Rcs.Core.Grid.GridPoint(1, 1), 0, null, null, 0,
            Array.Empty<TaskPeerState>(), SimSeconds: 0));

        simSeconds = 12.5;
        source.TryAssign(new TaskDispatchContext(
            1, new Rcs.Core.Grid.GridPoint(3, 3), 0, null, null, 0,
            Array.Empty<TaskPeerState>(), SimSeconds: 12.5));

        tracker.Tick(60, 60);
        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        Assert.Equal(1, snapshot.TotalCompleted);
        Assert.Equal(1, snapshot.BusinessSamples);
        Assert.Equal(0, snapshot.SimulatedSamples);
        Assert.Equal(ProductionCycleSource.Business, snapshot.DominantSource);

        // 周期耗时应当来自仿真时间差（12.5 秒），而不是墙钟。
        Assert.Equal(12.5, snapshot.AverageCycleSeconds, 6);
    }

    [Fact]
    public void 仿真耗时未记录时不应污染平均值()
    {
        var source = new HttpQueueTaskSource();
        var tracker = new ProductionTracker();
        using var bridge = new ProductionCycleBridge(source, tracker, () => (0, 0));

        // 上下文 SimSeconds 全程为 0：起点与终点相同 → 耗时 0。
        // 直方图刻意忽略非正样本，因此它既不进样本数、也不会把平均值拉低到 0。
        CompleteTask(source, "WES-2", 0);

        var snapshot = tracker.Snapshot(ProductionCycleSource.Business);

        // 完成计数照常（产能不能因为耗时缺失而丢件）。
        Assert.Equal(1, snapshot.TotalCompleted);

        // 但耗时样本为 0：宁可「无数据」也不要一个错误的 0 秒均值。
        Assert.Equal(0, snapshot.SampleCount);
        Assert.Equal(0d, snapshot.AverageCycleSeconds);
        Assert.False(snapshot.HasEnoughSamples);
    }

    [Fact]
    public void 释放桥接后不再接收事件()
    {
        var source = new HttpQueueTaskSource();
        var tracker = new ProductionTracker();
        var bridge = new ProductionCycleBridge(source, tracker, () => (5, 5));

        bridge.Dispose();

        CompleteTask(source, "WES-3", 5);

        Assert.Equal(0, tracker.Snapshot(ProductionCycleSource.Business).TotalCompleted);
    }

    [Fact]
    public void 派题失败回队后任务不应丢失()
    {
        var source = new HttpQueueTaskSource();
        source.EnqueueTask("WES-REQ", new Rcs.Core.Grid.GridPoint(5, 5), 1, TaskKind.ShelfPick);

        // 第一次派题：任务被取走成为 active。
        source.TryAssign(new TaskDispatchContext(
            1, new Rcs.Core.Grid.GridPoint(1, 1), 0, null, null, 0,
            Array.Empty<TaskPeerState>(), SimSeconds: 1));

        Assert.Equal(1, source.ActiveCount);
        Assert.Equal(0, source.PendingCount);

        // 协调器告知该任务寻路失败 → 必须回到待办队列，而不是消失。
        source.RequeueFailedTask(1);

        Assert.Equal(0, source.ActiveCount);
        Assert.Equal(1, source.PendingCount);
        Assert.True(source.TryGetTask("WES-REQ", out var record));
        Assert.NotNull(record);
        Assert.Null(record.AssignedRobotId);
        Assert.False(record.IsCompleted);

        // 另一台车可以重新接手。
        var reassigned = source.TryAssign(new TaskDispatchContext(
            2, new Rcs.Core.Grid.GridPoint(2, 2), 0, null, null, 0,
            Array.Empty<TaskPeerState>(), SimSeconds: 2));

        Assert.Equal(new Rcs.Core.Grid.GridPoint(5, 5), reassigned.Goal);
        Assert.Equal("WES-REQ", reassigned.ExternalTaskId);
    }
}
