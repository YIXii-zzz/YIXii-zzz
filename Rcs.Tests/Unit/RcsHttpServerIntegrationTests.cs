using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;
using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;
using Rcs.Server.Services;
using Xunit;

namespace Rcs.Core.Tests;

public class RcsHttpServerIntegrationTests
{
    private static readonly GridDefinition Grid = new(10, 10, 0.55);

    [Fact]
    public void HttpQueueTaskSource_EnqueuesAndAssignsToIdleRobot()
    {
        var map = GridObstacleMap.From(Grid);
        var source = new HttpQueueTaskSource();
        var traffic = new TrafficCoordinator(Grid, map, seed: 1)
        {
            RoamEnabled = true,
            TaskSource = source
        };

        var robot = new Robot(1, Grid, new GridPoint(1, 1), GridDirection.East);
        var agent = traffic.Register(robot);
        agent.RoamEnabled = true;

        // 外部 HTTP 灌入一个搬运任务
        var target = new GridPoint(3, 1);
        bool enqueued = source.EnqueueTask("TASK-TEST-001", target, workstationId: 1, TaskKind.ShelfPick);
        Assert.True(enqueued);
        Assert.Equal(1, source.PendingCount);

        // 协调器推进 1 步，触发任务派发
        traffic.Step(Robot.SimulationStepSeconds);

        Assert.Equal(0, source.PendingCount);
        Assert.Equal(1, source.ActiveCount);
        Assert.True(source.TryGetTask("TASK-TEST-001", out var record));
        Assert.NotNull(record);
        Assert.Equal(1, record.AssignedRobotId);
    }

    [Fact]
    public void HttpQueueTaskSource_TriggersTaskCompletedWhenRobotReachesGoal()
    {
        var map = GridObstacleMap.From(Grid);
        var source = new HttpQueueTaskSource();
        var traffic = new TrafficCoordinator(Grid, map, seed: 1)
        {
            RoamEnabled = true,
            TaskSource = source
        };

        var robot = new Robot(1, Grid, new GridPoint(1, 1), GridDirection.East);
        var agent = traffic.Register(robot);
        agent.RoamEnabled = true;

        bool completedEventFired = false;
        string completedTaskId = string.Empty;
        source.TaskCompleted += args =>
        {
            completedEventFired = true;
            completedTaskId = args.Task.TaskId;
        };

        // 派发相邻格任务 (1,1) -> (2,1)
        var target = new GridPoint(2, 1);
        source.EnqueueTask("TASK-FAST-001", target, workstationId: 0, TaskKind.Roam);

        // 推进步进，驱动机器人导航到目标
        const int maxSteps = 500;
        int step = 0;
        while (step++ < maxSteps && !completedEventFired)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            traffic.Step(Robot.SimulationStepSeconds);
        }

        Assert.True(completedEventFired, $"机器人未在 {maxSteps} 步内触发任务完成回调");
        Assert.Equal("TASK-FAST-001", completedTaskId);
        Assert.Equal(0, source.ActiveCount);
        Assert.Equal(1, source.CompletedCount);
    }

    [Fact]
    public void RcsSimulationManager_InitializesAndEnqueuesCorrectly()
    {
        using var manager = new RcsSimulationManager();

        Assert.NotNull(manager.Fleet);
        Assert.NotNull(manager.Traffic);
        Assert.NotNull(manager.TaskSource);
        Assert.Equal(4, manager.Fleet.Robots.Count);

        bool success = manager.EnqueueTask(
            taskId: "WES-REQ-100",
            target: new GridPointDto(5, 5),
            workstationId: 2,
            taskType: TaskType.ShelfPick,
            priority: 3,
            callbackUrl: "http://127.0.0.1:5100/callback");

        Assert.True(success);
        Assert.True(manager.TaskSource.TryGetTask("WES-REQ-100", out var task));
        Assert.NotNull(task);
        Assert.Equal("http://127.0.0.1:5100/callback", task.CallbackUrl);
        Assert.Equal(TaskKind.ShelfPick, task.Kind);
    }
}
