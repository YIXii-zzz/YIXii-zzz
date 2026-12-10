using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;
using Microsoft.AspNetCore.Routing;
using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;
using Rcs.Contracts.Requests;
using Rcs.Contracts.Responses;
using Rcs.Core.Production;
using Rcs.Server.Services;

namespace Rcs.Server.Endpoints;

public static class TaskEndpoints
{
    public static IEndpointRouteBuilder MapRcsEndpoints(this IEndpointRouteBuilder endpoints)
    {
        // 1. 任务下发 (WES -> RCS)
        endpoints.MapPost("/api/v1/tasks", (CreateTaskRequest request, RcsSimulationManager manager) =>
        {
            if (string.IsNullOrWhiteSpace(request.TaskId))
            {
                return Results.BadRequest(ApiResponse<string>.Failure(400, "TaskId 不能为空"));
            }

            bool queued = manager.EnqueueTask(
                request.TaskId,
                request.TargetCell,
                request.WorkstationId,
                request.TaskType,
                request.Priority,
                request.CallbackUrl);

            if (!queued)
            {
                return Results.Conflict(ApiResponse<string>.Failure(409, $"工单号 {request.TaskId} 已存在或入队失败"));
            }

            return Results.Accepted($"/api/v1/tasks/{request.TaskId}", ApiResponse<string>.Success(request.TaskId, "任务已成功进入 RCS 待分配队列"));
        })
        .WithName("CreateTask")
        .WithTags("RCS Tasks");

        // 2. 任务状态查询
        endpoints.MapGet("/api/v1/tasks/{taskId}", (string taskId, RcsSimulationManager manager) =>
        {
            if (!manager.TaskSource.TryGetTask(taskId, out var record) || record is null)
            {
                return Results.NotFound(ApiResponse<TaskStatusResponse>.Failure(404, $"未找到任务 {taskId}"));
            }

            var status = record.IsCompleted 
                ? TaskExecutionStatus.Completed 
                : (record.AssignedRobotId.HasValue ? TaskExecutionStatus.Executing : TaskExecutionStatus.Pending);

            var resp = new TaskStatusResponse
            {
                TaskId = record.TaskId,
                Status = status,
                AssignedRobotId = record.AssignedRobotId.HasValue ? $"AGV-{record.AssignedRobotId.Value:D2}" : null,
                CurrentRobotPos = new GridPointDto(record.TargetCell.Column, record.TargetCell.Row),
                DistanceRemaining = record.IsCompleted ? 0 : 1.0
            };

            return Results.Ok(ApiResponse<TaskStatusResponse>.Success(resp));
        })
        .WithName("GetTaskStatus")
        .WithTags("RCS Tasks");

        // 3. 车队状态监控
        endpoints.MapGet("/api/v1/fleet/status", (RcsSimulationManager manager) =>
        {
            var robots = manager.Fleet.Robots.Select(r => new
            {
                RobotId = $"AGV-{r.Id:D2}",
                Cell = new GridPointDto(r.CurrentCell.Column, r.CurrentCell.Row),
                Heading = r.Heading.ToString(),
                IsMoving = r.IsMoving,
                Arrived = r.Arrived
            });

            return Results.Ok(ApiResponse<object>.Success(new
            {
                PendingTasks = manager.TaskSource.PendingCount,
                ActiveTasks = manager.TaskSource.ActiveCount,
                CompletedTasks = manager.TaskSource.CompletedCount,
                Robots = robots
            }));
        })
        .WithName("GetFleetStatus")
        .WithTags("RCS Fleet");

        // 4. 产能统计（全队合计、排除人工干预）
        endpoints.MapGet("/api/v1/metrics/production", (RcsSimulationManager manager, string? source) =>
        {
            // source 参数：business（默认，业务单据）| simulated（仿真循环）
            var cycleSource = string.Equals(source, "simulated", StringComparison.OrdinalIgnoreCase)
                ? ProductionCycleSource.Simulated
                : ProductionCycleSource.Business;

            var snapshot = manager.Production.Snapshot(cycleSource);

            var resp = new ProductionMetricsResponse
            {
                TasksPerMinute = snapshot.TasksPerMinute,
                CumulativeTasksPerMinute = snapshot.CumulativeTasksPerMinute,
                TasksPerMinutePerRobot = snapshot.TasksPerMinutePerRobot,
                IsSampling = snapshot.IsSampling,
                CompletedInShortWindow = snapshot.CompletedInShortWindow,
                TotalCompleted = snapshot.TotalCompleted,
                WindowP50CycleSeconds = snapshot.WindowP50CycleSeconds,
                WindowP90CycleSeconds = snapshot.WindowP90CycleSeconds,
                WindowSampleCount = snapshot.WindowSampleCount,
                HasEnoughWindowSamples = snapshot.HasEnoughWindowSamples,
                TotalSampleCount = snapshot.TotalSampleCount,
                AverageCycleSeconds = snapshot.AverageCycleSeconds,
                ActiveRobotCount = snapshot.ActiveRobotCount,
                RegisteredRobotCount = snapshot.RegisteredRobotCount,
                TotalRobotSeconds = snapshot.TotalRobotSeconds,
                WindowRobotSeconds = snapshot.WindowRobotSeconds,
                TrafficStoppedSeconds = snapshot.TrafficStoppedSeconds,
                TrafficConflictWaitCount = snapshot.TrafficConflictWaitCount,
                ArbitrationCount = snapshot.ArbitrationCount,
                BusinessSamples = snapshot.BusinessSamples,
                SimulatedSamples = snapshot.SimulatedSamples,
                DominantSource = snapshot.DominantSource.ToString(),
                TimeSource = "Simulation",
                SimulationSpeedup = snapshot.SimulationSpeedup,
                SimulationSeconds = snapshot.GeneratedAtSimSeconds,
                WallSeconds = snapshot.GeneratedAtWallSeconds,
            };

            return Results.Ok(ApiResponse<ProductionMetricsResponse>.Success(resp));
        })
        .WithName("GetProductionMetrics")
        .WithTags("RCS Metrics");

        return endpoints;
    }
}
