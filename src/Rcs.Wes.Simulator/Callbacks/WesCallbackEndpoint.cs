using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Http;
using Microsoft.AspNetCore.Routing;
using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Responses;
using Rcs.Wes.Simulator.Business;

namespace Rcs.Wes.Simulator.Callbacks;

/// <summary>
/// WES 接收 RCS 异步报工的 HTTP 服务端端点
/// </summary>
public static class WesCallbackEndpoint
{
    public static IEndpointRouteBuilder MapWesCallbackEndpoints(this IEndpointRouteBuilder endpoints)
    {
        endpoints.MapPost("/api/wes/callback/task-report", (TaskCompletedReport report, IOrderStore store) =>
        {
            if (string.IsNullOrWhiteSpace(report.TaskId))
            {
                return Results.BadRequest(ApiResponse<string>.Failure(400, "TaskId 不能为空"));
            }

            bool updated = store.MarkCompleted(report.TaskId, report.RobotId, out var order);
            if (!updated)
            {
                return Results.NotFound(ApiResponse<string>.Failure(404, $"未找到对应工单: {report.TaskId}"));
            }

            Console.WriteLine($"[WES 报工接收] 工单 {report.TaskId} 由小车 {report.RobotId} 执行完成, 耗时 {report.ExecutionDurationMs}ms");
            return Results.Ok(ApiResponse<string>.Success(report.TaskId, "报工成功已记录"));
        })
        .WithName("ReceiveTaskReport")
        .WithTags("WES Callbacks");

        return endpoints;
    }
}
