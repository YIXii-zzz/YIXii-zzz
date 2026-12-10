using System.Net;
using System.Text.Json;
using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;
using Rcs.Contracts.Requests;
using Rcs.Contracts.Responses;
using Rcs.Wes.Simulator.Business;
using Rcs.Wes.Simulator.Clients;
using Xunit;

namespace Rcs.Core.Tests;

public class WesSimulatorTests
{
    [Fact]
    public void OrderGenerator_GeneratesValidOrderAndRequest()
    {
        var generator = new OrderGenerator(seed: 42);
        var order = generator.GenerateOrder(TaskType.ShelfPick, new GridPointDto(10, 15), workstationId: 2);

        Assert.NotNull(order.OrderId);
        Assert.StartsWith("WES-", order.OrderId);
        Assert.Equal(TaskType.ShelfPick, order.TaskType);
        Assert.Equal(10, order.TargetCell.X);
        Assert.Equal(15, order.TargetCell.Y);
        Assert.Equal(2, order.WorkstationId);
        Assert.Equal(WesOrderStatus.Created, order.Status);

        var request = generator.ToCreateTaskRequest(order, "http://localhost:5100/callback");
        Assert.Equal(order.OrderId, request.TaskId);
        Assert.Equal("http://localhost:5100/callback", request.CallbackUrl);
        Assert.Equal(10, request.TargetCell.X);
    }

    [Fact]
    public void OrderStore_TracksLifecycleAndStatisticsCorrectly()
    {
        var store = new InMemoryOrderStore();
        var order1 = new WesOrder
        {
            OrderId = "ORD-001",
            Sku = "SKU-A",
            TaskType = TaskType.Move,
            TargetCell = new GridPointDto(5, 5)
        };
        var order2 = new WesOrder
        {
            OrderId = "ORD-002",
            Sku = "SKU-B",
            TaskType = TaskType.ShelfPick,
            TargetCell = new GridPointDto(8, 8)
        };

        store.Add(order1);
        store.Add(order2);

        store.MarkDispatched("ORD-001");
        store.MarkExecuting("ORD-001", "AGV-01");
        bool completed = store.MarkCompleted("ORD-001", "AGV-01", out var completedOrder);

        Assert.True(completed);
        Assert.NotNull(completedOrder);
        Assert.Equal(WesOrderStatus.Completed, completedOrder.Status);
        Assert.Equal("AGV-01", completedOrder.AssignedRobotId);
        Assert.NotNull(completedOrder.CompletedAtUtc);

        var stats = store.GetStatistics();
        Assert.Equal(2, stats.Total);
        Assert.Equal(1, stats.Completed);
        Assert.Equal(1, stats.Pending);
        Assert.Equal(0, stats.Failed);
    }

    [Fact]
    public async Task RcsDispatchClient_SendTask_SuccessResponseParsedCorrectly()
    {
        string capturedJson = string.Empty;
        var mockHandler = new TestHttpMessageHandler(async (request, ct) =>
        {
            Assert.Equal(HttpMethod.Post, request.Method);
            Assert.Equal("/api/v1/tasks", request.RequestUri?.AbsolutePath);
            capturedJson = await request.Content!.ReadAsStringAsync(ct);

            var apiResp = ApiResponse<string>.Success("TASK-001", "Task queued");
            var jsonResp = JsonSerializer.Serialize(apiResp);

            return new HttpResponseMessage(HttpStatusCode.OK)
            {
                Content = new StringContent(jsonResp, System.Text.Encoding.UTF8, "application/json")
            };
        });

        using var httpClient = new HttpClient(mockHandler)
        {
            BaseAddress = new Uri("http://mock-rcs:5000")
        };
        var client = new RcsDispatchClient(httpClient);

        var req = new CreateTaskRequest
        {
            TaskId = "TASK-001",
            Priority = 5,
            TaskType = TaskType.ShelfPick,
            TargetCell = new GridPointDto(12, 18),
            WorkstationId = 3,
            CallbackUrl = "http://wes:5100/callback"
        };

        var result = await client.SendTaskAsync(req);

        Assert.Equal(0, result.Code);
        Assert.Equal("TASK-001", result.Data);
        Assert.Contains("\"taskId\":\"TASK-001\"", capturedJson);
        Assert.Contains("\"targetCell\":{\"x\":12,\"y\":18}", capturedJson);
    }

    [Fact]
    public async Task RcsDispatchClient_HandlesNetworkErrorGracefully()
    {
        var mockHandler = new TestHttpMessageHandler((_, _) =>
        {
            throw new HttpRequestException("Connection refused");
        });

        using var httpClient = new HttpClient(mockHandler)
        {
            BaseAddress = new Uri("http://mock-rcs:5000")
        };
        var client = new RcsDispatchClient(httpClient);

        var req = new CreateTaskRequest
        {
            TaskId = "TASK-ERR",
            TargetCell = new GridPointDto(1, 1)
        };

        var result = await client.SendTaskAsync(req);

        Assert.NotEqual(0, result.Code);
        Assert.Contains("网络请求异常", result.Message);
    }

    [Fact]
    public void TaskCompletedReport_RecordAndValidation()
    {
        var report = new TaskCompletedReport
        {
            TaskId = "TASK-999",
            Status = TaskExecutionStatus.Completed,
            RobotId = "AGV-02",
            ExecutionDurationMs = 4500
        };

        Assert.Equal("TASK-999", report.TaskId);
        Assert.Equal(TaskExecutionStatus.Completed, report.Status);
        Assert.Equal("AGV-02", report.RobotId);
        Assert.Equal(4500, report.ExecutionDurationMs);
    }

    private sealed class TestHttpMessageHandler : HttpMessageHandler
    {
        private readonly Func<HttpRequestMessage, CancellationToken, Task<HttpResponseMessage>> _handler;

        public TestHttpMessageHandler(Func<HttpRequestMessage, CancellationToken, Task<HttpResponseMessage>> handler)
        {
            _handler = handler;
        }

        protected override Task<HttpResponseMessage> SendAsync(HttpRequestMessage request, CancellationToken cancellationToken)
        {
            return _handler(request, cancellationToken);
        }
    }
}
