using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;
using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Enums;
using Rcs.Contracts.Models;
using Rcs.Contracts.Requests;
using Rcs.Net.Tcp;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// TCP 任务通道端到端测试：真实 <see cref="TcpListener"/>/<see cref="TcpClient"/> 回环。
/// <para>
/// <b>为什么必须走真实 socket：</b>这里要验证的正是「粘包拆包、并发写入、断线重连」
/// 这类只有真实网络栈才会产生的行为。用内存管道替代后，这些全测不到。
/// </para>
/// </summary>
[Collection(NetworkHostCollection.Name)]
public sealed class TcpTaskChannelTests
{
    private static CreateTaskRequest MakeRequest(string taskId) => new()
    {
        TaskId = taskId,
        Priority = 1,
        TaskType = TaskType.ShelfPick,
        TargetCell = new GridPointDto(10, 15),
        WorkstationId = 2,
        CallbackUrl = "http://127.0.0.1:5100/cb",
    };

    private static bool WaitUntil(Func<bool> condition, int timeoutMs = 5000)
    {
        var deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
        while (DateTime.UtcNow < deadline)
        {
            if (condition())
            {
                return true;
            }

            Thread.Sleep(20);
        }

        return condition();
    }

    [Fact]
    public void 客户端下发任务应被服务端受理并回执()
    {
        using var server = new TcpTaskServer();
        var received = new ConcurrentQueue<CreateTaskRequest>();
        server.TaskReceived = req =>
        {
            received.Enqueue(req);
            return (true, "AGV-03", null);
        };
        server.Start(port: 0);

        var accepted = new ConcurrentQueue<TaskAcceptedMessage>();
        using var client = new TcpTaskClient(port: server.ListenPort);
        client.TaskAccepted += msg => accepted.Enqueue(msg);
        client.Start();

        Assert.True(WaitUntil(() => client.IsConnected), "客户端应连上服务端");
        Assert.True(client.SendTask(MakeRequest("WES-TCP-001")), "任务应成功写入连接");

        Assert.True(WaitUntil(() => accepted.Count > 0), "应收到受理回执");
        Assert.True(accepted.TryDequeue(out var ack));
        Assert.Equal("WES-TCP-001", ack.TaskId);
        Assert.True(ack.Accepted);
        Assert.Equal("AGV-03", ack.AssignedRobotId);

        Assert.True(received.TryDequeue(out var req));
        Assert.Equal("WES-TCP-001", req.TaskId);
        Assert.Equal(10, req.TargetCell.X);
        Assert.Equal(15, req.TargetCell.Y);
    }

    [Fact]
    public void 服务端拒绝任务时应回执拒绝原因()
    {
        using var server = new TcpTaskServer();
        server.TaskReceived = _ => (false, null, "目标格不可作业");
        server.Start(port: 0);

        var accepted = new ConcurrentQueue<TaskAcceptedMessage>();
        using var client = new TcpTaskClient(port: server.ListenPort);
        client.TaskAccepted += msg => accepted.Enqueue(msg);
        client.Start();

        Assert.True(WaitUntil(() => client.IsConnected));
        client.SendTask(MakeRequest("WES-REJECT"));

        Assert.True(WaitUntil(() => accepted.Count > 0));
        Assert.True(accepted.TryDequeue(out var ack));
        Assert.False(ack.Accepted);
        Assert.Equal("目标格不可作业", ack.RejectReason);
    }

    [Fact]
    public void 连续下发多条任务应全部按序受理()
    {
        using var server = new TcpTaskServer();
        var order = new ConcurrentQueue<string>();
        server.TaskReceived = req =>
        {
            order.Enqueue(req.TaskId);
            return (true, "AGV-01", null);
        };
        server.Start(port: 0);

        using var client = new TcpTaskClient(port: server.ListenPort);
        client.Start();
        Assert.True(WaitUntil(() => client.IsConnected));

        const int count = 50;
        for (var i = 0; i < count; i++)
        {
            Assert.True(client.SendTask(MakeRequest($"WES-SEQ-{i:D3}")));
        }

        Assert.True(
            WaitUntil(() => order.Count >= count),
            $"期望收到 {count} 条任务，实际 {order.Count}");

        var ids = order.ToArray();
        for (var i = 0; i < count; i++)
        {
            Assert.Equal($"WES-SEQ-{i:D3}", ids[i]);
        }
    }

    [Fact]
    public void 服务端报工应推送到客户端()
    {
        using var server = new TcpTaskServer();
        server.TaskReceived = _ => (true, "AGV-02", null);
        server.Start(port: 0);

        var reports = new ConcurrentQueue<TaskCompletedReport>();
        using var client = new TcpTaskClient(port: server.ListenPort);
        client.TaskReported += r => reports.Enqueue(r);
        client.Start();

        Assert.True(WaitUntil(() => client.IsConnected));

        var payload = TcpMessages.SerializeTaskReport(new TaskCompletedReport
        {
            TaskId = "WES-REPORT-1",
            Status = TaskExecutionStatus.Completed,
            RobotId = "AGV-02",
            ExecutionDurationMs = 4321,
        });

        Assert.True(WaitUntil(() => server.ConnectedCount > 0));
        Assert.True(server.BroadcastTaskReport(payload) > 0);

        Assert.True(WaitUntil(() => reports.Count > 0), "客户端应收到报工");
        Assert.True(reports.TryDequeue(out var report));
        Assert.Equal("WES-REPORT-1", report.TaskId);
        Assert.Equal("AGV-02", report.RobotId);
        Assert.Equal(4321, report.ExecutionDurationMs);
    }

    [Fact]
    public void 心跳应被服务端应答()
    {
        using var server = new TcpTaskServer();
        server.Start(port: 0);

        using var client = new TcpTaskClient(port: server.ListenPort);
        client.Start();
        Assert.True(WaitUntil(() => client.IsConnected));

        // 心跳发出后保持连接存活，不应触发断开。
        Assert.True(client.SendHeartbeat());
        Thread.Sleep(300);
        Assert.True(client.IsConnected, "心跳后连接应仍然存活");
    }

    [Fact]
    public void 服务端停止后客户端应重连至新服务端()
    {
        // 场景：RCS 重启。客户端必须在退避后自动连回，而不是永久失联。
        var port = GetFreePort();

        var first = new TcpTaskServer();
        first.TaskReceived = _ => (true, "AGV-01", null);
        first.Start(port);

        using var client = new TcpTaskClient(port: port);
        client.Start();
        Assert.True(WaitUntil(() => client.IsConnected), "应先连上第一个服务端");

        first.Dispose();
        Assert.True(WaitUntil(() => !client.IsConnected, 5000), "服务端停止后连接应断开");

        // 在同一端口重启服务端。
        using var second = new TcpTaskServer();
        var received = new ConcurrentQueue<CreateTaskRequest>();
        second.TaskReceived = req =>
        {
            received.Enqueue(req);
            return (true, "AGV-09", null);
        };
        second.Start(port);

        Assert.True(
            WaitUntil(() => client.IsConnected, 15000),
            $"客户端应重连到新服务端（已重连 {client.TotalReconnects} 次）");

        Assert.True(client.SendTask(MakeRequest("WES-RECONNECT")));
        Assert.True(WaitUntil(() => received.Count > 0), "重连后应能正常下发任务");
    }

    [Fact]
    public void 多个客户端应能同时连接并各自收发()
    {
        using var server = new TcpTaskServer();
        var seen = new ConcurrentQueue<string>();
        server.TaskReceived = req =>
        {
            seen.Enqueue(req.TaskId);
            return (true, "AGV-01", null);
        };
        server.Start(port: 0);

        using var clientA = new TcpTaskClient(port: server.ListenPort);
        using var clientB = new TcpTaskClient(port: server.ListenPort);
        clientA.Start();
        clientB.Start();

        Assert.True(WaitUntil(() => clientA.IsConnected && clientB.IsConnected));
        Assert.True(WaitUntil(() => server.ConnectedCount >= 2), $"应有两个连接，实际 {server.ConnectedCount}");

        clientA.SendTask(MakeRequest("FROM-A"));
        clientB.SendTask(MakeRequest("FROM-B"));

        Assert.True(WaitUntil(() => seen.Count >= 2));
        var ids = seen.ToArray();
        Assert.Contains("FROM-A", ids);
        Assert.Contains("FROM-B", ids);
    }

    [Fact]
    public void 载荷无法解析的任务应被拒绝且连接保持可用()
    {
        using var server = new TcpTaskServer();
        server.TaskReceived = _ => (true, "AGV-01", null);
        server.Start(port: 0);

        using var client = new TcpTaskClient(port: server.ListenPort);
        client.Start();
        Assert.True(WaitUntil(() => client.IsConnected));

        // 畸形 JSON：不是合法 CreateTaskRequest。
        using var raw = new TcpClient();
        raw.Connect(IPAddress.Loopback, server.ListenPort);
        var stream = raw.GetStream();
        var badFrame = TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, "{ not json ]"u8);
        stream.Write(badFrame, 0, badFrame.Length);
        stream.Flush();

        Assert.True(WaitUntil(() => server.TotalFramesRejected > 0), "畸形任务应被计入拒绝数");

        // 正常客户端不受影响。
        Assert.True(client.SendTask(MakeRequest("STILL-WORKS")));
        Assert.True(WaitUntil(() => server.TotalFramesReceived > 0), "正常任务应仍被受理");
    }

    private static int GetFreePort()
    {
        var l = new TcpListener(IPAddress.Loopback, 0);
        l.Start();
        var port = ((IPEndPoint)l.LocalEndpoint).Port;
        l.Stop();
        return port;
    }
}
