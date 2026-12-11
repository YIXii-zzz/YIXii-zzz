using System.Net;
using System.Net.Http;
using Grpc.Net.Client;
using Microsoft.AspNetCore.Builder;
using Microsoft.AspNetCore.Hosting;
using Microsoft.AspNetCore.Server.Kestrel.Core;
using Microsoft.Extensions.DependencyInjection;
using Rcs.Grpc.Fleet.V1;
using Rcs.Net.Grpc;
using Rcs.Net.Telemetry;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// gRPC 车队状态服务的端到端测试：真实 Kestrel（HTTP/2 明文）+ 真实 <c>GrpcChannel</c>。
/// <para>
/// <b>为什么必须起真实 Kestrel：</b>gRPC 依赖 HTTP/2 的多路复用与帧语义，
/// 用 mock 替代传输层后，协议协商、流式推送、取消传播全都测不到。
/// 而这几项恰恰是 gRPC 与 REST 的根本差异。
/// </para>
/// </summary>
[Collection(NetworkHostCollection.Name)]
public sealed class FleetStateGrpcTests
{
    private static RobotTelemetry MakeRobot(byte id, ushort x, ushort y, RobotStateFlags flags) => new(
        RobotId: id,
        CellX: x,
        CellY: y,
        HeadingDegrees: 90,
        SpeedCentimetersPerSecond: 150,
        Flags: flags,
        WorkflowPhase: 2,
        AssignedWorkstationId: 3,
        WaitSteps: 0);

    /// <summary>
    /// 测试用宿主：手动构造 Kestrel（HTTP/2 明文）+ 直接注册服务实现实例。
    /// <para>
    /// 不用 <c>WebApplicationFactory</c>：那套依赖测试专用 Sdk 且默认走内存传输，
    /// 测不出真实的 HTTP/2 协商与流式行为。
    /// </para>
    /// </summary>
    private sealed class TestHost : IDisposable
    {
        public WebApplication App { get; }
        public int Port { get; }
        public FleetStateServiceImpl Impl { get; }

        public TestHost(Func<FleetTelemetrySnapshot> provider, Func<IReadOnlyList<string?>>? taskIds = null)
        {
            Impl = new FleetStateServiceImpl(provider, taskIds);

            var builder = WebApplication.CreateBuilder();
            builder.WebHost.ConfigureKestrel(o =>
                o.Listen(IPAddress.Loopback, 0, l => l.Protocols = HttpProtocols.Http2));
            builder.Services.AddSingleton(Impl);
            builder.Services.AddGrpc();

            App = builder.Build();
            App.MapGrpcService<FleetStateServiceImpl>();
            App.StartAsync().GetAwaiter().GetResult();

            Port = new Uri(App.Urls.First()).Port;
        }

        public void Dispose()
        {
            try
            {
                App.StopAsync().GetAwaiter().GetResult();
                App.DisposeAsync().AsTask().GetAwaiter().GetResult();
            }
            catch
            {
                // 测试清理失败不影响断言结论。
            }
        }
    }

    private static FleetStateClient CreateClient(int port)
        => new($"http://127.0.0.1:{port}");

    [Fact]
    public async Task 一元调用应返回全队快照()
    {
        var robots = new[]
        {
            MakeRobot(1, 10, 20, RobotStateFlags.Moving),
            MakeRobot(2, 11, 21, RobotStateFlags.Arrived),
        };

        using var host = new TestHost(() => new FleetTelemetrySnapshot(robots, 12345));
        using var client = CreateClient(host.Port);

        var snapshot = await client.GetSnapshotAsync();

        Assert.NotNull(snapshot);
        Assert.Equal(2, snapshot!.Robots.Count);
        Assert.Equal(12345, snapshot.SimTimeMs);
        Assert.Equal("AGV-01", snapshot.Robots[0].RobotId);
        Assert.Equal(10, snapshot.Robots[0].CellX);
        Assert.Equal(20, snapshot.Robots[0].CellY);
        Assert.True(snapshot.Robots[0].IsMoving);
        Assert.True(snapshot.Robots[1].Arrived);
    }

    [Fact]
    public async Task 快照应正确映射朝向与速度单位()
    {
        var robots = new[] { MakeRobot(3, 5, 5, RobotStateFlags.None) };

        using var host = new TestHost(() => new FleetTelemetrySnapshot(robots, 0));
        using var client = CreateClient(host.Port);

        var snapshot = await client.GetSnapshotAsync();

        Assert.NotNull(snapshot);
        var robot = snapshot!.Robots[0];
        Assert.Equal("East", robot.Heading);
        Assert.Equal(1.5, robot.SpeedMps, precision: 2); // 150 cm/s → 1.5 m/s
        Assert.Equal(2, robot.WorkflowPhase);
        Assert.Equal(3, robot.AssignedWorkstationId);
    }

    [Fact]
    public async Task 外部单据号应被填充()
    {
        var robots = new[] { MakeRobot(1, 1, 1, RobotStateFlags.HasExternalTask) };

        using var host = new TestHost(
            () => new FleetTelemetrySnapshot(robots, 0),
            () => new string?[] { "WES-0001" });
        using var client = CreateClient(host.Port);

        var snapshot = await client.GetSnapshotAsync();

        Assert.NotNull(snapshot);
        Assert.Equal("WES-0001", snapshot!.Robots[0].CurrentTaskId);
    }

    [Fact]
    public async Task 无外部单据时应为空字符串()
    {
        var robots = new[] { MakeRobot(1, 1, 1, RobotStateFlags.None) };

        using var host = new TestHost(() => new FleetTelemetrySnapshot(robots, 0));
        using var client = CreateClient(host.Port);

        var snapshot = await client.GetSnapshotAsync();

        // proto3 的 string 不支持 null，用空字符串表达「无」。
        Assert.Equal(string.Empty, snapshot!.Robots[0].CurrentTaskId);
    }

    [Fact]
    public async Task 按编号过滤应只返回指定车辆()
    {
        var robots = new[]
        {
            MakeRobot(1, 1, 1, RobotStateFlags.None),
            MakeRobot(2, 2, 2, RobotStateFlags.None),
            MakeRobot(3, 3, 3, RobotStateFlags.None),
        };

        using var host = new TestHost(() => new FleetTelemetrySnapshot(robots, 0));
        using var client = CreateClient(host.Port);

        var snapshot = await client.GetSnapshotAsync(new[] { "AGV-02" });

        Assert.Single(snapshot!.Robots);
        Assert.Equal("AGV-02", snapshot.Robots[0].RobotId);
    }

    [Fact]
    public async Task 流式订阅应收到多帧推送()
    {
        var robots = new[] { MakeRobot(1, 5, 5, RobotStateFlags.Moving) };

        using var host = new TestHost(() => new FleetTelemetrySnapshot(robots, 0));
        using var client = CreateClient(host.Port);

        var received = 0;
        var done = new TaskCompletionSource();

        client.StateUpdated += snapshot =>
        {
            if (Interlocked.Increment(ref received) >= 3)
            {
                done.TrySetResult();
            }
        };
        client.WatchFailed += _ => done.TrySetResult();

        client.StartWatch(pushIntervalMs: 100);

        var completed = await Task.WhenAny(done.Task, Task.Delay(8000));
        client.StopWatch();

        Assert.True(completed == done.Task, "应在超时内收到流式推送");
        Assert.True(received >= 3, $"应至少收到 3 帧，实际 {received}");
        Assert.True(client.FramesReceived >= 3);
    }

    [Fact]
    public async Task 流式推送的内容应与一元调用一致()
    {
        var robots = new[] { MakeRobot(7, 12, 34, RobotStateFlags.Arrived) };

        using var host = new TestHost(() => new FleetTelemetrySnapshot(robots, 999));
        using var client = CreateClient(host.Port);

        FleetSnapshot? latest = null;
        var got = new TaskCompletionSource();

        client.StateUpdated += snapshot =>
        {
            latest = snapshot;
            got.TrySetResult();
        };

        client.StartWatch(pushIntervalMs: 100);
        var completed = await Task.WhenAny(got.Task, Task.Delay(8000));
        client.StopWatch();

        Assert.True(completed == got.Task, "应收到推送");
        Assert.NotNull(latest);
        Assert.Equal(999, latest!.SimTimeMs);
        Assert.Single(latest.Robots);
        Assert.Equal(12, latest.Robots[0].CellX);
        Assert.Equal(34, latest.Robots[0].CellY);
    }

    [Fact]
    public async Task 客户端断开后服务端活跃订阅数应归零()
    {
        var robots = new[] { MakeRobot(1, 1, 1, RobotStateFlags.None) };

        using var host = new TestHost(() => new FleetTelemetrySnapshot(robots, 0));

        var client = CreateClient(host.Port);
        client.StartWatch(pushIntervalMs: 100);

        // 等订阅真正建立。
        var deadline = DateTime.UtcNow.AddSeconds(5);
        while (DateTime.UtcNow < deadline && host.Impl.ActiveWatchCount == 0)
        {
            await Task.Delay(50);
        }

        Assert.True(host.Impl.ActiveWatchCount > 0, "订阅应已建立");

        client.Dispose();

        // 断开后服务端应回收流，不能泄漏。
        deadline = DateTime.UtcNow.AddSeconds(5);
        while (DateTime.UtcNow < deadline && host.Impl.ActiveWatchCount > 0)
        {
            await Task.Delay(50);
        }

        Assert.Equal(0, host.Impl.ActiveWatchCount);
    }

    [Fact]
    public async Task 空车队应返回空快照而不报错()
    {
        using var host = new TestHost(() => new FleetTelemetrySnapshot(Array.Empty<RobotTelemetry>(), 0));
        using var client = CreateClient(host.Port);

        var snapshot = await client.GetSnapshotAsync();

        Assert.NotNull(snapshot);
        Assert.Empty(snapshot!.Robots);
    }

    [Fact]
    public async Task 服务不可达时客户端应返回空而不抛异常()
    {
        // 未启动任何服务端，直接连一个不会响应的端口。
        using var client = new FleetStateClient("http://127.0.0.1:59999");

        var snapshot = await client.GetSnapshotAsync();

        Assert.Null(snapshot);
    }
}
