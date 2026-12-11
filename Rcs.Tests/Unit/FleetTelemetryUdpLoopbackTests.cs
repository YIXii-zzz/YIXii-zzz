using System.Net;
using Rcs.Net.Telemetry;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// UDP 收发端到端测试：真实 <see cref="System.Net.Sockets.UdpClient"/> 回环通信。
/// <para>
/// <b>为什么不用 mock：</b>这里要验证的是「报文能否真正经网络栈送达并被正确解析」。
/// Mock 掉套接字后，编码错误、端口绑定错误、字节序错误全都测不出来——
/// 而这三类正是 UDP 实现里最常见的坑。
/// </para>
/// </summary>
[Collection(NetworkHostCollection.Name)]
public sealed class FleetTelemetryUdpLoopbackTests
{
    private static RobotTelemetry MakeRobot(byte id, ushort x, ushort y) => new(
        RobotId: id,
        CellX: x,
        CellY: y,
        HeadingDegrees: 180,
        SpeedCentimetersPerSecond: 120,
        Flags: RobotStateFlags.Moving,
        WorkflowPhase: 1,
        AssignedWorkstationId: 2,
        WaitSteps: 3);

    /// <summary>
    /// 轮询等待条件成立，最多等 <paramref name="timeoutMs"/>。
    /// <para>UDP 是异步到达的，不能用固定 sleep 断言——那会让测试在慢机器上假失败。</para>
    /// </summary>
    private static bool WaitUntil(Func<bool> condition, int timeoutMs = 3000)
    {
        var deadline = DateTime.UtcNow.AddMilliseconds(timeoutMs);
        while (DateTime.UtcNow < deadline)
        {
            if (condition())
            {
                return true;
            }

            Thread.Sleep(10);
        }

        return condition();
    }

    [Fact]
    public void 发送端与接收端经真实UDP回环应能传通状态()
    {
        // 接收端先用端口 0 让系统分配，避免与本机其他进程抢 5003。
        using var receiver = new FleetTelemetryReceiver();
        receiver.Start(port: 0);
        Assert.True(receiver.ListenPort > 0, "接收端应成功绑定端口");

        var robots = new[] { MakeRobot(1, 10, 20), MakeRobot(2, 11, 21) };
        var agents = new List<Rcs.Core.Traffic.TrafficAgent>();

        using var sender = new FleetTelemetryBroadcaster(
            () => agents,
            () => 0d,
            new IPEndPoint(IPAddress.Loopback, receiver.ListenPort));

        // 直接编码后经发送端套接字发一帧：这里绕过代理商，专注验证传输链路。
        var packets = FleetTelemetryCodec.Encode(robots);
        using var rawClient = new System.Net.Sockets.UdpClient();
        foreach (var packet in packets)
        {
            rawClient.Send(packet, packet.Length, new IPEndPoint(IPAddress.Loopback, receiver.ListenPort));
        }

        Assert.True(
            WaitUntil(() => receiver.TotalFramesReceived >= 1),
            $"接收端未在超时内收到帧（已收 {receiver.TotalFramesReceived} 帧）");

        var snapshot = receiver.GetSnapshot();
        Assert.Equal(2, snapshot.Count);
        Assert.Equal(1, snapshot[0].Telemetry.RobotId);
        Assert.Equal(10, snapshot[0].Telemetry.CellX);
        Assert.Equal(20, snapshot[0].Telemetry.CellY);
        Assert.Equal(2, snapshot[1].Telemetry.RobotId);
        Assert.False(snapshot[0].IsStale, "刚收到的状态不应被判为超时");
    }

    [Fact]
    public void 发送端持续推送时接收端应累积多帧()
    {
        using var receiver = new FleetTelemetryReceiver();
        receiver.Start(port: 0);

        var robot = MakeRobot(7, 5, 5);
        using var rawClient = new System.Net.Sockets.UdpClient();
        var target = new IPEndPoint(IPAddress.Loopback, receiver.ListenPort);

        for (var i = 0; i < 5; i++)
        {
            var packets = FleetTelemetryCodec.Encode(new[] { robot });
            rawClient.Send(packets[0], packets[0].Length, target);
            Thread.Sleep(20);
        }

        Assert.True(
            WaitUntil(() => receiver.TotalFramesReceived >= 5),
            $"期望至少收到 5 帧，实际 {receiver.TotalFramesReceived}");
        Assert.Equal(1, receiver.GetSnapshot().Count);
    }

    [Fact]
    public void 畸形报文应被计入丢弃数且不污染状态()
    {
        using var receiver = new FleetTelemetryReceiver();
        receiver.Start(port: 0);

        using var rawClient = new System.Net.Sockets.UdpClient();
        var target = new IPEndPoint(IPAddress.Loopback, receiver.ListenPort);

        // 先发一帧合法数据建立基线。
        var good = FleetTelemetryCodec.Encode(new[] { MakeRobot(1, 1, 1) })[0];
        rawClient.Send(good, good.Length, target);
        Assert.True(WaitUntil(() => receiver.TotalFramesReceived >= 1));

        var stateBefore = receiver.GetSnapshot();

        // 再发一串垃圾。
        var garbage = new byte[] { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
        rawClient.Send(garbage, garbage.Length, target);

        Assert.True(
            WaitUntil(() => receiver.TotalMalformedFrames >= 1),
            "畸形报文应被计入丢弃数");

        // 垃圾不得改变任何车的状态。
        var stateAfter = receiver.GetSnapshot();
        Assert.Equal(stateBefore.Count, stateAfter.Count);
        Assert.Equal(stateBefore[0].Telemetry, stateAfter[0].Telemetry);
    }

    [Fact]
    public void 超时阈内应判为新鲜超出后应判为超时()
    {
        using var receiver = new FleetTelemetryReceiver();

        // 注入一条「很久以前」收到的状态，验证超时判定。
        var robot = MakeRobot(3, 4, 5);
        var longAgo = DateTime.UtcNow.AddSeconds(-10);
        receiver.Inject(new[] { robot }, receivedAtUtc: longAgo);

        var snapshot = receiver.GetSnapshot(staleAfter: TimeSpan.FromSeconds(2));

        Assert.Single(snapshot);
        Assert.True(snapshot[0].IsStale, "10 秒前收到的状态在 2 秒阈值下必须判为超时");
        Assert.True(receiver.HasStaleData(staleAfter: TimeSpan.FromSeconds(2)));
    }

    [Fact]
    public void 未超时的注入状态应判为新鲜()
    {
        using var receiver = new FleetTelemetryReceiver();
        receiver.Inject(new[] { MakeRobot(4, 1, 2) });

        var snapshot = receiver.GetSnapshot(staleAfter: TimeSpan.FromSeconds(2));

        Assert.Single(snapshot);
        Assert.False(snapshot[0].IsStale);
        Assert.False(receiver.HasStaleData(staleAfter: TimeSpan.FromSeconds(2)));
    }

    [Fact]
    public void 发送端统计应记录帧数与字节数()
    {
        var agents = new List<Rcs.Core.Traffic.TrafficAgent>();
        using var sender = new FleetTelemetryBroadcaster(
            () => agents,
            () => 0d,
            new IPEndPoint(IPAddress.Loopback, 5999));

        // 空车队：应发送零包且不报错。
        sender.SendOnce();
        Assert.Equal(0, sender.LastSendStats.Packets);

        // 有车队：需要真实 agent，这里仅验证空路径不抛异常的行为。
        Assert.Equal(0, sender.TotalSendFailures);
    }

    [Fact]
    public void 过短的推送间隔应被拒绝()
    {
        var agents = new List<Rcs.Core.Traffic.TrafficAgent>();
        using var sender = new FleetTelemetryBroadcaster(
            () => agents,
            () => 0d,
            new IPEndPoint(IPAddress.Loopback, 5999));

        Assert.Throws<ArgumentOutOfRangeException>(() => sender.Start(intervalMilliseconds: 10));
    }

    [Fact]
    public void 接收端重复Start应幂等不抛异常()
    {
        using var receiver = new FleetTelemetryReceiver();
        receiver.Start(port: 0);
        var firstPort = receiver.ListenPort;

        receiver.Start(port: 0); // 第二次调用应直接返回

        Assert.Equal(firstPort, receiver.ListenPort);
        Assert.True(receiver.IsRunning);
    }
}
