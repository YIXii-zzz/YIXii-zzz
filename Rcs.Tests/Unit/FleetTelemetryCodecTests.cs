using Rcs.Net.Telemetry;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// UDP 遥测编解码的回归测试。
/// <para>
/// <b>为什么这类测试必须有：</b>UDP 报文是手写的二进制布局，任何字段偏移写错
/// 都不会让编译失败，只会在运行时把「速度」解成「朝向」——而且因为 UDP 无校验，
/// 这种错误会以「界面数字乱跳」的形态出现，极难定位。编码→解码往返是唯一能在
/// 单元测试里证伪它的手段。
/// </para>
/// </summary>
public sealed class FleetTelemetryCodecTests
{
    private static RobotTelemetry MakeRobot(byte id, ushort x = 10, ushort y = 20) => new(
        RobotId: id,
        CellX: x,
        CellY: y,
        HeadingDegrees: 90,
        SpeedCentimetersPerSecond: 150,
        Flags: RobotStateFlags.Moving | RobotStateFlags.Arrived,
        WorkflowPhase: 2,
        AssignedWorkstationId: 3,
        WaitSteps: 7);

    [Fact]
    public void 单台车编码后解码_所有字段应完全一致()
    {
        var source = MakeRobot(id: 5);

        var packets = FleetTelemetryCodec.Encode(new[] { source });

        Assert.Single(packets);
        Assert.True(FleetTelemetryCodec.TryDecode(packets[0], out var decoded, out var chunkIndex, out var chunkTotal));

        Assert.Equal(0, chunkIndex);
        Assert.Equal(1, chunkTotal);
        Assert.Single(decoded);
        Assert.Equal(source, decoded[0]);
    }

    [Fact]
    public void 报文长度必须等于头部加每台车固定长度()
    {
        var packets = FleetTelemetryCodec.Encode(new[] { MakeRobot(1), MakeRobot(2) });

        Assert.Single(packets);
        Assert.Equal(
            FleetTelemetryProtocol.HeaderSize + 2 * RobotTelemetry.WireSize,
            packets[0].Length);
    }

    [Fact]
    public void 满容量单包不得超出以太网MTU()
    {
        // 这是硬约束：超出 1472 字节就会触发 IPv4 分片，UDP 不重传，丢一片即整包作废。
        var robots = Enumerable.Range(1, FleetTelemetryProtocol.MaxRobotsPerPacket)
            .Select(i => MakeRobot((byte)i))
            .ToArray();

        var packets = FleetTelemetryCodec.Encode(robots);

        Assert.Single(packets);
        Assert.True(
            packets[0].Length <= 1472,
            $"单包 {packets[0].Length} 字节超过以太网 MTU 上限 1472");
    }

    [Fact]
    public void 超过单包容量时应自动分片且片序连续()
    {
        var count = FleetTelemetryProtocol.MaxRobotsPerPacket + 5;
        var robots = Enumerable.Range(1, count).Select(i => MakeRobot((byte)(i % 256))).ToArray();

        var packets = FleetTelemetryCodec.Encode(robots);

        Assert.Equal(2, packets.Count);
        Assert.All(packets, p => Assert.True(p.Length <= 1472));

        var allRobots = new List<RobotTelemetry>();
        for (var i = 0; i < packets.Count; i++)
        {
            Assert.True(FleetTelemetryCodec.TryDecode(packets[i], out var chunk, out var idx, out var total));
            Assert.Equal(i, idx);
            Assert.Equal(packets.Count, total);
            allRobots.AddRange(chunk);
        }

        Assert.Equal(count, allRobots.Count);
    }

    [Fact]
    public void 空输入应返回空报文列表()
    {
        var packets = FleetTelemetryCodec.Encode(Array.Empty<RobotTelemetry>());

        Assert.Empty(packets);
    }

    [Fact]
    public void 魔数错误的报文必须被拒绝()
    {
        var packets = FleetTelemetryCodec.Encode(new[] { MakeRobot(1) });
        var bad = (byte[])packets[0].Clone();
        bad[0] = 0xFF; // 破坏魔数首字节

        Assert.False(FleetTelemetryCodec.TryDecode(bad, out _, out _, out _));
    }

    [Fact]
    public void 版本号不匹配的报文必须被拒绝()
    {
        var packets = FleetTelemetryCodec.Encode(new[] { MakeRobot(1) });
        var bad = (byte[])packets[0].Clone();
        bad[2] = 99; // 篡改版本

        Assert.False(FleetTelemetryCodec.TryDecode(bad, out _, out _, out _));
    }

    [Fact]
    public void 声明长度与实际长度不符的报文必须被拒绝()
    {
        var packets = FleetTelemetryCodec.Encode(new[] { MakeRobot(1) });

        // 截断一半：长度字段仍声称完整，必须被长度一致性校验拦下。
        var truncated = packets[0].AsSpan(0, packets[0].Length - 3).ToArray();

        Assert.False(FleetTelemetryCodec.TryDecode(truncated, out _, out _, out _));
    }

    [Fact]
    public void 台数与载荷长度不一致的报文必须被拒绝()
    {
        var packets = FleetTelemetryCodec.Encode(new[] { MakeRobot(1) });
        var bad = (byte[])packets[0].Clone();
        bad[4] = 5; // 声称 5 台，实际只编码了 1 台

        Assert.False(FleetTelemetryCodec.TryDecode(bad, out _, out _, out _));
    }

    [Fact]
    public void 过短的报文必须被安全拒绝而不抛异常()
    {
        Assert.False(FleetTelemetryCodec.TryDecode(ReadOnlySpan<byte>.Empty, out _, out _, out _));
        Assert.False(FleetTelemetryCodec.TryDecode(new byte[3], out _, out _, out _));
        Assert.False(FleetTelemetryCodec.TryDecode(new byte[FleetTelemetryProtocol.HeaderSize - 1], out _, out _, out _));
    }

    [Fact]
    public void 片序越界的报文必须被拒绝()
    {
        var packets = FleetTelemetryCodec.Encode(new[] { MakeRobot(1) });
        var bad = (byte[])packets[0].Clone();
        bad[5] = 3; // chunkIndex = 3
        bad[6] = 2; // chunkTotal = 2 → 3 >= 2 越界

        Assert.False(FleetTelemetryCodec.TryDecode(bad, out _, out _, out _));
    }
}
