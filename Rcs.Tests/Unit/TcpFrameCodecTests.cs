using System.Text;
using Rcs.Net.Tcp;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// TCP 帧编解码回归测试。
/// <para>
/// <b>重点在粘包与拆包：</b>这是 TCP 编程最容易出错的地方，且错误往往只在
/// 「网络恰好把两条消息拼在一起」时才暴露，人工测试几乎测不出来。
/// 下面用真实的字节序列拼接来模拟这两种情况。
/// </para>
/// </summary>
public sealed class TcpFrameCodecTests
{
    private static byte[] Utf8(string s) => Encoding.UTF8.GetBytes(s);

    [Fact]
    public void 单帧编码后应能解析出相同类型与载荷()
    {
        var payload = Utf8("{\"TaskId\":\"WES-001\"}");
        var frame = TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, payload);

        Assert.True(TcpFrameCodec.TryParse(frame, out var type, out var decoded, out var consumed, out var fatal));

        Assert.Equal(TcpMessageType.TaskAssigned, type);
        Assert.Equal(payload, decoded);
        Assert.Equal(frame.Length, consumed);
        Assert.False(fatal);
    }

    [Fact]
    public void 长度前缀应统计类型字段与载荷之和()
    {
        var payload = new byte[10];
        var frame = TcpFrameCodec.Encode(TcpMessageType.Heartbeat, payload);

        // 4 字节前缀 + 1 字节类型 + 10 字节载荷
        Assert.Equal(15, frame.Length);

        var declaredLength = System.Buffers.Binary.BinaryPrimitives.ReadInt32BigEndian(frame);
        Assert.Equal(11, declaredLength); // 1 + 10
    }

    [Fact]
    public void 空载荷应能正常编解码()
    {
        var frame = TcpFrameCodec.Encode(TcpMessageType.Heartbeat, ReadOnlySpan<byte>.Empty);

        Assert.True(TcpFrameCodec.TryParse(frame, out var type, out var payload, out var consumed, out _));

        Assert.Equal(TcpMessageType.Heartbeat, type);
        Assert.Empty(payload);
        Assert.Equal(TcpFrameCodec.HeaderOverhead, consumed);
    }

    [Fact]
    public void 数据不足时不得消费任何字节()
    {
        var frame = TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, Utf8("hello"));

        // 只给长度前缀的前 2 字节：必须返回 false 且不消费。
        Assert.False(TcpFrameCodec.TryParse(frame.AsSpan(0, 2), out _, out _, out var consumed, out var fatal));
        Assert.Equal(0, consumed);
        Assert.False(fatal);
    }

    [Fact]
    public void 帧未收全时不得消费任何字节()
    {
        var frame = TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, Utf8("hello world"));
        var partial = frame.AsSpan(0, frame.Length - 3);

        Assert.False(TcpFrameCodec.TryParse(partial, out _, out _, out var consumed, out var fatal));
        Assert.Equal(0, consumed);
        Assert.False(fatal);
    }

    [Fact]
    public void 粘包两帧拼接后应能连续解析()
    {
        // 模拟最典型的粘包：两条消息在同一次 Receive 里到达。
        var payload1 = Utf8("{\"n\":1}");
        var payload2 = Utf8("{\"n\":2}");
        var frame1 = TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, payload1);
        var frame2 = TcpFrameCodec.Encode(TcpMessageType.TaskAccepted, payload2);

        var buffer = new byte[frame1.Length + frame2.Length];
        frame1.CopyTo(buffer, 0);
        frame2.CopyTo(buffer, frame1.Length);

        // 第一帧
        Assert.True(TcpFrameCodec.TryParse(buffer, out var t1, out var p1, out var c1, out _));
        Assert.Equal(TcpMessageType.TaskAssigned, t1);
        Assert.Equal(payload1, p1);

        // 第二帧：从第一帧消费后的位置继续
        Assert.True(TcpFrameCodec.TryParse(buffer.AsSpan(c1), out var t2, out var p2, out var c2, out _));
        Assert.Equal(TcpMessageType.TaskAccepted, t2);
        Assert.Equal(payload2, p2);

        Assert.Equal(buffer.Length, c1 + c2);
    }

    [Fact]
    public void 三帧粘包应能全部顺序解析()
    {
        var frames = new[]
        {
            TcpFrameCodec.Encode(TcpMessageType.Heartbeat, ReadOnlySpan<byte>.Empty),
            TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, Utf8("A")),
            TcpFrameCodec.Encode(TcpMessageType.TaskReport, Utf8("BB")),
        };

        var buffer = frames.SelectMany(f => f).ToArray();
        var offset = 0;
        var parsedTypes = new List<TcpMessageType>();

        while (TcpFrameCodec.TryParse(buffer.AsSpan(offset), out var type, out _, out var consumed, out _))
        {
            parsedTypes.Add(type);
            offset += consumed;
        }

        Assert.Equal(3, parsedTypes.Count);
        Assert.Equal(TcpMessageType.Heartbeat, parsedTypes[0]);
        Assert.Equal(TcpMessageType.TaskAssigned, parsedTypes[1]);
        Assert.Equal(TcpMessageType.TaskReport, parsedTypes[2]);
        Assert.Equal(buffer.Length, offset);
    }

    [Fact]
    public void 拆包后逐字节累积应最终解析成功()
    {
        // 模拟最恶劣的拆包：对端每次只发 1 字节。
        var payload = Utf8("{\"TaskId\":\"WES-XYZ\"}");
        var frame = TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, payload);

        var accumulator = new List<byte>();
        TcpMessageType? parsedType = null;
        byte[]? parsedPayload = null;

        foreach (var b in frame)
        {
            accumulator.Add(b);

            if (TcpFrameCodec.TryParse(accumulator.ToArray(), out var type, out var p, out var consumed, out _))
            {
                parsedType = type;
                parsedPayload = p;
                accumulator.RemoveRange(0, consumed);
                break;
            }
        }

        Assert.NotNull(parsedType);
        Assert.Equal(TcpMessageType.TaskAssigned, parsedType!.Value);
        Assert.Equal(payload, parsedPayload);
        Assert.Empty(accumulator);
    }

    [Fact]
    public void 载荷超过单帧上限时应拒绝编码()
    {
        var tooBig = new byte[TcpFrameCodec.MaxPayloadBytes + 1];

        Assert.Throws<ArgumentException>(() =>
            TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, tooBig));
    }

    [Fact]
    public void 声明长度超限的恶意帧应被判为致命错误()
    {
        // 伪造一个声称载荷 2GB 的长度前缀。
        var malicious = new byte[8];
        System.Buffers.Binary.BinaryPrimitives.WriteInt32BigEndian(malicious, int.MaxValue);
        malicious[4] = (byte)TcpMessageType.TaskAssigned;

        Assert.False(TcpFrameCodec.TryParse(malicious, out _, out _, out var consumed, out var fatal));
        Assert.Equal(0, consumed);
        Assert.True(fatal, "声称超限长度的帧必须判为致命错误，否则会按恶意长度分配内存");
    }

    [Fact]
    public void 长度字段小于类型字段的畸形帧应被判为致命错误()
    {
        var malformed = new byte[8];
        System.Buffers.Binary.BinaryPrimitives.WriteInt32BigEndian(malformed, 0); // 长度 0 < 类型字段 1

        Assert.False(TcpFrameCodec.TryParse(malformed, out _, out _, out _, out var fatal));
        Assert.True(fatal);
    }

    [Fact]
    public void 载荷边界刚好等于上限时应允许()
    {
        var exact = new byte[TcpFrameCodec.MaxPayloadBytes];
        var frame = TcpFrameCodec.Encode(TcpMessageType.TaskAssigned, exact);

        Assert.True(TcpFrameCodec.TryParse(frame, out _, out var payload, out _, out var fatal));
        Assert.Equal(TcpFrameCodec.MaxPayloadBytes, payload.Length);
        Assert.False(fatal);
    }
}
