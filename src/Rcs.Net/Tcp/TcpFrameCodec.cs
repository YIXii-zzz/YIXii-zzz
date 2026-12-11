using System.Buffers.Binary;

namespace Rcs.Net.Tcp;

/// <summary>
/// TCP 帧的消息类型。
/// <para>
/// 编号一经发布不得复用含义：接收端按编号分发，改语义等于静默改变对端行为。
/// 新类型一律追加，不复用已删除的编号。
/// </para>
/// </summary>
public enum TcpMessageType : byte
{
    /// <summary>RCS → WES：任务已受理（含分配的执行车辆）。</summary>
    TaskAccepted = 0x02,

    /// <summary>WES → RCS：下发一条搬运任务。</summary>
    TaskAssigned = 0x01,

    /// <summary>RCS → WES：任务完成/失败报工。</summary>
    TaskReport = 0x03,

    /// <summary>WES → RCS：心跳（保活，无业务语义）。</summary>
    Heartbeat = 0x04,

    /// <summary>RCS → WES：心跳应答。</summary>
    HeartbeatAck = 0x05,

    /// <summary>RCS → WES：协议层错误（例如帧超长、JSON 解析失败）。</summary>
    Error = 0x06,
}

/// <summary>
/// TCP 帧编解码器：<c>[4 字节大端长度][1 字节类型][N 字节载荷]</c>。
/// <para>
/// <b>为什么必须有长度前缀（这是 TCP 编程最容易踩的坑）：</b>TCP 是<b>字节流</b>而非
/// 消息流——它只保证字节按序到达，不保证「一次 Receive 正好等于一条消息」。
/// 连续发两条 100 字节消息，接收端可能一次收到 200 字节（粘包），也可能先收到 60
/// 字节再收到 140 字节（拆包），甚至一次只给 1 字节。没有长度前缀就必须靠分隔符
/// 猜边界，而 JSON 载荷里天然可能包含任何分隔符。
/// </para>
/// <para>
/// <b>为什么长度放在头部最前面：</b>接收端可以先读 4 字节确定后续要读多少，
/// 从而在缓冲区里「凑够一整帧再解析」，把流语义转成消息语义。
/// </para>
/// </summary>
public static class TcpFrameCodec
{
    /// <summary>长度前缀的字节数（大端 int32）。</summary>
    public const int LengthPrefixSize = 4;

    /// <summary>消息类型字段的字节数。</summary>
    public const int MessageTypeSize = 1;

    /// <summary>长度前缀之后、载荷之前的最小开销。</summary>
    public const int HeaderOverhead = LengthPrefixSize + MessageTypeSize;

    /// <summary>
    /// 单帧允许的最大载荷字节数（1 MiB）。
    /// <para>
    /// <b>为什么必须设上限：</b>长度前缀是攻击面——对端（或劣质实现）声称要发
    /// 2GB，接收端若照单分配缓冲区会立刻 OOM。有上限就能在读到长度字段后
    /// 立即判定「这条帧不可能合法」并断开连接。
    /// </para>
    /// </summary>
    public const int MaxPayloadBytes = 1024 * 1024;

    /// <summary>把一条消息编码为完整帧。</summary>
    /// <param name="type">消息类型。</param>
    /// <param name="payload">载荷（可为空）。</param>
    /// <exception cref="ArgumentException">载荷超过 <see cref="MaxPayloadBytes"/>。</exception>
    public static byte[] Encode(TcpMessageType type, ReadOnlySpan<byte> payload)
    {
        if (payload.Length > MaxPayloadBytes)
        {
            throw new ArgumentException(
                $"载荷 {payload.Length} 字节超过单帧上限 {MaxPayloadBytes} 字节",
                nameof(payload));
        }

        // 长度字段统计的是「类型 + 载荷」，即长度前缀之后的所有内容。
        var frameLength = MessageTypeSize + payload.Length;
        var frame = new byte[LengthPrefixSize + frameLength];

        BinaryPrimitives.WriteInt32BigEndian(frame, frameLength);
        frame[LengthPrefixSize] = (byte)type;
        payload.CopyTo(frame.AsSpan(HeaderOverhead));

        return frame;
    }

    /// <summary>
    /// 尝试从缓冲区头部解析出一条完整帧。
    /// </summary>
    /// <param name="buffer">接收缓冲区。</param>
    /// <param name="type">解析出的消息类型。</param>
    /// <param name="payload">解析出的载荷（指向新分配数组，可安全持有）。</param>
    /// <param name="consumed">本次消费的字节数；用于把已解析部分从缓冲区前移。</param>
    /// <returns>
    /// true = 成功解析一帧；false = 数据不足（需继续接收）。
    /// 若长度字段超出 <see cref="MaxPayloadBytes"/>，通过 <paramref name="isFatal"/> 报告。
    /// </returns>
    public static bool TryParse(
        ReadOnlySpan<byte> buffer,
        out TcpMessageType type,
        out byte[] payload,
        out int consumed,
        out bool isFatal)
    {
        type = default;
        payload = Array.Empty<byte>();
        consumed = 0;
        isFatal = false;

        if (buffer.Length < LengthPrefixSize)
        {
            return false; // 连长度前缀都没收全。
        }

        var frameLength = BinaryPrimitives.ReadInt32BigEndian(buffer);
        if (frameLength < MessageTypeSize)
        {
            // 长度小于类型字段本身：协议违约，无法恢复同步点，必须断开。
            isFatal = true;
            return false;
        }

        if (frameLength - MessageTypeSize > MaxPayloadBytes)
        {
            // 声称的载荷超限：判定为致命错误，避免按恶意长度分配内存。
            isFatal = true;
            return false;
        }

        var totalLength = LengthPrefixSize + frameLength;
        if (buffer.Length < totalLength)
        {
            return false; // 帧还没收全，等下一次读取。
        }

        type = (TcpMessageType)buffer[LengthPrefixSize];
        payload = buffer.Slice(HeaderOverhead, frameLength - MessageTypeSize).ToArray();
        consumed = totalLength;
        return true;
    }
}
