using System.Buffers.Binary;

namespace Rcs.Net.Telemetry;

/// <summary>
/// UDP 遥测报文的帧头。
/// <para>
/// <b>为什么自定义二进制而不是 JSON：</b>遥测 5Hz × 80 台车，JSON 每台约 200 字节、
/// 每帧 16KB，直接触发 IP 分片（MTU 1500），丢片率会高到状态面板肉眼可见地抽动。
/// 二进制定长 14 字节/车 + 12 字节头，80 台共 1132 字节，稳妥落在单包内。
/// </para>
/// </summary>
public static class FleetTelemetryProtocol
{
    /// <summary>报文魔数 'R' 'C'（0x52 0x43），用于快速丢弃乱包。</summary>
    public const ushort Magic = 0x5243;

    /// <summary>协议版本。报文布局变更时递增，接收端据此拒绝不兼容报文。</summary>
    public const byte Version = 1;

    /// <summary>消息类型：全队遥测。</summary>
    public const byte MsgTypeFleetTelemetry = 0x01;

    /// <summary>帧头固定字节数：魔数(2) + 版本(1) + 类型(1) + 台数(1) + 片序(1) + 片总(1) + 载荷长(2) = 9。</summary>
    public const int HeaderSize = 9;

    /// <summary>
    /// 单包载荷上限。
    /// <para>
    /// 1472 = 1500(以太网 MTU) − 20(IPv4 头) − 8(UDP 头)。超过此值 IPv4 会分片，
    /// 任一碎片丢失整包作废——UDP 不重传，分片等于放大丢包。
    /// </para>
    /// </summary>
    public const int MaxPayloadBytes = 1472 - HeaderSize;

    /// <summary>单包最多能装几台车（向下取整）。</summary>
    public const int MaxRobotsPerPacket = MaxPayloadBytes / RobotTelemetry.WireSize;
}

/// <summary>
/// 把 <see cref="RobotTelemetry"/> 编码成 UDP 报文 / 从报文解码。
/// <para>
/// <b>设计约束：</b>编解码必须是纯函数、无状态、可单测。整型一律小端——
/// 本系统全部在同构 x86/x64 环境运行，小端省一次字节交换；
/// 若将来要跨大端平台，只需改本文件。
/// </para>
/// </summary>
public static class FleetTelemetryCodec
{
    /// <summary>
    /// 把一批机器人状态编码为一串 UDP 报文（超过单包容量时自动分片）。
    /// </summary>
    /// <param name="robots">待编码的机器人状态。</param>
    /// <returns>按片序排列的报文列表；输入为空时返回空列表。</returns>
    public static IReadOnlyList<byte[]> Encode(IReadOnlyList<RobotTelemetry> robots)
    {
        ArgumentNullException.ThrowIfNull(robots);

        if (robots.Count == 0)
        {
            return Array.Empty<byte[]>();
        }

        var perPacket = FleetTelemetryProtocol.MaxRobotsPerPacket;
        var chunkTotal = (robots.Count + perPacket - 1) / perPacket;
        if (chunkTotal > byte.MaxValue)
        {
            throw new ArgumentOutOfRangeException(
                nameof(robots),
                $"机器人数量 {robots.Count} 需要 {chunkTotal} 个分片，超出单字节片序上限 255。");
        }

        var packets = new List<byte[]>(chunkTotal);
        for (var chunkIndex = 0; chunkIndex < chunkTotal; chunkIndex++)
        {
            var offset = chunkIndex * perPacket;
            var count = Math.Min(perPacket, robots.Count - offset);
            packets.Add(EncodeChunk(robots, offset, count, (byte)chunkIndex, (byte)chunkTotal));
        }

        return packets;
    }

    private static byte[] EncodeChunk(
        IReadOnlyList<RobotTelemetry> robots,
        int offset,
        int count,
        byte chunkIndex,
        byte chunkTotal)
    {
        var payloadLength = count * RobotTelemetry.WireSize;
        var buffer = new byte[FleetTelemetryProtocol.HeaderSize + payloadLength];
        var span = buffer.AsSpan();

        BinaryPrimitives.WriteUInt16LittleEndian(span[0..], FleetTelemetryProtocol.Magic);
        span[2] = FleetTelemetryProtocol.Version;
        span[3] = FleetTelemetryProtocol.MsgTypeFleetTelemetry;
        span[4] = (byte)count;
        span[5] = chunkIndex;
        span[6] = chunkTotal;
        BinaryPrimitives.WriteUInt16LittleEndian(span[7..], (ushort)payloadLength);

        var cursor = FleetTelemetryProtocol.HeaderSize;
        for (var i = 0; i < count; i++)
        {
            var robot = robots[offset + i];
            span[cursor] = robot.RobotId;
            span[cursor + 1] = (byte)robot.Flags;
            BinaryPrimitives.WriteUInt16LittleEndian(span[(cursor + 2)..], robot.CellX);
            BinaryPrimitives.WriteUInt16LittleEndian(span[(cursor + 4)..], robot.CellY);
            BinaryPrimitives.WriteUInt16LittleEndian(span[(cursor + 6)..], robot.SpeedCentimetersPerSecond);
            BinaryPrimitives.WriteUInt16LittleEndian(span[(cursor + 8)..], robot.HeadingDegrees);
            span[cursor + 10] = robot.WorkflowPhase;
            span[cursor + 11] = robot.AssignedWorkstationId;
            BinaryPrimitives.WriteUInt16LittleEndian(span[(cursor + 12)..], robot.WaitSteps);
            cursor += RobotTelemetry.WireSize;
        }

        return buffer;
    }

    /// <summary>
    /// 尝试从单个 UDP 报文解码出一片机器人状态。
    /// </summary>
    /// <param name="datagram">收到的原始报文。</param>
    /// <param name="robots">解出的机器人状态（可能为空片）。</param>
    /// <param name="chunkIndex">片序号，从 0 开始。</param>
    /// <param name="chunkTotal">本次传输的总片数。</param>
    /// <returns>报文合法时返回 true；魔数/版本/长度任一不符返回 false（并置空输出）。</returns>
    public static bool TryDecode(
        ReadOnlySpan<byte> datagram,
        out RobotTelemetry[] robots,
        out byte chunkIndex,
        out byte chunkTotal)
    {
        robots = Array.Empty<RobotTelemetry>();
        chunkIndex = 0;
        chunkTotal = 0;

        if (datagram.Length < FleetTelemetryProtocol.HeaderSize)
        {
            return false;
        }

        if (BinaryPrimitives.ReadUInt16LittleEndian(datagram) != FleetTelemetryProtocol.Magic)
        {
            return false;
        }

        if (datagram[2] != FleetTelemetryProtocol.Version
            || datagram[3] != FleetTelemetryProtocol.MsgTypeFleetTelemetry)
        {
            return false;
        }

        var count = datagram[4];
        chunkIndex = datagram[5];
        chunkTotal = datagram[6];
        var payloadLength = BinaryPrimitives.ReadUInt16LittleEndian(datagram[7..]);

        // 三重一致性校验：台数推算长度、声明长度、实际长度必须全部吻合。
        // 少任何一项，畸形报文都能让游标越界或解出半台车的垃圾数据。
        if (payloadLength != count * RobotTelemetry.WireSize)
        {
            return false;
        }

        if (datagram.Length != FleetTelemetryProtocol.HeaderSize + payloadLength)
        {
            return false;
        }

        if (chunkTotal == 0 || chunkIndex >= chunkTotal)
        {
            return false;
        }

        var result = new RobotTelemetry[count];
        var cursor = FleetTelemetryProtocol.HeaderSize;
        for (var i = 0; i < count; i++)
        {
            result[i] = new RobotTelemetry(
                RobotId: datagram[cursor],
                CellX: BinaryPrimitives.ReadUInt16LittleEndian(datagram[(cursor + 2)..]),
                CellY: BinaryPrimitives.ReadUInt16LittleEndian(datagram[(cursor + 4)..]),
                SpeedCentimetersPerSecond: BinaryPrimitives.ReadUInt16LittleEndian(datagram[(cursor + 6)..]),
                HeadingDegrees: BinaryPrimitives.ReadUInt16LittleEndian(datagram[(cursor + 8)..]),
                Flags: (RobotStateFlags)datagram[cursor + 1],
                WorkflowPhase: datagram[cursor + 10],
                AssignedWorkstationId: datagram[cursor + 11],
                WaitSteps: BinaryPrimitives.ReadUInt16LittleEndian(datagram[(cursor + 12)..]));
            cursor += RobotTelemetry.WireSize;
        }

        robots = result;
        return true;
    }
}
