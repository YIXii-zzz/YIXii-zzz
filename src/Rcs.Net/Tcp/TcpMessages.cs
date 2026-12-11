using System.Text.Json;
using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Requests;

namespace Rcs.Net.Tcp;

/// <summary>
/// TCP 通道的消息体与序列化。
/// <para>
/// <b>为什么载荷用 JSON 而不是二进制：</b>UDP 遥测追求极致体积（每 200ms 一帧、
/// 每帧几十台车），值得手写定长布局。TCP 任务是<b>低频、单条、语义丰富</b>的事件流，
/// 用 JSON 换来的是「可直接阅读抓包内容」「字段可增删」「复用 <c>Rcs.Contracts</c>
/// 既有 DTO」——这三点的价值远超那几十字节。这是一个刻意的取舍，不是偷懒。
/// </para>
/// <para>
/// 帧边界由 <see cref="TcpFrameCodec"/> 的长度前缀保证，因此载荷内部无需任何转义，
/// JSON 里出现换行、引号都不影响解析。
/// </para>
/// </summary>
public static class TcpMessages
{
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        PropertyNameCaseInsensitive = true,
        // 不缩进：TCP 是机器读的，缩进只是白占带宽。
        WriteIndented = false,
    };

    /// <summary>把任务下发请求序列化为载荷。</summary>
    public static byte[] SerializeTaskAssigned(CreateTaskRequest request)
    {
        ArgumentNullException.ThrowIfNull(request);
        return JsonSerializer.SerializeToUtf8Bytes(request, JsonOptions);
    }

    /// <summary>解析任务下发请求。</summary>
    /// <returns>解析失败返回 null（载荷非法，不应断开连接——对端可能是新版本）。</returns>
    public static CreateTaskRequest? DeserializeTaskAssigned(ReadOnlySpan<byte> payload)
    {
        try
        {
            return JsonSerializer.Deserialize<CreateTaskRequest>(payload, JsonOptions);
        }
        catch (JsonException)
        {
            return null;
        }
    }

    /// <summary>把受理应答序列化为载荷。</summary>
    public static byte[] SerializeTaskAccepted(TaskAcceptedMessage message)
    {
        ArgumentNullException.ThrowIfNull(message);
        return JsonSerializer.SerializeToUtf8Bytes(message, JsonOptions);
    }

    /// <summary>解析受理应答。</summary>
    public static TaskAcceptedMessage? DeserializeTaskAccepted(ReadOnlySpan<byte> payload)
    {
        try
        {
            return JsonSerializer.Deserialize<TaskAcceptedMessage>(payload, JsonOptions);
        }
        catch (JsonException)
        {
            return null;
        }
    }

    /// <summary>把报工消息序列化为载荷。</summary>
    public static byte[] SerializeTaskReport(TaskCompletedReport report)
    {
        ArgumentNullException.ThrowIfNull(report);
        return JsonSerializer.SerializeToUtf8Bytes(report, JsonOptions);
    }

    /// <summary>解析报工消息。</summary>
    public static TaskCompletedReport? DeserializeTaskReport(ReadOnlySpan<byte> payload)
    {
        try
        {
            return JsonSerializer.Deserialize<TaskCompletedReport>(payload, JsonOptions);
        }
        catch (JsonException)
        {
            return null;
        }
    }

    /// <summary>把错误描述序列化为载荷。</summary>
    public static byte[] SerializeError(string message)
        => JsonSerializer.SerializeToUtf8Bytes(new ErrorMessage { Message = message }, JsonOptions);

    /// <summary>解析错误描述。</summary>
    public static ErrorMessage? DeserializeError(ReadOnlySpan<byte> payload)
    {
        try
        {
            return JsonSerializer.Deserialize<ErrorMessage>(payload, JsonOptions);
        }
        catch (JsonException)
        {
            return null;
        }
    }
}

/// <summary>
/// 任务受理应答。
/// </summary>
public sealed class TaskAcceptedMessage
{
    /// <summary>被受理的任务号。</summary>
    public string TaskId { get; set; } = string.Empty;

    /// <summary>是否受理成功。</summary>
    public bool Accepted { get; set; }

    /// <summary>受理时已分配的执行车辆（"AGV-01"）；尚未分配时为 null。</summary>
    public string? AssignedRobotId { get; set; }

    /// <summary>拒绝原因（<see cref="Accepted"/> 为 false 时有值）。</summary>
    public string? RejectReason { get; set; }
}

/// <summary>
/// 协议层错误描述。
/// </summary>
public sealed class ErrorMessage
{
    /// <summary>错误说明（面向开发者，不面向最终用户）。</summary>
    public string Message { get; set; } = string.Empty;
}
