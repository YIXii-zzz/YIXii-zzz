using System.Buffers;
using System.Net.Sockets;

namespace Rcs.Net.Tcp;

/// <summary>
/// 单条 TCP 连接的收发会话：负责缓冲累积、帧边界切分、消息分发。
/// <para>
/// <b>缓冲区为什么是动态增长的：</b>TCP 一次读取可能只到半帧，也可能一次到多帧。
/// 必须把「已读但未成帧」的字节留在缓冲区里，等下次读取后拼接再尝试解析。
/// 若每次读取后直接丢弃剩余，半帧就永久丢失，后续所有帧的边界都错位。
/// </para>
/// </summary>
internal sealed class TcpClientSession : IDisposable
{
    private readonly TcpTaskServer _server;
    private readonly TcpClient _client;
    private readonly NetworkStream _stream;
    private readonly SemaphoreSlim _sendLock = new(1, 1);

    private byte[] _receiveBuffer = ArrayPool<byte>.Shared.Rent(8192);
    private int _buffered;

    public TcpClientSession(TcpTaskServer server, TcpClient client)
    {
        _server = server;
        _client = client;
        _client.NoDelay = true; // 任务帧都很小，禁用 Nagle 合并可让延迟降到最低。
        _stream = client.GetStream();
    }

    /// <summary>
    /// 收发循环，直到连接断开或被取消。
    /// </summary>
    public async Task RunAsync(CancellationToken token)
    {
        var scratch = new byte[8192];

        while (!token.IsCancellationRequested)
        {
            int read;
            try
            {
                read = await _stream.ReadAsync(scratch, token).ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
                return;
            }
            catch (IOException)
            {
                return; // 对端重置或半关闭。
            }
            catch (ObjectDisposedException)
            {
                return;
            }

            if (read <= 0)
            {
                return; // 对端正常关闭。
            }

            AppendToBuffer(scratch.AsSpan(0, read));

            if (!DrainFrames())
            {
                // 帧边界已无法恢复（长度字段违约）：断开这条连接，
                // 继续读只会把后续字节越解越错。
                return;
            }
        }
    }

    private void AppendToBuffer(ReadOnlySpan<byte> data)
    {
        var required = _buffered + data.Length;
        if (required > _receiveBuffer.Length)
        {
            // 按 2 倍扩张，避免大帧时反复拷贝。
            var newSize = Math.Max(required, _receiveBuffer.Length * 2);
            var newBuffer = ArrayPool<byte>.Shared.Rent(newSize);
            _receiveBuffer.AsSpan(0, _buffered).CopyTo(newBuffer);
            ArrayPool<byte>.Shared.Return(_receiveBuffer);
            _receiveBuffer = newBuffer;
        }

        data.CopyTo(_receiveBuffer.AsSpan(_buffered));
        _buffered = required;
    }

    /// <summary>
    /// 尽可能多地解析并分发已缓冲的帧。
    /// </summary>
    /// <returns>false 表示遇到致命协议错误，连接应断开。</returns>
    private bool DrainFrames()
    {
        var offset = 0;

        while (true)
        {
            var span = _receiveBuffer.AsSpan(offset, _buffered - offset);
            if (!TcpFrameCodec.TryParse(span, out var type, out var payload, out var consumed, out var isFatal))
            {
                if (isFatal)
                {
                    _server.OnFrameHandled(accepted: false);
                    _ = TrySend(TcpMessageType.Error, TcpMessages.SerializeError("帧格式非法：长度字段违约"));
                    return false;
                }

                break; // 数据不足，等下一次读取。
            }

            offset += consumed;
            HandleFrame(type, payload);
        }

        // 把未消费的残余字节前移，保证下次解析从帧头开始。
        if (offset > 0)
        {
            var remaining = _buffered - offset;
            if (remaining > 0)
            {
                Array.Copy(_receiveBuffer, offset, _receiveBuffer, 0, remaining);
            }

            _buffered = remaining;
        }

        return true;
    }

    private void HandleFrame(TcpMessageType type, byte[] payload)
    {
        switch (type)
        {
            case TcpMessageType.TaskAssigned:
                HandleTaskAssigned(payload);
                break;

            case TcpMessageType.Heartbeat:
                // 心跳只用于测活，收到即回执。
                _ = TrySend(TcpMessageType.HeartbeatAck, ReadOnlySpan<byte>.Empty);
                break;

            default:
                // 对端发来本端不处理的消息（例如误发 TaskAccepted）：忽略但不断开，
                // 保持向前兼容——新版本对端可能有本版本不认识的消息。
                break;
        }
    }

    private void HandleTaskAssigned(byte[] payload)
    {
        var request = TcpMessages.DeserializeTaskAssigned(payload);
        if (request is null || string.IsNullOrWhiteSpace(request.TaskId))
        {
            _server.OnFrameHandled(accepted: false);
            _ = TrySend(
                TcpMessageType.TaskAccepted,
                TcpMessages.SerializeTaskAccepted(new TaskAcceptedMessage
                {
                    TaskId = request?.TaskId ?? string.Empty,
                    Accepted = false,
                    RejectReason = "载荷无法解析或缺 TaskId",
                }));
            return;
        }

        (bool Accepted, string? RobotId, string? Reason) result;
        try
        {
            result = _server.TaskReceived?.Invoke(request)
                ?? (false, null, "服务端未挂载任务处理回调");
        }
        catch (Exception ex)
        {
            // 业务回调抛异常不能带崩连接：报错并回绝这条任务。
            result = (false, null, $"任务处理异常: {ex.Message}");
        }

        _server.OnFrameHandled(result.Accepted);

        _ = TrySend(
            TcpMessageType.TaskAccepted,
            TcpMessages.SerializeTaskAccepted(new TaskAcceptedMessage
            {
                TaskId = request.TaskId,
                Accepted = result.Accepted,
                AssignedRobotId = result.RobotId,
                RejectReason = result.Reason,
            }));
    }

    /// <summary>
    /// 发送一条消息（线程安全）。
    /// </summary>
    /// <remarks>
    /// 用信号量串行化写入：多个线程同时写同一个 <see cref="NetworkStream"/>
    /// 会让帧字节交错，对端收到的就是坏帧。
    /// </remarks>
    public bool TrySend(TcpMessageType type, ReadOnlySpan<byte> payload)
    {
        byte[] frame;
        try
        {
            frame = TcpFrameCodec.Encode(type, payload);
        }
        catch (ArgumentException)
        {
            return false;
        }

        return TrySendRaw(frame);
    }

    private bool TrySendRaw(byte[] frame)
    {
        if (!_sendLock.Wait(TimeSpan.FromSeconds(5)))
        {
            return false; // 发送阻塞过久说明对端已不读，直接放弃这条。
        }

        try
        {
            _stream.Write(frame, 0, frame.Length);
            return true;
        }
        catch (IOException)
        {
            return false;
        }
        catch (ObjectDisposedException)
        {
            return false;
        }
        finally
        {
            _sendLock.Release();
        }
    }

    public void Dispose()
    {
        ArrayPool<byte>.Shared.Return(_receiveBuffer);
        _receiveBuffer = Array.Empty<byte>();
        _sendLock.Dispose();
        try { _stream.Dispose(); } catch { }
        try { _client.Dispose(); } catch { }
    }
}
