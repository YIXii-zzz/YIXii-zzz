using System.Buffers;
using System.Net.Sockets;
using Rcs.Contracts.Callbacks;
using Rcs.Contracts.Requests;

namespace Rcs.Net.Tcp;

/// <summary>
/// TCP 任务通道客户端（WES 侧）：维持到 RCS 的长连接，下发任务、接收受理与报工。
/// <para>
/// <b>长连接的核心难点是「断了怎么办」：</b>网络抖动、RCS 重启、防火墙超时都会让
/// 连接静默失效——TCP 不会主动通知应用层，只有下次写入才会发现。因此本客户端做两件事：
/// 定期心跳探测（发现半开连接）+ 指数退避重连（避免服务端刚恢复就被大量重连打垮）。
/// </para>
/// <para>
/// <b>为什么退避而不是固定间隔重连：</b>RCS 若停机 10 分钟，固定 1 秒间隔会产生
/// 600 次无效连接尝试，既刷爆日志也占用端口资源；指数退避到 30 秒上限后
/// 只有 20 次左右，且服务端恢复后最多 30 秒内必然连上。
/// </para>
/// </summary>
public sealed class TcpTaskClient : IDisposable
{
    /// <summary>重连退避的起始间隔。</summary>
    public static readonly TimeSpan InitialReconnectDelay = TimeSpan.FromSeconds(1);

    /// <summary>重连退避的上限间隔。</summary>
    public static readonly TimeSpan MaxReconnectDelay = TimeSpan.FromSeconds(30);

    /// <summary>心跳发送间隔。</summary>
    public static readonly TimeSpan HeartbeatInterval = TimeSpan.FromSeconds(10);

    /// <summary>心跳无应答多久判定连接已死。</summary>
    public static readonly TimeSpan HeartbeatTimeout = TimeSpan.FromSeconds(30);

    private readonly string _host;
    private readonly int _port;
    private readonly CancellationTokenSource _cts = new();

    private readonly object _gate = new();
    private TcpClient? _client;
    private NetworkStream? _stream;
    private Task? _runLoop;
    private int _disposed;
    private int _connected;

    private byte[] _receiveBuffer = ArrayPool<byte>.Shared.Rent(8192);
    private int _buffered;

    private readonly SemaphoreSlim _sendLock = new(1, 1);

    private DateTime _lastFrameAtUtc = DateTime.UtcNow;
    private DateTime _lastHeartbeatSentUtc = DateTime.MinValue;

    /// <summary>连接已建立时触发。</summary>
    public event Action? Connected;

    /// <summary>连接断开时触发（参数为原因描述）。</summary>
    public event Action<string>? Disconnected;

    /// <summary>收到受理应答时触发。</summary>
    public event Action<TaskAcceptedMessage>? TaskAccepted;

    /// <summary>收到报工消息时触发。</summary>
    public event Action<TaskCompletedReport>? TaskReported;

    /// <summary>收到服务端错误消息时触发。</summary>
    public event Action<string>? ServerError;

    /// <summary>是否已连接。</summary>
    public bool IsConnected => Volatile.Read(ref _connected) == 1;

    /// <summary>累计成功发送的任务数。</summary>
    public long TotalTasksSent { get; private set; }

    private long _totalReconnects;

    /// <summary>累计重连次数。</summary>
    public long TotalReconnects => Interlocked.Read(ref _totalReconnects);

    public TcpTaskClient(string host = "127.0.0.1", int port = RcsEndpoints.TcpTaskPort)
    {
        _host = host;
        _port = port;
    }

    /// <summary>
    /// 启动后台连接循环（立即返回，连接与重连在后台线程进行）。
    /// </summary>
    public void Start()
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);

        lock (_gate)
        {
            if (_runLoop is not null)
            {
                return;
            }

            var token = _cts.Token;
            _runLoop = Task.Run(() => ConnectionLoopAsync(token), token);
        }
    }

    private async Task ConnectionLoopAsync(CancellationToken token)
    {
        var delay = InitialReconnectDelay;

        while (!token.IsCancellationRequested)
        {
            TcpClient? client = null;
            try
            {
                client = new TcpClient { NoDelay = true };
                await client.ConnectAsync(_host, _port, token).ConfigureAwait(false);

                lock (_gate)
                {
                    _client = client;
                    _stream = client.GetStream();
                    _buffered = 0;
                }

                Volatile.Write(ref _connected, 1);
                _lastFrameAtUtc = DateTime.UtcNow;
                delay = InitialReconnectDelay; // 连上就把退避重置。
                Connected?.Invoke();

                // 连接期间：持续读帧，并在空闲时发心跳。
                await PumpAsync(client, token).ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
                break;
            }
            catch (SocketException ex)
            {
                Disconnected?.Invoke($"连接失败: {ex.SocketErrorCode}");
            }
            catch (IOException ex)
            {
                Disconnected?.Invoke($"连接中断: {ex.Message}");
            }
            finally
            {
                Volatile.Write(ref _connected, 0);
                lock (_gate)
                {
                    try { _stream?.Dispose(); } catch { }
                    try { _client?.Dispose(); } catch { }
                    _stream = null;
                    _client = null;
                }

                client?.Dispose();
            }

            if (token.IsCancellationRequested)
            {
                break;
            }

            Interlocked.Increment(ref _totalReconnects);
            Disconnected?.Invoke($"{delay.TotalSeconds:F0}s 后重连");

            try
            {
                await Task.Delay(delay, token).ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
                break;
            }

            // 指数退避，上限封顶。
            delay = TimeSpan.FromTicks(Math.Min(delay.Ticks * 2, MaxReconnectDelay.Ticks));
        }
    }

    private async Task PumpAsync(TcpClient client, CancellationToken token)
    {
        var scratch = new byte[8192];

        while (!token.IsCancellationRequested)
        {
            // 心跳：到点就发，并对超时无应答的连接主动断开。
            var now = DateTime.UtcNow;
            if (now - _lastHeartbeatSentUtc >= HeartbeatInterval)
            {
                _lastHeartbeatSentUtc = now;
                TrySendFrame(TcpMessageType.Heartbeat, ReadOnlySpan<byte>.Empty);
            }

            if (now - _lastFrameAtUtc > HeartbeatTimeout)
            {
                throw new IOException($"心跳超时（{HeartbeatTimeout.TotalSeconds:F0}s 未收到任何帧）");
            }

            int read;
            using (var readCts = CancellationTokenSource.CreateLinkedTokenSource(token))
            {
                // 读超时略小于心跳周期，让循环能定期回到上面的心跳判断。
                readCts.CancelAfter(TimeSpan.FromSeconds(2));
                try
                {
                    read = await client.GetStream().ReadAsync(scratch, readCts.Token).ConfigureAwait(false);
                }
                catch (OperationCanceledException) when (!token.IsCancellationRequested)
                {
                    continue; // 只是本轮读超时，继续循环以便发心跳。
                }
            }

            if (read <= 0)
            {
                throw new IOException("对端关闭连接");
            }

            _lastFrameAtUtc = DateTime.UtcNow;
            AppendToReceiveBuffer(scratch.AsSpan(0, read));

            if (!DrainFrames())
            {
                throw new IOException("帧边界违约，连接已不可用");
            }
        }
    }

    private void AppendToReceiveBuffer(ReadOnlySpan<byte> data)
    {
        var required = _buffered + data.Length;
        if (required > _receiveBuffer.Length)
        {
            var newSize = Math.Max(required, _receiveBuffer.Length * 2);
            var newBuffer = ArrayPool<byte>.Shared.Rent(newSize);
            _receiveBuffer.AsSpan(0, _buffered).CopyTo(newBuffer);
            ArrayPool<byte>.Shared.Return(_receiveBuffer);
            _receiveBuffer = newBuffer;
        }

        data.CopyTo(_receiveBuffer.AsSpan(_buffered));
        _buffered = required;
    }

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
                    return false;
                }

                break;
            }

            offset += consumed;
            DispatchFrame(type, payload);
        }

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

    private void DispatchFrame(TcpMessageType type, byte[] payload)
    {
        switch (type)
        {
            case TcpMessageType.TaskAccepted:
                var accepted = TcpMessages.DeserializeTaskAccepted(payload);
                if (accepted is not null)
                {
                    TaskAccepted?.Invoke(accepted);
                }
                break;

            case TcpMessageType.TaskReport:
                var report = TcpMessages.DeserializeTaskReport(payload);
                if (report is not null)
                {
                    TaskReported?.Invoke(report);
                }
                break;

            case TcpMessageType.Error:
                var error = TcpMessages.DeserializeError(payload);
                ServerError?.Invoke(error?.Message ?? "服务端返回未描述的错误");
                break;

            case TcpMessageType.HeartbeatAck:
                // 收到回执即已刷新 _lastFrameAtUtc，无需额外处理。
                break;

            default:
                break;
        }
    }

    /// <summary>
    /// 下发一条任务。
    /// </summary>
    /// <returns>帧成功写入连接时返回 true；未连接或写入失败返回 false。</returns>
    public bool SendTask(CreateTaskRequest request)
    {
        ArgumentNullException.ThrowIfNull(request);

        if (!IsConnected)
        {
            return false;
        }

        var payload = TcpMessages.SerializeTaskAssigned(request);
        if (!TrySendFrame(TcpMessageType.TaskAssigned, payload))
        {
            return false;
        }

        TotalTasksSent++;
        return true;
    }

    /// <summary>发送一条心跳。</summary>
    public bool SendHeartbeat() => TrySendFrame(TcpMessageType.Heartbeat, ReadOnlySpan<byte>.Empty);

    private bool TrySendFrame(TcpMessageType type, ReadOnlySpan<byte> payload)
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

        NetworkStream? stream;
        lock (_gate)
        {
            stream = _stream;
        }

        if (stream is null)
        {
            return false;
        }

        if (!_sendLock.Wait(TimeSpan.FromSeconds(5)))
        {
            return false;
        }

        try
        {
            stream.Write(frame, 0, frame.Length);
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
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        _cts.Cancel();

        lock (_gate)
        {
            try { _stream?.Dispose(); } catch { }
            try { _client?.Dispose(); } catch { }
            _stream = null;
            _client = null;
            _runLoop = null;
        }

        ArrayPool<byte>.Shared.Return(_receiveBuffer);
        _receiveBuffer = Array.Empty<byte>();
        _sendLock.Dispose();
        _cts.Dispose();
    }
}
