using System.Net;
using System.Net.Sockets;
using Rcs.Contracts.Requests;

namespace Rcs.Net.Tcp;

/// <summary>
/// TCP 任务通道服务端（RCS 侧）：接受 WES 长连接，接收任务帧并下发应答。
/// <para>
/// <b>为什么需要 TCP 通道而不是只有 HTTP：</b>HTTP 是「一问一答的短连接」，
/// 每条任务都要重新握手（TCP 三次握手 + HTTP 头），且 RCS 无法主动推送。
/// TCP 长连接则让同一连接上双向持续收发：WES 推任务、RCS 回受理与报工，
/// 一次握手长期复用。这两者的差异正是本需求要展示的知识点。
/// </para>
/// <para>
/// <b>多连接支持：</b>允许多个 WES 客户端同时连接（例如 UI 内嵌 WES 与
/// 独立进程版 WES 并存）。每条连接独立收发、独立缓冲，互不影响。
/// </para>
/// </summary>
public sealed class TcpTaskServer : IDisposable
{
    /// <summary>心跳超时：超过该时长未收到任何帧判定连接已死。</summary>
    public static readonly TimeSpan HeartbeatTimeout = TimeSpan.FromSeconds(30);

    private readonly object _gate = new();
    private readonly List<TcpClientSession> _sessions = new();
    private readonly CancellationTokenSource _cts = new();

    private TcpListener? _listener;
    private Task? _acceptLoop;
    private int _disposed;

    /// <summary>收到任务帧时触发。<b>返回值表示是否受理成功。</b></summary>
    /// <remarks>
    /// 回调在连接线程上执行，实现方必须自行封送到 UI/仿真线程。
    /// 返回 false 时服务端会向对端回 <see cref="TcpMessageType.TaskAccepted"/> 并置 <c>Accepted=false</c>。
    /// </remarks>
    public Func<CreateTaskRequest, (bool Accepted, string? RobotId, string? Reason)>? TaskReceived { get; set; }

    /// <summary>当前活跃连接数。</summary>
    public int ConnectedCount
    {
        get
        {
            lock (_gate)
            {
                return _sessions.Count;
            }
        }
    }

    /// <summary>累计受理的帧数（诊断用）。</summary>
    public long TotalFramesReceived { get; private set; }

    /// <summary>累计拒绝/异常的帧数（诊断用）。</summary>
    public long TotalFramesRejected { get; private set; }

    /// <summary>实际监听端口（<c>Start</c> 后有效）。</summary>
    public int ListenPort { get; private set; }

    /// <summary>
    /// 启动监听。
    /// </summary>
    /// <param name="port">端口；0 表示由系统分配（测试用）。</param>
    /// <param name="bindAddress">绑定地址，默认回环。</param>
    public void Start(int port = RcsEndpoints.TcpTaskPort, IPAddress? bindAddress = null)
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);

        lock (_gate)
        {
            if (_listener is not null)
            {
                return;
            }

            var address = bindAddress ?? IPAddress.Loopback;
            _listener = new TcpListener(address, port);
            _listener.Start();
            ListenPort = ((IPEndPoint)_listener.LocalEndpoint).Port;

            var token = _cts.Token;
            _acceptLoop = Task.Run(() => AcceptLoopAsync(token), token);
        }
    }

    private async Task AcceptLoopAsync(CancellationToken token)
    {
        var listener = _listener;
        if (listener is null)
        {
            return;
        }

        while (!token.IsCancellationRequested)
        {
            TcpClient client;
            try
            {
                client = await listener.AcceptTcpClientAsync(token).ConfigureAwait(false);
            }
            catch (OperationCanceledException)
            {
                return;
            }
            catch (ObjectDisposedException)
            {
                return;
            }
            catch (SocketException)
            {
                // 单次 accept 失败不应终止整个监听循环。
                continue;
            }

            var session = new TcpClientSession(this, client);
            lock (_gate)
            {
                _sessions.Add(session);
            }

            _ = Task.Run(() => RunSessionAsync(session, token), token);
        }
    }

    private async Task RunSessionAsync(TcpClientSession session, CancellationToken token)
    {
        try
        {
            await session.RunAsync(token).ConfigureAwait(false);
        }
        finally
        {
            lock (_gate)
            {
                _sessions.Remove(session);
            }

            session.Dispose();
        }
    }

    /// <summary>向所有客户端推送一条错误消息。</summary>
    public int BroadcastError(string message)
        => BroadcastFrame(TcpMessageType.Error, TcpMessages.SerializeError(message));

    /// <summary>向所有客户端推送一条报工消息（语义明确的重载）。</summary>
    public int BroadcastTaskReport(byte[] reportPayload)
        => BroadcastFrame(TcpMessageType.TaskReport, reportPayload);

    private int BroadcastFrame(TcpMessageType type, byte[] payload)
    {
        TcpClientSession[] snapshot;
        lock (_gate)
        {
            snapshot = _sessions.ToArray();
        }

        var sent = 0;
        foreach (var session in snapshot)
        {
            if (session.TrySend(type, payload))
            {
                sent++;
            }
        }

        return sent;
    }

    internal void OnFrameHandled(bool accepted)
    {
        if (accepted)
        {
            TotalFramesReceived++;
        }
        else
        {
            TotalFramesRejected++;
        }
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        lock (_gate)
        {
            _cts.Cancel();
            try { _listener?.Stop(); } catch { }
            _listener = null;

            foreach (var session in _sessions.ToArray())
            {
                session.Dispose();
            }

            _sessions.Clear();
            _acceptLoop = null;
        }

        _cts.Dispose();
    }
}
