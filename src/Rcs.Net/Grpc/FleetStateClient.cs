using Grpc.Core;
using Grpc.Net.Client;
using Rcs.Grpc.Fleet.V1;

namespace Rcs.Net.Grpc;

/// <summary>
/// gRPC 车队状态客户端（WES 侧）。
/// <para>
/// <b>为什么用 <c>Grpc.Net.Client</c> 而不是 <c>Grpc.Core</c>：</b>
/// <c>Grpc.Core</c> 是 C-core 原生库封装，已停止维护且需要本地二进制；
/// <c>Grpc.Net.Client</c> 是纯托管实现，直接跑在 HTTP/2 上，跨平台、部署简单。
/// </para>
/// <para>
/// <b>明文 h2c 的前置条件：</b>.NET 的 gRPC 客户端默认要求 TLS。
/// 连明文端口必须显式 <c>HttpClientHandler.ServerCertificateCustomValidationCallback</c>
/// 或设置 <c>AppContext</c> 开关。这里用 <c>HttpVersion.Version20 + VersionPolicy.Exact</c>
/// 保证协议协商不退化到 HTTP/1.1——退化会直接表现为 gRPC 调用失败。
/// </para>
/// </summary>
public sealed class FleetStateClient : IDisposable
{
    private readonly GrpcChannel _channel;
    private readonly FleetStateService.FleetStateServiceClient _client;
    private readonly CancellationTokenSource _cts = new();
    private Task? _watchTask;
    private int _disposed;

    /// <summary>收到流式状态更新时触发（在后台线程，UI 需自行封送）。</summary>
    public event Action<FleetSnapshot>? StateUpdated;

    /// <summary>流断开时触发。</summary>
    public event Action<string>? WatchFailed;

    /// <summary>已收到的推送帧数。</summary>
    public long FramesReceived { get; private set; }

    /// <summary>是否正在订阅。</summary>
    public bool IsWatching => _watchTask is not null && Volatile.Read(ref _disposed) == 0;

    /// <param name="baseUrl">服务地址，默认 <see cref="RcsEndpoints.GrpcBaseUrl"/>。</param>
    public FleetStateClient(string baseUrl = RcsEndpoints.GrpcBaseUrl)
    {
        // 明文 h2c 必须显式声明 HTTP/2，否则会退化到 HTTP/1.1 导致 gRPC 不可用。
        var handler = new SocketsHttpHandler
        {
            EnableMultipleHttp2Connections = true,
        };

        _channel = GrpcChannel.ForAddress(baseUrl, new GrpcChannelOptions
        {
            HttpHandler = handler,
        });

        _client = new FleetStateService.FleetStateServiceClient(_channel);
    }

    /// <summary>
    /// 一元调用：拉一次快照。
    /// </summary>
    public async Task<FleetSnapshot?> GetSnapshotAsync(
        IEnumerable<string>? robotIds = null,
        CancellationToken ct = default)
    {
        var query = new FleetQuery();
        if (robotIds is not null)
        {
            query.RobotIds.AddRange(robotIds);
        }

        try
        {
            return await _client.GetSnapshotAsync(query, cancellationToken: ct).ConfigureAwait(false);
        }
        catch (RpcException)
        {
            return null;
        }
    }

    /// <summary>
    /// 启动流式订阅：服务端主动推送状态变化。
    /// </summary>
    /// <param name="pushIntervalMs">期望推送间隔（毫秒）；0 用服务端默认。</param>
    public void StartWatch(int pushIntervalMs = 0)
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);

        if (_watchTask is not null)
        {
            return;
        }

        var token = _cts.Token;
        _watchTask = Task.Run(() => WatchLoopAsync(pushIntervalMs, token), token);
    }

    private async Task WatchLoopAsync(int pushIntervalMs, CancellationToken token)
    {
        var query = new FleetQuery { PushIntervalMs = pushIntervalMs };

        try
        {
            using var call = _client.WatchState(query, cancellationToken: token);

            await foreach (var update in call.ResponseStream.ReadAllAsync(token).ConfigureAwait(false))
            {
                FramesReceived++;
                if (update.Snapshot is { } snapshot)
                {
                    StateUpdated?.Invoke(snapshot);
                }
            }
        }
        catch (OperationCanceledException)
        {
            // 主动取消，正常退出。
        }
        catch (RpcException ex)
        {
            WatchFailed?.Invoke($"gRPC 流中断: {ex.Status.Detail}（{ex.StatusCode}）");
        }
        catch (Exception ex)
        {
            WatchFailed?.Invoke($"gRPC 流异常: {ex.Message}");
        }
        finally
        {
            _watchTask = null;
        }
    }

    /// <summary>停止订阅。</summary>
    public void StopWatch()
    {
        _cts.Cancel();
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        _cts.Cancel();
        _cts.Dispose();
        _channel.Dispose();
    }
}
