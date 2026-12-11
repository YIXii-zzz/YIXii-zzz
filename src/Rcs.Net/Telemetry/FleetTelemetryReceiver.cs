using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;

namespace Rcs.Net.Telemetry;

/// <summary>
/// 接收端持有的一台车的最新遥测。
/// </summary>
/// <param name="Telemetry">状态值。</param>
/// <param name="ReceivedAtUtc">收到该帧的本地时刻。</param>
/// <param name="IsStale">
/// 是否已超时。超时的条目<b>不再可信任状态值</b>，调用方应按「未知」处理，
/// 而不是沿用最后一次已知值。
/// </param>
public readonly record struct ReceivedRobotState(
    RobotTelemetry Telemetry,
    DateTime ReceivedAtUtc,
    bool IsStale);

/// <summary>
/// UDP 遥测接收端：订阅 <see cref="FleetTelemetryBroadcaster"/> 的广播帧。
/// <para>
/// <b>关键设计——超时必须让状态失效：</b>如果 RCS 停掉而接收端仍报告最后一次
/// 收到的坐标，界面会显示一台「静止但看起来正常」的车，运维据此会误判系统仍在运行。
/// 因此超过 <see cref="StaleTimeout"/> 未收到新帧时，条目必须被标记为
/// <see cref="ReceivedRobotState.IsStale"/>，界面显示为「遥测中断」。
/// </para>
/// <para>
/// <b>为什么用「收到时刻」而不是帧内仿真时间判新鲜度：</b>
/// 一个 UDP 报文可能只装载一队车中的一部分（分片），帧级仿真时间若只放在
/// 第一片上，后续片就无从判断。而遥测的语义本就是「最新值覆盖旧值」，
/// 用接收时刻既简单又对分片天然免疫。跨帧乱序的旧值最多让界面晚 200ms 才纠正，
/// 远小于超时阈值，不影响可用性。
/// </para>
/// </summary>
public sealed class FleetTelemetryReceiver : IDisposable
{
    /// <summary>
    /// 判定遥测中断的超时时长。
    /// <para>
    /// 取 2 秒 = 默认 200ms 间隔的 10 倍：允许连续丢 9 帧仍不报警，
    /// 又能在真正断流时 2 秒内给出明确信号。
    /// </para>
    /// </summary>
    public static readonly TimeSpan StaleTimeout = TimeSpan.FromSeconds(2);

    private readonly ConcurrentDictionary<byte, ReceivedRobotState> _robots = new();
    private readonly object _gate = new();

    private UdpClient? _client;
    private CancellationTokenSource? _cts;
    private Task? _receiveLoop;
    private int _disposed;

    private long _totalFramesReceived;
    private long _totalMalformedFrames;

    /// <summary>本地监听端口。</summary>
    public int ListenPort { get; private set; }

    /// <summary>是否正在接收。</summary>
    public bool IsRunning => _receiveLoop is not null && Volatile.Read(ref _disposed) == 0;

    /// <summary>累计收到的合法帧数。</summary>
    public long TotalFramesReceived => Interlocked.Read(ref _totalFramesReceived);

    /// <summary>累计丢弃的畸形帧数（魔数/版本/长度不符）。</summary>
    public long TotalMalformedFrames => Interlocked.Read(ref _totalMalformedFrames);

    /// <summary>最近一次成功收到帧的本地时刻；从未收到时为 null。</summary>
    public DateTime? LastFrameAtUtc { get; private set; }

    /// <summary>收到一帧合法遥测时触发（在线程池线程上，UI 需自行封送）。</summary>
    public event Action<IReadOnlyList<RobotTelemetry>>? FrameReceived;

    /// <summary>
    /// 开始监听。
    /// </summary>
    /// <param name="port">监听端口；0 表示由系统分配（测试用）。</param>
    /// <param name="bindAddress">绑定地址，默认回环。</param>
    public void Start(int port = RcsEndpoints.UdpTelemetryPort, IPAddress? bindAddress = null)
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);

        lock (_gate)
        {
            if (_receiveLoop is not null)
            {
                return; // 已在运行，幂等返回。
            }

            var address = bindAddress ?? IPAddress.Loopback;
            _client = new UdpClient(new IPEndPoint(address, port));
            ListenPort = ((IPEndPoint)_client.Client.LocalEndPoint!).Port;

            _cts = new CancellationTokenSource();
            var token = _cts.Token;
            _receiveLoop = Task.Run(() => ReceiveLoopAsync(token), token);
        }
    }

    private async Task ReceiveLoopAsync(CancellationToken token)
    {
        var client = _client;
        if (client is null)
        {
            return;
        }

        while (!token.IsCancellationRequested)
        {
            UdpReceiveResult result;
            try
            {
                result = await client.ReceiveAsync(token).ConfigureAwait(false);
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
                // 单次接收失败（例如对端重置）不应终止整个接收循环。
                continue;
            }

            HandleDatagram(result.Buffer);
        }
    }

    private void HandleDatagram(byte[] buffer)
    {
        if (!FleetTelemetryCodec.TryDecode(buffer, out var robots, out _, out _))
        {
            Interlocked.Increment(ref _totalMalformedFrames);
            return;
        }

        var now = DateTime.UtcNow;
        foreach (var robot in robots)
        {
            _robots[robot.RobotId] = new ReceivedRobotState(robot, now, IsStale: false);
        }

        Interlocked.Increment(ref _totalFramesReceived);
        LastFrameAtUtc = now;

        FrameReceived?.Invoke(robots);
    }

    /// <summary>
    /// 直接注入一帧状态（供同进程路径与测试复用，语义与网络路径完全一致）。
    /// </summary>
    public void Inject(IReadOnlyList<RobotTelemetry> robots, DateTime? receivedAtUtc = null)
    {
        ArgumentNullException.ThrowIfNull(robots);

        var now = receivedAtUtc ?? DateTime.UtcNow;
        foreach (var robot in robots)
        {
            _robots[robot.RobotId] = new ReceivedRobotState(robot, now, IsStale: false);
        }

        Interlocked.Increment(ref _totalFramesReceived);
        LastFrameAtUtc = now;
    }

    /// <summary>
    /// 取当前全队状态。
    /// </summary>
    /// <param name="staleAfter">超时阈值；null 用 <see cref="StaleTimeout"/>。</param>
    /// <returns>
    /// 按机器人编号升序的状态列表。超时条目<b>仍会返回但 IsStale=true</b>，
    /// 让调用方能区分「车停了」与「数据没了」。
    /// </returns>
    public IReadOnlyList<ReceivedRobotState> GetSnapshot(TimeSpan? staleAfter = null)
    {
        var timeout = staleAfter ?? StaleTimeout;
        var now = DateTime.UtcNow;

        return _robots.Values
            .Select(state => state with { IsStale = now - state.ReceivedAtUtc > timeout })
            .OrderBy(state => state.Telemetry.RobotId)
            .ToArray();
    }

    /// <summary>是否有任意一条状态已超时。</summary>
    public bool HasStaleData(TimeSpan? staleAfter = null)
        => GetSnapshot(staleAfter).Any(state => state.IsStale);

    /// <summary>清空所有已缓存状态。</summary>
    public void Clear()
    {
        _robots.Clear();
        LastFrameAtUtc = null;
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        lock (_gate)
        {
            _cts?.Cancel();
            _client?.Dispose();
            _cts?.Dispose();
            _cts = null;
            _client = null;
            _receiveLoop = null;
        }
    }
}
