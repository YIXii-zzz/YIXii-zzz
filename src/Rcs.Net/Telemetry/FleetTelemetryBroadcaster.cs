using System.Net;
using System.Net.Sockets;
using Rcs.Core.Traffic;

namespace Rcs.Net.Telemetry;

/// <summary>
/// UDP 遥测发送端：按固定频率把全队状态广播给任意订阅方。
/// <para>
/// <b>为什么用 UDP 而不是 TCP 送遥测：</b>状态快照是「只关心最新值」的数据——
/// 丢一帧下一帧就覆盖，天然幂等。用 TCP 反而会因为重传与队头阻塞，让「旧状态
/// 堵住新状态」，界面上表现为车辆位置卡住再突然跳。UDP 在这里不是妥协，是正确选择。
/// </para>
/// <para>
/// <b>为什么发送在独立定时器线程：</b>若挂在 UI 帧循环上，界面拖动窗口或弹窗
/// 阻塞时遥测就断流，接收端会误判超时。<see cref="System.Threading.Timer"/>
/// 用线程池，与 UI 解耦。
/// </para>
/// </summary>
public sealed class FleetTelemetryBroadcaster : IDisposable
{
    /// <summary>默认推送频率：每秒 5 帧。</summary>
    public const int DefaultIntervalMilliseconds = 200;

    private readonly Func<IReadOnlyList<TrafficAgent>> _agentsProvider;
    private readonly Func<double> _simSecondsProvider;
    private readonly UdpClient _client;
    private readonly IPEndPoint _target;
    private readonly object _gate = new();

    private Timer? _timer;
    private int _disposed;
    private long _totalFramesSent;
    private long _totalSendFailures;

    /// <summary>最近一次发送的报文片数与字节数（诊断用，供界面显示）。</summary>
    public (int Packets, int Bytes) LastSendStats { get; private set; }

    /// <summary>累计发送帧数（诊断用）。</summary>
    public long TotalFramesSent => Interlocked.Read(ref _totalFramesSent);

    /// <summary>累计发送失败次数（诊断用）。</summary>
    public long TotalSendFailures => Interlocked.Read(ref _totalSendFailures);

    /// <param name="agentsProvider">
    /// 取当前全队状态的委托。<b>必须保证线程安全</b>——本类在线程池线程上调用它。
    /// </param>
    /// <param name="simSecondsProvider">取当前仿真时间（秒）的委托。</param>
    /// <param name="targetEndPoint">目标地址，默认本机回环。</param>
    public FleetTelemetryBroadcaster(
        Func<IReadOnlyList<TrafficAgent>> agentsProvider,
        Func<double> simSecondsProvider,
        IPEndPoint? targetEndPoint = null)
    {
        _agentsProvider = agentsProvider ?? throw new ArgumentNullException(nameof(agentsProvider));
        _simSecondsProvider = simSecondsProvider ?? throw new ArgumentNullException(nameof(simSecondsProvider));
        _target = targetEndPoint ?? new IPEndPoint(IPAddress.Loopback, RcsEndpoints.UdpTelemetryPort);

        // 广播方是纯发送端，不绑固定端口——让系统随机分配，避免与接收方抢端口。
        _client = new UdpClient();
        _client.EnableBroadcast = false;
    }

    /// <summary>目标端点（供诊断显示）。</summary>
    public IPEndPoint Target => _target;

    /// <summary>是否正在推送。</summary>
    public bool IsRunning => _timer is not null && Volatile.Read(ref _disposed) == 0;

    /// <summary>
    /// 启动推送。
    /// </summary>
    /// <param name="intervalMilliseconds">
    /// 推送间隔。低于 50ms 意义不大——接收端界面刷新率通常也就 20~60Hz，
    /// 更快只会增加网络与 CPU 开销。
    /// </param>
    public void Start(int intervalMilliseconds = DefaultIntervalMilliseconds)
    {
        ObjectDisposedException.ThrowIf(Volatile.Read(ref _disposed) != 0, this);

        if (intervalMilliseconds < 50)
        {
            throw new ArgumentOutOfRangeException(
                nameof(intervalMilliseconds),
                "推送间隔不得小于 50ms：更快的频率超出接收端界面刷新能力，只是白白增加负载。");
        }

        lock (_gate)
        {
            _timer?.Dispose();
            _timer = new Timer(
                _ => SendOnce(),
                state: null,
                dueTime: intervalMilliseconds,
                period: intervalMilliseconds);
        }
    }

    /// <summary>停止推送（不释放套接字，可再次 Start）。</summary>
    public void Stop()
    {
        lock (_gate)
        {
            _timer?.Dispose();
            _timer = null;
        }
    }

    /// <summary>立即发送一帧（测试与手动触发用）。</summary>
    public void SendOnce()
    {
        if (Volatile.Read(ref _disposed) != 0)
        {
            return;
        }

        try
        {
            var agents = _agentsProvider();
            if (agents.Count == 0)
            {
                LastSendStats = (0, 0);
                return;
            }

            var snapshot = FleetStateProjector.Project(agents, _simSecondsProvider());
            var packets = FleetTelemetryCodec.Encode(snapshot.Robots);

            var bytes = 0;
            foreach (var packet in packets)
            {
                // 单包发送失败不影响后续包：遥测是「尽力而为」，不做重试。
                // 重试会让旧帧累积在发送队列里，反而加剧延迟。
                try
                {
                    _client.Send(packet, packet.Length, _target);
                    bytes += packet.Length;
                }
                catch (SocketException)
                {
                    Interlocked.Increment(ref _totalSendFailures);
                }
            }

            LastSendStats = (packets.Count, bytes);
            Interlocked.Increment(ref _totalFramesSent);
        }
        catch (Exception ex) when (ex is SocketException or ObjectDisposedException)
        {
            // 套接字被释放或网络栈异常：记录但不抛出，遥测不能拖垮仿真主循环。
            Interlocked.Increment(ref _totalSendFailures);
        }
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        Stop();
        _client.Dispose();
    }
}
