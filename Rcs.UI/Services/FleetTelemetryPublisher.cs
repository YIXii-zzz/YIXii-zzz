using Rcs.Core.Traffic;
using Rcs.Net.Telemetry;

namespace Rcs.UI.Services;

/// <summary>
/// RCS 侧的 UDP 遥测发布桥：把仿真状态按固定频率经真实 socket 广播出去。
/// <para>
/// <b>为什么单独成类而不直接塞进 <see cref="MainForm"/>：</b>UI 渲染帧率约 62Hz
/// （16ms），而遥测只需 5Hz（200ms）。把节流逻辑留在窗体里会让「多久发一次」
/// 这个协议参数散落在 UI 代码中，后期调整必然漏改。此处封装后，窗体只负责
/// 「告诉我现在能取到什么」，发送节奏由本类统一裁决。
/// </para>
/// <para>
/// <b>为什么由 UI 线程驱动而不是独立定时器：</b>遥测需要读 <c>TrafficCoordinator.Agents</c>
/// 与 <c>IRobot</c> 的实时状态，而仿真推进发生在引擎线程。若本类自带定时器，
/// 就会与 <c>Step</c> 并发读，得到撕裂的中间态（例如坐标已更新但朝向未更新）。
/// 挂在 UI 刷新回调里则天然与 <c>RefreshRobot</c> 同线程、同帧，口径一致。
/// </para>
/// </summary>
public sealed class FleetTelemetryPublisher : IDisposable
{
    private readonly FleetTelemetryBroadcaster _broadcaster;
    private readonly int _intervalMilliseconds;
    private readonly Func<IReadOnlyList<TrafficAgent>> _agentsProvider;
    private readonly Func<double> _simSecondsProvider;

    private DateTime _lastSentUtc = DateTime.MinValue;
    private int _disposed;

    /// <summary>是否启用（关闭时不产生任何网络流量）。</summary>
    public bool Enabled { get; private set; } = true;

    /// <summary>目标端点描述（供状态栏显示）。</summary>
    public string TargetDescription => _broadcaster.Target.ToString();

    /// <summary>累计已发送帧数。</summary>
    public long TotalFramesSent => _broadcaster.TotalFramesSent;

    /// <summary>最近一帧的报文片数与字节数。</summary>
    public (int Packets, int Bytes) LastSendStats => _broadcaster.LastSendStats;

    public FleetTelemetryPublisher(
        Func<IReadOnlyList<TrafficAgent>> agentsProvider,
        Func<double> simSecondsProvider,
        int intervalMilliseconds = FleetTelemetryBroadcaster.DefaultIntervalMilliseconds)
    {
        _agentsProvider = agentsProvider ?? throw new ArgumentNullException(nameof(agentsProvider));
        _simSecondsProvider = simSecondsProvider ?? throw new ArgumentNullException(nameof(simSecondsProvider));
        _intervalMilliseconds = intervalMilliseconds;

        _broadcaster = new FleetTelemetryBroadcaster(agentsProvider, simSecondsProvider);
    }

    /// <summary>
    /// 由 UI 刷新回调每帧调用；内部按 <paramref name="intervalMilliseconds"/> 节流。
    /// <para>调用频率高于节流间隔时直接返回，不做任何网络工作。</para>
    /// </summary>
    public void Tick()
    {
        if (!Enabled || Volatile.Read(ref _disposed) != 0)
        {
            return;
        }

        var now = DateTime.UtcNow;
        if (now - _lastSentUtc < TimeSpan.FromMilliseconds(_intervalMilliseconds))
        {
            return;
        }

        _lastSentUtc = now;
        _broadcaster.SendOnce();
    }

    /// <summary>开启或关闭遥测推送。</summary>
    public void SetEnabled(bool enabled) => Enabled = enabled;

    /// <summary>立即发一帧（忽略节流，供手动触发与验证使用）。</summary>
    public void SendNow()
    {
        if (Volatile.Read(ref _disposed) != 0)
        {
            return;
        }

        _lastSentUtc = DateTime.UtcNow;
        _broadcaster.SendOnce();
    }

    public void Dispose()
    {
        if (Interlocked.Exchange(ref _disposed, 1) != 0)
        {
            return;
        }

        _broadcaster.Dispose();
    }
}
