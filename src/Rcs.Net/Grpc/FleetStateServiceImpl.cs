using Grpc.Core;
using Rcs.Grpc.Fleet.V1;
using Rcs.Net.Telemetry;

namespace Rcs.Net.Grpc;

/// <summary>
/// gRPC 车队状态服务的实现：把仿真内核状态投影成 proto 消息。
/// <para>
/// <b>为什么服务实现放在 Rcs.Net 而不是 Rcs.Grpc：</b><c>Rcs.Grpc</c> 只持有
/// proto 生成的代码与 gRPC 运行时，刻意<b>不依赖仿真内核</b>——它必须能被任何
/// 客户端项目引用（包括纯 WES 客户端），不该被拖进整个 Core。
/// 真正需要读 <c>TrafficCoordinator</c> 的这一层放在 <c>Rcs.Net</c>，
/// 那里已经依赖 Core，是合适的边界。
/// </para>
/// <para>
/// <b>线程安全：</b><see cref="SnapshotProvider"/> 会在 gRPC 线程池线程上被调用。
/// 实现方（Host 项目）负责把读取封送到安全线程；本类只做纯映射。
/// </para>
/// </summary>
public sealed class FleetStateServiceImpl : FleetStateService.FleetStateServiceBase
{
    private readonly Func<FleetTelemetrySnapshot> _snapshotProvider;
    private readonly Func<IReadOnlyList<string?>>? _taskIdProvider;

    /// <summary>
    /// 流式推送的默认节流间隔。
    /// <para>
    /// 250ms ≈ 4Hz。比 UDP 的 5Hz 略低：gRPC 走 HTTP/2、有帧头与 HPACK 开销，
    /// 且流式推送本身已省掉轮询，无须追平 UDP 频率。
    /// </para>
    /// </summary>
    public static readonly TimeSpan DefaultPushInterval = TimeSpan.FromMilliseconds(250);

    /// <param name="snapshotProvider">
    /// 取当前全队遥测快照的委托。由 Host 注入，内部负责线程安全。
    /// </param>
    /// <param name="taskIdProvider">
    /// 可选：取每台车当前外部单据号的委托（与快照同序）。
    /// 该信息不在紧凑遥测记录里（UDP 装不下字符串），gRPC 有带宽所以单独补上。
    /// </param>
    public FleetStateServiceImpl(
        Func<FleetTelemetrySnapshot> snapshotProvider,
        Func<IReadOnlyList<string?>>? taskIdProvider = null)
    {
        _snapshotProvider = snapshotProvider ?? throw new ArgumentNullException(nameof(snapshotProvider));
        _taskIdProvider = taskIdProvider;
    }

    /// <summary>累计一元调用次数（诊断用）。</summary>
    public long GetSnapshotCallCount { get; private set; }

    /// <summary>累计流式订阅次数（诊断用）。</summary>
    public long WatchStateCallCount { get; private set; }

    /// <summary>当前活跃的流式订阅数（用于检测泄漏）。</summary>
    public int ActiveWatchCount { get; private set; }

    /// <summary>
    /// 一元调用：拉取一次全队快照。
    /// </summary>
    public override Task<FleetSnapshot> GetSnapshot(FleetQuery request, ServerCallContext context)
    {
        GetSnapshotCallCount++;
        return Task.FromResult(BuildSnapshot(request));
    }

    /// <summary>
    /// 流式调用：持续推送状态变化。
    /// <para>
    /// <b>这是引入 gRPC 的核心价值：</b>REST 只能轮询——
    /// 客户端为了及时性必须高频请求，绝大多数响应是「没变化」。
    /// gRPC 的 server streaming 让服务端主动推送，客户端只需被动接收。
    /// </para>
    /// </summary>
    public override async Task WatchState(
        FleetQuery request,
        IServerStreamWriter<FleetStateUpdate> responseStream,
        ServerCallContext context)
    {
        WatchStateCallCount++;
        ActiveWatchCount++;

        var interval = request.PushIntervalMs > 0
            ? TimeSpan.FromMilliseconds(Math.Max(50, request.PushIntervalMs))
            : DefaultPushInterval;

        try
        {
            while (!context.CancellationToken.IsCancellationRequested)
            {
                var update = new FleetStateUpdate
                {
                    Snapshot = BuildSnapshot(request),
                    ChangeReason = "step",
                };

                try
                {
                    await responseStream.WriteAsync(update).ConfigureAwait(false);
                }
                catch (InvalidOperationException)
                {
                    // 流已被客户端关闭：正常终止，不是错误。
                    return;
                }
                catch (IOException)
                {
                    return;
                }

                try
                {
                    await Task.Delay(interval, context.CancellationToken).ConfigureAwait(false);
                }
                catch (OperationCanceledException)
                {
                    return;
                }
            }
        }
        finally
        {
            ActiveWatchCount--;
        }
    }

    /// <summary>
    /// 构建 proto 快照。
    /// </summary>
    private FleetSnapshot BuildSnapshot(FleetQuery request)
    {
        var telemetry = _snapshotProvider();
        var taskIds = _taskIdProvider?.Invoke();

        var snapshot = new FleetSnapshot
        {
            SimTimeMs = telemetry.SimTimeMilliseconds,
            CapturedAtUtcMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
        };

        // 过滤条件为空 = 全量返回。
        var filter = request.RobotIds.Count > 0
            ? new HashSet<string>(request.RobotIds, StringComparer.OrdinalIgnoreCase)
            : null;

        for (var i = 0; i < telemetry.Robots.Count; i++)
        {
            var robot = telemetry.Robots[i];
            var robotId = $"AGV-{robot.RobotId:D2}";

            if (filter is not null && !filter.Contains(robotId))
            {
                continue;
            }

            var state = new RobotState
            {
                RobotId = robotId,
                CellX = robot.CellX,
                CellY = robot.CellY,
                Heading = HeadingName(robot.HeadingDegrees),
                SpeedMps = robot.SpeedCentimetersPerSecond / 100d,
                IsMoving = robot.Flags.HasFlag(RobotStateFlags.Moving),
                IsRotating = robot.Flags.HasFlag(RobotStateFlags.Rotating),
                Arrived = robot.Flags.HasFlag(RobotStateFlags.Arrived),
                IsStopped = robot.Flags.HasFlag(RobotStateFlags.Stopped),
                IsUnderManualControl = robot.Flags.HasFlag(RobotStateFlags.UnderManualControl),

                // 注意：空字符串表示「无外部单据」，proto3 的 string 不支持 null。
                CurrentTaskId = taskIds is not null && i < taskIds.Count && taskIds[i] is { } id ? id : string.Empty,

                WorkflowPhase = robot.WorkflowPhase,
                AssignedWorkstationId = robot.AssignedWorkstationId,
                WaitSteps = robot.WaitSteps,
            };

            snapshot.Robots.Add(state);
        }

        return snapshot;
    }

    private static string HeadingName(ushort degrees) => degrees switch
    {
        0 => "North",
        90 => "East",
        180 => "South",
        270 => "West",
        _ => $"{degrees}deg",
    };
}
