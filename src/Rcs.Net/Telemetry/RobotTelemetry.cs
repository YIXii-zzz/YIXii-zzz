namespace Rcs.Net.Telemetry;

/// <summary>
/// 单台机器人的遥测快照——UDP 与 gRPC 共用的<b>唯一</b>状态口径来源。
/// <para>
/// <b>为什么需要这个中间层而不是各协议自己读机器人：</b>UDP 遥测、gRPC
/// <c>GetSnapshot</c>、REST <c>/fleet/status</c> 若各自去 <c>TrafficAgent</c> 与
/// <c>IRobot</c> 上取字段，三处口径必然缓慢漂移（谁漏了新字段、谁改了单位、
/// 谁忘了判空），这类不一致在演示时表现为「同一个界面三个数字对不上」。
/// 因此三处统一先投影成本类型，再各自序列化。
/// </para>
/// <para>
/// <b>为什么放在 Rcs.Net 而不是 Rcs.Core：</b>本类型是「对外传输用的状态口径」，
/// 属于网络契约而非仿真内核。放进 Core 会让 Core 承担协议职责，
/// 也会让 gRPC 项目被迫依赖整个仿真内核。
/// </para>
/// </summary>
/// <param name="RobotId">机器人编号，从 1 开始。</param>
/// <param name="CellX">栅格列。</param>
/// <param name="CellY">栅格行。</param>
/// <param name="HeadingDegrees">朝向角度（0=北，顺时针 90=东），0..359。</param>
/// <param name="SpeedCentimetersPerSecond">速度，单位厘米/秒（整数，省带宽）。</param>
/// <param name="Flags">布尔状态位集合，见 <see cref="RobotStateFlags"/>。</param>
/// <param name="WorkflowPhase">五阶段动线阶段（0..4）；不跑动线的宿主恒为 0。</param>
/// <param name="AssignedWorkstationId">绑定的工位编号；0 表示未绑定。</param>
/// <param name="WaitSteps">连续等待步数（拥塞指示，饱和到 ushort 上限）。</param>
public readonly record struct RobotTelemetry(
    byte RobotId,
    ushort CellX,
    ushort CellY,
    ushort HeadingDegrees,
    ushort SpeedCentimetersPerSecond,
    RobotStateFlags Flags,
    byte WorkflowPhase,
    byte AssignedWorkstationId,
    ushort WaitSteps)
{
    /// <summary>
    /// 本记录在 UDP 报文中的固定字节数。
    /// <para>
    /// 12 = 1(id) + 1(flags) + 2(x) + 2(y) + 2(speed) + 2(heading) + 1(phase) + 1(ws)，
    /// 其中 wait 复用 heading 的高位不可行，故独立 2 字节，
    /// 实际布局见 <c>FleetTelemetryCodec</c> 的注释。
    /// </para>
    /// </summary>
    public const int WireSize = 14;
}

/// <summary>
/// 单台机器人的布尔状态位。
/// <para>用位标志而非逐个 bool：一条报文要装几十台车，每省 1 字节都是净收益。</para>
/// </summary>
[Flags]
public enum RobotStateFlags : byte
{
    None = 0,

    /// <summary>正在移动（有未完成路段或旋转）。</summary>
    Moving = 1 << 0,

    /// <summary>正在原地旋转（此时速度恒为 0）。</summary>
    Rotating = 1 << 1,

    /// <summary>已到达当前目标格。</summary>
    Arrived = 1 << 2,

    /// <summary>被用户单机停止。</summary>
    Stopped = 1 << 3,

    /// <summary>处于用户键盘接管状态。</summary>
    UnderManualControl = 1 << 4,

    /// <summary>有正在执行的外部业务单据。</summary>
    HasExternalTask = 1 << 5,
}

/// <summary>
/// 全队遥测快照。
/// </summary>
/// <param name="Robots">本帧包含的机器人状态。</param>
/// <param name="SimTimeMilliseconds">仿真时间（毫秒），供消费方判断数据新鲜度。</param>
public readonly record struct FleetTelemetrySnapshot(
    IReadOnlyList<RobotTelemetry> Robots,
    long SimTimeMilliseconds);
