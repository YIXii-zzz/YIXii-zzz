using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;

namespace Rcs.Net.Telemetry;

/// <summary>
/// 把仿真内核的实时状态投影成对外传输口径（<see cref="RobotTelemetry"/> / gRPC 消息）。
/// <para>
/// <b>这是全系统唯一允许读 <c>TrafficAgent</c> + <c>IRobot</c> 组装状态的地方。</b>
/// UDP 遥测、gRPC <c>GetSnapshot</c>、REST <c>/fleet/status</c> 都调这里，
/// 否则三处各自取字段，口径必然缓慢漂移，最终表现为「三个界面数字对不上」。
/// </para>
/// <para>
/// <b>线程安全：</b>调用方必须保证在仿真线程或 UI 线程内调用（即不与 <c>Step</c>
/// 并发）。本类刻意不加锁——加锁会在每 200ms 一次的遥测里与仿真推进争锁，
/// 得不偿失。调用点由 <c>FleetStatePublisher</c> 统一串行化。
/// </para>
/// </summary>
public static class FleetStateProjector
{
    /// <summary>
    /// 把协调器内全部车投影成遥测记录。
    /// </summary>
    /// <param name="agents">协调器持有的车列表。</param>
    /// <param name="simSeconds">当前仿真时间（秒）。</param>
    public static FleetTelemetrySnapshot Project(IReadOnlyList<TrafficAgent> agents, double simSeconds)
    {
        ArgumentNullException.ThrowIfNull(agents);

        var robots = new List<RobotTelemetry>(agents.Count);
        for (var i = 0; i < agents.Count; i++)
        {
            robots.Add(ProjectAgent(agents[i]));
        }

        return new FleetTelemetrySnapshot(robots, (long)Math.Round(simSeconds * 1000d));
    }

    /// <summary>把单台车投影成遥测记录。</summary>
    public static RobotTelemetry ProjectAgent(TrafficAgent agent)
    {
        ArgumentNullException.ThrowIfNull(agent);

        var robot = agent.Robot;

        var flags = RobotStateFlags.None;
        if (robot.IsMoving || robot.IsRotating)
        {
            flags |= RobotStateFlags.Moving;
        }

        if (robot.IsRotating)
        {
            flags |= RobotStateFlags.Rotating;
        }

        if (robot.Arrived)
        {
            flags |= RobotStateFlags.Arrived;
        }

        if (robot.IsStopped)
        {
            flags |= RobotStateFlags.Stopped;
        }

        if (robot.IsUnderManualControl)
        {
            flags |= RobotStateFlags.UnderManualControl;
        }

        if (agent.CurrentTask?.ExternalTaskId is not null)
        {
            flags |= RobotStateFlags.HasExternalTask;
        }

        return new RobotTelemetry(
            RobotId: (byte)Math.Clamp(robot.Id, 0, byte.MaxValue),
            CellX: (ushort)Math.Clamp(robot.CurrentCell.Column, 0, ushort.MaxValue),
            CellY: (ushort)Math.Clamp(robot.CurrentCell.Row, 0, ushort.MaxValue),
            HeadingDegrees: HeadingToDegrees(robot.Heading),
            SpeedCentimetersPerSecond: (ushort)Math.Clamp(
                Math.Round(Math.Abs(robot.CurrentSpeed) * 100d),
                0,
                ushort.MaxValue),
            Flags: flags,
            WorkflowPhase: (byte)Math.Clamp(agent.WorkflowPhase, 0, byte.MaxValue),
            AssignedWorkstationId: (byte)Math.Clamp(agent.AssignedWorkstationId, 0, byte.MaxValue),
            WaitSteps: (ushort)Math.Clamp(agent.WaitSteps, 0, ushort.MaxValue));
    }

    /// <summary>
    /// 离散朝向转角度：0=北、90=东、180=南、270=西。
    /// <para>
    /// 与 <see cref="GridDirection"/> 的枚举值（North=0, East=1, South=2, West=3）对齐，
    /// 故直接乘 90。接收端若需世界坐标弧度，自行按需转换——传输层只保证离散朝向不失真。
    /// </para>
    /// </summary>
    public static ushort HeadingToDegrees(GridDirection heading)
        => (ushort)((((int)heading % 4) + 4) % 4 * 90);

    /// <summary>取某台车的当前外部单据号；无单据返回 null。</summary>
    public static string? ExternalTaskIdOf(TrafficAgent agent)
        => agent?.CurrentTask?.ExternalTaskId;
}
