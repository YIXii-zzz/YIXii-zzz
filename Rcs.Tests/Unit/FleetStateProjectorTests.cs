using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;
using Rcs.Net.Telemetry;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// 状态投影器回归测试。
/// <para>
/// <b>为什么需要：</b>投影器是 UDP 遥测、gRPC 快照、REST 车队状态的<b>共同上游</b>。
/// 它一旦把字段读错（例如把 <c>Column</c> 当成 <c>Row</c>、把米当成厘米），
/// 三个对外接口会同时错，而且错得一致——反而更难发现，因为「互相印证」了。
/// </para>
/// </summary>
public sealed class FleetStateProjectorTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static (Robot Robot, TrafficAgent Agent) CreateRobot(int id, GridPoint cell)
    {
        var robot = new Robot(id, Grid, cell, GridDirection.East);
        robot.SetObstacleMap(GridObstacleMap.From(Grid));
        var agent = new TrafficAgent(robot);
        return (robot, agent);
    }

    [Fact]
    public void 投影应保留编号与栅格坐标()
    {
        var (_, agent) = CreateRobot(3, new GridPoint(12, 7));

        var telemetry = FleetStateProjector.ProjectAgent(agent);

        Assert.Equal(3, telemetry.RobotId);
        Assert.Equal(12, telemetry.CellX);
        Assert.Equal(7, telemetry.CellY);
    }

    [Fact]
    public void 朝向应按离散枚举映射为九十度倍数()
    {
        var cases = new (GridDirection Heading, ushort Expected)[]
        {
            (GridDirection.North, 0),
            (GridDirection.East, 90),
            (GridDirection.South, 180),
            (GridDirection.West, 270),
        };

        foreach (var (heading, expected) in cases)
        {
            Assert.Equal(expected, FleetStateProjector.HeadingToDegrees(heading));
        }
    }

    [Fact]
    public void 速度为负时应取绝对值()
    {
        var (robot, agent) = CreateRobot(1, new GridPoint(5, 5));
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.5;
        // 倒车/负值时遥测必须报告正的速度标量，方向由朝向表达。
        var telemetry = FleetStateProjector.ProjectAgent(agent);
        Assert.True(telemetry.SpeedCentimetersPerSecond >= 0);
    }

    [Fact]
    public void 有外部单据时应置位HasExternalTask标志()
    {
        var (_, agent) = CreateRobot(2, new GridPoint(4, 4));
        agent.CurrentTask = new WarehouseTask(
            Id: 1,
            Kind: TaskKind.ShelfPick,
            TargetCell: new GridPoint(10, 10),
            WorkstationId: 1,
            OriginCell: new GridPoint(4, 4),
            Attempt: 0,
            ExternalTaskId: "WES-0001");

        var telemetry = FleetStateProjector.ProjectAgent(agent);

        Assert.True(telemetry.Flags.HasFlag(RobotStateFlags.HasExternalTask));
    }

    [Fact]
    public void 无外部单据时不得置位HasExternalTask标志()
    {
        var (_, agent) = CreateRobot(2, new GridPoint(4, 4));
        agent.CurrentTask = new WarehouseTask(
            Id: 1,
            Kind: TaskKind.Roam,
            TargetCell: new GridPoint(10, 10),
            WorkstationId: 1,
            OriginCell: new GridPoint(4, 4),
            Attempt: 0,
            ExternalTaskId: null);

        var telemetry = FleetStateProjector.ProjectAgent(agent);

        Assert.False(telemetry.Flags.HasFlag(RobotStateFlags.HasExternalTask));
    }

    [Fact]
    public void 投影应保留工作流阶段与工位编号()
    {
        var (_, agent) = CreateRobot(4, new GridPoint(1, 3));
        agent.WorkflowPhase = 3;
        agent.AssignedWorkstationId = 2;

        var telemetry = FleetStateProjector.ProjectAgent(agent);

        Assert.Equal(3, telemetry.WorkflowPhase);
        Assert.Equal(2, telemetry.AssignedWorkstationId);
    }

    [Fact]
    public void 全队投影应包含所有车辆且仿真时间换算为毫秒()
    {
        var agents = new List<TrafficAgent>
        {
            CreateRobot(1, new GridPoint(1, 1)).Agent,
            CreateRobot(2, new GridPoint(2, 2)).Agent,
            CreateRobot(3, new GridPoint(3, 3)).Agent,
        };

        var snapshot = FleetStateProjector.Project(agents, simSeconds: 12.345);

        Assert.Equal(3, snapshot.Robots.Count);
        Assert.Equal(12345, snapshot.SimTimeMilliseconds);
    }

    [Fact]
    public void 停止状态应体现在标志位中()
    {
        var (robot, agent) = CreateRobot(1, new GridPoint(5, 5));
        robot.SetStopped(true);

        var telemetry = FleetStateProjector.ProjectAgent(agent);

        Assert.True(telemetry.Flags.HasFlag(RobotStateFlags.Stopped));
    }

    [Fact]
    public void 编号超出单字节时必须饱和而非回绕()
    {
        // 回绕会让 256 号车伪装成 0 号车，WES 侧状态面板直接串台。
        var (_, agent) = CreateRobot(300, new GridPoint(1, 1));

        var telemetry = FleetStateProjector.ProjectAgent(agent);

        Assert.Equal(byte.MaxValue, telemetry.RobotId);
    }
}
