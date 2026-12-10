using Rcs.Core.Grid;
using Rcs.Core.Robots;
using Rcs.Core.Tasks;
using Rcs.Core.Traffic;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// 回归：目标均为「本车当前所在格」时必须仍被判定为已到达。
/// <para>
/// 缺陷原形（实测）：<c>NavigateTo(自身所在格)</c> 产生单点零长度路径，
/// 旧实现的 <c>Arrived</c> 对 <c>_totalLength == 0</c> 直接返回 false，
/// 于是该车永久处于「有目标但永不完成」的僵尸态；协调器的显式任务同步分支
/// 每帧命中并 <c>continue</c>，任务源再无机会给它派题——表现为队列堆积几十单、
/// 个别车长期原地不动。
/// </para>
/// </summary>
public sealed class SelfCellNavigationRegressionTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    [Fact]
    public void NavigateTo自身所在格_应立即视为到达()
    {
        var map = GridObstacleMap.From(Grid);
        var robot = new Robot(1, Grid, new GridPoint(5, 5), GridDirection.East);
        robot.SetObstacleMap(map);

        var start = robot.CurrentCell;
        var result = robot.NavigateTo(start);

        Assert.True(result.Found, "目标为自身所在格时寻路应视为可达");
        Assert.True(robot.Arrived, "目标已在脚下，必须立即判定为已到达（否则会造成僵尸任务态）");
        Assert.False(robot.IsMoving, "无位移可走，不应处于运动态");
    }

    [Fact]
    public void 到达后再次导航到同一格_仍应视为已到达()
    {
        var map = GridObstacleMap.From(Grid);
        var robot = new Robot(1, Grid, new GridPoint(1, 3), GridDirection.East);
        robot.SetObstacleMap(map);

        var goal = new GridPoint(2, 3);
        Assert.True(robot.NavigateTo(goal).Found);

        for (var i = 0; i < 3000 && !robot.Arrived; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
        }

        Assert.True(robot.Arrived, "首次导航必须正常到达");
        Assert.Equal(goal, robot.CurrentCell);

        // 关键：重复导航到已到达的同一格，不得让 Arrived 退化为 false
        Assert.True(robot.NavigateTo(goal).Found);
        Assert.True(robot.Arrived, "重复导航到已到达格后仍须为已到达，Arrived 不得退化");
    }

    [Fact]
    public void 协调器对自身格目标应自愈并继续派题_不产生长期僵尸车()
    {
        var grid = new GridDefinition(20, 20, 0.55);
        var map = GridObstacleMap.From(grid);

        var source = new WesWorkflowTaskSource(grid, map) { RoamAllowed = false };
        var traffic = new TrafficCoordinator(grid, map, seed: 7)
        {
            RoamEnabled = true,
            TaskSource = source
        };

        var robot = new Robot(1, grid, new GridPoint(5, 5), GridDirection.East);
        robot.SetObstacleMap(map);
        traffic.Register(robot).RoamEnabled = true;

        // 人为制造僵尸态：目标 = 自身所在格
        var selfGoal = robot.CurrentCell;
        robot.NavigateTo(selfGoal);
        if (traffic.Agents.FirstOrDefault() is { } agent)
        {
            agent.Goal = selfGoal;
        }

        // 推进若干步：修复后必须被自愈，且后续能正常派题
        for (var i = 0; i < 120; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            traffic.Step(Robot.SimulationStepSeconds);
        }

        var finalAgent = traffic.Agents.FirstOrDefault();
        Assert.NotNull(finalAgent);
        Assert.True(finalAgent.Goal is null || finalAgent.Goal != finalAgent.Robot.CurrentCell,
            "自身格目标必须被自愈，不得长期挂在 Goal 上阻塞派题");
    }
}
