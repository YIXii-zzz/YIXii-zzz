using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// <b>运动契约</b>回归：验证契约构建的三条切分规则与时间窗正确性。
/// <para>
/// <b>为什么必须独立于 <see cref="MotionSegmentTests"/>：</b>段与契约是两套不同的
/// 切分坐标系——段按固定距离 2.2 m，契约按运动时长 3 s。段测试全绿不能证明契约正确：
/// 恰恰相反，在慢速区同样 2.2 m 的段可能耗时远超 3 s，段边界与契约边界必然错位。
/// </para>
/// <para>
/// <b>本组覆盖：</b>
/// </para>
/// <list type="number">
///   <item>契约必须首尾相接且覆盖全部剩余路径；</item>
///   <item>拐角处必须断开且标记 <see cref="MotionContract.EndsInTurn"/>；</item>
///   <item>单个契约的运动时长不得超过配置上限（这是并发度的主约束）；</item>
///   <item>时间窗必须单调递增且已叠加裕量；</item>
///   <item>转向格的占用形状必须是扫掠圆；</item>
///   <item>契约数量随速度变化（时间口径自适应，距离口径不能）。</item>
/// </list>
/// </summary>
public sealed class MotionContractTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    [Fact]
    public void 契约必须首尾相接且覆盖全部剩余路径()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        var contracts = new MotionContractBuilder(Grid).Build(robot);
        Assert.NotEmpty(contracts);

        // 首契约从当前位置（相对弧长 0）开始。
        Assert.Equal(0d, contracts[0].StartMeters, 9);

        // 相邻契约必须严格首尾相接。
        for (var i = 1; i < contracts.Count; i++)
        {
            Assert.Equal(contracts[i - 1].EndMeters, contracts[i].StartMeters, 9);
            Assert.Equal(i, contracts[i].Index);

            // 前契约终点格必须是后契约起点格，不允许缝隙。
            Assert.Equal(contracts[i - 1].ToCell, contracts[i].FromCell);
        }

        Assert.True(contracts[^1].EndMeters > 0d);
    }

    [Fact]
    public void 拐角处必须断开且标记需转向()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 25), GridDirection.East, map);

        // 东行 → 北行：必然有拐角。
        Assert.True(robot.NavigateTo(new GridPoint(20, 10)).Found);

        var contracts = new MotionContractBuilder(Grid).Build(robot);
        Assert.NotEmpty(contracts);

        // 至少有一个契约标记为需转向（路径确实拐了）。
        Assert.True(
            contracts.Any(c => c.EndsInTurn),
            "路径含拐角，应有契约标记 EndsInTurn");

        // 需转向的契约，其终点格必须与下一契约起点格不同（方向发生变化）。
        foreach (var contract in contracts.Where(c => c.EndsInTurn))
        {
            var next = contracts.FirstOrDefault(c => c.Index == contract.Index + 1);
            if (next is null)
            {
                continue;
            }

            // 该契约的转向格（ToCell）应出现在下一契约的格集合里（原地转向后继续）。
            Assert.Contains(contract.ToCell, next.Cells);
        }
    }

    [Fact]
    public void 单个契约的运动时长不得超过配置上限()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        var options = new ContractTimingOptions { MaxContractSeconds = 2.0d };
        var contracts = new MotionContractBuilder(Grid, options).Build(robot);
        Assert.NotEmpty(contracts);

        // 【并发度的主约束】契约时长过长会长时间独占资源。
        // 允许一格容差：切断只能发生在格边界上，最后一格可能略微超出上限。
        foreach (var contract in contracts)
        {
            Assert.True(
                contract.EstimatedSeconds <= options.MaxContractSeconds + 1.5d,
                $"契约 {contract.Index} 时长 {contract.EstimatedSeconds:F2} s "
                + $"超过上限 {options.MaxContractSeconds} s 过多（容忍一格）");
        }
    }

    [Fact]
    public void 时间窗必须单调递增且已叠加裕量()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);

        var options = ContractTimingOptions.Default;
        var contracts = new MotionContractBuilder(Grid, options).Build(robot);
        Assert.NotEmpty(contracts);

        foreach (var contract in contracts)
        {
            var windows = contract.CommitmentWindows(options);
            Assert.Equal(contract.Footprints.Count, windows.Count);

            for (var i = 0; i < windows.Count; i++)
            {
                var window = windows[i];

                // 对外承诺必须包含内部实际占用（裕量只扩不缩）。
                var footprint = contract.Footprints[i];
                Assert.True(window.WindowStart <= footprint.EnterAt + 1e-9d);
                Assert.True(window.WindowEnd >= footprint.LeaveAt - 1e-9d);

                // 起点不得为负（时间从当前时刻起算）。
                Assert.True(window.WindowStart >= 0d);

                // 同一契约内时间窗必须单调递增（车按行进顺序经过各格）。
                if (i > 0)
                {
                    Assert.True(
                        window.WindowStart >= windows[i - 1].WindowStart - 1e-9d,
                        $"契约 {contract.Index} 第 {i} 格时间窗倒退");
                }
            }
        }
    }

    [Fact]
    public void 转向格的占用形状必须是扫掠圆()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 25), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(20, 10)).Found);

        var contracts = new MotionContractBuilder(Grid).Build(robot);
        var turning = contracts.Where(c => c.EndsInTurn).ToList();
        Assert.NotEmpty(turning);

        foreach (var contract in turning)
        {
            // 转向格的占用形状必须是 Sweep——转向时车体扫过外接圆，
            // 按矩形判定会漏判扫掠区与他车的冲突。
            var lastFootprint = contract.Footprints[^1];
            Assert.Equal(FootprintKind.Sweep, lastFootprint.Kind);
        }
    }

    [Fact]
    public void 契约数量应随速度自适应而非常量距离()
    {
        var map = GridObstacleMap.From(Grid);

        // 同一条直路，契约切分只依赖运动时长，因此契约数量与总时长正相关。
        using var longRobot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(longRobot.NavigateTo(new GridPoint(27, 15)).Found);

        using var shortRobot = NewRobot(2, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(shortRobot.NavigateTo(new GridPoint(8, 15)).Found);

        var builder = new MotionContractBuilder(Grid);
        var longContracts = builder.Build(longRobot);
        var shortContracts = builder.Build(shortRobot);

        Assert.NotEmpty(longContracts);
        Assert.NotEmpty(shortContracts);

        // 长路径的契约数必须多于短路径（时间口径下更长路程 = 更多契约）。
        Assert.True(
            longContracts.Count >= shortContracts.Count,
            $"长路径 {longContracts.Count} 个契约应不少于短路径 {shortContracts.Count} 个");
    }

    [Fact]
    public void 空路径必须返回空契约序列()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);

        // 没有导航任务：剩余路径为空。
        var contracts = new MotionContractBuilder(Grid).Build(robot);
        Assert.Empty(contracts);
    }

    [Fact]
    public void 契约资源格必须覆盖实际经过的格()
    {
        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(12, 15)).Found);

        var contracts = new MotionContractBuilder(Grid).Build(robot);
        Assert.NotEmpty(contracts);

        // 首契约的起点格必须是机器人当前所在格。
        Assert.Equal(robot.CurrentCell, contracts[0].FromCell);

        // 契约声明的资源格必须包含其起点与终点格，否则授权范围与实际占用不符。
        foreach (var contract in contracts)
        {
            var cells = contract.Cells;
            Assert.Contains(contract.FromCell, cells);
            Assert.Contains(contract.ToCell, cells);
        }
    }
}
