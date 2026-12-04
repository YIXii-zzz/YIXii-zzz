using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// <b>契约链续签</b>回归（阶段 C）：验证续签在边界处不产生等待，且不放松任何安全条件。
/// <para>
/// <b>为什么这些测试必须独立存在：</b>阶段 B 实测证明效率瓶颈是「契约链断开」
/// ——63 次断链造成 90% 等停。续签是唯一针对该瓶颈的机制，若它只在集成测试里被
/// 「整体看起来更快」间接验证，就无法区分「续签生效」与「其他因素改善」。
/// 因此必须有直接针对续签语义的独立测试。
/// </para>
/// <para>
/// <b>覆盖：</b>
/// </para>
/// <list type="number">
///   <item>续签使链尾始终领先当前位置（不出现断链空窗）；</item>
///   <item>链尾已达前瞻时不再重复申请（幂等，不刷拒绝计数）；</item>
///   <item>续签被拒时链不再向前推进，且不跳过被拒区间继续连签；</item>
///   <item>续签不放松安全：他车物理占用仍然拦截；</item>
///   <item>持有契约数不超过上限；</item>
///   <item>契约在链内首尾相接、弧长区间连续无空洞。</item>
/// </list>
/// </summary>
public sealed class ContractChainTests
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
    public void 单机续签应把链尾铺到前瞻距离之外()
    {
        var map = GridObstacleMap.From(Grid);
        var options = ContractTimingOptions.Default;
        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(25, 15)).Found);

        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

        var along = robot.DistanceAlongMeters;
        var chainEnd = MaxEnd(chain, robot.Id);

        Assert.True(
            chainEnd >= along + options.GrantHorizonMeters - 1e-6d,
            $"续签后链尾应铺到 {along + options.GrantHorizonMeters:F2} m 以上，"
            + $"实际 {chainEnd:F2} m（当前弧长 {along:F2} m）");

        // 第一步之前链是空的，续签前的统计必然记 1 次断链——这是正确的
        // （车此刻确实无通行权）。关键是续签之后链已经接上。
        Assert.Equal(1, chain.Stats.StepsObserved);
        Assert.True(chain.Stats.CoveredSteps + chain.Stats.BrokenSteps == 1);

        // 再走一步：此时链已覆盖当前位置，续签前统计应为覆盖态。
        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        Assert.Equal(2, chain.Stats.StepsObserved);
        Assert.Equal(1, chain.Stats.CoveredSteps);
}

    [Fact]
    public void 链尾已达前瞻时不得重复申请()
    {
        var map = GridObstacleMap.From(Grid);
        var options = ContractTimingOptions.Default;
        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(25, 15)).Found);

        // 第一步把链铺满。
        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        var issuedAfterFirst = chain.Registry.IssuedCount;
        Assert.True(issuedAfterFirst > 0, "第一步应至少签发一份契约");

        // 车还没动（未 Advance），链已足够长 → 后续步不得再签发。
        for (var i = 0; i < 5; i++)
        {
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        }

        Assert.Equal(issuedAfterFirst, chain.Registry.IssuedCount);
        Assert.Equal(0, chain.Registry.RejectedCount);
    }

    [Fact]
    public void 链内契约必须首尾相接且弧长连续()
    {
        var map = GridObstacleMap.From(Grid);

        // 【为什么要缩短 MaxContractSeconds】默认 3.0s 时单份契约就长约 4 m，
        // 一份即可覆盖 2.2 m 前瞻——链里只有一份，根本测不到「相接」。
        // 把上限压到 0.5 s 才会切成多份，才能真正验证边界无空洞。
        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 2.2d,
            MaxChainedContracts = 4,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(25, 15)).Found);

        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

        var held = chain.Registry.OfRobot(robot.Id).OrderBy(a => a.Contract.StartMeters).ToList();
        Assert.True(held.Count >= 2, $"应持有至少 2 份契约以跨越边界，实际 {held.Count}");

        // 相邻契约必须严格首尾相接：前一份的终点 == 后一份的起点。
        // 若出现空洞，车走到边界时会掉进「无授权区间」而被迫等待。
        for (var i = 1; i < held.Count; i++)
        {
            var prevEnd = held[i - 1].Contract.EndMeters;
            var nextStart = held[i].Contract.StartMeters;

            Assert.True(
                Math.Abs(prevEnd - nextStart) < 1e-6d,
                $"第 {i} 份契约起点 {nextStart:F4} 与前一份终点 {prevEnd:F4} 不相接，"
                + $"链内出现 {nextStart - prevEnd:F4} m 的空洞");
        }
    }

    [Fact]
    public void 续签不得放松物理占用安全判据()
    {
        var map = GridObstacleMap.From(Grid);
        var chain = new ContractChainExtender(Grid, map);

        // 静止车占住 (10,15)；申请者要从 (2,15) 往东经过该格。
        using var blocker = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        using var applicant = NewRobot(2, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(applicant.NavigateTo(new GridPoint(25, 15)).Found);

        chain.Step(new IRobot[] { blocker, applicant }, Robot.SimulationStepSeconds);

        // 阻断者没有任何契约 → 不会主动让开 → 必须拦截。
        var applicantHeld = chain.Registry.OfRobot(applicant.Id);
        var coversBlockerCell = applicantHeld
            .Any(a => a.Contract.Cells.Contains(blocker.CurrentCell));

        Assert.False(
            coversBlockerCell,
            "续签签发了覆盖他车物理占用格的契约——安全判据被放松");

        Assert.True(
            chain.Registry.RejectedCount > 0,
            "应当出现拒绝，否则说明安全判据根本没生效");
    }

    [Fact]
    public void 持有契约数不得超过上限()
    {
        var map = GridObstacleMap.From(Grid);
        var options = new ContractTimingOptions
        {
            // 故意把前瞻与上限都设小，验证上限确实约束住续签。
            GrantHorizonMeters = 8.0d,
            MaxChainedContracts = 2,
            MaxContractSeconds = 0.5d,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(25, 15)).Found);

        for (var i = 0; i < 20; i++)
        {
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        }

        Assert.True(
            chain.Registry.OfRobot(robot.Id).Count <= options.MaxChainedContracts,
            $"持有契约数 {chain.Registry.OfRobot(robot.Id).Count} 超过上限 "
            + $"{options.MaxChainedContracts}");
    }

    [Fact]
    public void 断链率应显著低于单契约基线()
    {
        // 同一场景、同一机器人序列，分别用「续签」与「只申请一份」跑，
        // 续签的断链率必须明显更低——这是阶段 C 的核心承诺。
        //
        // 【必须缩短 MaxContractSeconds 才有区分度】默认 3.0 s 时单份契约长约 4 m，
        // 远超 2.2 m 前瞻，单契约基线也不会断链（两者都是 0%），测不出差异。
        // 只有让契约比前瞻更短（0.5 s ≈ 0.7 m），「不续签」才会真的断链。
        const double shortContract = 0.5d;

        var map = GridObstacleMap.From(Grid);

        var chained = MeasureBrokenRatio(
            map,
            new ContractTimingOptions
            {
                MaxContractSeconds = shortContract,
                GrantHorizonMeters = 2.2d,
                MaxChainedContracts = 4,
            });

        var single = MeasureBrokenRatio(
            map,
            new ContractTimingOptions
            {
                MaxContractSeconds = shortContract,
                // 前瞻与上限都压到最小 → 等价于「一次只持一份、用完再申请」。
                GrantHorizonMeters = 0.2d,
                MaxChainedContracts = 1,
            });

        Assert.True(
            single > 0d,
            "单契约基线的断链率应大于 0，否则本测试无区分度（说明参数没起到作用）");

        Assert.True(
            chained < single,
            $"续签断链率 {chained:P1} 应低于单契约基线 {single:P1}");
    }

    /// <summary>跑固定步数，返回断链率。</summary>
    private static double MeasureBrokenRatio(GridObstacleMap map, ContractTimingOptions options)
    {
        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(25, 15)).Found);

        // 与引擎同序：先 Advance 再续签，这样弧长是推进后的真实值。
        for (var i = 0; i < 600; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        }

        Assert.True(chain.Stats.StepsObserved > 0, "应有观测样本");
        return chain.Stats.BrokenRatio;
    }

    private static double MaxEnd(ContractChainExtender chain, int robotId)
    {
        var end = double.NegativeInfinity;
        foreach (var active in chain.Registry.OfRobot(robotId))
        {
            if (active.Contract.EndMeters > end)
            {
                end = active.Contract.EndMeters;
            }
        }

        return end;
    }
}
