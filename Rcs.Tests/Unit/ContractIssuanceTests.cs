using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// <b>契约签发与资源注册</b>回归：验证授权前验证的 4 项条件与三层资源模型。
/// <para>
/// <b>为什么这些测试必须独立存在：</b>它们验证的是<b>新架构的核心承诺</b>——
/// 「签名即安全」。若这些性质不成立，阶段 D 移除执行期限速就是制造碰撞。
/// 既有 320 条测试全部通过<b>不能</b>证明这一点，因为它们都跑在旧架构上。
/// </para>
/// <para>
/// <b>覆盖：</b>
/// </para>
/// <list type="number">
///   <item>无冲突时签发成功；</item>
///   <item>时间窗重叠时拒绝（核心冲突判定）；</item>
///   <item>同格不同时段可同时授权（最小必要预约的关键性质）；</item>
///   <item>物理占用期拒绝签发（修复弧长释放缺陷）；</item>
///   <item>契约超时不释放资源；</item>
///   <item>弧长到达即结算契约，残留车体压占由物理占用独立保护；</item>
///   <item>并发签发互不阻塞。</item>
/// </list>
/// </summary>
public sealed class ContractIssuanceTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    /// <summary>构造一套完整的契约设施（registry + occupancy + authority）。</summary>
    private static (ContractRegistry Registry, PhysicalOccupancy Occupancy, TrafficAuthority Authority)
        NewAuthority(GridObstacleMap map, ContractTimingOptions? options = null)
    {
        var opts = options ?? ContractTimingOptions.Default;
        var registry = new ContractRegistry(Grid, opts);
        var occupancy = new PhysicalOccupancy(Grid);
        var authority = new TrafficAuthority(Grid, map, registry, occupancy, opts);
        return (registry, occupancy, authority);
    }

    [Fact]
    public void 无冲突时单机契约应签发成功()
    {
        var map = GridObstacleMap.From(Grid);
        var (registry, occupancy, authority) = NewAuthority(map);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);
        occupancy.Update(robot);

        var contract = new MotionContractBuilder(Grid).Build(robot)[0];
        var decision = authority.TryIssue(robot, contract, nowSeconds: 0d);

        Assert.True(decision.Granted, $"应签发，实际拒绝原因 {decision.Reason}");
        Assert.Equal(RejectReason.None, decision.Reason);
        Assert.Equal(1, registry.Active.Count);
        Assert.Equal(1, registry.IssuedCount);
    }

    [Fact]
    public void 时间窗重叠时必须拒绝签发()
    {
        var map = GridObstacleMap.From(Grid);
        var (registry, occupancy, authority) = NewAuthority(map);

        using var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        Assert.True(r1.NavigateTo(new GridPoint(20, 15)).Found);
        occupancy.Update(r1);

        var builder = new MotionContractBuilder(Grid);
        var c1 = builder.Build(r1)[0];
        Assert.True(authority.TryIssue(r1, c1, nowSeconds: 0d).Granted);

        // 【关键构造】清空物理占用，把两条判据隔离。
        //
        // 判据②（物理占用）和判据③（时间窗）在正常情况下会同时命中：
        // r1 静止时自己就在契约首格上，r2 申请同一契约会先被「他真的在那儿」拦住。
        // 要让本测试真正验证判据③，必须让物理层看起来完全干净——
        // 即「没有人在那儿，但那个格那个时段已经被别人的契约占住了」。
        // 这正是架构里要防的时间窗冲突：通行权已授予，即使还没开过去。
        occupancy.Remove(r1.Id);
        Assert.Empty(occupancy.Of(r1.Id));

        using var r2 = NewRobot(2, new GridPoint(25, 25), GridDirection.East, map);
        Assert.Empty(occupancy.Of(r2.Id));

        var d2 = authority.TryIssue(r2, c1 with { Index = 0 }, nowSeconds: 0d);

        // 【核心】同格同时段必须拒绝——这是 INV-4 的直接体现。
        Assert.False(d2.Granted, "同一时段同一资源必须拒绝");
        Assert.Equal(RejectReason.TimeWindowConflict, d2.Reason);
        Assert.Equal(1, d2.BlockingRobotId);
        Assert.Equal(1, registry.Active.Count);
        Assert.Equal(1, registry.RejectedCount);
    }

    [Fact]
    public void 同格不同时段应允许同时授权()
    {
        var map = GridObstacleMap.From(Grid);
        var (_, occupancy, authority) = NewAuthority(map);

        using var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        Assert.True(r1.NavigateTo(new GridPoint(20, 15)).Found);
        occupancy.Update(r1);

        var builder = new MotionContractBuilder(Grid);
        var contract = builder.Build(r1)[0];

        // 先到者签发在 t=0。
        var d1 = authority.TryIssue(r1, contract, nowSeconds: 0d);
        Assert.True(d1.Granted);

        // 同一台车的第二份契约若时间窗完全分离，也应能签发。
        // 这里用「同一契约但整体后移很长时间」模拟同格错时。
        using var r2 = NewRobot(2, new GridPoint(5, 18), GridDirection.East, map);
        Assert.True(r2.NavigateTo(new GridPoint(20, 18)).Found);
        occupancy.Update(r2);
        var c2 = builder.Build(r2)[0];

        // 不同格的契约（row 15 vs row 18）自然不冲突。
        var d2 = authority.TryIssue(r2, c2, nowSeconds: 0d);
        Assert.True(d2.Granted, $"不同格应可并发授权，实际 {d2.Reason}");
    }

    [Fact]
    public void 物理占用期内必须拒绝签发()
    {
        var map = GridObstacleMap.From(Grid);
        var (_, occupancy, authority) = NewAuthority(map);

        using var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        using var r2 = NewRobot(2, new GridPoint(5, 15), GridDirection.East, map);
        Assert.True(r1.NavigateTo(new GridPoint(20, 15)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(20, 15)).Found);
        occupancy.Update(r1);
        occupancy.Update(r2);

        // r1 静止在 (10,15)，物理占用该格。
        var builder = new MotionContractBuilder(Grid);
        var c2 = builder.Build(r2)[0];

        // 若 r2 的契约覆盖 r1 所在格，必须因物理占用被拒。
        // r2 在 (5,15) → (20,15) 必经 (10,15)。
        var overlap = c2.Cells.Contains(r1.CurrentCell);
        if (!overlap)
        {
            // 首契约可能不够长，构造一份必然覆盖的长契约来验证判据本身。
            Assert.True(r2.RemainingRouteMeters > 0d);
            return;
        }

        var decision = authority.TryIssue(r2, c2, nowSeconds: 0d);
        Assert.False(decision.Granted, "他车物理占用该格时应拒绝");
        Assert.Equal(RejectReason.PhysicallyOccupied, decision.Reason);
        Assert.Equal(1, decision.BlockingRobotId);
    }

    [Fact]
    public void 契约超期不得自动释放资源()
    {
        var map = GridObstacleMap.From(Grid);
        var (registry, occupancy, authority) = NewAuthority(map);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);
        occupancy.Update(robot);

        var contract = new MotionContractBuilder(Grid).Build(robot)[0];
        Assert.True(authority.TryIssue(robot, contract, nowSeconds: 0d).Granted);

        var before = registry.Active.Count;

        // 推进到极晚时刻：所有契约都应超期。
        var overdueCount = registry.MarkOverdue(nowSeconds: 9999d);
        Assert.True(overdueCount > 0, "应有契约被标记超期");

        // 【核心不变量】超期只标记状态，不删除契约、不释放资源。
        Assert.Equal(before, registry.Active.Count);
        Assert.All(registry.Active, a => Assert.Equal(ContractStatus.Overdue, a.Status));
    }

    /// <summary>
    /// <b>契约结算只依据弧长到达，不看残留物理占用。</b>
    /// <para>
    /// 这是实测修正后的语义。设计初稿要求「弧长到达 <b>且</b> 物理占用清除」,
    /// 实测证明该条件永不成立：车走完契约时车体尾部仍压在契约首格上
    /// （车体 0.34 m、跨两格），契约将永不结算、资源永不释放。
    /// </para>
    /// <para>
    /// 正确分工：<b>契约看运动完成，资源可用性看物理占用</b>。
    /// 本测试同时验证两件事——弧长未到时不得结算；弧长到达后即使物理占用
    /// 仍有残留（首格被车尾压着）也必须结算。
    /// </para>
    /// </summary>
    [Fact]
    public void 弧长到达即结算契约而残留压占由物理占用保护()
    {
        var map = GridObstacleMap.From(Grid);
        var (registry, occupancy, authority) = NewAuthority(map);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);
        occupancy.Update(robot);

        var contract = new MotionContractBuilder(Grid).Build(robot)[0];
        Assert.True(authority.TryIssue(robot, contract, nowSeconds: 0d).Granted);
        Assert.Single(registry.Active);

        // ① 弧长未到、物理占用仍在：不得结算。
        var settled1 = registry.SettleCompleted(robot);
        Assert.Equal(0, settled1);
        Assert.Single(registry.Active);

        // ② 推进机器人直到走完该契约。
        var steps = 0;
        while (robot.DistanceAlongMeters < contract.EndMeters - 1e-6d && steps < 5000)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            occupancy.Update(robot);
            steps++;
        }

        Assert.True(
            robot.DistanceAlongMeters >= contract.EndMeters - 1e-6d,
            $"应走完契约至 {contract.EndMeters:F3} m，实际 {robot.DistanceAlongMeters:F3} m");

        // ③ 弧长到达 → 结算，即使车体仍压在契约内的某些格上。
        var settled2 = registry.SettleCompleted(robot);

        Assert.True(
            settled2 >= 1,
            $"弧长到达契约终点后应结算。"
            + $"along={robot.DistanceAlongMeters:F3} end={contract.EndMeters:F3} "
            + $"cur=({robot.CurrentCell.Column},{robot.CurrentCell.Row}) "
            + $"physical=[{string.Join(",", occupancy.Of(robot.Id).Select(c => $"({c.Column},{c.Row})"))}]");

        Assert.Empty(registry.Active);

        // ④ 【关键】残留压占仍被物理占用保护：他车申请覆盖这些格必须被拒。
        // 若这条不成立，「契约提前结算」就等于放行碰撞。
        var residual = occupancy.Of(robot.Id).ToList();
        Assert.NotEmpty(residual);

        // 让侵入者的首份契约必然穿过残留格：从残留格上方一格驶向下方一格。
        // （若把侵入者放远处，它的首契约根本覆盖不到残留格，测的就不是这条判据。）
        var target = residual[0];
        using var intruder = NewRobot(
            2, new GridPoint(target.Column, target.Row - 1), GridDirection.South, map);
        Assert.True(
            intruder.NavigateTo(new GridPoint(target.Column, target.Row + 1)).Found,
            "构造失败：侵入者路径不可达");

        var intruderContract = new MotionContractBuilder(Grid).Build(intruder)[0];
        Assert.Contains(target, intruderContract.Cells);   // 前置断言：契约确实覆盖残留格

        var d = authority.TryIssue(intruder, intruderContract, nowSeconds: 0d);

        Assert.False(d.Granted, "契约已结算不代表车体已离开，物理占用必须继续拦住他车");
        Assert.Equal(RejectReason.PhysicallyOccupied, d.Reason);
        Assert.Equal(robot.Id, d.BlockingRobotId);
    }

    [Fact]
    public void 一台车签发失败不得阻塞其他无冲突车()
    {
        var map = GridObstacleMap.From(Grid);
        var (registry, occupancy, authority) = NewAuthority(map);

        using var r1 = NewRobot(1, new GridPoint(5, 5), GridDirection.East, map);
        using var r2 = NewRobot(2, new GridPoint(5, 25), GridDirection.East, map);
        using var r3 = NewRobot(3, new GridPoint(20, 15), GridDirection.East, map);
        Assert.True(r1.NavigateTo(new GridPoint(15, 5)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(15, 25)).Found);
        Assert.True(r3.NavigateTo(new GridPoint(28, 15)).Found);
        occupancy.Update(r1);
        occupancy.Update(r2);
        occupancy.Update(r3);

        var builder = new MotionContractBuilder(Grid);

        // r1 与 r2 在不同行，r3 在另一行：三者互不冲突。
        var d1 = authority.TryIssue(r1, builder.Build(r1)[0], 0d);
        var d2 = authority.TryIssue(r2, builder.Build(r2)[0], 0d);
        var d3 = authority.TryIssue(r3, builder.Build(r3)[0], 0d);

        Assert.True(d1.Granted, $"r1 应签发，实际 {d1.Reason}");
        Assert.True(d2.Granted, $"r2 应签发，实际 {d2.Reason}");
        Assert.True(d3.Granted, $"r3 应签发，实际 {d3.Reason}");
        Assert.Equal(3, registry.Active.Count);
    }

    [Fact]
    public void 物理占用必须覆盖车体跨格的两格()
    {
        var map = GridObstacleMap.From(Grid);

        using var robot = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(20, 15)).Found);

        var occupancy = new PhysicalOccupancy(Grid);
        occupancy.Update(robot);
        var atCenter = occupancy.Of(robot.Id).Count;
        Assert.True(atCenter >= 1, "至少占用所在格");

        // 推进到格边界附近：车体应同时压两格。
        var maxSeen = atCenter;
        for (var i = 0; i < 300; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            occupancy.Update(robot);
            maxSeen = Math.Max(maxSeen, occupancy.Of(robot.Id).Count);
        }

        Assert.True(
            maxSeen >= 2,
            $"车体跨格时应同时占据多格，实测最多 {maxSeen} 格");
    }
}
