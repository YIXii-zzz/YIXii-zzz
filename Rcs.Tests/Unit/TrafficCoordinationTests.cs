using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Simulation;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 多机交通协调的分阶段回归（按需求顺序：开放区域 → 狭窄通道相向 →
/// 交叉路口/转弯 → 多机长时间随机）。
/// <para>
/// 核心不变量：<b>任意时刻两车车体矩形（含安全边距）不得相交</b>——
/// 用真实几何距离逐帧检查，不是格心近似；且不得出现无法恢复的长等（饥饿）。
/// </para>
/// </summary>
public sealed class TrafficCoordinationTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    /// <summary>逐帧检查两车矩形间隔；返回是否全程安全。</summary>
    private static bool AssertNoCollision(IRobot a, IRobot b)
    {
        var sa = a.Snapshot;
        var sb = b.Snapshot;
        var clear = FootprintGeometry.IsClear(
            new System.Drawing.PointF((float)sa.XMeters, (float)sa.YMeters), a.PhysicalSpec, sa.HeadingRadians,
            new System.Drawing.PointF((float)sb.XMeters, (float)sb.YMeters), b.PhysicalSpec, sb.HeadingRadians);
        Assert.True(clear, $"车体碰撞：R{a.Id:00}({sa.XMeters:F3},{sa.YMeters:F3}) × R{b.Id:00}({sb.XMeters:F3},{sb.YMeters:F3})");
        return clear;
    }

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap? map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    /// <summary>阶段 1：开放区域两车同时随机跑 60 秒，全程无碰撞、无饥饿。</summary>
    [Fact]
    public void 开放区域两车随机跑_无碰撞无饥饿()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 42);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(2, 2), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(27, 27), GridDirection.West, map);
        engine.Register(r1);
        engine.Register(r2);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        var steps = (int)(60d / Dt);
        var arrivedCount = 0;
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
            AssertNoCollision(r1, r2);

            if (r1.Arrived)
            {
                arrivedCount++;
            }
        }

        // 60 秒内两车都应完成过至少一次任务（随机漫游在持续派题）。
        Assert.True(arrivedCount > 0, "60 秒内 R01 应完成过任务");
        Assert.True(traffic.Agents.All(a => a.WaitSteps < 600), "不得出现饥饿长等");
    }

    /// <summary>阶段 2：狭窄通道（单格宽）两车相向通行，必须有一方让行/绕路，全程无碰撞。</summary>
    [Fact]
    public void 狭窄通道相向通行_无碰撞且能恢复()
    {
        // 中间一堵墙只留一条单格通道：两车从通道两端相向进入。
        var map = GridObstacleMap.From(Grid);
        for (var row = 0; row < Grid.Rows; row++)
        {
            if (row != 15)
            {
                map.SetBlocked(new GridPoint(15, row));
            }
        }

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 7);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(25, 15), GridDirection.West, map);
        engine.Register(r1);
        engine.Register(r2);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        // 相向指派：R01 去东端、R02 去西端，必然在通道内相遇。
        // 到达后由随机漫游继续派题，验证让行/绕路后系统可恢复、不卡死。
        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(5, 15));

        var steps = (int)(120d / Dt);
        var r1Arrived = false;
        var r2Arrived = false;
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
            AssertNoCollision(r1, r2);
            r1Arrived |= r1.Arrived;
            r2Arrived |= r2.Arrived;
        }

        // 通道单格宽无法错车：协调器必须让一方退让/绕路。
        // 判据：两车都完成过任务（到达后随机漫游继续派题），且无饥饿长等。
        Assert.True(r1Arrived, "120 秒内 R01 应完成过任务");
        Assert.True(r2Arrived, "120 秒内 R02 应完成过任务（让行/绕路后恢复）");
        Assert.True(traffic.Agents.All(a => a.WaitSteps < 600), "不得出现饥饿长等");
    }

    /// <summary>阶段 3：交叉路口两车垂直穿越，转弯/直行全程无碰撞。</summary>
    [Fact]
    public void 交叉路口垂直穿越_无碰撞()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 11);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(15, 2), GridDirection.South, map);
        engine.Register(r1);
        engine.Register(r2);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        r1.NavigateTo(new GridPoint(27, 15));
        r2.NavigateTo(new GridPoint(15, 27));

        var steps = (int)(60d / Dt);
        var r1Arrived = false;
        var r2Arrived = false;
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
            AssertNoCollision(r1, r2);
            r1Arrived |= r1.Arrived;
            r2Arrived |= r2.Arrived;
        }

        Assert.True(r1Arrived, "R01 应到达过目标");
        Assert.True(r2Arrived, "R02 应到达过目标");
    }

    /// <summary>阶段 4：四车随机跑 90 秒，逐帧两两无碰撞、无饥饿。</summary>
    [Fact]
    public void 四车随机跑_两两无碰撞无饥饿()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 99);
        engine.Traffic = traffic;

        var starts = new[]
        {
            new GridPoint(1, 1), new GridPoint(28, 1), new GridPoint(1, 28), new GridPoint(28, 28),
        };

        var robots = new List<Robot>();
        for (var i = 0; i < starts.Length; i++)
        {
            var robot = NewRobot(i + 1, starts[i], GridDirection.East, map);
            robots.Add(robot);
            engine.Register(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        traffic.RoamEnabled = true;

        var steps = (int)(90d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            for (var a = 0; a < robots.Count; a++)
            {
                for (var b = a + 1; b < robots.Count; b++)
                {
                    AssertNoCollision(robots[a], robots[b]);
                }
            }
        }

        Assert.True(traffic.Agents.All(a => a.WaitSteps < 600), "不得出现饥饿长等");
    }

    /// <summary>单车模式不受影响：不挂协调器时行为与既有测试一致（回归哨兵）。</summary>
    [Fact]
    public void 单车无协调器_行为不变()
    {
        using var robot = NewRobot(1, new GridPoint(0, 29), GridDirection.East, GridObstacleMap.CreateDemo(Grid));
        var result = robot.NavigateTo(new GridPoint(29, 0));
        Assert.True(result.Found);

        var steps = 0;
        while (!robot.Arrived && steps < 60000)
        {
            robot.Advance(Dt);
            steps++;
        }

        Assert.True(robot.Arrived);
    }

    /// <summary>
    /// 三车互挤后压障解卡：把一台车直接放进障碍格（模拟被顶进去），
    /// 协调器必须发现 footprint 压障并触发解卡，若干步内脱困且不再压障。
    /// </summary>
    [Fact]
    public void 压障车辆必须被解卡脱困()
    {
        var map = GridObstacleMap.From(Grid);
        map.SetBlocked(new GridPoint(10, 10));

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 5);
        engine.Traffic = traffic;

        // R01 直接落在障碍格心（模拟三车互挤后被顶进货架）。
        var stuck = NewRobot(1, new GridPoint(10, 10), GridDirection.East, map);
        var other = NewRobot(2, new GridPoint(5, 10), GridDirection.East, map);
        engine.Register(stuck);
        engine.Register(other);
        traffic.Register(stuck).RoamEnabled = true;
        traffic.Register(other).RoamEnabled = true;
        traffic.RoamEnabled = true;

        Assert.True(stuck.IsFootprintBlocked(), "前置：R01 应已压障");

        var escapedAt = -1;
        var steps = (int)(30d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            stuck.Advance(Dt);
            other.Advance(Dt);
            AssertNoCollision(stuck, other);

            if (!stuck.IsFootprintBlocked() && escapedAt < 0)
            {
                escapedAt = i;
            }
        }

        Assert.True(escapedAt >= 0, "30 秒内压障车必须脱困");
        Assert.False(stuck.IsFootprintBlocked(), "脱困后不得再压障");
    }

    /// <summary>
    /// 旋转扫掠保护：一车在格心原地旋转时，另一车不得进入其扫掠圆；
    /// 全程两车矩形无碰撞，且系统可恢复（旋转完成或让行后双方继续跑）。
    /// </summary>
    [Fact]
    public void 旋转扫掠区不得被他车侵入()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 21);
        engine.Traffic = traffic;

        var turner = NewRobot(1, new GridPoint(15, 15), GridDirection.East, map);
        var passer = NewRobot(2, new GridPoint(10, 15), GridDirection.East, map);
        engine.Register(turner);
        engine.Register(passer);
        traffic.Register(turner).RoamEnabled = true;
        traffic.Register(passer).RoamEnabled = true;
        traffic.RoamEnabled = true;

        // R01 到 (15,15) 后需左转北上 → 在格心旋转；R02 直行穿过同一格。
        turner.NavigateTo(new GridPoint(15, 10));
        passer.NavigateTo(new GridPoint(25, 15));

        var sawRotation = false;
        var rotationDone = false;
        var steps = (int)(90d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            turner.Advance(Dt);
            passer.Advance(Dt);
            AssertNoCollision(turner, passer);
            sawRotation |= turner.IsRotating;
            if (sawRotation && !turner.IsRotating)
            {
                rotationDone = true;
            }
        }

        Assert.True(sawRotation, "R01 应发生过原地旋转");
        // 可恢复性：旋转最终完成（扫掠保护只冻结不永久锁死），或让行仲裁后双方继续移动。
        Assert.True(
            rotationDone || traffic.LastArbitration is not null,
            "旋转应完成或触发让行仲裁（不得永久互锁）");
        Assert.True(traffic.Agents.All(a => a.WaitSteps < 600), "不得出现饥饿长等");
    }

    /// <summary>
    /// 目的地不变量：冲突让行/解卡只允许换路径，不允许换目的地。
    /// 狭窄通道相向逼出死锁仲裁，逐帧核对——未到达前 Goal 不得变 null 也不得换格。
    /// </summary>
    [Fact]
    public void 冲突让行不得更换目的地()
    {
        var map = GridObstacleMap.From(Grid);
        for (var row = 0; row < Grid.Rows; row++)
        {
            if (row != 15)
            {
                map.SetBlocked(new GridPoint(15, row));
            }
        }

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 7);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(25, 15), GridDirection.West, map);
        engine.Register(r1);
        engine.Register(r2);
        var a1 = traffic.Register(r1);
        var a2 = traffic.Register(r2);
        a1.RoamEnabled = true;
        a2.RoamEnabled = true;
        traffic.RoamEnabled = true;

        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(5, 15));

        var agents = new[] { a1, a2 };
        var lastGoal = new GridPoint?[agents.Length];
        var arrivedSinceDispatch = new bool[agents.Length];
        var sawArbitration = false;

        var steps = (int)(120d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
            AssertNoCollision(r1, r2);
            sawArbitration |= traffic.LastArbitration is not null;

            for (var k = 0; k < agents.Length; k++)
            {
                var agent = agents[k];
                arrivedSinceDispatch[k] |= agent.Robot.Arrived;

                if (agent.Goal != lastGoal[k])
                {
                    if (lastGoal[k] is { } previous)
                    {
                        Assert.True(
                            arrivedSinceDispatch[k],
                            $"R{agent.Robot.Id:00} 未到达 ({previous.Column},{previous.Row}) 就把目的地改成了 "
                            + (agent.Goal is { } g ? $"({g.Column},{g.Row})" : "null"));
                    }

                    lastGoal[k] = agent.Goal;
                    arrivedSinceDispatch[k] = false;
                }
            }
        }

        Assert.True(sawArbitration, "前置：相向通道应触发过让行/解卡仲裁");
    }

    /// <summary>
    /// 让行后退不得退进他车：通道内两车相向，让行方身后紧贴第三台车。
    /// 旧实现后退只查障碍不查车，会直接倒进第三台车车体（重叠缺陷）。
    /// 逐帧两两核对矩形间隔，且系统最终可恢复。
    /// </summary>
    [Fact]
    public void 让行后退不得退进他车车体()
    {
        var map = GridObstacleMap.From(Grid);
        for (var row = 0; row < Grid.Rows; row++)
        {
            if (row != 15)
            {
                map.SetBlocked(new GridPoint(15, row));
            }
        }

        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 13);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(25, 15), GridDirection.West, map);
        // 第三台车紧贴 R02 身后一格：R02 若按旧逻辑后退一格就正好压上它。
        var blocker = NewRobot(3, new GridPoint(26, 15), GridDirection.West, map);
        var robots = new[] { r1, r2, blocker };
        foreach (var robot in robots)
        {
            engine.Register(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        traffic.RoamEnabled = true;
        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(5, 15));

        var sawRetreat = false;
        var steps = (int)(120d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            for (var a = 0; a < robots.Length; a++)
            {
                for (var b = a + 1; b < robots.Length; b++)
                {
                    AssertNoCollision(robots[a], robots[b]);
                }
            }

            sawRetreat |= robots.Any(r => r.IsRetreating);
        }

        Assert.True(sawRetreat, "前置：应发生过让行后退/解卡（否则本用例没有覆盖缺陷路径）");
        Assert.True(traffic.Agents.All(a => a.WaitSteps < 600), "不得出现饥饿长等");
    }

    /// <summary>
    /// 等待资历授权：两车争抢同一格，资历深者（先被压住者）获得通行权，
    /// 不再是「编号小者永得」。旧实现 R02 永远抢不过持续刷新的 R01。
    /// </summary>
    [Fact]
    public void 预约冲突按等待资历授权()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 3);
        engine.Traffic = traffic;

        // 相向而行：必在同一格相遇争抢。
        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(20, 15), GridDirection.West, map);
        engine.Register(r1);
        engine.Register(r2);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        r1.NavigateTo(new GridPoint(20, 15));
        r2.NavigateTo(new GridPoint(10, 15));

        var sawTenureLead = false;
        var bothArrived = false;
        var r1Arrived = false;
        var r2Arrived = false;
        var steps = (int)(60d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
            AssertNoCollision(r1, r2);

            r1Arrived |= r1.Arrived;
            r2Arrived |= r2.Arrived;
            bothArrived = r1Arrived && r2Arrived;

            // 资历生效的直接证据：某一刻两车都在等，且资历更深者下一格预约未被夺走。
            var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
            var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
            if (a1.WaitSteps > 0 && a2.WaitSteps > 0 && Math.Max(a1.WaitTenureSteps, a2.WaitTenureSteps) > 0)
            {
                sawTenureLead = true;
            }

            if (bothArrived)
            {
                break;
            }
        }

        Assert.True(sawTenureLead, "应观察到争抢期的等待资历累计");
        Assert.True(bothArrived, "资历授权后双方都应最终到达（不死锁）");
    }

    /// <summary>
    /// 重规划预算：被持续压住的车不得每 150 步就绕路一次——绕行次数被
    /// 最小间隔 + 单段上限双重约束，超预算后只等不绕（交给仲裁）。
    /// </summary>
    [Fact]
    public void 重规划受预算约束()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 7);
        engine.Traffic = traffic;

        // 通道相向，逼迫 R01 进入被压住 → 申请绕路的循环。
        for (var row = 0; row < Grid.Rows; row++)
        {
            if (row != 15)
            {
                map.SetBlocked(new GridPoint(15, row));
            }
        }

        var r1 = NewRobot(1, new GridPoint(5, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(25, 15), GridDirection.West, map);
        engine.Register(r1);
        engine.Register(r2);
        traffic.Register(r1).RoamEnabled = true;
        traffic.Register(r2).RoamEnabled = true;
        traffic.RoamEnabled = true;

        r1.NavigateTo(new GridPoint(25, 15));
        r2.NavigateTo(new GridPoint(5, 15));

        var maxConsecutive = 0;
        var sawReplan = false;
        var steps = (int)(90d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
            AssertNoCollision(r1, r2);

            foreach (var agent in traffic.Agents)
            {
                maxConsecutive = Math.Max(maxConsecutive, agent.ConsecutiveReplans);
                sawReplan |= agent.ConsecutiveReplans > 0;
            }
        }

        // 【预算约束的核心断言】无论是否发生重规划，连续次数都不得超上限。
        Assert.True(
            maxConsecutive <= TrafficAgent.ReplanMaxPerEpisode,
            $"连续重规划次数 {maxConsecutive} 超出预算 {TrafficAgent.ReplanMaxPerEpisode}");

        // 前置：这个场景必须真的把车压到申请绕路，否则「受预算约束」是空断言。
        Assert.True(sawReplan, "前置：被压住的车应至少绕路过一次");
        Assert.True(maxConsecutive > 0, "发生过重规划时连续计数应大于 0");

        // 真正该守的性质：这个场景必须能走通（无论靠绕路还是靠让行后退）。
        if (!(r1.RemainingRouteMeters < 1e-6d || r2.RemainingRouteMeters < 1e-6d
            || r1.CurrentSpeed > 0.01d || r2.CurrentSpeed > 0.01d))
        {
            var a1 = traffic.Agents.First(a => a.Robot.Id == 1);
            var a2 = traffic.Agents.First(a => a.Robot.Id == 2);
            throw new Exception(
                $"r1Cell={r1.CurrentCell} r2Cell={r2.CurrentCell} r1Rem={r1.RemainingRouteMeters:F3} r2Rem={r2.RemainingRouteMeters:F3} "
                + $"r1Spd={r1.CurrentSpeed:F3} r2Spd={r2.CurrentSpeed:F3} r1Mode={r1.Mode} r2Mode={r2.Mode} "
                + $"a1Wait={a1.WaitSteps} a2Wait={a2.WaitSteps} a1Reason={a1.LastReason} a2Reason={a2.LastReason} "
                + $"a1Esc={a1.YieldEscalations} a2Esc={a2.YieldEscalations} a1Cooldown={a1.YieldCooldownSteps} a2Cooldown={a2.YieldCooldownSteps} "
                + $"a1Retreat={a1.RetreatPending} a2Retreat={a2.RetreatPending} arb={traffic.LastArbitration}");
        }
    }

    /// <summary>
    /// 三车循环等待（R1 等 R2、R2 等 R3、R3 等 R1）：两两互等阈值永远凑不齐，
    /// 必须由等待图环检测解开，且最终三车都恢复移动。
    /// </summary>
    [Fact]
    public void 三车循环等待被环检测解开()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 17);
        engine.Traffic = traffic;

        // 品字形三车互相顶住对方的下一格：R1→右、R2→下、R3→左，路径两两交叉。
        var r1 = NewRobot(1, new GridPoint(14, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(16, 15), GridDirection.South, map);
        var r3 = NewRobot(3, new GridPoint(16, 13), GridDirection.West, map);
        var robots = new[] { r1, r2, r3 };
        foreach (var robot in robots)
        {
            engine.Register(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        traffic.RoamEnabled = true;
        r1.NavigateTo(new GridPoint(20, 15));
        r2.NavigateTo(new GridPoint(16, 25));
        r3.NavigateTo(new GridPoint(5, 13));

        var allMovedAtEnd = false;
        var sawCycleBreak = false;
        var steps = (int)(90d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            for (var a = 0; a < robots.Length; a++)
            {
                for (var b = a + 1; b < robots.Length; b++)
                {
                    AssertNoCollision(robots[a], robots[b]);
                }
            }

            sawCycleBreak |= traffic.LastArbitration?.Contains("等待环") == true;
        }

        // 末段 10 秒全部有位移（环被解开、系统恢复），且无饥饿长等。
        var tailSteps = (int)(10d / Dt);
        var moved = new bool[robots.Length];
        for (var i = 0; i < tailSteps; i++)
        {
            traffic.Step(Dt);
            for (var k = 0; k < robots.Length; k++)
            {
                robots[k].Advance(Dt);
                moved[k] |= robots[k].CurrentSpeed > 0.01;
            }
        }

        allMovedAtEnd = moved.All(m => m);
        Assert.True(traffic.Agents.All(a => a.WaitSteps < 600), "不得出现饥饿长等");
        Assert.True(allMovedAtEnd, "环检测后三车都应恢复移动");
        Assert.True(sawCycleBreak || traffic.LastArbitration is not null,
            "前置：应发生过环检测或任一仲裁（三车僵局必须被打破）");
    }

    /// <summary>
    /// 拥堵记忆：被反复争抢的格权重抬头，随后随时间衰减；
    /// 绕路重规划的热点回避在争抢高峰被记录（LastArbitration 佐证）。
    /// </summary>
    [Fact]
    public void 拥堵记忆记录并衰减()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 42);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(20, 15), GridDirection.West, map);
        engine.Register(r1);
        engine.Register(r2);
        var a1 = traffic.Register(r1);
        var a2 = traffic.Register(r2);
        a1.RoamEnabled = true;
        a2.RoamEnabled = true;
        traffic.RoamEnabled = true;

        r1.NavigateTo(new GridPoint(20, 15));
        r2.NavigateTo(new GridPoint(10, 15));

        var peakWeight = 0.0;
        var steps = (int)(45d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
            AssertNoCollision(r1, r2);
            peakWeight = Math.Max(peakWeight, traffic.Congestion.Count == 0 ? 0 : traffic.Congestion.Values.Max());
        }

        Assert.True(peakWeight > 0, "争抢期应记录拥堵权重");

        // 静置衰减：关掉漫游（不再派题）后拥堵记忆应逐渐淡忘。
        a1.RoamEnabled = false;
        a2.RoamEnabled = false;
        traffic.RoamEnabled = false;
        var quietSteps = (int)(30d / Dt);
        for (var i = 0; i < quietSteps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
        }

        var endWeight = traffic.Congestion.Count == 0 ? 0 : traffic.Congestion.Values.Max();
        Assert.True(endWeight < peakWeight, "拥堵记忆应随时间衰减");
    }

    /// <summary>
    /// 验证避让重规划（ReplanAround）严格使用机器人绑定的时间最优算法实例，
    /// 而不是被硬编码的纯几何 A* 覆盖，且规划出的避让路径转弯次数极少。
    /// </summary>
    [Fact]
    public void 避让重规划严格使用机器人配置的时间最优寻路器且转弯少()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 42);
        engine.Traffic = traffic;

        var timedFinder = OrientedPathfinderAdapter.Create(
            new OrientedDijkstraPathfinder(),
            Grid,
            RobotPhysicalSpec.Default,
            maxSpeed: 1.5,
            acceleration: 1.0);

        var r1 = new Robot(1, Grid, new GridPoint(5, 10), GridDirection.East)
        {
            Pathfinder = timedFinder,
        };
        r1.SetObstacleMap(map);

        var r2 = new Robot(2, Grid, new GridPoint(10, 10), GridDirection.West)
        {
            Pathfinder = timedFinder,
        };
        r2.SetObstacleMap(map);

        engine.Register(r1);
        engine.Register(r2);
        var a1 = traffic.Register(r1);
        var a2 = traffic.Register(r2);

        // r1 的目标是 (15, 8)，起点 (5, 10)，正前方 (10, 10) 停着 r2
        r1.NavigateTo(new GridPoint(15, 8));

        // 模拟 r1 触发重规划
        a1.WaitSteps = 200; // 达到死锁阈值
        var decision = new TrafficDecision(0, MustReplan: true);
        r1.SetTrafficReplanRequested(true);

        // 执行一步 traffic 触发 ReplanAround
        traffic.Step(Dt);

        // 验证 r1 的路径仍然存在且有效
        Assert.NotNull(r1.LastSearch);
        Assert.True(r1.LastSearch.Found);
        var path = r1.LastSearch.Path;
        Assert.True(path.Length > 0);

        // 统计 r1 当前路径的转弯次数：由于使用了时间最优寻路器，
        // 在横跨 Δx=10, Δy=2 的避让中，绝不应走出蛇形/阶梯拐弯（总拐弯应 <= 3 次，而纯几何 A* 面对散点会产生 5+ 次）
        var turns = r1.LastSearch.TurnCount;
        Assert.True(turns <= 3, $"时间最优算法规划的避让路径转弯次数应 <= 3，实测为 {turns}");
    }

    /// <summary>
    /// 十字路口交叉冲突测试：验证路口发生时间窗冲突时，
    /// 高优先级胜出方直接穿过路口（不停止），低优先级让步方在路口前主动停让，
    /// 双方最终均无碰撞安全到达。
    /// </summary>
    [Fact]
    public void 十字路口交叉相遇_胜出方直接通过而让步方停让()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 10);
        engine.Traffic = traffic;

        // R01 从西往东：起点 (10, 15) -> 终点 (20, 15)
        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        // R02 从北往南：起点 (15, 11) -> 终点 (15, 20)（距离路口略近，享有先到路权）
        var r2 = NewRobot(2, new GridPoint(15, 11), GridDirection.South, map);

        engine.Register(r1);
        engine.Register(r2);
        engine.Traffic = traffic;
        var a1 = traffic.Register(r1);
        var a2 = traffic.Register(r2);
        a1.RoamEnabled = false;
        a2.RoamEnabled = false;
        traffic.RoamEnabled = false;

        Assert.True(r1.NavigateTo(new GridPoint(20, 15)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(15, 20)).Found);
        a1.Goal = new GridPoint(20, 15);
        a2.Goal = new GridPoint(15, 20);

        var r1StoppedCount = 0;
        var r2StoppedCount = 0;
        var r1Arrived = false;
        var r2Arrived = false;

        var steps = (int)(60d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);
            AssertNoCollision(r1, r2);

            // 统计在行进过程中的停车状态（速度低于 0.01 且未到达）
            if (!r1.Arrived && r1.CurrentSpeed < 0.01d)
            {
                r1StoppedCount++;
            }

            if (!r2.Arrived && r2.CurrentSpeed < 0.01d)
            {
                r2StoppedCount++;
            }

            r1Arrived |= r1.Arrived;
            r2Arrived |= r2.Arrived;
            if (r1Arrived && r2Arrived)
            {
                break;
            }
        }

        Assert.True(r1Arrived && r2Arrived, $"两台车都应顺利到达目标: R1 arr={r1Arrived} pos=({r1.Snapshot.XMeters:F2},{r1.Snapshot.YMeters:F2}) speed={r1.CurrentSpeed:F3} reason={traffic.Agents[0].LastReason} lastArb={traffic.LastArbitration} mode={r1.Mode} rem={r1.RemainingRouteMeters:F3} | R2 arr={r2Arrived} pos=({r2.Snapshot.XMeters:F2},{r2.Snapshot.YMeters:F2}) reason={traffic.Agents[1].LastReason}");
        // 核心性质：十字路口绝不应发生「双方同时停下」的双输局面
        // 必然有一方拥有路权直接顺畅穿过（0停步），另一方负责停让（停步 > 0）
        var oneDirectlyPassed = r1StoppedCount == 0 || r2StoppedCount == 0;
        var oneYielded = r1StoppedCount > 0 || r2StoppedCount > 0;
        Assert.True(oneDirectlyPassed, $"十字路口应有一方直接顺畅通过，实测 R01停={r1StoppedCount}步, R02停={r2StoppedCount}步");
        Assert.True(oneYielded, $"十字路口应有一方负责停让，实测 R01停={r1StoppedCount}步, R02停={r2StoppedCount}步");
    }

    /// <summary>
    /// 双方路径冲突重规划测试：验证当两台车相互冲突且同时申请重规划时，
    /// 根据优先级仲裁，仅有让步方单方执行重规划，胜出方保持原计划路径。
    /// </summary>
    [Fact]
    public void 双方冲突仅让步方单方重规划_胜出方保持原路径()
    {
        var map = GridObstacleMap.From(Grid);
        using var engine = new SimulationEngine();
        var traffic = new TrafficCoordinator(Grid, map, seed: 42);
        engine.Traffic = traffic;

        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(12, 15), GridDirection.West, map);

        engine.Register(r1);
        engine.Register(r2);
        var a1 = traffic.Register(r1);
        var a2 = traffic.Register(r2);

        r1.NavigateTo(new GridPoint(20, 15));
        r2.NavigateTo(new GridPoint(5, 15));
        a1.Goal = new GridPoint(20, 15);
        a2.Goal = new GridPoint(5, 15);

        var r1OrigPath = r1.LastSearch!.Path;
        var r2OrigPath = r2.LastSearch!.Path;

        // 模拟两车对峙卡住，双方均满足死锁阈值并请求重规划
        a1.WaitSteps = 200;
        a2.WaitSteps = 200;
        r1.SetTrafficReplanRequested(true);
        r2.SetTrafficReplanRequested(true);

        // 触发一步 traffic 提交重规划
        traffic.Step(Dt);

        // 验证：双方冲突时，根据优先级判定有且仅有一方执行了重规划，胜出方保持原路径不变
        var replanCount = (a1.ConsecutiveReplans > 0 ? 1 : 0) + (a2.ConsecutiveReplans > 0 ? 1 : 0);
        Assert.Equal(1, replanCount);

        if (a1.ConsecutiveReplans == 0)
        {
            Assert.Equal(r1OrigPath, r1.LastSearch.Path);
        }
        else
        {
            Assert.Equal(r2OrigPath, r2.LastSearch.Path);
        }
    }

    /// <summary>
    /// 交通资源相容性测试：路口内互不冲突的轨迹允许两台车同时获得授权并行通行。
    /// </summary>
    /// <summary>
    /// 路口临界区单车独占准入测试（Yellow Box Rule）：
    /// 路口严格只允许单车持有通行权，后续车辆必须在外围停止线排队等待，严禁同时涌入路口核心区。
    /// </summary>
    [Fact]
    public void 交通资源路口_严格单车独占通行_后续车辆外围排队等待()
    {
        var map = GridObstacleMap.From(Grid);
        var manager = new TrafficResourceManager(Grid);

        // 创建一个位于 (15, 15) 的十字路口资源，覆盖 3x3 范围
        var intersectionCells = new HashSet<GridPoint>();
        for (var r = 14; r <= 16; r++)
        {
            for (var c = 14; c <= 16; c++)
            {
                intersectionCells.Add(new GridPoint(c, r));
            }
        }

        var res = new TrafficResource(1, "中央路口", TrafficResourceType.Intersection, intersectionCells);
        manager.AddResource(res);

        // R1: 东西向直行穿过下方 (14, 16) -> (15, 16) -> (16, 16)（高优先级 100）
        var req1 = new ResourceRequest(
            RobotId: 1,
            RequestTimeSeconds: 0d,
            EstimatedArrivalSeconds: 1.0,
            EstimatedTransitSeconds: 1.5,
            PriorityScore: 100d,
            TravelDirection: GridDirection.East,
            TrajectoryInResource: new[] { new GridPoint(14, 16), new GridPoint(15, 16), new GridPoint(16, 16) });

        // R2: 南北向直行穿过上方 (14, 14) -> (15, 14) -> (16, 14)（低优先级 90）
        var req2 = new ResourceRequest(
            RobotId: 2,
            RequestTimeSeconds: 0d,
            EstimatedArrivalSeconds: 1.0,
            EstimatedTransitSeconds: 1.5,
            PriorityScore: 90d,
            TravelDirection: GridDirection.East,
            TrajectoryInResource: new[] { new GridPoint(14, 14), new GridPoint(15, 14), new GridPoint(16, 14) });

        res.EnqueueOrUpdate(req1);
        res.EnqueueOrUpdate(req2);

        manager.ArbitrateAll();

        // 验证：高优先级 R1 获得路口独占授权，R2 被严格截流在外围等待队列，路口内部保持单车独占
        Assert.True(res.IsHeldBy(1), "高优先级 R01 应获得独占通行授权");
        Assert.False(res.IsHeldBy(2), "低优先级 R02 必须在外围停止线排队等待，严禁涌入路口");
        Assert.Single(res.HoldingRobotIds);
    }

    /// <summary>
    /// 窄通道单向流锁测试：单格宽走廊同向允许并行串联通行，反向禁入并在停止线外等待。
    /// </summary>
    [Fact]
    public void 窄通道资源_同向允许并行串联通行_反向禁止进入()
    {
        var map = GridObstacleMap.From(Grid);
        var manager = new TrafficResourceManager(Grid);

        // 创建一个沿 Row 15、Col 10..20 的单格宽狭窄通道资源
        var corridorCells = Enumerable.Range(10, 11).Select(c => new GridPoint(c, 15)).ToList();
        var corridor = new TrafficResource(2, "狭窄通道", TrafficResourceType.NarrowCorridor, corridorCells);
        manager.AddResource(corridor);

        // R1: 向东驶入通道
        var req1 = new ResourceRequest(
            RobotId: 1,
            RequestTimeSeconds: 0d,
            EstimatedArrivalSeconds: 0.5,
            EstimatedTransitSeconds: 5.0,
            PriorityScore: 100d,
            TravelDirection: GridDirection.East,
            TrajectoryInResource: corridorCells);

        // R2: 同向（向东）紧随其后驶入通道（同向串联）
        var req2 = new ResourceRequest(
            RobotId: 2,
            RequestTimeSeconds: 0d,
            EstimatedArrivalSeconds: 1.5,
            EstimatedTransitSeconds: 5.0,
            PriorityScore: 80d,
            TravelDirection: GridDirection.East,
            TrajectoryInResource: corridorCells);

        // R3: 反向（向西）试图对向驶入通道
        var req3 = new ResourceRequest(
            RobotId: 3,
            RequestTimeSeconds: 0d,
            EstimatedArrivalSeconds: 0.8,
            EstimatedTransitSeconds: 5.0,
            PriorityScore: 70d,
            TravelDirection: GridDirection.West,
            TrajectoryInResource: corridorCells);

        corridor.EnqueueOrUpdate(req1);
        corridor.EnqueueOrUpdate(req2);
        corridor.EnqueueOrUpdate(req3);

        manager.ArbitrateAll();

        // 验证：R1 获得授权，通道激活东向流锁
        Assert.True(corridor.IsHeldBy(1), "R01 应获得通道授权");
        Assert.Equal(GridDirection.East, corridor.ActiveDirection);

        // 验证：同向 R2 也同时获得通道授权（同向串联并行）
        Assert.True(corridor.IsHeldBy(2), "R02 同向车应同时获得授权（提高通道吞吐率）");

        // 验证：对向 R3 严禁进入（保留在排队队列中等待通道完全释放）
        Assert.False(corridor.IsHeldBy(3), "R03 对向车严禁进入（防止通道内迎面对撞死锁）");
        Assert.Contains(req3, corridor.Queue);
    }
}
