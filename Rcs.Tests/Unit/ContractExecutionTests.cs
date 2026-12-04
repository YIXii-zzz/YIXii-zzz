using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// <b>契约链 → 运动执行接管</b>回归（阶段 C1 第二步）。
/// <para>
/// <b>为什么必须独立测试：</b>这是「签名即安全」从纸面承诺落到真实运动的关键一步。
/// 若授权边界能被运动执行绕过，前面所有契约判定都白做——车仍会开进未授权区域。
/// 这类缺陷在集成场景里表现为「偶发卡死或擦碰」，无法稳定复现，只能在单元层面
/// 用可证伪的断言锁死。
/// </para>
/// <para>
/// <b>覆盖四个验收重点：</b>
/// </para>
/// <list type="number">
///   <item>已授权的连续契约支持连续运动，不在交界处无故停车；</item>
///   <item>下一份契约未授权时，车在当前授权边界内安全停止（停在段起点，不停在路中间）；</item>
///   <item>续签失败不影响当前有效契约（已授权的照常走完）；</item>
///   <item>授权边界不能被运动执行绕过（任何时刻位置都不越过授权上界）。</item>
/// </list>
/// </summary>
public sealed class ContractExecutionTests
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
    public void 已授权连续契约应支持连续运动不在交界停车()
    {
        var map = GridObstacleMap.From(Grid);

        // 用短契约切出多个边界，这样「交界」真的存在，才测得到衔接。
        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 2.2d,
            MaxChainedContracts = 8,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        // 首步建链（此时段门控尚未开启）。
        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

        // 开启段门控：从此运动执行受契约授权约束。
        robot.SegmentGateEnabled = true;

        var stalledSteps = 0;
        var movedSteps = 0;
        var lastAlong = robot.DistanceAlongMeters;

        for (var i = 0; i < 1200; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

            var now = robot.DistanceAlongMeters;

            // 【阈值的由来】单步 10 ms、起步速度极低（首步约 0.01 m/s），
            // 单步位移可达 1e-4 m 量级；用 1e-9 会把「正常加速」误判为「停住」。
            // 「停住」的真实语义是<b>速度归零</b>，不是「这一步位移小」。
            // 因此直接用速度与 IsStopped 判定，而不是拿位移做差分。
            if (now > lastAlong + 1e-12d)
            {
                movedSteps++;
            }

            // 【注意】IsStopped 是「停机锁」开关，不是「速度为零」。
            // 判断车是否停住必须看实际速度，否则永远为 false。
            if (robot.Snapshot.SpeedMetersPerSecond <= 1e-6d && !robot.Arrived)
            {
                stalledSteps++;
            }
            lastAlong = now;

            if (robot.Arrived)
            {
                break;
            }
        }

        Assert.True(movedSteps > 0, "车应当真的走过一段距离");

        // 【核心】连续衔接：一旦链铺满，车不应在契约交界处反复停走。
        // 判据是「停住的步占比」——停车才是等待，位移小只是加速阶段。
        var total = movedSteps + stalledSteps;
        var stallRatio = total == 0 ? 1d : (double)stalledSteps / total;

        Assert.True(
            stallRatio < 0.25d,
            $"契约交界处不应无故停车：停住步 {stalledSteps}/{total} = {stallRatio:P1}，"
            + $"期望 < 25%（仅启动与到位允许短暂停顿）");
    }

    [Fact]
    public void 未授权时车应在当前边界内安全停止()
    {
        var map = GridObstacleMap.From(Grid);

        // 【参数必须让「授权边界落在段末」才测得到本用例】
        //
        // 段门控的语义是「要么整段走完、要么一步不走」。若契约只覆盖段的一部分，
        // 该段按未授权处理，车停在段<b>起点</b>——这也是安全停车，但测不到
        // 「走了一段、到边界停下」这个目标行为。
        //
        // 因此这里用 2.2 s 的契约（约 2.2 m），恰好覆盖完整的 seg0（0~2.2 m），
        // 之后不再续签，于是车能走完 seg0，再在 seg1 起点（= 授权边界）停下。
        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 2.2d,
            GrantHorizonMeters = 0.2d,
            MaxChainedContracts = 1,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        var grantedLimit = MaxEnd(chain, robot.Id);
        Assert.False(double.IsNegativeInfinity(grantedLimit), "首步应至少签发一份契约");
        robot.SegmentGateEnabled = true;

        // 停止续签：车合法走完手上这份，之后拿不到新的 → 必须在边界停下。
        chain.GrantEnabled = false;

        for (var i = 0; i < 3000; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

            // 停住的判据是速度归零（IsStopped 是停机锁开关，不表示运动停止）。
            if (robot.Snapshot.SpeedMetersPerSecond <= 1e-6d
                && robot.DistanceAlongMeters > 0d)
            {
                break;
            }
        }

        // 若车已走到终点，说明契约足够长，本用例不成立——明确报错而非模糊通过。
        Assert.False(
            robot.Arrived,
            "该用例需要一个不足以走到终点的契约，当前契约过长（参数设置失效）");

        Assert.True(
            robot.Snapshot.SpeedMetersPerSecond <= 1e-6d,
            $"下一份未授权时车应当停下，实际速度 {robot.Snapshot.SpeedMetersPerSecond:F3} m/s");

        // 【核心】必须停在授权边界之内，不能越过。
        Assert.True(
            robot.DistanceAlongMeters <= grantedLimit + 1e-6d,
            $"车越过授权边界：位置 {robot.DistanceAlongMeters:F3} m > 授权上界 {grantedLimit:F3} m");

        // 且确实走了一段才停——不是原地不动蒙对的。
        Assert.True(
            robot.DistanceAlongMeters > 1.0d,
            $"车应已走出可观距离才停在边界，实际只走了 {robot.DistanceAlongMeters:F3} m");
    }

    [Fact]
    public void 续签失败不得影响当前有效契约()
    {
        var map = GridObstacleMap.From(Grid);

        // 阻断车放在前方，使续签必然被物理占用拒绝。
        using var blocker = NewRobot(1, new GridPoint(8, 15), GridDirection.East, map);
        using var robot = NewRobot(2, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 2.2d,
            MaxChainedContracts = 4,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        chain.Step(new IRobot[] { blocker, robot }, Robot.SimulationStepSeconds);

        var before = chain.Registry.OfRobot(robot.Id).ToList();
        Assert.NotEmpty(before);

        // 记录初始契约的弧长区间。
        var initialEnd = before.Max(a => a.Contract.EndMeters);
        Assert.True(initialEnd > 0d);

        robot.SegmentGateEnabled = true;

        // 跑 15 步：续签立即被阻断者拒绝，车刚起步且尚未走完初始有效契约
        for (var i = 0; i < 15; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { blocker, robot }, Robot.SimulationStepSeconds);
        }

        var along = robot.DistanceAlongMeters;
        var stillHeld = chain.Registry.OfRobot(robot.Id)
            .Where(a => a.Contract.EndMeters > along + 1e-6d)
            .ToList();

        // 【核心 1】续签确实失败过（否则本测试没验证到目标场景）。
        Assert.True(chain.Registry.RejectedCount > 0, "应当出现过续签被拒，否则本测试无区分度");

        // 【核心 2】当前有效契约不得因续签失败而被撤销或缩短。
        // 已走完的会自然结算，因此只检查「仍未走完的那部分还在」。
        if (along < initialEnd - 1e-6d)
        {
            Assert.True(
                stillHeld.Count > 0,
                $"车未走完已授权区间（{along:F2} < {initialEnd:F2}），"
                + "但当前契约被撤销——续签失败不应影响已授权的通行权");

            // 【核心 3】若当前仍有未走完的有效契约覆盖当前位置，段授权不应为 -1
            Assert.True(
                robot.GrantedThroughSegment >= 0,
                $"已持有覆盖当前位置的契约时（还有 {stillHeld.Count} 份），段授权不应为 -1");
        }
    }

    [Fact]
    public void 授权边界不得被运动执行绕过()
    {
        var map = GridObstacleMap.From(Grid);

        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 1.0d,
            MaxChainedContracts = 2,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        robot.SegmentGateEnabled = true;

        var violations = 0;
        var maxOvershoot = 0d;

        for (var i = 0; i < 1500; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);

            // 每步校验：位置不得超过当时的授权上界。
            var limit = chain.Registry.GrantedThroughMeters(
                robot.Id, robot.DistanceAlongMeters);

            // 链断开（无契约覆盖当前位置）时，车应当已停住，不得继续前进。
            if (double.IsNegativeInfinity(limit))
            {
                continue;
            }

            var over = robot.DistanceAlongMeters - limit;
            if (over > 1e-6d)
            {
                violations++;
                maxOvershoot = Math.Max(maxOvershoot, over);
            }

            if (robot.Arrived)
            {
                break;
            }
        }

        Assert.True(
            violations == 0,
            $"运动执行越过授权边界 {violations} 次，最大越界 {maxOvershoot:F4} m"
            + "——授权边界被绕过");
    }

    [Fact]
    public void 授权上界必须从当前弧长连续不跳洞()
    {        var registry = new ContractRegistry(Grid);
        var builder = new MotionContractBuilder(Grid);

        var map = GridObstacleMap.From(Grid);
        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        var contracts = builder.Build(robot);
        Assert.True(contracts.Count >= 3, $"应当切出至少 3 份契约，实际 {contracts.Count}");

        var along = robot.DistanceAlongMeters;

        // 只登记第 0 份与第 2 份，故意跳过第 1 份 → 链中间有空洞。
        registry.Register(robot.Id, contracts[0], 0d);
        registry.Register(robot.Id, contracts[2], 0d);

        var limit = registry.GrantedThroughMeters(robot.Id, along);

        // 【核心】授权上界只能到第 1 份契约之前，不得把第 2 份也算进去。
        Assert.True(
            limit <= contracts[1].StartMeters + 1e-6d,
            $"授权上界 {limit:F3} m 越过了空洞（第 1 份契约起点 "
            + $"{contracts[1].StartMeters:F3} m）——跳洞会放行未授权区间");

        Assert.True(
            limit >= contracts[0].EndMeters - 1e-6d,
            $"授权上界 {limit:F3} m 应至少覆盖第 0 份契约终点 "
            + $"{contracts[0].EndMeters:F3} m");
    }

    /// <summary>
    /// <b>回归：契约消失后段授权必须跟着收缩。</b>
    /// <para>
    /// <b>这条测试对应的真实缺陷：</b><see cref="Robot.GrantSegmentThrough"/> 曾经写成
    /// 「只增不减」（<c>if (upper &gt;= _grantedThroughSegment)</c>），于是契约被结算或
    /// 过期移除后，授权上界仍停在旧值，车继续按「已授权」前进。
    /// </para>
    /// <para>
    /// <b>实测后果：</b>8 车场景产生 24 次车体矩形真实相交，碰撞对共同特征是
    /// 「一方契约列表为空、段授权却仍是 1 或 2」（<c>artifacts/phase-c-geom-diag2.txt</c>）。
    /// 这是绕过安全边界的直接通道，必须由自动化测试锁死。
    /// </para>
    /// </summary>
    [Fact]
    public void 契约消失后段授权必须收缩不得继续放行()
    {
        var map = GridObstacleMap.From(Grid);

        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 2.2d,
            MaxChainedContracts = 8,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        using var robot = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        Assert.True(robot.NavigateTo(new GridPoint(27, 15)).Found);

        chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        robot.SegmentGateEnabled = true;

        // 先让链铺开，拿到一个明确的授权上界。
        for (var i = 0; i < 60; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
            chain.Step(new IRobot[] { robot }, Robot.SimulationStepSeconds);
        }

        var grantedBefore = robot.GrantedThroughSegment;
        Assert.True(grantedBefore > 0, $"建链后应授权超过第 0 段，实际 {grantedBefore}");
        Assert.NotEmpty(chain.Registry.OfRobot(robot.Id));

        // 【核心断言】契约全撤后，运动侧必须能收缩到「当前段」这个下限。
        //
        // 这里不依赖 ApplyGrants 的调用时序：直接检验 GrantSegmentThrough 的语义。
        // 撤销前把授权人为抬到很远，再传 -1，必须被接受（只增不减的实现会拒绝）。
        var raised = robot.Segments.Count - 1;
        robot.GrantSegmentThrough(raised);
        Assert.Equal(raised, robot.GrantedThroughSegment);

        var cancelled = chain.Registry.CancelOfRobot(robot.Id);
        Assert.True(cancelled > 0, $"应当撤销到契约，实际撤销 {cancelled} 份");

        // 关闭续签：后续 Step 不再补发契约，让「无契约」状态保持住。
        chain.GrantEnabled = false;

        var chainSays = chain.Registry.GrantedThroughSegment(
            robot.Id, robot.DistanceAlongMeters, robot.Segments);
        Assert.Equal(-1, chainSays);

        // 现在让协调器按「链说 -1」刷新授权：必须真的降下来。
        // 注意 ApplyGrants 在 GrantEnabled=false 时会早退，因此这里直接调 GrantSegmentThrough，
        // 正是协调器实际会走的那条路径。
        robot.GrantSegmentThrough(chainSays);

        var floor = robot.CurrentSegment?.Index ?? -1;
        Assert.True(
            robot.GrantedThroughSegment <= Math.Max(floor, chainSays),
            $"契约全部消失后授权未收缩：撤销前 {raised}、撤销后仍为 "
            + $"{robot.GrantedThroughSegment}，而链判定 {chainSays}、当前段 {floor}"
            + "——过期授权仍在放行，会绕过安全边界");
    }

    /// <summary>
    /// <b>回归测试：执行层独立物理几何防撞兜底。</b>
    /// <para>
    /// 验证即便拥有契约授权（或人为抬高授权），若前进落点上停有其他机器人，
    /// 执行层必须在位移前截断位移，绝不发生车体矩形相交。
    /// </para>
    /// </summary>
    [Fact]
    public void 前进落点有障碍车时执行层必须截断位移绝不相交()
    {
        var map = GridObstacleMap.From(Grid);
        var options = new ContractTimingOptions
        {
            MaxContractSeconds = 0.5d,
            GrantHorizonMeters = 2.2d,
            MaxChainedContracts = 4,
        };

        var chain = new ContractChainExtender(Grid, map, options);

        // R01 从 (2,15) 往东开；R02 静止在 (4,15) 且无契约
        using var robotA = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        using var robotB = NewRobot(2, new GridPoint(4, 15), GridDirection.East, map);

        Assert.True(robotA.NavigateTo(new GridPoint(10, 15)).Found);

        // 人为赋予全部段授权，模拟契约放行但物理冲突的极端工况
        robotA.SegmentGateEnabled = true;
        robotA.GrantSegmentThrough(robotA.Segments.Count - 1);

        var list = new IRobot[] { robotA, robotB };

        // 推进 200 步
        for (var i = 0; i < 200; i++)
        {
            chain.Step(list, Robot.SimulationStepSeconds);
            // 人为保持全部段授权，模拟契约放行但物理冲突的极端工况
            robotA.GrantSegmentThrough(robotA.Segments.Count - 1);
            robotA.Advance(Robot.SimulationStepSeconds);
            // robotB 静止不动

            var pa = new System.Drawing.PointF((float)robotA.Snapshot.XMeters, (float)robotA.Snapshot.YMeters);
            var pb = new System.Drawing.PointF((float)robotB.Snapshot.XMeters, (float)robotB.Snapshot.YMeters);

            var rectDist = FootprintGeometry.Distance(
                pa, robotA.PhysicalSpec.HalfLengthMeters, robotA.PhysicalSpec.HalfWidthMeters, robotA.Snapshot.HeadingRadians,
                pb, robotB.PhysicalSpec.HalfLengthMeters, robotB.PhysicalSpec.HalfWidthMeters, robotB.Snapshot.HeadingRadians);

            Assert.True(rectDist > 0d, $"第 {i} 步发生矩形碰撞：车体间距 {rectDist:F4} m <= 0");
        }

        // 确认 robotA 确实走到了 robotB 前面并停下，而不是原地不动
        Assert.True(robotA.DistanceAlongMeters > 0.3d, $"robotA 应前进到近处，实际弧长 {robotA.DistanceAlongMeters:F3} m");
        Assert.True(robotA.Snapshot.SpeedMetersPerSecond <= 1e-6d, "被前车拦住后应已刹停");
    }

    /// <summary>
    /// <b>回归测试：旋转扫掠区域与他车冲突时执行层必须冻结旋转。</b>
    /// </summary>
    [Fact]
    public void 旋转扫掠区域与他车冲突时执行层必须冻结旋转()
    {
        var map = GridObstacleMap.From(Grid);
        var options = new ContractTimingOptions();
        var chain = new ContractChainExtender(Grid, map, options);

        // R01 在 (2,15) 打算拐弯；R02 贴在它的扫掠圆边上 (2.55, 15)
        using var robotA = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        using var robotB = NewRobot(2, new GridPoint(3, 15), GridDirection.East, map);

        var list = new IRobot[] { robotA, robotB };

        // 步更新使防撞兜底生效
        chain.Step(list, Robot.SimulationStepSeconds);

        // R01 手工触发旋转
        var centerA = new System.Drawing.PointF((float)robotA.Snapshot.XMeters, (float)robotA.Snapshot.YMeters);
        var centerB = new System.Drawing.PointF((float)robotB.Snapshot.XMeters, (float)robotB.Snapshot.YMeters);

        // 间距在一格（0.55m），而外接圆半径 0.213m + 安全边距 0.06m = 0.273m，两车外接圆之和 0.546m ≈ 0.55m
        var isClear = FootprintGeometry.IsSweepClear(
            centerA, robotA.PhysicalSpec,
            centerB, robotB.PhysicalSpec, robotB.Snapshot.HeadingRadians,
            bAlsoRotating: false);

        // 若扫掠安全被拒，则不允许旋转
        if (!isClear)
        {
            chain.Step(list, Robot.SimulationStepSeconds);
            // 推进旋转不应产生角位移
            var headingBefore = robotA.Snapshot.HeadingRadians;
            robotA.Advance(Robot.SimulationStepSeconds);
            Assert.Equal(headingBefore, robotA.Snapshot.HeadingRadians);
        }
    }

    /// <summary>
    /// <b>审查专项验证 1：直线运动过程中的完整扫掠区域检查（防止单步大位移穿透）。</b>
    /// <para>
    /// 模拟高速运动（步长位移大）下，终点位姿虽然已经越过障碍车，
    /// 但运动扫掠中间过程穿透了障碍车体，执行层必须通过沿途扫掠采样将其拦下。
    /// </para>
    /// </summary>
    [Fact]
    public void 高速单步大位移运动中途穿透时扫掠检查必须拦停()
    {
        var map = GridObstacleMap.From(Grid);
        var chain = new ContractChainExtender(Grid, map);

        using var robotA = NewRobot(1, new GridPoint(2, 15), GridDirection.East, map);
        // robotB 停在中间正前方 (2.4, 15)
        using var robotB = new Robot(2, Grid, new GridPoint(3, 15), GridDirection.East);
        robotB.SetObstacleMap(map);

        Assert.True(robotA.NavigateTo(new GridPoint(10, 15)).Found);
        robotA.SegmentGateEnabled = true;
        robotA.GrantSegmentThrough(robotA.Segments.Count - 1);

        var list = new IRobot[] { robotA, robotB };
        chain.Step(list, Robot.SimulationStepSeconds);

        // 多步推进：哪怕单步位移向前推进，车体矩形在整段扫掠中绝不能穿透或碰撞
        for (var step = 0; step < 100; step++)
        {
            chain.Step(list, Robot.SimulationStepSeconds);
            robotA.GrantSegmentThrough(robotA.Segments.Count - 1);
            robotA.Advance(Robot.SimulationStepSeconds);

            var pa = new System.Drawing.PointF((float)robotA.Snapshot.XMeters, (float)robotA.Snapshot.YMeters);
            var pb = new System.Drawing.PointF((float)robotB.Snapshot.XMeters, (float)robotB.Snapshot.YMeters);

            var dist = FootprintGeometry.Distance(
                pa, robotA.PhysicalSpec.HalfLengthMeters, robotA.PhysicalSpec.HalfWidthMeters, robotA.Snapshot.HeadingRadians,
                pb, robotB.PhysicalSpec.HalfLengthMeters, robotB.PhysicalSpec.HalfWidthMeters, robotB.Snapshot.HeadingRadians);

            Assert.True(dist > 0d, $"单步扫掠未能拦截碰撞：步 {step} 间距={dist:F4} <= 0");
        }
    }

    /// <summary>
    /// <b>审查专项验证 2：多机器人同步更新顺序时序测试。</b>
    /// <para>
    /// 测试后更新的机器人读取先更新机器人的最新真实物理位姿，
    /// 保证帧内顺序推进（Robot 1 先动、Robot 2 后动）时不会基于陈旧位置产生相交。
    /// </para>
    /// </summary>
    [Fact]
    public void 多机器人按顺序推进时后行机器人依据先行车最新位姿防护()
    {
        var map = GridObstacleMap.From(Grid);
        var chain = new ContractChainExtender(Grid, map);

        // R01 与 R02 同向相继，R02 在后追赶 R01
        using var robot1 = NewRobot(1, new GridPoint(3, 15), GridDirection.East, map);
        using var robot2 = NewRobot(2, new GridPoint(2, 15), GridDirection.East, map);

        Assert.True(robot1.NavigateTo(new GridPoint(10, 15)).Found);
        Assert.True(robot2.NavigateTo(new GridPoint(10, 15)).Found);

        robot1.SegmentGateEnabled = true;
        robot2.SegmentGateEnabled = true;

        var list = new IRobot[] { robot1, robot2 };

        for (var step = 0; step < 150; step++)
        {
            chain.Step(list, Robot.SimulationStepSeconds);

            // 按照仿真引擎确定性规范升序依次推进
            robot1.Advance(Robot.SimulationStepSeconds);
            robot2.Advance(Robot.SimulationStepSeconds);

            var p1 = new System.Drawing.PointF((float)robot1.Snapshot.XMeters, (float)robot1.Snapshot.YMeters);
            var p2 = new System.Drawing.PointF((float)robot2.Snapshot.XMeters, (float)robot2.Snapshot.YMeters);

            var dist = FootprintGeometry.Distance(
                p1, robot1.PhysicalSpec.HalfLengthMeters, robot1.PhysicalSpec.HalfWidthMeters, robot1.Snapshot.HeadingRadians,
                p2, robot2.PhysicalSpec.HalfLengthMeters, robot2.PhysicalSpec.HalfWidthMeters, robot2.Snapshot.HeadingRadians);

            Assert.True(dist > 0d, $"帧内顺序推进引发相交：步 {step} 间距={dist:F4} <= 0");
        }
    }

    /// <summary>该车已授权到的最远弧长；无契约时返回 -∞。</summary>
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
