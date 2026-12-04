using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 自动巡航的<b>起步对齐</b>验证：车头朝向与路径第一段不一致时，必须先原地转过去再起步。
/// <para>
/// <b>为什么专门为这件事开一组测试？</b>因为它是补反向验证时发现的一个真实漏洞：
/// 我把修复代码注释掉、重跑全部 171 条测试，<b>竟然全绿</b>——
/// 说明这处修复当时零覆盖。而它造成的偏差是实打实的：
/// 朝南起步、路径第一段向东时，寻路预估"转 2 次"，机器人实际只转 1 次，
/// 实测耗时 25.05 s vs 预估 27.27 s。
/// </para>
/// <para>
/// 这类缺陷的隐蔽之处在于：机器人<b>仍然会到达终点</b>，路径也合法，
/// 只是"朝南却直接朝东开走"——违反物理，且白拿了不该省的时间。
/// 所有"能到达""路径不穿障碍"的断言都抓不到它。
/// </para>
/// </summary>
public sealed class StartAlignmentTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static readonly GridObstacleMap Map = GridObstacleMap.CreateDemo(Grid);

    /// <summary>默认出发格：左下角 (0, Rows-1)。</summary>
    private static readonly GridPoint Origin = new(0, GridDefinition.Default.Rows - 1);

    private static Robot NewRobot(GridDirection heading)
    {
        var robot = new Robot(1, Grid, Origin, heading);
        robot.SetObstacleMap(Map);
        return robot;
    }

    /// <summary>以固定步长推进直到到达或超时，返回耗时秒数。</summary>
    private static double RunToArrival(Robot robot, double limitSeconds = 600d)
    {
        const double dt = 0.01;
        var elapsed = 0d;

        while (!robot.Arrived && elapsed < limitSeconds)
        {
            robot.Advance(dt);
            elapsed += dt;
        }

        return elapsed;
    }

    /// <summary>
    /// 朝向与第一段方向不一致时，必须先转再走，且总转向次数与寻路预估一致。
    /// <para>
    /// 起点在左下角、目标在右上角时，最优路径第一段总是向东。
    /// 因此朝东起步不需转，朝南起步必须转一次——后者正是曾经被跳过的那一次。
    /// </para>
    /// </summary>
    [Theory]
    [InlineData(GridDirection.East, 1)]
    [InlineData(GridDirection.South, 2)]
    public void 实际转向次数必须与寻路预估一致(GridDirection heading, int expectedTurns)
    {
        using var robot = NewRobot(heading);
        robot.Pathfinder = OrientedPathfinderAdapter.Create(
            new OrientedAStarPathfinder(), Grid, robot.PhysicalSpec, robot.MaxSpeed, robot.Acceleration);

        var planned = robot.NavigateTo(new GridPoint(Grid.Columns - 1, 0));
        Assert.True(planned.Found);

        // 数真实旋转次数：IsRotating 由 false 变 true 记一次。
        const double dt = 0.01;
        var elapsed = 0d;
        var rotations = 0;
        var wasRotating = false;

        while (!robot.Arrived && elapsed < 600d)
        {
            robot.Advance(dt);
            elapsed += dt;

            if (robot.IsRotating && !wasRotating)
            {
                rotations++;
            }

            wasRotating = robot.IsRotating;
        }

        Assert.True(robot.Arrived, "应到达目标");
        Assert.Equal(expectedTurns, rotations);
        Assert.Equal(planned.TurnCount, rotations);
    }

    /// <summary>
    /// 起步朝向不利时，实际耗时必须真的更长（而不是被跳过转向而"免费"）。
    /// <para>
    /// 这条是上面那条的"时间维度"版本，防的是同一类缺陷的另一种表现：
    /// 若起步对齐被跳过，车会瞬间转向，两种朝向的耗时就会几乎相同。
    /// </para>
    /// <para>
    /// <b>为什么门槛不能写死具体秒数？</b>
    /// 我最初按"旋转 1.5 + 重新加速 1.5 = 3.0"写了 <c>&gt; 2.5</c>，实测只有 <b>1.43 s</b>。
    /// 核查后确认这不是缺陷，而是模型里一笔已知偏差的精确体现：
    /// </para>
    /// <list type="bullet">
    ///   <item>模型<b>不</b>收取"路径起点从静止起步"的加速开销（只在转弯后收）；</item>
    ///   <item>但现实里朝东起步<b>也</b>要付这笔钱，于是两侧各付一次、相互抵消；</item>
    ///   <item>于是真实差值只剩纯旋转时间，而模型报 3.0 s。</item>
    /// </list>
    /// <para>
    /// 后来为改善交互观感把角速度调到 540°/s，一次旋转只要约 0.53 s，
    /// 任何写死的秒数门槛都会立刻失效。因此这里改为从
    /// <see cref="RobotPhysicalSpec.RotationTimeSeconds"/> 派生阈值——
    /// 断言的是"多一次转弯就必然多花一次旋转时间"这个**关系**，它与参数无关。
    /// </para>
    /// </summary>
    [Fact]
    public void 起步朝向不利时实际耗时必须显著更长()
    {
        var goal = new GridPoint(Grid.Columns - 1, 0);

        double TimeFor(GridDirection heading)
        {
            using var robot = NewRobot(heading);
            robot.Pathfinder = OrientedPathfinderAdapter.Create(
                new OrientedAStarPathfinder(), Grid, robot.PhysicalSpec, robot.MaxSpeed, robot.Acceleration);

            Assert.True(robot.NavigateTo(goal).Found);
            return RunToArrival(robot);
        }

        var favorable = TimeFor(GridDirection.East);    // 第一段就是向东，无需起步转向
        var unfavorable = TimeFor(GridDirection.South); // 需先转 90°

        // 门槛必须从**当前**旋转参数派生，不能写死。
        //
        // 我曾写死 1.2 s（那是 ω=90°/s 时的旋转耗时），角速度调到 540°/s 后
        // 一次旋转只剩约 0.53 s，断言立刻假失败。而“多一次转弯就必然多花
        // 一次旋转的时间”这个**关系**与参数无关，所以要断言关系而不是数字。
        var spec = RobotPhysicalSpec.ForGrid(Grid);
        var oneRotation = spec.RotationTimeSeconds(Math.PI / 2);

        // 打 7 折容忍离散积分：实测旋转比解析解略快（末帧截断）。
        var threshold = oneRotation * 0.7d;

        Assert.True(
            unfavorable > favorable + threshold,
            $"朝南 {unfavorable:F2}s 应比朝东 {favorable:F2}s 至少多 {threshold:F2}s（一次旋转），"
            + $"实差 {unfavorable - favorable:F2}s");
    }

    /// <summary>
    /// 起步对齐必须真的产生转向动作，而不是"瞬移式"改朝向。
    /// <para>
    /// 检查 t=0 之后的第一帧就进入旋转阶段。若这一步被跳过，
    /// <c>IsRotating</c> 会一直为 false，而 <c>HeadingRadians</c> 却被
    /// <c>PoseAt</c> 瞬间吸附到线段方向——那正是修复前的行为。
    /// </para>
    /// </summary>
    [Fact]
    public void 起步对齐必须在第一帧就进入旋转阶段()
    {
        using var robot = NewRobot(GridDirection.South);
        robot.Pathfinder = OrientedPathfinderAdapter.Create(
            new OrientedAStarPathfinder(), Grid, robot.PhysicalSpec, robot.MaxSpeed, robot.Acceleration);

        Assert.True(robot.NavigateTo(new GridPoint(Grid.Columns - 1, 0)).Found);

        // 规划完成后、推进之前，就应处于旋转态。
        Assert.True(robot.IsRotating, "规划完成时应已进入起步对齐旋转");
        Assert.Equal(CruisePhase.Rotating, robot.Phase);

        // 推进一帧后仍在旋转，且位置基本没动（原地转，不是边转边走）。
        var x0 = robot.Snapshot.XMeters;
        var y0 = robot.Snapshot.YMeters;
        robot.Advance(0.01);

        Assert.True(robot.IsRotating);
        Assert.Equal(x0, robot.Snapshot.XMeters, 6);
        Assert.Equal(y0, robot.Snapshot.YMeters, 6);
    }

    /// <summary>
    /// 朝向本就正确时不得凭空多出一次旋转：那会让每次直路出发都白花 3 秒。
    /// </summary>
    [Fact]
    public void 朝向正确时不得产生多余的起步旋转()
    {
        using var robot = NewRobot(GridDirection.East);
        robot.Pathfinder = new AStarPathfinder(); // 几何寻路：第一段必然向东

        Assert.True(robot.NavigateTo(new GridPoint(Grid.Columns - 1, Grid.Rows - 1)).Found);

        Assert.False(robot.IsRotating, "朝东起步、首段向东，不该有起步旋转");
        Assert.Equal(CruisePhase.Driving, robot.Phase);
    }

    /// <summary>
    /// 起步对齐必须让朝向最终精确落在网格方向上，不能留浮点残余。
    /// </summary>
    [Fact]
    public void 起步对齐后朝向应精确对齐到网格方向()
    {
        using var robot = NewRobot(GridDirection.South);
        robot.Pathfinder = OrientedPathfinderAdapter.Create(
            new OrientedAStarPathfinder(), Grid, robot.PhysicalSpec, robot.MaxSpeed, robot.Acceleration);

        Assert.True(robot.NavigateTo(new GridPoint(Grid.Columns - 1, 0)).Found);
        RunToArrival(robot);

        Assert.True(robot.Arrived);

        // 终点朝向应是某个 90° 的整数倍（东/北/西/南）。
        var quarter = robot.Snapshot.HeadingRadians / (Math.PI / 2);
        Assert.Equal(Math.Round(quarter), quarter, 9);
    }
}
