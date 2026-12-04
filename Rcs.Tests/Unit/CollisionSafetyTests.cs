using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Input;
using Rcs.Core.Motion;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 碰撞检测与安全制动的验证（本次安全升级的三条核心要求）。
/// <para>
/// <b>要求一：机器人是有长宽朝向的矩形，不是点。</b>格心空闲不代表车身安全——
/// 跨格或转向时车身会伸入邻格，必须按真实占地范围判碰撞，且把安全距离纳入检测。
/// </para>
/// <para>
/// <b>要求二：完整停车距离 = 延迟距离 + 减速距离 + 安全余量。</b>
/// 机器人有惯性，发现障碍到制动生效有延迟，延迟期间仍前进；
/// 不能等接触才制动，要提前限速。障碍膨胀是与之配套的规划策略。
/// </para>
/// <para>
/// <b>要求三：堵死即完全禁行。</b>顶到障碍后持续按键不得反复前冲蠕动；
/// 松键滑行若常规减速刹不住，必须紧急制动，绝不撞上才停。
/// </para>
/// </summary>
public sealed class CollisionSafetyTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static readonly RobotPhysicalSpec Spec = RobotPhysicalSpec.ForGrid(Grid);

    private const double Dt = Robot.SimulationStepSeconds;

    // ───────────────────── 要求一：矩形车身碰撞 ─────────────────────

    /// <summary>
    /// 格心空闲、但车身伸入障碍格时，必须判定为碰撞。
    /// <para>
    /// 仿真车体按格距缩放（半车长 0.168 m），停在格心时车身完整待在本格内，
    /// 不会伸入邻格——所以「车心在格心」本身不构成碰撞。要触发碰撞，必须把车心
    /// 移到<b>跨格途中</b>：车头越过本格边界、伸进前方障碍格。这正是真实风险场景：
    /// 机器人移动中车身探入邻格，而「中心格空闲」的旧判据完全发现不了。
    /// </para>
    /// </summary>
    [Fact]
    public void 格心空闲但车身伸入障碍格应判碰撞()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        var start = new GridPoint(5, 5);
        var ahead = new GridPoint(6, 5); // 正东相邻格设为障碍
        map.SetBlocked(ahead);

        var detector = new FootprintCollisionDetector(Grid, Spec, map);
        var center = GridCellGeometry.CenterOf(start, Grid.CellMeters);

        // 车心仍在 (5,5) 格内（该格空闲），但向东移到车头探入 (6,5) 障碍格。
        // 本格右边界 x = 6 × 0.55 = 3.3；车头 = 车心 + 半车长。
        // 令车头越过右边界 0.05 m → 车心 = 3.3 + 0.05 − 半车长。
        var cellRight = (start.Column + 1) * Grid.CellMeters;
        var x = cellRight + 0.05 - Spec.HalfLengthMeters;

        Assert.False(map.IsBlocked(start)); // 中心格仍空闲
        Assert.True(x < cellRight); // 车心确实在本格内
        var probe = detector.Probe(x, center.Y, GridDirection.East.HeadingRadians());

        Assert.True(probe.Collides, "中心格空闲但车头已探入障碍格，必须判碰撞");
    }

    /// <summary>
    /// 车身完全在空闲区域内、且离障碍足够远时，应判安全。
    /// </summary>
    [Fact]
    public void 车身远离障碍应判安全()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        // 障碍放在远处，车心周围一圈全空。
        map.SetBlocked(new GridPoint(20, 20));

        var detector = new FootprintCollisionDetector(Grid, Spec, map);
        var center = GridCellGeometry.CenterOf(new GridPoint(5, 5), Grid.CellMeters);

        var probe = detector.Probe(center.X, center.Y, GridDirection.East.HeadingRadians());

        Assert.False(probe.Collides);
        Assert.True(probe.ClearanceMeters > Spec.SafetyMarginMeters);
    }

    /// <summary>
    /// 安全距离纳入检测：车身离障碍还有「安全边距」时就应判不安全，而不是等接触。
    /// <para>
    /// 把车心放在「车头距障碍恰好 = 安全边距」的位置，此时几何距离 = 边距，
    /// 按「距离 ≤ 边距即不安全」的判据应判碰撞。这验证检测提前于接触。
    /// </para>
    /// </summary>
    [Fact]
    public void 车身距障碍等于安全边距时应判不安全()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        var obstacle = new GridPoint(10, 5);
        map.SetBlocked(obstacle);

        var detector = new FootprintCollisionDetector(Grid, Spec, map);

        // 障碍左边界 x = 10 × 0.55 = 5.5。车头 = 车心 + 半车长。
        // 令车头距障碍略小于安全边距（再靠近 1 mm）→ 车心 = 5.5 − 半车长 − 边距 + 0.001。
        // 用「略小于」而非「恰好等于」：检测器内部用 float 坐标，恰好等于边距时
        // 浮点残差可能让算出的距离比边距大几e-7，落在判据外侧。略靠近一点稳健触发。
        var obstacleLeft = obstacle.Column * Grid.CellMeters;
        var x = obstacleLeft - Spec.HalfLengthMeters - Spec.SafetyMarginMeters + 0.001;
        var y = GridCellGeometry.CenterOf(obstacle, Grid.CellMeters).Y;

        var probe = detector.Probe(x, y, GridDirection.East.HeadingRadians());

        // 几何距离略小于边距，判据是 ≤，所以应判不安全（提前于接触）。
        Assert.True(probe.Collides, "距离小于安全边距就应判不安全，不能等接触");
        Assert.True(probe.ClearanceMeters < Spec.SafetyMarginMeters);
    }

    /// <summary>
    /// 墙体与障碍同等对待：车身贴近地图边界时也应判不安全。
    /// <para>
    /// 停在格心时车身离墙还有 0.107 m（&gt; 边距），是安全的；
    /// 把车心向东移到车头距墙恰好 = 边距，就应判不安全。
    /// </para>
    /// </summary>
    [Fact]
    public void 车身贴近墙体应判不安全()
    {
        var detector = new FootprintCollisionDetector(Grid, Spec, map: null);

        var wallX = Grid.Columns * Grid.CellMeters;
        var y = GridCellGeometry.CenterOf(new GridPoint(Grid.Columns - 1, 5), Grid.CellMeters).Y;

        // 车头距墙略小于边距（再靠近 1 mm）→ 车心 = 墙 − 半车长 − 边距 + 0.001。
        var x = wallX - Spec.HalfLengthMeters - Spec.SafetyMarginMeters + 0.001;
        var probe = detector.Probe(x, y, GridDirection.East.HeadingRadians());

        Assert.True(probe.Collides, "车头距墙小于安全边距就应判不安全");
    }

    // ───────────────────── 要求二：障碍膨胀 ─────────────────────

    /// <summary>
    /// 膨胀 1 圈后，障碍的正交与对角邻格都应被标记。
    /// </summary>
    [Fact]
    public void 膨胀一圈应覆盖八邻域()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        map.SetBlocked(new GridPoint(10, 10));

        var dilated = map.Dilated(1);

        // 原障碍仍在。
        Assert.True(dilated.IsBlocked(new GridPoint(10, 10)));

        // 八邻域全部被标记。
        for (var dr = -1; dr <= 1; dr++)
        {
            for (var dc = -1; dc <= 1; dc++)
            {
                Assert.True(
                    dilated.IsBlocked(new GridPoint(10 + dc, 10 + dr)),
                    $"邻格 ({10 + dc},{10 + dr}) 应被膨胀标记");
            }
        }

        // 两圈外不受影响。
        Assert.False(dilated.IsBlocked(new GridPoint(12, 10)));
    }

    /// <summary>
    /// 膨胀返回新图，原始地图不被改动（渲染层要画真实货架）。
    /// </summary>
    [Fact]
    public void 膨胀不应改动原始地图()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        map.SetBlocked(new GridPoint(10, 10));
        var before = map.BlockedCount;

        var dilated = map.Dilated(1);

        Assert.Equal(before, map.BlockedCount);
        Assert.False(map.IsBlocked(new GridPoint(11, 10)));
        Assert.True(dilated.BlockedCount > before);
    }

    /// <summary>
    /// 膨胀 0 圈等于原样复制。
    /// </summary>
    [Fact]
    public void 膨胀零圈应原样复制()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        var copy = map.Dilated(0);

        Assert.Equal(map.BlockedCount, copy.BlockedCount);
    }

    // ───────────────────── 要求二：完整停车距离 ─────────────────────

    /// <summary>
    /// 完整停车距离 = 延迟距离 v·t + 减速距离 v²/(2a)。
    /// </summary>
    [Fact]
    public void 完整停车距离应含延迟项()
    {
        var controller = new SafetyController(Grid, Spec, map: null)
        {
            ReactionDelaySeconds = 0.1d,
        };

        const double v = 1.5;
        const double a = 1.0;

        var stopping = controller.StoppingDistance(v, a);
        var expected = (v * 0.1d) + ((v * v) / (2d * a));

        Assert.Equal(expected, stopping, 9);

        // 必须严格大于纯减速距离（延迟项为正）。
        Assert.True(stopping > (v * v) / (2d * a));
    }

    /// <summary>
    /// 含延迟的离散限速：反解出的速度，其完整停车距离恰好 ≤ 剩余距离。
    /// <para>
    /// 这是限速公式的自洽性验证：用公式算出 v，再代回停车距离公式，
    /// 结果不应超过给定的剩余距离（含离散修正）。
    /// </para>
    /// </summary>
    [Theory]
    [InlineData(0.5, 1.0, 0.01, 0.01)]
    [InlineData(2.0, 1.0, 0.01, 0.05)]
    [InlineData(5.0, 2.0, 0.01, 0.1)]
    public void 离散限速反解应自洽(double distance, double decel, double dt, double delay)
    {
        var v = SafetyController.DelayAwareDiscreteSafeSpeed(distance, decel, dt, delay);

        // 离散完整停车距离 = v·delay + v²/(2d) + v·dt/2。
        var stopping = (v * delay) + ((v * v) / (2d * decel)) + (v * dt / 2d);

        Assert.True(
            stopping <= distance + 1e-9,
            $"反解速度 {v:F4} 的停车距离 {stopping:F4} 超过剩余 {distance:F4}");
    }

    // ───────────────────── 要求三：堵死禁行 + 紧急制动 ─────────────────────

    /// <summary>
    /// 顶到障碍后持续按住前进键，车必须完全静止，不得反复前冲蠕动。
    /// </summary>
    [Fact]
    public void 堵死后持续按键不得蠕动()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        // 车朝东，正前方两格处设障碍，让它先加速再顶上去。
        map.SetBlocked(new GridPoint(8, 15));

        using var robot = new Robot(1, Grid, new GridPoint(5, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);

        // 跑到顶住障碍。
        for (var i = 0; i < 1000; i++)
        {
            robot.Advance(Dt);
        }

        var stopX = robot.Snapshot.XMeters;
        Assert.Equal(0d, robot.Snapshot.SpeedMetersPerSecond);

        // 持续按住再跑 3 秒：位置必须纹丝不动。
        var moved = 0;
        for (var i = 0; i < 300; i++)
        {
            robot.Advance(Dt);
            if (Math.Abs(robot.Snapshot.XMeters - stopX) > 1e-6)
            {
                moved++;
            }
        }

        Assert.Equal(0, moved);

        // 车头与障碍之间必须保持安全边距。
        var obstacleLeft = 8 * Grid.CellMeters;
        var noseX = robot.Snapshot.XMeters + robot.PhysicalSpec.HalfLengthMeters;
        Assert.True(obstacleLeft - noseX >= Spec.SafetyMarginMeters - 1e-3);
    }

    /// <summary>
    /// 高速松键且常规减速刹不住时，必须紧急制动，且单步减速度物理合理（非瞬移归零）。
    /// <para>
    /// 构造：先把加速度调高让车跑到高速，再骤降加速度使常规停车距离暴涨，
    /// 松键后车应在停止线内平滑刹停，最大单步减速度等于按物理反解的紧急值，
    /// 而不是几百 m/s² 的跳变。
    /// </para>
    /// </summary>
    [Fact]
    public void 高速松键刹不住时应平滑紧急制动()
    {
        using var robot = new Robot(2, Grid, new GridPoint(2, 15), GridDirection.East);
        robot.MaxSpeed = 5.0;
        robot.Acceleration = 1.0;
        robot.Press(DriveCommand.Forward);

        // 加速到接近巡航。
        for (var i = 0; i < 450; i++)
        {
            robot.Advance(Dt);
        }

        Assert.True(robot.Snapshot.SpeedMetersPerSecond > 3.0);

        // 松键并骤降加速度：常规停车距离 v²/(2·0.1) 变得巨大，必须急停。
        robot.Release(DriveCommand.Forward);
        robot.Acceleration = 0.1;

        var maxDecel = 0d;
        var prevV = robot.Snapshot.SpeedMetersPerSecond;
        var guard = 0;
        while (robot.IsMoving && guard++ < 5000)
        {
            robot.Advance(Dt);
            var v = robot.Snapshot.SpeedMetersPerSecond;
            maxDecel = Math.Max(maxDecel, (prevV - v) / Dt);
            prevV = v;
        }

        Assert.True(robot.Snapshot.SpeedMetersPerSecond < 1e-6, "应已停稳");

        // 【核心断言：单步减速度不得超过紧急减速度上限】
        //
        // 紧急制动可以放大减速度，但必须被一个绝对的物理上限封顶（默认 10 m/s²）。
        // 若超过上限，说明减速度随剩余净空→0 而爆炸，最后靠位移夹断瞬移归零——
        // 那不是制动，是撞停。上限留 1.5 倍裕量容忍离散积分的单步残差。
        var cap = new SafetyController(Grid, Spec, map: null).EmergencyDecelerationCap;
        Assert.True(
            maxDecel <= cap * 1.5d,
            $"最大单步减速度 {maxDecel:F1} m/s² 超过紧急上限 {cap:F1} 的 1.5 倍，"
            + "说明减速度爆炸、靠位移夹断瞬移归零而非真实制动");

        // 减速度确实被放大过（体现「紧急」）：应明显大于骤降后的常规值 0.1。
        Assert.True(maxDecel > 0.5d, $"最大减速度 {maxDecel:F2} 未放大，紧急制动未生效");

        // 车头不得越过右墙。
        var noseX = robot.Snapshot.XMeters + robot.PhysicalSpec.HalfLengthMeters;
        Assert.True(noseX <= Grid.Columns * Grid.CellMeters + 1e-6);
    }

    /// <summary>
    /// 键盘控制下机器人不得穿过障碍格（改造前的核心缺陷）。
    /// </summary>
    [Fact]
    public void 键盘前进不得穿过障碍()
    {
        var map = new GridObstacleMap(Grid.Columns, Grid.Rows);
        // 正东一整列障碍墙，车不可能穿过去。
        for (var row = 0; row < Grid.Rows; row++)
        {
            map.SetBlocked(new GridPoint(10, row));
        }

        using var robot = new Robot(3, Grid, new GridPoint(5, 15), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Press(DriveCommand.Forward);

        for (var i = 0; i < 2000; i++)
        {
            robot.Advance(Dt);

            // 任何时刻车身都不得与障碍相交。
            var probe = new FootprintCollisionDetector(Grid, Spec, map)
                .Probe(robot.Snapshot.XMeters, robot.Snapshot.YMeters, robot.Snapshot.HeadingRadians);

            // 允许「恰好停在停止线」的临界（距离 = 边距），但不得真正相交（距离 < 边距 且已压入）。
            var noseX = robot.Snapshot.XMeters + robot.PhysicalSpec.HalfLengthMeters;
            Assert.True(
                noseX <= 10 * Grid.CellMeters - Spec.SafetyMarginMeters + 1e-3,
                $"第 {i} 帧车头 {noseX:F4} 越过停止线，穿入了障碍");
        }
    }
}
