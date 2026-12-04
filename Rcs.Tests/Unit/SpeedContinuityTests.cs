using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;

namespace Rcs.Core.Tests;

/// <summary>
/// 速度曲线连续性回归：<b>交通限速不得让速度跳变</b>。
/// <para>
/// 实测缺陷（2026-11-27 定位）：<c>AdvanceAuto</c> 把协调器给的限速直接赋给速度。
/// 限速是几何制动曲线的离散值（√(2a·d)），一步之隔可能从 1.5 掉到 0，
/// 等效减速度 150 m/s²——正常加速度的 100 倍。用户看到的是
/// 「直行中途猛减速一下，又猛提速」。探针实测：跟车场景最大单步跳变 1.2695 m/s，
/// 12 台漫游 3000 步内有 17 次「一步从 >0.3 m/s 归零」。
/// </para>
/// <para>
/// 修复后：限速只作目标值，实际速度按本车最大常规制动能力（<c>TrafficDeceleration</c>）
/// 逐步逼近；唯一例外是「车体已贴合到安全间隔下限」（<c>MustStopNow</c>），
/// 此刻任何前进都是碰撞，必须立即归零。
/// </para>
/// <para>
/// <b>为什么断言上界是 <c>TrafficDeceleration·dt</c> 而不是 <c>Acceleration·dt</c>：</b>
/// 交通降速允许用到本车最大常规制动能力（与手动制动的减速度同源），
/// 因此合理上界是它而不是加速度。这仍然远小于缺陷时的 1.27。
/// </para>
/// </summary>
public sealed class SpeedContinuityTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    private static Robot NewRobot(int id, GridPoint start, GridDirection heading, GridObstacleMap map)
    {
        var robot = new Robot(id, Grid, start, heading);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();
        return robot;
    }

    /// <summary>单步允许的最大速度变化量（m/s）：本车最大常规制动能力 × 步长，加浮点余量。</summary>
    private static double AllowedJump(Robot robot)
        => Math.Max(robot.Acceleration, robot.ManualDeceleration) * Dt + 1e-6;

    /// <summary>
    /// 前车静止挡在同一走廊，后车接近时必须平滑减速：
    /// 每步速度变化不得超过 <see cref="AllowedJump"/>，且要真的停住。
    /// </summary>
    [Fact]
    public void 跟车减速全程不得出现速度跳变()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 1) { RoamEnabled = false };

        // 前车停在走廊中间当障碍；后车从西端驶向东端，必然进入其预测占用区。
        var leader = NewRobot(1, new GridPoint(20, 15), GridDirection.East, map);
        var follower = NewRobot(2, new GridPoint(5, 15), GridDirection.East, map);
        traffic.Register(leader).RoamEnabled = false;
        traffic.Register(follower).RoamEnabled = false;

        Assert.True(follower.NavigateTo(new GridPoint(28, 15)).Found);
        leader.ResetRoute();

        var allowed = AllowedJump(follower);
        var maxJump = 0d;
        var jumped = 0;
        var reachedTopSpeed = false;
        string? firstViolation = null;

        for (var i = 0; i < 1500; i++)
        {
            var before = follower.Snapshot.SpeedMetersPerSecond;
            traffic.Step(Dt);
            follower.Advance(Dt);
            var after = follower.Snapshot.SpeedMetersPerSecond;

            reachedTopSpeed |= before >= follower.MaxSpeed - 1e-9;

            var dv = Math.Abs(after - before);
            if (dv > allowed)
            {
                jumped++;
                maxJump = Math.Max(maxJump, dv);
                firstViolation ??=
                    $"第 {i} 步 {before:F4} -> {after:F4}（Δ{dv:F4} > 允许 {allowed:F4}），"
                    + $"原因={traffic.Agents.First(a => a.Robot.Id == follower.Id).LastReason ?? "(无)"}";
            }
        }

        // 前置：确实跑到了巡航速度，否则「没加速过当然不会跳」是假绿。
        Assert.True(reachedTopSpeed, "前置：后车应至少达到一次巡航速度");
        Assert.True(jumped == 0, $"减速过程出现 {jumped} 次超限跳变，最大 Δ{maxJump:F4}。首个：{firstViolation}");

        // 还要真的停住：跳变数为 0 但车停不下来同样是缺陷。
        Assert.True(
            follower.Snapshot.SpeedMetersPerSecond < 0.05,
            $"后车应减速停下，实际速度 {follower.Snapshot.SpeedMetersPerSecond:F4}");
    }

    /// <summary>
    /// 多机漫游下的全队断言：任何一台车的任何一步都不得出现「一步内从有速度直接归零」，
    /// 除非当步裁决明确要求立即停车（车体贴合）。
    /// <para>
    /// 只断「归零」而不限所有跳变：多机场景里让行/退让/换路径会带来各种合法速度变化，
    /// 但「从 >0.3 m/s 一个 10 ms 步内归零」在任何物理模型下都不合法。
    /// </para>
    /// </summary>
    [Fact]
    public void 多机漫游不得出现瞬时归零()
    {
        var map = GridObstacleMap.CreateDemo(Grid);
        var spec = RobotPhysicalSpec.ForGrid(Grid);

        // 出生点池：与 UI/性能测试同判据，保证每台车都能原地旋转。
        var policy = new Rcs.Core.Navigation.ClearancePolicy(map, Grid, spec);
        var pool = new List<GridPoint>();
        for (var row = 0; row < Grid.Rows; row++)
        {
            for (var col = 0; col < Grid.Columns; col++)
            {
                var cell = new GridPoint(col, row);
                if (!map.IsBlocked(cell) && policy.CanRotateInPlace(cell))
                {
                    pool.Add(cell);
                }
            }
        }

        const int count = 12;
        Assert.True(pool.Count >= count, $"前置：可通行出生格应不少于 {count}（实际 {pool.Count}）");

        var traffic = new TrafficCoordinator(Grid, map, seed: 77) { RoamEnabled = true };
        var robots = new List<Robot>(count);
        for (var i = 0; i < count; i++)
        {
            var robot = new Robot(i + 1, Grid, pool[i * pool.Count / count], GridDirection.East)
            {
                Pathfinder = OrientedPathfinderAdapter.Create(
                    new OrientedDijkstraPathfinder(), Grid, spec,
                    Robot.DefaultMaxSpeed, Robot.DefaultAcceleration),
            };
            robot.SetObstacleMap(map);
            robots.Add(robot);
            traffic.Register(robot).RoamEnabled = true;
        }

        var violations = 0;
        string? firstViolation = null;

        for (var step = 0; step < 1500; step++)
        {
            var before = robots.ToDictionary(r => r.Id, r => r.Snapshot.SpeedMetersPerSecond);
            traffic.Step(Dt);
            foreach (var robot in robots)
            {
                robot.Advance(Dt);
            }

            foreach (var robot in robots)
            {
                var after = robot.Snapshot.SpeedMetersPerSecond;
                var was = before[robot.Id];
                if (was <= 0.3 || after > 1e-9)
                {
                    continue;
                }

                // 允许立即归零的唯一情形：车体已贴合到安全间隔下限。
                var agent = traffic.Agents.First(a => a.Robot.Id == robot.Id);
                var touching = robots.Any(other =>
                {
                    if (other.Id == robot.Id)
                    {
                        return false;
                    }

                    var sa = robot.Snapshot;
                    var sb = other.Snapshot;
                    var gap = FootprintGeometry.Distance(
                            new System.Drawing.PointF((float)sa.XMeters, (float)sa.YMeters),
                            robot.PhysicalSpec.HalfLengthMeters, robot.PhysicalSpec.HalfWidthMeters,
                            sa.HeadingRadians,
                            new System.Drawing.PointF((float)sb.XMeters, (float)sb.YMeters),
                            other.PhysicalSpec.HalfLengthMeters, other.PhysicalSpec.HalfWidthMeters,
                            sb.HeadingRadians)
                        - robot.PhysicalSpec.SafetyMarginMeters - other.PhysicalSpec.SafetyMarginMeters;
                    return gap <= 0d;
                });

                if (touching)
                {
                    continue;
                }

                violations++;
                firstViolation ??=
                    $"第 {step} 步 R{robot.Id:00} {was:F3} -> 0（车体未贴合），"
                    + $"原因={agent.LastReason ?? "(无)"}";
            }
        }

        Assert.True(violations == 0, $"出现 {violations} 次瞬时归零。首个：{firstViolation}");
    }
}
