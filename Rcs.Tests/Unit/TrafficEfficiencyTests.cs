using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;
using Rcs.Core.Traffic;
using Xunit;

namespace Rcs.Core.Tests;

/// <summary>
/// <b>路口路权与「三格预约制度」的效率回归。</b>
/// <para>
/// 这组测试针对两类实测缺陷，且都按「可证伪」的方式断言：
/// </para>
/// <list type="number">
///   <item><b>路口胜出方不得减速</b>：旧实现即使判了 isCrossing &amp;&amp; !isYielder，
///         仍会走「预测占用 / 时间窗」的限速路径，于是理论上「直接通过」的车
///         实际也在路口前掉速。真正的不减速只能是 cap 保持无穷大、全程贴着 MaxSpeed。</item>
///   <item><b>远方来车不得触发减速</b>：冲突判据扫整个 3.0 s 时域（≈8 格），
///         六七格外的车也会导致限速与重规划。改用「三格预约」后，只有眼前
///         <see cref="ReservationLookaheadCells"/> 格内的冲突才允许改变本步速度。</item>
/// </list>
/// </summary>
public sealed class TrafficEfficiencyTests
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

    /// <summary>
    /// 十字路口：胜出方必须在整个通行过程中保持接近最高速，绝不能「减速通过」。
    /// <para>
    /// <b>为什么用「最低速度」而不是「停车步数」：</b>停车步数只能抓到速度归零，
    /// 抓不到「1.5 → 0.6 → 1.5」这种减速再加速——而那正是用户肉眼看到的
    /// 「明明可以让却刹车」的现象。取全程速度最小值才能证伪它。
    /// </para>
    /// </summary>
    [Fact]
    public void 十字路口胜出方应全程保持高速通过_不得减速()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 10);

        var r1 = NewRobot(1, new GridPoint(10, 15), GridDirection.East, map);
        var r2 = NewRobot(2, new GridPoint(15, 11), GridDirection.South, map);
        var a1 = traffic.Register(r1);
        var a2 = traffic.Register(r2);
        a1.RoamEnabled = false;
        a2.RoamEnabled = false;
        traffic.RoamEnabled = false;

        Assert.True(r1.NavigateTo(new GridPoint(20, 15)).Found);
        Assert.True(r2.NavigateTo(new GridPoint(15, 20)).Found);
        a1.Goal = new GridPoint(20, 15);
        a2.Goal = new GridPoint(15, 20);

        // 记录两车在「已离开起点、尚未接近终点」区间内的最低速度。
        //
        // 【为什么必须排除接近终点的区间】到达终点时机器人本就会按制动曲线减速到 0，
        // 那是最正常的停车，与被测的「路口冲突减速」无关。早先没排除，
        // 结果把正常到站减速也算成缺陷，报出 0.015 / 0.160 的假失败。
        var r1MinSpeed = double.MaxValue;
        var r2MinSpeed = double.MaxValue;
        var r1Arrived = false;
        var r2Arrived = false;

        var steps = (int)(60d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            r1.Advance(Dt);
            r2.Advance(Dt);

            // 只统计巡航区间：起点加速段与终点制动段都不算「被路口限速」。
            var r1Cruising = !r1.Arrived
                && r1.DistanceAlongMeters > Grid.CellMeters
                && r1.RemainingRouteMeters > Grid.CellMeters * 2;
            if (r1Cruising && r1.CurrentSpeed > 0)
            {
                r1MinSpeed = Math.Min(r1MinSpeed, r1.CurrentSpeed);
            }

            var r2Cruising = !r2.Arrived
                && r2.DistanceAlongMeters > Grid.CellMeters
                && r2.RemainingRouteMeters > Grid.CellMeters * 2;
            if (r2Cruising && r2.CurrentSpeed > 0)
            {
                r2MinSpeed = Math.Min(r2MinSpeed, r2.CurrentSpeed);
            }

            r1Arrived |= r1.Arrived;
            r2Arrived |= r2.Arrived;
            if (r1Arrived && r2Arrived)
            {
                break;
            }
        }

        Assert.True(r1Arrived && r2Arrived, "两车都应到达目标");

        // 必有且仅有一方「几乎不减速」通过；另一方可以慢（它负责让行）。
        var r1Cruised = r1MinSpeed >= r1.MaxSpeed * 0.85d;
        var r2Cruised = r2MinSpeed >= r2.MaxSpeed * 0.85d;

        Assert.True(
            r1Cruised || r2Cruised,
            $"路口必须有一方不减速通过：R01 最低速={r1MinSpeed:F3}，R02 最低速={r2MinSpeed:F3}，"
            + $"MaxSpeed={r1.MaxSpeed:F3}");

        // 同一时刻不能双方都保持高速（那就说明路口冲突根本没被识别，是漏判而非优化）。
        Assert.False(
            r1Cruised && r2Cruised,
            $"两车同时在路口保持高速说明冲突未被识别：R01={r1MinSpeed:F3}，R02={r2MinSpeed:F3}");

        r1.Dispose();
        r2.Dispose();
    }

    /// <summary>
    /// 同向行驶、相距很远（≥6 格）的两车不得互相触发减速或重规划。
    /// <para>
    /// <b>这正是用户肉眼的判断：</b>「看着还有六七格，一定能相安无事通过」。
    /// 旧实现把整个 3 s 预测时域（≈8 格）都当成决策依据，于是远处来车也写 reason、
    /// 累积 WaitSteps，最后莫名其妙地重规划。三格预约制度后，这种远距冲突不应改变速度。
    /// </para>
    /// <para>
    /// <b>为什么用「对方起点 ≥6 格」：</b>6 格 = 3.3 m，超出三格预约视野一倍，
    /// 但仍落在旧的 8 格预测域内——正好卡在「旧实现会管、新实现不该管」的区间。
    /// </para>
    /// </summary>
    [Fact]
    public void 同向相距六格以上的后车不得触发前车减速()
    {
        var map = GridObstacleMap.From(Grid);
        var traffic = new TrafficCoordinator(Grid, map, seed: 11);

        // 同向同车道，前车在 6 格之外，后车紧跟。两车都往东走。
        var front = NewRobot(1, new GridPoint(18, 15), GridDirection.East, map);
        var back = NewRobot(2, new GridPoint(12, 15), GridDirection.East, map);
        var af = traffic.Register(front);
        var ab = traffic.Register(back);
        af.RoamEnabled = false;
        ab.RoamEnabled = false;
        traffic.RoamEnabled = false;

        Assert.True(front.NavigateTo(new GridPoint(30, 15)).Found);
        Assert.True(back.NavigateTo(new GridPoint(30, 15)).Found);
        af.Goal = new GridPoint(30, 15);
        ab.Goal = new GridPoint(30, 15);

        // 先让两车都加速到巡航（约 1 s），再观察是否被无端限速。
        // 【为什么必须跳过起步段】起步阶段速度从 0 爬升，最低速必然很低——
        // 用它做断言会恒失败，且与被测行为无关（实测该误设计报出 0.915 vs 1.125 的假失败）。
        for (var i = 0; i < (int)(1.0d / Dt); i++)
        {
            traffic.Step(Dt);
            front.Advance(Dt);
            back.Advance(Dt);
        }

        var backMinSpeed = double.MaxValue;
        string? backBlockingReason = null;
        var replansAfterCruise = 0;

        // 继续跑 2 s：两车同速巡航，间距保持 ~6 格（同向不会缩短，因前车也在全速）。
        var steps = (int)(2.0d / Dt);
        for (var i = 0; i < steps; i++)
        {
            traffic.Step(Dt);
            front.Advance(Dt);
            back.Advance(Dt);

            // 只有在「已经被正确加速到巡航」之后才取样，排除加速段。
            if (back.CurrentSpeed > 0 && back.DistanceAlongMeters > Grid.CellMeters * 2)
            {
                backMinSpeed = Math.Min(backMinSpeed, back.CurrentSpeed);
                if (ab.LastReason is { Length: > 0 })
                {
                    backBlockingReason ??= ab.LastReason;
                }
            }

            replansAfterCruise += ab.ConsecutiveReplans;
        }

        var maxSpeed = back.MaxSpeed;
        var gapCells = (front.Snapshot.XMeters - back.Snapshot.XMeters) / Grid.CellMeters;

        // 核心断言：6 格外的同向前车不得让后车减速。
        Assert.True(
            backMinSpeed >= maxSpeed * 0.85d,
            $"后车被 {gapCells:F1} 格外的前车无故限速：最低速={backMinSpeed:F3}，"
            + $"期望≥{maxSpeed * 0.85d:F3}；限速原因={backBlockingReason ?? "(无记录)"}");

        // 也不应因此进入重规划。
        Assert.Equal(0, replansAfterCruise);

        front.Dispose();
        back.Dispose();
    }
}
