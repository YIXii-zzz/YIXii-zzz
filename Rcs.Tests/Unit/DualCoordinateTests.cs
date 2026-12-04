using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 双轨坐标的验证：同一台机器人同时用「格」与「米」两种方式描述自己。
/// <para>
/// <b>为什么必须测这个？</b>物理化之后，系统里同时存在两套坐标：
/// </para>
/// <list type="bullet">
///   <item><b>格</b>（离散）——寻路算法的输入输出，只有 30×30 个可能值；</item>
///   <item><b>米</b>（连续）——机器人真实位置，可以是任意实数。</item>
/// </list>
/// <para>
/// 两套坐标必须始终描述同一个现实，否则就会出现「算法以为车在格 A，
/// 运动系统以为车在格 B」这种分裂状态。这类 bug 极难发现：
/// 界面上车看得见地走着，状态栏的格号却不对，或者反过来。
/// 这组测试把两者的对应关系钉死。
/// </para>
/// </summary>
public sealed class DualCoordinateTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private const double Dt = Robot.SimulationStepSeconds;

    // ─────────────────────────── 快照的双视角 ───────────────────────────

    [Fact]
    public void 快照应能同时给出物理坐标与所属格()
    {
        var robot = new Robot(1, Grid, new GridPoint(7, 12), GridDirection.East);
        using var _ = robot;

        var snapshot = robot.Snapshot;

        // 物理坐标：格 (7,12) 的格心 = (7.5×0.55, 12.5×0.55) = (4.125, 6.875)
        Assert.Equal(4.125d, snapshot.XMeters, 6);
        Assert.Equal(6.875d, snapshot.YMeters, 6);

        // 离散坐标：由物理坐标派生，必须回到同一个格。
        Assert.Equal(new GridPoint(7, 12), snapshot.CellOf(Grid.CellMeters));
    }

    [Fact]
    public void 快照的格坐标应与Robot的当前格一致()
    {
        using var robot = new Robot(1, Grid, new GridPoint(3, 4), GridDirection.East);
        robot.SetRoute(new[] { new GridPoint(4, 4), new GridPoint(5, 4), new GridPoint(6, 4) });

        // 沿途每一帧，两个视角都必须一致。
        var mismatches = 0;
        var ticks = 0;

        while (robot.Phase != CruisePhase.Finished && ticks < 5000)
        {
            var snapshot = robot.Snapshot;
            var fromSnapshot = snapshot.CellOf(Grid.CellMeters);
            var fromRobot = robot.CurrentCell;

            if (fromSnapshot != fromRobot)
            {
                mismatches++;
            }

            robot.Advance(Dt);
            ticks++;
        }

        Assert.True(ticks > 50, "路径太短，没采到足够样本");
        Assert.Equal(0, mismatches);
    }

    [Fact]
    public void 走完全程后派生格序列应与规划路径一致()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 29), GridDirection.East);

        var route = new[]
        {
            new GridPoint(1, 29),
            new GridPoint(2, 29),
            new GridPoint(2, 28),
            new GridPoint(2, 27),
        };

        robot.SetRoute(route);

        // 记录机器人真正"经过"的格序列：每当派生格发生变化就记一笔。
        var visited = new List<GridPoint> { robot.Snapshot.CellOf(Grid.CellMeters) };

        var ticks = 0;
        while (robot.Phase != CruisePhase.Finished && ticks < 10_000)
        {
            robot.Advance(Dt);
            var current = robot.Snapshot.CellOf(Grid.CellMeters);

            if (visited[^1] != current)
            {
                visited.Add(current);
            }

            ticks++;
        }

        Assert.Equal(CruisePhase.Finished, robot.Phase);

        // 实际经过的格序列应当是 起点 + 规划路径（去重后）。
        // 这正是「规划用格、行进用米」两者对齐的直接证据：
        // 算法给的格序列，与运动学走出来的格序列完全一致。
        var expected = new List<GridPoint> { new(0, 29) };
        expected.AddRange(route);

        Assert.Equal(expected, visited);
    }

    // ─────────────────────── 相邻采样点之间的连续性 ───────────────────────

    [Fact]
    public void 相邻两个快照之间的位移不得超过速度乘步长()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 29), GridDirection.East);
        robot.MaxSpeed = 1.5;
        robot.Acceleration = 1.0;
        robot.SetRoute(new[] { new GridPoint(1, 29), new GridPoint(2, 29), new GridPoint(3, 29), new GridPoint(3, 28) });

        var maxAllowed = 0d;
        var worstRatio = 0d;
        var failures = 0;

        var previous = robot.Snapshot;
        var ticks = 0;

        while (robot.Phase != CruisePhase.Finished && ticks < 10_000)
        {
            var before = robot.Snapshot;
            robot.Advance(Dt);
            var after = robot.Snapshot;

            var dx = after.XMeters - before.XMeters;
            var dy = after.YMeters - before.YMeters;
            var moved = Math.Sqrt((dx * dx) + (dy * dy));

            // 理论位移上限：本步速度 × 步长。用前后两帧的较大速度做保守估计，
            // 再加上一个极小量吸收浮点误差。
            var speedBound = Math.Max(Math.Abs(before.SpeedMetersPerSecond), Math.Abs(after.SpeedMetersPerSecond));
            maxAllowed = Math.Max(maxAllowed, speedBound * Dt);

            if (speedBound > 1e-6)
            {
                var ratio = moved / (speedBound * Dt);
                worstRatio = Math.Max(worstRatio, ratio);

                // 【容差不能用 1e-6】
                // 位置存在 PointF（单精度）里，16 m 处的浮点间隔约 1.9e-6 m，
                // 反而比 1e-6 的容差还大。改造中因此得到 15 次误报失败，
                // 而实际位置完全正常——这是测量工具精度不够，不是被测逻辑错。
                // 取 1e-5 既能容忍单精度舍入（< 2e-6），又能捕获真实的跳变（毫秒级位移 ~1.5e-2 m）。
                if (moved > (speedBound * Dt) + 1e-5)
                {
                    failures++;
                }
            }

            previous = after;
            ticks++;
        }

        Assert.True(ticks > 50, "路径太短");
        Assert.Equal(0, failures);

        // 位移与速度×步长之比应接近 1：说明位置确实由速度积分得出，
        // 而不是跳跃式赋值。
        Assert.True(worstRatio < 1.05d, $"位移/速度比达到 {worstRatio:F3}，疑似位置跳变");
    }

    [Fact]
    public void 旋转期间不应产生任何位移()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 29), GridDirection.East);
        robot.SetRoute(new[] { new GridPoint(1, 29), new GridPoint(2, 29), new GridPoint(2, 28) });

        // 走到进入旋转。
        var guard = 0;
        while (robot.Phase != CruisePhase.Rotating && guard++ < 5000)
        {
            robot.Advance(Dt);
        }

        Assert.Equal(CruisePhase.Rotating, robot.Phase);

        var x0 = robot.Snapshot.XMeters;
        var y0 = robot.Snapshot.YMeters;

        var rotated = 0;
        while (robot.Phase == CruisePhase.Rotating && rotated < 5000)
        {
            robot.Advance(Dt);
            rotated++;
        }

        Assert.True(rotated > 50, "旋转步数太少");

        // 旋转结束后位置仍应与旋转开始时完全一致。
        Assert.Equal(x0, robot.Snapshot.XMeters, 9);
        Assert.Equal(y0, robot.Snapshot.YMeters, 9);
    }

    // ───────────────────────── 米与格的换算边界 ─────────────────────────

    [Fact]
    public void 格心换算在整张地图上都必须可逆()
    {
        for (var row = 0; row < Grid.Rows; row++)
        {
            for (var column = 0; column < Grid.Columns; column++)
            {
                var cell = new GridPoint(column, row);
                var center = GridCellGeometry.CenterOf(cell, Grid.CellMeters);
                var back = GridCellGeometry.CellAt(center.X, center.Y, Grid.CellMeters);

                Assert.Equal(cell, back);
            }
        }
    }

    [Fact]
    public void 格边界上的位置应归属右侧下方的格()
    {
        // 这是 Floor 约定的直接体现：格子是左闭右开的区间。
        // 压在边界上属于"新格的第一刻"，而不是"旧格的最后一刻"。
        //
        // 【不要用 RectF.Right 作为输入】它存的是 float：
        // 6×0.55 = 3.3，而 float(3.3) 实际是 3.299999952316284，
        // 除以 0.55 得 5.99999991，Floor 后仍是 5。
        // 这不是 CellAt 的缺陷，而是拿一个"已经丢失精度"的边界值当精确输入。
        // 这里改用 double 现场算边界，才能真正确认"压在边界上归谁"的约定。
        const double left = 5 * 0.55;
        const double right = 6 * 0.55;
        const double top = 5 * 0.55;
        const double bottom = 6 * 0.55;

        // 上/左边界属于本格。
        Assert.Equal(new GridPoint(5, 5), GridCellGeometry.CellAt(left, top + 0.01, Grid.CellMeters));

        // 右边界属于右邻格。
        Assert.Equal(new GridPoint(6, 5), GridCellGeometry.CellAt(right, top + 0.01, Grid.CellMeters));

        // 下边界属于下邻格。
        Assert.Equal(new GridPoint(5, 6), GridCellGeometry.CellAt(left + 0.01, bottom, Grid.CellMeters));
    }

    [Fact]
    public void 自动巡航时应始终待在格心连线上()
    {
        using var robot = new Robot(1, Grid, new GridPoint(0, 29), GridDirection.East);
        robot.SetRoute(new[]
        {
            new GridPoint(1, 29), new GridPoint(2, 29), new GridPoint(2, 28), new GridPoint(3, 28),
        });

        // 四连通路径的每一段都是纯横向或纯纵向，
        // 因此机器人任一时刻必有某个坐标恰好落在格心坐标上。
        var offAxis = 0;
        var samples = 0;
        var ticks = 0;

        while (robot.Phase != CruisePhase.Finished && ticks < 10_000)
        {
            var snapshot = robot.Snapshot;

            if (!IsOnCellCenterLine(snapshot.XMeters, Grid.CellMeters)
                && !IsOnCellCenterLine(snapshot.YMeters, Grid.CellMeters))
            {
                offAxis++;
            }

            samples++;
            robot.Advance(Dt);
            ticks++;
        }

        Assert.True(samples > 100, "样本太少");
        Assert.Equal(0, offAxis);
    }

    /// <summary>
    /// 坐标是否落在某条格心线上，即 (coord / cell − 0.5) 为整数。
    /// <para>
    /// 注意这是<b>格心</b>线而不是网格线：格心线经过每个格子的正中央，
    /// 网格线是格子之间的分界。机器人在格心线上走，说明它沿走廊中央行驶，
    /// 这正是侧向安全距离成立的前提。
    /// </para>
    /// </summary>
    private static bool IsOnCellCenterLine(double coordinate, double cellMeters)
    {
        var shifted = (coordinate / cellMeters) - 0.5d;
        return Math.Abs(shifted - Math.Round(shifted)) < 1e-6;
    }
}
