using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Navigation;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 通行能力判定的验证。
/// <para>
/// 这一组测试锁住的是「物理约束是否真的生效」。最关键的用例是
/// <see cref="未缩放的真实车体会被判定为无法原地转向"/>：
/// 它把 486×380 mm 的实车尺寸直接放进 0.55 m 格子，断言系统会判定它转不了身。
/// 如果这条测试失败，说明判定逻辑根本没在用外接圆，后面所有安全性结论都不成立。
/// </para>
/// </summary>
public sealed class ClearancePolicyTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static readonly GridObstacleMap Map = GridObstacleMap.CreateDemo(Grid);

    private static readonly ClearancePolicy Policy = new(Map, Grid, RobotPhysicalSpec.Default);

    /// <summary>
    /// 未缩放的实车（100% 尺寸）在 0.55 m 格距下，只要正交四邻有一个障碍就转不过身。
    /// <para>
    /// 这是整个缩放设计的<b>存在理由</b>。外接圆 0.3084623 m 大于半格 0.275 m，差 33.46 mm。
    /// </para>
    /// </summary>
    [Fact]
    public void 未缩放的真实车体会被判定为无法原地转向()
    {
        var realSpec = new RobotPhysicalSpec { Scale = 1d };
        var realPolicy = new ClearancePolicy(Map, Grid, realSpec);

        // 先确认这个"未缩放"的规格确实是自己想的那样。
        Assert.Equal(0.3084623d, realSpec.CircumscribedRadiusMeters, 6);
        Assert.True(realSpec.CircumscribedRadiusMeters > (Grid.CellMeters / 2d));

        // 起点 (0,29) 在角落，正北与正东都是墙——实车转不了。
        var start = new GridPoint(0, Grid.Rows - 1);
        Assert.False(
            realPolicy.CanRotateInPlace(start),
            "未缩放的实车在角落格必须判定为无法原地转向，否则缩放就没有必要了");

        // 旋转净空应为负数：说明包络已经压进障碍里。
        Assert.True(realPolicy.RotationClearance(start) < 0d);
    }

    /// <summary>
    /// 缩放后的车体在整张地图上<b>任何</b>空闲格都能原地转向。
    /// <para>
    /// 这不是巧合，而是缩放系数取「恰好放得下」的直接结果：
    /// 半格 0.275 − 旋转净空 0.273 = 2 mm 余量。
    /// </para>
    /// </summary>
    [Fact]
    public void 缩放后的车体在任何空闲格都能原地转向()
    {
        var free = 0;
        var cannotRotate = new List<GridPoint>();

        for (var row = 0; row < Grid.Rows; row++)
        {
            for (var column = 0; column < Grid.Columns; column++)
            {
                var cell = new GridPoint(column, row);
                if (Map.IsBlocked(cell))
                {
                    continue;
                }

                free++;
                if (!Policy.CanRotateInPlace(cell))
                {
                    cannotRotate.Add(cell);
                }
            }
        }

        Assert.Equal(830, free); // 900 − 70 个障碍

        // 注意：失败消息里不能直接取 cannotRotate[0]，列表为空时那会抛
        // ArgumentOutOfRangeException，把一条清晰的断言失败变成一次令人困惑的异常。
        Assert.True(
            cannotRotate.Count == 0,
            $"本应所有空闲格都可转向，但有 {cannotRotate.Count} 格不行：{string.Join(", ", cannotRotate.Take(5))}");
    }

    [Fact]
    public void 起终点在缩放后均可原地转向()
    {
        Assert.True(Policy.CanRotateInPlace(new GridPoint(0, Grid.Rows - 1)));
        Assert.True(Policy.CanRotateInPlace(new GridPoint(Grid.Columns - 1, 0)));
    }

    [Fact]
    public void 障碍格本身永远不可转向()
    {
        // (6,5) 是演示地图里的货架格。
        Assert.True(Map.IsBlocked(new GridPoint(6, 5)));
        Assert.False(Policy.CanRotateInPlace(new GridPoint(6, 5)));
    }

    [Fact]
    public void 越界格必须判定为不可转向()
    {
        Assert.False(Policy.CanRotateInPlace(new GridPoint(-1, 5)));
        Assert.False(Policy.CanRotateInPlace(new GridPoint(Grid.Columns, 5)));
    }

    [Fact]
    public void 直行侧向净空应为正的八厘米级()
    {
        // 0.275 − 0.131199 − 0.06 = 0.0838
        Assert.Equal(0.0838008291963188d, Policy.LateralClearance(), 9);
        Assert.True(Policy.LateralClearance() > 0d);
    }

    [Fact]
    public void 朝空地的方向应当可以前进()
    {
        // (1,1) 四邻全空。
        Assert.True(Policy.CanAdvance(new GridPoint(1, 1), GridDirection.East));
        Assert.True(Policy.CanAdvance(new GridPoint(1, 1), GridDirection.West));
        Assert.True(Policy.CanAdvance(new GridPoint(1, 1), GridDirection.North));
        Assert.True(Policy.CanAdvance(new GridPoint(1, 1), GridDirection.South));
    }

    [Fact]
    public void 前进方向是障碍时必须判定为不可前进()
    {
        // (5,5) 空闲，正东 (6,5) 是货架。
        Assert.False(Map.IsBlocked(new GridPoint(5, 5)));
        Assert.True(Map.IsBlocked(new GridPoint(6, 5)));
        Assert.False(Policy.CanAdvance(new GridPoint(5, 5), GridDirection.East));

        // 同一格朝北仍是空地，可以走。
        Assert.True(Policy.CanAdvance(new GridPoint(5, 5), GridDirection.North));
    }

    [Fact]
    public void 前进方向越界时必须判定为不可前进()
    {
        Assert.False(Policy.CanAdvance(new GridPoint(0, 5), GridDirection.West));
        Assert.False(Policy.CanAdvance(new GridPoint(5, 0), GridDirection.North));
        Assert.False(Policy.CanAdvance(new GridPoint(Grid.Columns - 1, 5), GridDirection.East));
        Assert.False(Policy.CanAdvance(new GridPoint(5, Grid.Rows - 1), GridDirection.South));
    }

    [Fact]
    public void 障碍格上不允许任何方向前进()
    {
        var shelf = new GridPoint(6, 5);
        Assert.True(Map.IsBlocked(shelf));

        foreach (var direction in new[] { GridDirection.North, GridDirection.East, GridDirection.South, GridDirection.West })
        {
            Assert.False(Policy.CanAdvance(shelf, direction));
        }
    }

    [Fact]
    public void 地图与格定义尺寸不一致时应拒绝构造()
    {
        var mismatched = new GridObstacleMap(10, 10);
        Assert.Throws<ArgumentException>(() => new ClearancePolicy(mismatched, Grid, RobotPhysicalSpec.Default));
    }

    [Fact]
    public void 几何姿态净空在正对障碍时应小于侧向净空()
    {
        // (7,11) 的空闲格，正东 (8,11) 是货架（FillRect(6,5,6,10) 只到行 10，
        // 但 FillRect(17,9,17,14) 在列 17，所以这里用更直接的例子：
        // (16,10) 的西邻 (15,10) 空闲，(17,9)-(17,14) 那根立柱在列 17。
        // 为避开地图细节，这里直接用几何事实构造：找一对「空闲格 + 正东障碍」。
        GridPoint cell = default;
        var found = false;

        for (var row = 0; row < Grid.Rows && !found; row++)
        {
            for (var column = 0; column < Grid.Columns - 1; column++)
            {
                var candidate = new GridPoint(column, row);
                if (!Map.IsBlocked(candidate) && Map.IsBlocked(new GridPoint(column + 1, row)))
                {
                    cell = candidate;
                    found = true;
                    break;
                }
            }
        }

        Assert.True(found, "演示地图里应当存在「空闲格 + 正东邻格是障碍」的组合");

        // 朝东：车头正对障碍，纵向伸出量是半长 → 净空最小。
        // 朝北：侧对障碍，横向伸出量是半宽 → 净空较大。
        // 半长 0.1678 > 半宽 0.1312，所以朝东净空必须更小——
        // 这正是「车头比车侧更容易撞」的定量体现。
        var facingEast = Policy.GeometricPoseClearance(cell, GridDirection.East.HeadingRadians());
        var facingNorth = Policy.GeometricPoseClearance(cell, GridDirection.North.HeadingRadians());

        Assert.True(
            facingEast < facingNorth,
            $"格 {cell}：朝东（正对障碍）净空 {facingEast} 应小于朝北（侧对障碍）净空 {facingNorth}");

        // 两个值都必须大于安全边距，否则说明缩放没算对。
        Assert.True(facingEast >= RobotPhysicalSpec.DefaultSafetyMarginMeters);
        Assert.True(facingNorth >= RobotPhysicalSpec.DefaultSafetyMarginMeters);
    }
}
