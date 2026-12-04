using System.Drawing;
using Rcs.Core.Geometry;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Navigation;

/// <summary>
/// 通行能力判定：给定障碍地图与车体参数，回答两个物理问题——
/// 「这个格子能否原地转向」「能否往前开一格」。
/// <para>
/// <b>为什么单独抽一个类？</b>这两件事同时被三个地方需要：寻路（必须绕开转不过来的格子）、
/// 运动学（决定何时允许开始旋转）、渲染（把禁止转向区画出来）。
/// 如果各写一份判断，必然出现「寻路放行、运动学拒绝」这种互相矛盾的状态，
/// 表现出来就是机器人卡在原地或者穿模。集中到一处，只有一个答案。
/// </para>
/// <para>
/// <b>两类动作的约束强度完全不同，这是本类最重要的一句话：</b>
/// </para>
/// <list type="bullet">
///   <item><b>直行只需「目标格空闲」。</b>因为车宽 0.380 m 小于格宽 0.550 m，
///         沿格心直行时车身左右各余 0.085 m，扣掉 0.060 m 安全边距还剩 0.025 m。
///         而障碍物以整格为单位、边界与网格线对齐，所以这个 0.025 m 对任何格子都成立——
///         直行安全性由「格距 &gt; 车宽」这一条几何事实自动保证，不需要逐格检查。</item>
///   <item><b>原地转向需要额外的净空。</b>转向时车体绕自身中心扫过的是
///         <b>外接圆</b>（半径 0.3085 m），而格心到相邻格边界的距离只有半格 0.275 m。
///         0.3085 &gt; 0.275，因此<b>只要正交四邻中有任何一个障碍格或墙体，就转不过去</b>。
///         这不是仿真缺陷，是 0.55 m 格距下实车的真实约束。</item>
/// </list>
/// <para>
/// <b>纵向安全为什么不作为约束：</b>车长 0.486 m、格宽 0.550 m，车居中时车头/车尾
/// 距本格边界各 0.032 m，小于 0.060 m 的边距。想满足它需要格宽 ≥ 0.606 m，与课题规定的
/// 0.55 m 冲突。但纵向边距<b>不需要</b>满足：因为 0.486 &lt; 0.550，车身纵向始终完整地
/// 待在自己那一格里，障碍物又以整格为单位，所以「目标格空闲」就已经蕴含了纵向安全。
/// 把纵向也塞进边距判定只会得到大量误拒——改造过程中确实踩过这个坑，记在这里。
/// </para>
/// </summary>
public sealed class ClearancePolicy
{
    private readonly GridObstacleMap _map;
    private readonly GridDefinition _grid;
    private readonly RobotPhysicalSpec _spec;

    /// <summary>
    /// 扫描障碍时只看格心周围几圈以内的格子。
    /// <para>
    /// 判定阈值最大是旋转净空（外接圆半径 + 边距），本车约 0.368 m。
    /// 一个距离 2 格（1.5×0.55 = 0.825 m，取最近角点还更远）的障碍格，
    /// 不可能比 0.368 m 更近，所以再往外扫是纯浪费。
    /// 这个上界让每次判定只需检查 5×5 范围内的格子，整个 30×30 地图的全部判定
    /// 也在毫秒级完成，不需要缓存。
    /// </para>
    /// </summary>
    private readonly int _scanRadiusCells;

    public ClearancePolicy(GridObstacleMap map, GridDefinition grid, RobotPhysicalSpec spec)
    {
        ArgumentNullException.ThrowIfNull(map);
        ArgumentNullException.ThrowIfNull(grid);
        ArgumentNullException.ThrowIfNull(spec);

        if (map.Columns != grid.Columns || map.Rows != grid.Rows)
        {
            // 地图与格定义必须描述同一个仓库，否则后面所有坐标换算都在撒谎。
            throw new ArgumentException(
                $"障碍地图 {map.Columns}×{map.Rows} 与格定义 {grid.Columns}×{grid.Rows} 不一致。",
                nameof(grid));
        }

        _map = map;
        _grid = grid;
        _spec = spec;

        _scanRadiusCells = (int)Math.Ceiling(spec.RotationClearanceMeters / grid.CellMeters) + 1;
    }

    /// <summary>车体参数。</summary>
    public RobotPhysicalSpec Spec => _spec;

    /// <summary>障碍地图。</summary>
    public GridObstacleMap Map => _map;

    /// <summary>格定义。</summary>
    public GridDefinition Grid => _grid;

    /// <summary>
    /// 原地旋转时的净空：车心到最近障碍（含墙体）的距离，减去外接圆半径。
    /// <para>
    /// 为什么是「距离减半径」而不是逐个方向采样车身矩形？
    /// 因为旋转时车体扫过的区域<b>正好</b>是外接圆（矩形绕自身中心转一圈的包络就是它），
    /// 所以用圆盘来判断是精确的，而且与朝向无关——这正是我们要的性质：
    /// 「能不能在这儿转」不该取决于当前朝哪。
    /// </para>
    /// <para>
    /// 返回负值表示包络已经压进障碍里。墙体参与判定的方式是把「格心到四条边界线」
    /// 也作为候选距离——这样最外圈格子天然无法转向，不需要为墙体单开一个布尔分支。
    /// </para>
    /// </summary>
    public double RotationClearance(GridPoint cell)
    {
        var center = GridCellGeometry.CenterOf(cell, _grid.CellMeters);
        return DistanceToNearestObstacle(center) - _spec.CircumscribedRadiusMeters;
    }

    /// <summary>
    /// 该格心能否完成原地转向：旋转净空必须 ≥ 安全边距。
    /// <para>
    /// 以本车为例（外接圆 0.3085 m、边距 0.06 m、格宽 0.55 m）：
    /// 正交四邻中只要有一个是货架或墙，格心到它的近边就只有半格 0.275 m，
    /// 小于所需 0.3685 m，因此<b>判定为不可转向</b>。
    /// 反之若四邻全空，最近的障碍必然在斜角格以外（≥ √2×0.275 ≈ 0.389 m），
    /// 大于 0.3685 m，判定可转向。
    /// </para>
    /// <para>
    /// 换句话说，本车在 0.55 m 格距下的转向规则可以简化为「周围一圈正交格全空」，
    /// 但这里仍然用通用几何来计算——一旦车体或格距被改动，规则自动跟着变，
    /// 不会留下一句悄悄失效的口头约定。
    /// </para>
    /// </summary>
    public bool CanRotateInPlace(GridPoint cell)
    {
        if (!_map.Contains(cell) || _map.IsBlocked(cell))
        {
            return false;
        }

        return RotationClearance(cell) >= _spec.SafetyMarginMeters;
    }

    /// <summary>
    /// 沿当前朝向直行时的侧向净空（已扣掉安全边距）。
    /// <para>
    /// 对格距 0.55 m、车宽 0.380 m、边距 0.060 m：0.275 − 0.190 − 0.060 = <b>0.025 m</b>。
    /// 这个值与具体在哪个格子无关，因为障碍物边界与网格线对齐。
    /// 只要它为正，直行就永远满足安全边距——这正是「直行不需要逐格检查」的依据。
    /// </para>
    /// </summary>
    public double LateralClearance() => _spec.LateralClearanceWhenTravelling(_grid);

    /// <summary>
    /// 车心位于该格心、车头指向 <paramref name="headingRadians"/> 时，
    /// 车身矩形到最近障碍（含墙体）的<b>实际几何距离</b>。
    /// <para>
    /// <b>注意：这个值不用于通行判定，只用于诊断与渲染。</b>它同时混合了横向与纵向间隙，
    /// 而纵向间隙（车头对正前方障碍）天生只有 0.032 m，小于 0.060 m 的边距。
    /// 拿它跟边距比大小会把合法的直行姿态也判成违规——改造中确实踩过这个坑。
    /// 真正的通行判定见 <see cref="CanAdvance"/> 与 <see cref="CanRotateInPlace"/>。
    /// </para>
    /// </summary>
    public double GeometricPoseClearance(GridPoint cell, double headingRadians)
    {
        var center = GridCellGeometry.CenterOf(cell, _grid.CellMeters);

        var best = double.PositiveInfinity;
        foreach (var blocked in BlockedCellsNear(center))
        {
            var rect = GridCellGeometry.BoundsOf(blocked, _grid.CellMeters);
            best = Math.Min(best, Geometry2D.DistanceOrientedRectToRect(
                center, _spec.HalfLengthMeters, _spec.HalfWidthMeters, headingRadians, rect));

            if (best <= 0d)
            {
                return 0d;
            }
        }

        var corners = Geometry2D.OrientedRectCorners(
            center, _spec.HalfLengthMeters, _spec.HalfWidthMeters, headingRadians);

        return Math.Min(best, DistanceFromCornersToWalls(corners));
    }

    /// <summary>
    /// 能否从 <paramref name="cell"/> 沿 <paramref name="heading"/> 前进一格。
    /// <para>
    /// 条件：本格空闲、侧向净空为正、目标格在地图内且空闲。
    /// 三条都是精确判定，没有任何采样近似（理由见类注释）。
    /// </para>
    /// <para>
    /// 直行时<b>不做</b>「本格能不能转向」的检查——开进一个死胡同格是允许的，
    /// 只是进去之后转不了身；这个代价由寻路负责避开，而不是由单步判定代劳。
    /// </para>
    /// </summary>
    public bool CanAdvance(GridPoint cell, GridDirection heading)
    {
        if (!_map.Contains(cell) || _map.IsBlocked(cell))
        {
            return false;
        }

        if (LateralClearance() < 0d)
        {
            // 车宽已经吃满走廊，任何直行都不安全。当前尺寸下不会发生。
            return false;
        }

        var (deltaColumn, deltaRow) = heading.Delta();
        var next = new GridPoint(cell.Column + deltaColumn, cell.Row + deltaRow);

        return _map.Contains(next) && !_map.IsBlocked(next);
    }

    /// <summary>
    /// 点（视为车心）到最近障碍格或墙体的距离，不考虑车身尺寸。
    /// </summary>
    private double DistanceToNearestObstacle(PointF point)
    {
        var best = DistanceFromPointToWalls(point);

        foreach (var blocked in BlockedCellsNear(point))
        {
            var rect = GridCellGeometry.BoundsOf(blocked, _grid.CellMeters);
            var distance = Geometry2D.DistancePointToRect(point, rect);
            if (distance < best)
            {
                best = distance;
                if (best <= 0d)
                {
                    return 0d;
                }
            }
        }

        return best;
    }

    /// <summary>有朝向的车身矩形到最近障碍格的距离（墙体由调用方另外合并）。</summary>
    private double DistanceFromOrientedRectToNearestObstacle(PointF center, double headingRadians)
    {
        var best = double.PositiveInfinity;

        foreach (var blocked in BlockedCellsNear(center))
        {
            var rect = GridCellGeometry.BoundsOf(blocked, _grid.CellMeters);
            var distance = Geometry2D.DistanceOrientedRectToRect(
                center, _spec.HalfLengthMeters, _spec.HalfWidthMeters, headingRadians, rect);

            if (distance < best)
            {
                best = distance;
                if (best <= 0d)
                {
                    return 0d;
                }
            }
        }

        return best;
    }

    /// <summary>
    /// 点或车心到四面墙的最短距离。四面墙分别是
    /// x = 0、x = 地图宽、y = 0、y = 地图高。
    /// <para>
    /// 对车身矩形，因为矩形完全位于墙的内侧，所以到某面墙的最短距离
    /// 就等于「矩形上离该墙最近的顶点」到墙的距离，遍历四个角点即可精确求出。
    /// </para>
    /// </summary>
    private double DistanceFromPointToWalls(PointF point)
        => Math.Min(
            Math.Min(point.X, _grid.WidthMeters - point.X),
            Math.Min(point.Y, _grid.HeightMeters - point.Y));

    private double DistanceFromCornersToWalls(IReadOnlyList<PointF> corners)
    {
        var minX = corners.Min(p => p.X);
        var maxX = corners.Max(p => p.X);
        var minY = corners.Min(p => p.Y);
        var maxY = corners.Max(p => p.Y);

        return Math.Min(
            Math.Min(minX, _grid.WidthMeters - maxX),
            Math.Min(minY, _grid.HeightMeters - maxY));
    }

    /// <summary>
    /// 枚举 <paramref name="point"/> 周围 <see cref="_scanRadiusCells"/> 圈以内的被占用格。
    /// 超出这个范围的格子在几何上不可能成为最近障碍（见 <see cref="_scanRadiusCells"/> 的推导）。
    /// </summary>
    private IEnumerable<GridPoint> BlockedCellsNear(PointF point)
    {
        var origin = GridCellGeometry.CellAt(point.X, point.Y, _grid.CellMeters);

        for (var row = origin.Row - _scanRadiusCells; row <= origin.Row + _scanRadiusCells; row++)
        {
            if (row < 0 || row >= _grid.Rows)
            {
                continue;
            }

            for (var column = origin.Column - _scanRadiusCells; column <= origin.Column + _scanRadiusCells; column++)
            {
                if (column < 0 || column >= _grid.Columns)
                {
                    continue;
                }

                var cell = new GridPoint(column, row);
                if (_map.IsBlocked(cell))
                {
                    yield return cell;
                }
            }
        }
    }
}
