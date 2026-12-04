using System.Drawing;
using Rcs.Core.Geometry;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Motion;

/// <summary>
/// 一次碰撞检测的结果。
/// </summary>
/// <param name="Collides">车身矩形（含安全边距）是否与任何障碍或墙体相交。</param>
/// <param name="ClearanceMeters">
/// 车身外轮廓到最近障碍/墙体的最短几何距离（米）。0 表示已接触或相交；
/// 已相交时为负值不适用，统一截断为 0。这个值<b>不扣</b>安全边距，是纯几何距离。
/// </param>
public readonly record struct FootprintProbe(bool Collides, double ClearanceMeters);

/// <summary>
/// <b>车身占地碰撞检测：机器人是一个有长、宽、朝向的矩形，不是格子里的一个点。</b>
/// <para>
/// 这是本次安全升级要纠正的第一个根本误解：<b>格心没有障碍，不代表车身安全。</b>
/// 车长 0.486 m、格宽 0.550 m，车沿格心直行时纵向只余 0.032 m；
/// 一旦跨格、或朝向偏一点，车头/车角就会伸进相邻格。若相邻格是货架，
/// 「中心格空闲」这个判据完全发现不了——车已经压上货架了。
/// </para>
/// <para>
/// <b>检测方式：车身矩形 × 障碍矩形求真实几何距离。</b>
/// 用 <see cref="Geometry2D.DistanceOrientedRectToRect"/> 逐格算车身四条边到障碍格的
/// 最短距离，任一距离 ≤ 安全边距即判定为「不安全」。这不是采样近似：
/// 障碍以整格为单位、边界与网格线对齐，车身是精确的有向矩形，两者距离可精确求出。
/// </para>
/// <para>
/// <b>安全边距纳入检测，而不是等接触才制动。</b>判据是
/// <c>距离 ≤ SafetyMarginMeters</c>，也就是说车身离障碍还有 0.06 m 时就已经算「不安全」，
/// 上层据此提前限速/制动。等真正接触（距离 = 0）才反应，车早撞上了。
/// </para>
/// <para>
/// <b>只扫 nearby 格子。</b>车身外接圆半径约 0.31 m，加安全边距不到 0.37 m，
/// 一个距离 2 格（≥ 0.825 m）的障碍不可能比它更近，所以只需检查车心周围一圈多。
/// 这让每帧检测是常数级开销，30×30 地图全程实时无压力。
/// </para>
/// </summary>
public sealed class FootprintCollisionDetector
{
    private readonly GridDefinition _grid;
    private readonly RobotPhysicalSpec _spec;
    private readonly int _scanRadiusCells;

    public FootprintCollisionDetector(GridDefinition grid, RobotPhysicalSpec spec, GridObstacleMap? map)
    {
        ArgumentNullException.ThrowIfNull(grid);
        ArgumentNullException.ThrowIfNull(spec);

        _grid = grid;
        _spec = spec;
        Map = map;

        // 扫描半径 = 外接圆 + 安全边距，向上取整到格数再加 1 圈冗余。
        _scanRadiusCells = (int)Math.Ceiling(
            (spec.CircumscribedRadiusMeters + spec.SafetyMarginMeters) / grid.CellMeters) + 1;
    }

    /// <summary>当前障碍地图；null 表示只有墙体约束。</summary>
    public GridObstacleMap? Map { get; private set; }

    /// <summary>换地图。</summary>
    public void SetMap(GridObstacleMap? map) => Map = map;

    /// <summary>
    /// 检测车心位于 (<paramref name="xMeters"/>, <paramref name="yMeters"/>)、
    /// 朝向 <paramref name="headingRadians"/> 时，车身是否安全。
    /// <para>
    /// 「安全」= 车身外轮廓到所有障碍与墙体的距离都 <b>&gt;</b> 安全边距。
    /// 返回的 <see cref="FootprintProbe.ClearanceMeters"/> 是纯几何最短距离，
    /// 供上层做「还差多少到不安全」的连续判断（例如提前限速）。
    /// </para>
    /// </summary>
    public FootprintProbe Probe(double xMeters, double yMeters, double headingRadians)
    {
        var center = new PointF((float)xMeters, (float)yMeters);

        // 先算到墙体的距离：车身四个角点里离某面墙最近的那个。
        var corners = Geometry2D.OrientedRectCorners(
            center, _spec.HalfLengthMeters, _spec.HalfWidthMeters, headingRadians);

        var clearance = DistanceFromCornersToWalls(corners);

        // 再逐格算到障碍的距离，取最小。任一 ≤ 边距即可提前返回。
        foreach (var blocked in BlockedCellsNear(center))
        {
            var rect = GridCellGeometry.BoundsOf(blocked, _grid.CellMeters);
            var distance = Geometry2D.DistanceOrientedRectToRect(
                center, _spec.HalfLengthMeters, _spec.HalfWidthMeters, headingRadians, rect);

            if (distance < clearance)
            {
                clearance = distance;
            }

            if (clearance <= _spec.SafetyMarginMeters)
            {
                return new FootprintProbe(Collides: true, ClearanceMeters: Math.Max(0d, clearance));
            }
        }

        return new FootprintProbe(
            Collides: clearance <= _spec.SafetyMarginMeters,
            ClearanceMeters: Math.Max(0d, clearance));
    }

    /// <summary>
    /// 车身矩形（含安全边距）在给定姿态下是否<b>完全落在可通行区域内</b>。
    /// <para>
    /// 这是 <see cref="Probe"/> 的布尔封装，供「这一步能不能走」的直接判定。
    /// </para>
    /// </summary>
    public bool IsPoseSafe(double xMeters, double yMeters, double headingRadians)
        => !Probe(xMeters, yMeters, headingRadians).Collides;

    /// <summary>
    /// 车身四角到四面墙的最短距离。墙 = x∈{0, 地图宽}、y∈{0, 地图高}。
    /// </summary>
    private double DistanceFromCornersToWalls(PointF[] corners)
    {
        var minX = double.PositiveInfinity;
        var maxX = double.NegativeInfinity;
        var minY = double.PositiveInfinity;
        var maxY = double.NegativeInfinity;

        foreach (var c in corners)
        {
            minX = Math.Min(minX, c.X);
            maxX = Math.Max(maxX, c.X);
            minY = Math.Min(minY, c.Y);
            maxY = Math.Max(maxY, c.Y);
        }

        return Math.Min(
            Math.Min(minX, _grid.WidthMeters - maxX),
            Math.Min(minY, _grid.HeightMeters - maxY));
    }

    /// <summary>枚举车心周围扫描半径内的被占用格。</summary>
    private IEnumerable<GridPoint> BlockedCellsNear(PointF center)
    {
        if (Map is null)
        {
            yield break;
        }

        var origin = GridCellGeometry.CellAt(center.X, center.Y, _grid.CellMeters);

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
                if (Map.IsBlocked(cell))
                {
                    yield return cell;
                }
            }
        }
    }
}
