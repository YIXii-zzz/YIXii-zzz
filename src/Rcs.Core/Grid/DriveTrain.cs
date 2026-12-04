using System.Drawing;

namespace Rcs.Core.Grid;

/// <summary>
/// 逐格运动的底盘：持有当前格、朝向与「正在跨向下一格」的进度。
/// 纯数学，不含线程与 UI，可被确定性断言驱动。
/// <para>
/// <b>职责边界（物理化改造后已收窄）：</b>本类只负责「格 ↔ 米」的派生视图——
/// 当前在哪一格、朝向哪边、跨格途中的插值位置。速度积分与制动已全部上移到
/// <see cref="Robots.Robot"/> + <see cref="Robots.RobotKinematics"/>，
/// 因此这里不再有速度字段与逐格积分（旧 Advance/TurnLeft/TurnRight/CurrentSpeed
/// 无任何调用方，已删除）。
/// </para>
/// </summary>
public sealed class DriveTrain
{
    private readonly GridDefinition _grid;

    private GridPoint? _target;
    private double _progress;

    public DriveTrain(GridDefinition grid, GridPoint start, GridDirection heading = GridDirection.East)
    {
        ArgumentNullException.ThrowIfNull(grid);

        _grid = grid;
        Column = start.Column;
        Row = start.Row;
        Heading = heading;
    }

    public int Column { get; private set; }

    public int Row { get; private set; }

    public GridDirection Heading { get; private set; }

    /// <summary>是否正在跨向相邻格。</summary>
    public bool IsMoving => _target.HasValue;

    /// <summary>跨格途中的目标格；闲置时为 null。</summary>
    public GridPoint? TargetCell => _target;

    public GridPoint Cell => new(Column, Row);

    /// <summary>
    /// 当前世界坐标（米），跨格途中按进度线性插值。
    /// <para>
    /// <b>基准点是格心，不是格角。</b>用 <see cref="GridCellGeometry.CenterOf"/> 而不是
    /// <c>Column * cellMeters</c>：后者会把格子编号直接当成米坐标，机器人就永远骑在网格线上。
    /// 插值时在「格心 → 目标格心」之间线性推进，起点和终点都是格心，因此进度 0 和 1
    /// 分别精确落在两个格子的正中央。
    /// </para>
    /// </summary>
    public PointF PositionMeters()
    {
        var from = GridCellGeometry.CenterOf(new GridPoint(Column, Row), _grid.CellMeters);

        if (_target is not { } target)
        {
            return from;
        }

        var to = GridCellGeometry.CenterOf(target, _grid.CellMeters);

        return new PointF(
            (float)(from.X + ((to.X - from.X) * _progress)),
            (float)(from.Y + ((to.Y - from.Y) * _progress)));
    }

    /// <summary>
    /// 朝当前朝向尝试前进一格。越界或正在移动时返回 false。
    /// </summary>
    public bool TryStepForward()
    {
        if (IsMoving)
        {
            return false;
        }

        var (deltaColumn, deltaRow) = Heading.Delta();
        var nextColumn = Column + deltaColumn;
        var nextRow = Row + deltaRow;

        if (nextColumn < 0 || nextColumn >= _grid.Columns || nextRow < 0 || nextRow >= _grid.Rows)
        {
            return false;
        }

        _target = new GridPoint(nextColumn, nextRow);
        _progress = 0d;
        return true;
    }

    /// <summary>直接朝向指定方向，供自动巡游对位使用。</summary>
    public void Face(GridDirection direction) => Heading = direction;

    /// <summary>
    /// 把底盘直接移到指定格心并清除跨格进度。
    /// 用于自动巡航被键盘接管时吸附到最近格。
    /// </summary>
    public void SnapTo(GridPoint cell)
    {
        Column = Math.Clamp(cell.Column, 0, _grid.Columns - 1);
        Row = Math.Clamp(cell.Row, 0, _grid.Rows - 1);
        _target = null;
        _progress = 0d;
    }
}
