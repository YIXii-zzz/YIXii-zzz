namespace Rcs.Core.Grid;

/// <summary>
/// 带障碍物的栅格地图，寻路算法的唯一输入。
/// <para>
/// <b>为什么单独做一个类型，而不直接在 <see cref="GridDefinition"/> 上加障碍集合？</b>
/// <see cref="GridDefinition"/> 描述的是「地图有多大、每格多少米」这类物理事实，
/// 它在整个程序生命周期里不变；而障碍物是会随仓库货架调整、任务调度而变化的业务数据。
/// 把会变的东西和不变的东西分开，寻路算法就只需要读这一份紧凑的布尔数组，
/// 也便于以后从 JSON 文件加载地图（第十步的需求）。
/// </para>
/// <para>
/// 内部用一维 <c>bool[]</c> 而不是二维数组：一维连续内存对缓存友好，
/// 且下标换算 <c>row * Columns + column</c> 是寻路过程中最频繁的运算，
/// 一维摊平后不需要两次边界检查。
/// </para>
/// </summary>
public sealed class GridObstacleMap
{
    private readonly bool[] _blocked;

    /// <summary>
    /// 创建一张空地图（无任何障碍）。
    /// </summary>
    /// <param name="columns">列数，必须为正。</param>
    /// <param name="rows">行数，必须为正。</param>
    public GridObstacleMap(int columns, int rows)
    {
        if (columns <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(columns), columns, "列数必须为正。");
        }

        if (rows <= 0)
        {
            throw new ArgumentOutOfRangeException(nameof(rows), rows, "行数必须为正。");
        }

        Columns = columns;
        Rows = rows;
        _blocked = new bool[columns * rows];
    }

    /// <summary>用既有地图的尺寸创建一张空地图，便于在默认 30×30 上布置障碍。</summary>
    public static GridObstacleMap From(GridDefinition grid)
    {
        ArgumentNullException.ThrowIfNull(grid);
        return new GridObstacleMap(grid.Columns, grid.Rows);
    }

    /// <summary>列数。</summary>
    public int Columns { get; }

    /// <summary>行数。</summary>
    public int Rows { get; }

    /// <summary>障碍格总数，仅用于界面展示。</summary>
    public int BlockedCount { get; private set; }

    /// <summary>
    /// 该格是否在地图内。寻路时每次扩展邻居都要判断，因此做成静态内联友好的简单比较。
    /// </summary>
    public bool Contains(GridPoint cell)
        => cell.Column >= 0 && cell.Column < Columns && cell.Row >= 0 && cell.Row < Rows;

    /// <summary>该格是否为障碍。越界视为障碍，这样算法不必先判界再判障碍。</summary>
    public bool IsBlocked(GridPoint cell)
        => !Contains(cell) || _blocked[(cell.Row * Columns) + cell.Column];

    /// <summary>设置某格为障碍。重复设置不会重复计数。</summary>
    public void SetBlocked(GridPoint cell)
    {
        if (!Contains(cell))
        {
            throw new ArgumentOutOfRangeException(nameof(cell), cell, "格子超出地图范围。");
        }

        var index = (cell.Row * Columns) + cell.Column;
        if (_blocked[index])
        {
            return;
        }

        _blocked[index] = true;
        BlockedCount++;
    }

    /// <summary>取消某格的障碍。</summary>
    public void ClearBlocked(GridPoint cell)
    {
        if (!Contains(cell))
        {
            throw new ArgumentOutOfRangeException(nameof(cell), cell, "格子超出地图范围。");
        }

        var index = (cell.Row * Columns) + cell.Column;
        if (!_blocked[index])
        {
            return;
        }

        _blocked[index] = false;
        BlockedCount--;
    }

    /// <summary>
    /// 枚举全部障碍格（行优先，顺序稳定）。
    /// <para>
    /// 供地图文件保存使用。之所以放在本类而不是让调用方双重循环，
    /// 是因为内部存储是一维 <c>bool[]</c>：只有本类知道下标换算，
    /// 外部若自己算 <c>row * Columns + column</c> 就形成第二份实现。
    /// </para>
    /// </summary>
    public IEnumerable<GridPoint> BlockedCells()
    {
        for (var row = 0; row < Rows; row++)
        {
            var rowBase = row * Columns;
            for (var column = 0; column < Columns; column++)
            {
                if (_blocked[rowBase + column])
                {
                    yield return new GridPoint(column, row);
                }
            }
        }
    }

    /// <summary>
    /// 批量填充一个矩形区域的障碍，用于快速搭出货架。
    /// </summary>
    /// <param name="left">左边界列（含）。</param>
    /// <param name="top">上边界行（含）。</param>
    /// <param name="right">右边界列（含）。</param>
    /// <param name="bottom">下边界行（含）。</param>
    public void FillRect(int left, int top, int right, int bottom)
    {
        for (var row = Math.Max(0, top); row <= Math.Min(Rows - 1, bottom); row++)
        {
            for (var column = Math.Max(0, left); column <= Math.Min(Columns - 1, right); column++)
            {
                SetBlocked(new GridPoint(column, row));
            }
        }
    }

    /// <summary>
    /// 枚举该格的所有可通行四邻格。
    /// <para>
    /// 只取上下左右四个方向，不取对角。原因有两条：
    /// 一是本项目的机器人只能沿格线逐格移动（见 <see cref="DriveTrain"/>），不能斜穿；
    /// 二是允许对角会让「从两格障碍的夹角中穿过去」成为合法路径，物理上不可能发生。
    /// </para>
    /// </summary>
    public IEnumerable<GridPoint> Neighbors(GridPoint cell)
    {
        // 顺序固定为 北、东、南、西，保证算法结果可复现（平局时的选择稳定）。
        var north = new GridPoint(cell.Column, cell.Row - 1);
        if (!IsBlocked(north))
        {
            yield return north;
        }

        var east = new GridPoint(cell.Column + 1, cell.Row);
        if (!IsBlocked(east))
        {
            yield return east;
        }

        var south = new GridPoint(cell.Column, cell.Row + 1);
        if (!IsBlocked(south))
        {
            yield return south;
        }

        var west = new GridPoint(cell.Column - 1, cell.Row);
        if (!IsBlocked(west))
        {
            yield return west;
        }
    }

    /// <summary>
    /// 构造课题要求的那张演示地图：左下角出发、右上角为目的地，中间布置货架与障碍。
    /// <para>
    /// 坐标约定：列 0 在最左，行 0 在最上，因此「右上角」是 (列最大, 行 0)，
    /// 「左下角」是 (列 0, 行最大)。
    /// </para>
    /// </summary>
    public static GridObstacleMap CreateDemo(GridDefinition grid)
    {
        ArgumentNullException.ThrowIfNull(grid);

        var map = From(grid);
        var maxColumn = grid.Columns - 1;
        var maxRow = grid.Rows - 1;

        // 三排横向货架，每排留出通行缺口，迫使算法必须绕行而不是直着走。
        // 之所以做「缺口」而不是实心墙：纯实心墙会让路径看起来只有一条，无法体现
        // Dijkstra 与 A* 的差异，也不利于演示「绕开障碍」这个主题。
        map.FillRect(6, 5, 12, 6);
        map.FillRect(6, 5, 6, 10);
        map.FillRect(17, 9, 23, 10);
        map.FillRect(17, 9, 17, 14);
        map.FillRect(6, 18, 13, 19);
        map.FillRect(22, 17, 23, 23);

        // 孤立的柱子，模拟分拣机立柱，制造需要绕行的小障碍。
        map.SetBlocked(new GridPoint(14, 14));
        map.SetBlocked(new GridPoint(15, 14));
        map.SetBlocked(new GridPoint(14, 15));
        map.SetBlocked(new GridPoint(15, 15));

        // 保护起终点，避免以后调整货架时不小心把起点或终点埋掉。
        map.ClearBlocked(new GridPoint(0, maxRow));
        map.ClearBlocked(new GridPoint(maxColumn, 0));

        return map;
    }

    /// <summary>
    /// <b>障碍膨胀：把每个障碍周围一圈安全缓冲区也标记为不可通行，返回一张新地图。</b>
    /// <para>
    /// 这是「安全距离纳入规划」的离散做法。原本只有货架格本身不可通行，
    /// 车贴着货架边沿走也算合法；膨胀后货架外扩 <paramref name="ringCells"/> 圈，
    /// 规划器自然会把路径推离货架，留出车身 + 安全边距所需的空间。
    /// </para>
    /// <para>
    /// <b>为什么返回新图而不是就地改？</b>渲染层要画的是<b>真实</b>货架位置，
    /// 不是膨胀后的缓冲区；若就地膨胀，画面上货架会凭空胖一圈，与实物不符。
    /// 因此原始地图保持不变，膨胀图只用于「规划 / 安全判定」这条链路。
    /// </para>
    /// <para>
    /// <b>膨胀半径怎么定？</b>调用方按 <c>ceil((半车宽 + 安全边距) / 格宽)</c> 传入。
    /// 本车半宽 0.19 m + 边距 0.06 m = 0.25 m &lt; 半格 0.275 m，所以 1 圈就够——
    /// 但格心直行时车身侧面到邻格障碍本就有 0.085 m 净空，膨胀 1 圈会把
    /// 「本来能过的窄巷」也堵死。是否膨胀、膨胀几圈是<b>规划策略</b>，
    /// 由上层按通道宽度决定，这里只提供机制。
    /// </para>
    /// </summary>
    /// <param name="ringCells">向外膨胀的格数（切比雪夫距离，含对角）。</param>
    public GridObstacleMap Dilated(int ringCells)
    {
        if (ringCells < 0)
        {
            throw new ArgumentOutOfRangeException(nameof(ringCells), "膨胀圈数不能为负。");
        }

        var result = new GridObstacleMap(Columns, Rows);
        if (ringCells == 0)
        {
            // 0 圈 = 原样复制。
            for (var row = 0; row < Rows; row++)
            {
                for (var column = 0; column < Columns; column++)
                {
                    if (_blocked[(row * Columns) + column])
                    {
                        result.SetBlocked(new GridPoint(column, row));
                    }
                }
            }

            return result;
        }

        // 对每个原始障碍格，把它周围 ringCells 圈（方形邻域）全部标记。
        // 用「遍历障碍 → 外扩」而不是「遍历空格 → 查附近有无障碍」，
        // 是因为障碍通常远少于空格，前者复杂度更低。
        for (var row = 0; row < Rows; row++)
        {
            for (var column = 0; column < Columns; column++)
            {
                if (!_blocked[(row * Columns) + column])
                {
                    continue;
                }

                for (var dr = -ringCells; dr <= ringCells; dr++)
                {
                    for (var dc = -ringCells; dc <= ringCells; dc++)
                    {
                        var cell = new GridPoint(column + dc, row + dr);
                        if (result.Contains(cell))
                        {
                            result.SetBlocked(cell);
                        }
                    }
                }
            }
        }

        return result;
    }
}
