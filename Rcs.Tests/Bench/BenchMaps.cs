using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;

namespace Rcs.Pathfinding.Bench;

/// <summary>
/// 基准测试用的地图库：<b>四张用途不同、且必须可复现的地图</b>。
/// <para>
/// <b>为什么地图要集中定义在代码里，而不是从文件加载？</b>
/// 因为基准测试的价值全在“同一输入下可重复比较”。一旦地图来自外部文件，
/// 有人的仓库里改了一格，两台机器跑出的数字就无法对照了。
/// 写死在代码里，地图本身就是版本受控的。
/// </para>
/// <para>
/// 四张地图各自的<b>考察目的</b>不同——这是设计重点，不是随手画几张：
/// </para>
/// <list type="number">
///   <item><b>无障碍</b>：基准线。路径必等于曼哈顿距离，任何算法都不该多走一格。
///         它把“算法本身的开销”从“避障的开销”里剥离出来。</item>
///   <item><b>普通障碍</b>：模拟仓库货架。考察绕障能力，同时保证有解。</item>
///   <item><b>多转弯</b>：<b>专门用来放大两种代价口径的差异。</b>
///         它是一条“阶梯”，几何最短路与时间最短路会走出明显不同的形状——
///         几何版走阶梯（格数最短，但每格都转），时间版走直路（多走几格，几乎不转）。</item>
///   <item><b>复杂迷宫</b>：考察搜索规模。有大量死路，迫使算法扩展更多节点，
///         是扩展数与耗时的压力测试。</item>
/// </list>
/// </summary>
public static class BenchMaps
{
    /// <summary>栅格定义：与主程序完全一致，否则数字无法与界面上的结果对照。</summary>
    public static GridDefinition Grid { get; } = GridDefinition.Default;

    /// <summary>一张地图的定义：名称、地图本体、起终点、以及“这条用例想考察什么”。</summary>
    /// <param name="Name">显示名称。</param>
    /// <param name="Map">障碍地图。</param>
    /// <param name="Start">起点格。</param>
    /// <param name="Goal">终点格。</param>
    /// <param name="Purpose">这条用例的考察目的，会打印在报告里。</param>
    public sealed record Case(
        string Name,
        GridObstacleMap Map,
        GridPoint Start,
        GridPoint Goal,
        string Purpose);

    /// <summary>构建全部四张地图。每次调用都返回全新实例，避免用例之间互相污染。</summary>
    public static IReadOnlyList<Case> All() => new[]
    {
        Empty(),
        Scattered(),
        ZigZag(),
        Maze(),
    };

    /// <summary>
    /// 地图一：无障碍。
    /// <para>
    /// 起终点取对角，于是曼哈顿距离 = 58 格，任何拐弯都是浪费。
    /// 这张图上<b>几何最短路与时间最短路等价</b>——都是 58 格、1 次转弯（或 0 次，
    /// 取决于起始朝向）。若两者出现差异，说明代价模型有 bug。
    /// </para>
    /// </summary>
    public static Case Empty()
        => new(
            "无障碍",
            GridObstacleMap.From(Grid),
            new GridPoint(0, Grid.Rows - 1),
            new GridPoint(Grid.Columns - 1, 0),
            "基准线：路径应恰好等于曼哈顿距离，两种代价口径应给出等价结果");

    /// <summary>
    /// 地图二：散布障碍（模拟货架）。
    /// <para>
    /// 用规则排列的矩形货架块，块间留出通道。规则排列的好处是
    /// <b>结果可预测</b>——路径形状虽然复杂，但每次运行都一样。
    /// </para>
    /// </summary>
    public static Case Scattered()
    {
        var map = GridObstacleMap.From(Grid);

        // 四个货架块，形成横向与纵向通道。
        // 每个块 4×5 格，块间留 3 格通道（足够机器人带安全边距通过）。
        map.FillRect(left: 6, top: 4, right: 9, bottom: 8);
        map.FillRect(left: 15, top: 4, right: 18, bottom: 8);
        map.FillRect(left: 6, top: 15, right: 9, bottom: 19);
        map.FillRect(left: 15, top: 15, right: 18, bottom: 19);

        return new Case(
            "普通障碍",
            map,
            new GridPoint(0, Grid.Rows - 1),
            new GridPoint(Grid.Columns - 1, 0),
            "绕障：四个货架块逼出真实绕行，考察避障与扩展量");
    }

    /// <summary>
    /// 地图三：多转弯（阶梯障碍）。
    /// <para>
    /// <b>这张图是本套基准的核心。</b>它由一排间隔的竖墙组成，
    /// 使路径必须左右穿梭：
    /// </para>
    /// <code>
    ///   ┌─┐   ┌─┐   ┌─┐
    ///   │ │   │ │   │ │      机器人在上方，只能从缺口绕
    ///   └─┘   └─┘   └─┘
    /// </code>
    /// <para>
    /// 几何最短路会找到“拐很多次但格数最少”的路；
    /// 时间最短路因为转弯很贵（转一次 ≈ 8 格），会倾向于“少转但可能多走几格”。
    /// 两者在这里的差异最明显，正是用来验证代价模型确实生效。
    /// </para>
    /// </summary>
    public static Case ZigZag()
    {
        var map = GridObstacleMap.From(Grid);

        // 四道竖墙，交替从上方与下方留出缺口，形成 S 形通道。
        // 缺口只有 4 格宽，逼出真实的转向动作。
        for (var i = 0; i < 4; i++)
        {
            var column = 6 + (i * 6);           // 6, 12, 18, 24
            var gapFromTop = i % 2 == 0;        // 交替

            for (var row = 0; row < Grid.Rows; row++)
            {
                // 偶数道墙从上留缺口，奇数道从下留缺口。
                var inGap = gapFromTop
                    ? row < 5
                    : row >= Grid.Rows - 5;

                if (!inGap)
                {
                    map.SetBlocked(new GridPoint(column, row));
                }
            }
        }

        return new Case(
            "多转弯",
            map,
            new GridPoint(0, Grid.Rows - 1),
            new GridPoint(Grid.Columns - 1, 0),
            "多转弯：四道交替竖墙逼出 S 形通道，最能放大两种代价口径的差异");
    }

    /// <summary>
    /// 地图四：复杂迷宫。
    /// <para>
    /// 用“梳齿式”结构造出大量死路：每条竖墙只在底部留一个缺口，
    /// 算法若没有好的启发函数就会钻进死路再退出来。
    /// 这是扩展数与搜索耗时的压力测试。
    /// </para>
    /// <para>
    /// 刻意<b>保证有解</b>：所有墙都不封住最后一行与最后一列，
    /// 因此至少存在一条沿底边绕行的通路。基准测试最怕“用例本身不可达”——
    /// 那样两边都返回不可达，看起来“一致”，其实什么也没测到。
    /// </para>
    /// </summary>
    public static Case Maze()
    {
        var map = GridObstacleMap.From(Grid);

        // 竖墙从第 0 行延伸到第 25 行，留最后 4 行作通道。
        for (var column = 3; column < Grid.Columns - 1; column += 3)
        {
            for (var row = 0; row < Grid.Rows - 4; row++)
            {
                map.SetBlocked(new GridPoint(column, row));
            }
        }

        // 加几道横墙制造额外的死路（不封死通道）。
        for (var column = 0; column < 14; column++)
        {
            map.SetBlocked(new GridPoint(column, 10));
        }

        for (var column = 16; column < Grid.Columns - 1; column++)
        {
            map.SetBlocked(new GridPoint(column, 18));
        }

        return new Case(
            "复杂迷宫",
            map,
            new GridPoint(0, Grid.Rows - 1),
            new GridPoint(Grid.Columns - 1, 0),
            "复杂迷宫：梳齿墙 + 横墙制造大量死路，考察扩展量与搜索耗时");
    }
}
