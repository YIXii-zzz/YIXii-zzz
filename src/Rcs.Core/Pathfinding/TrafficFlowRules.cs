using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// 全局路网单向交通流拓扑规则（One-Way Traffic Flow Rule）：
/// 针对标准仓储网格布局，提供主干道单向流向约束，
/// 从而从寻路起点彻底消除双向对顶（Head-to-Head）和路口反向顶牛死锁。
/// </summary>
public static class TrafficFlowRules
{
    /// <summary>
    /// 全局单向流规则是否处于激活状态（可在单机测试中自由开关，默认按需启用）。
    /// <para>
    /// <b>为什么用 [ThreadStatic] 而不是普通静态字段：</b>这是进程级共享的状态，
    /// 测试框架会并行跑不同测试类，一个用例把单向流打开后，另一个正在寻路的用例
    /// 会突然被判「这段方向不允许」——表现为寻路直接失败（CostSeconds 为 null），
    /// 且单独跑该用例又一切正常，极难定位。改成按线程隔离后，
    /// 「开关单向流」的作用域自然收敛到发起它的那个线程（生产环境里 UI 主线程
    /// 与仿真线程各自独立，也符合「谁开谁负责」的语义）。
    /// </para>
    /// </summary>
    [ThreadStatic]
    private static bool _globalOneWayEnabled;

    /// <summary>
    /// 全局单向流规则是否处于激活状态（可在单机测试中自由开关，默认按需启用）。
    /// </summary>
    public static bool GlobalOneWayEnabled
    {
        get => _globalOneWayEnabled;
        set => _globalOneWayEnabled = value;
    }

    /// <summary>
    /// 判定从 <paramref name="from"/> 移动到 <paramref name="to"/> 是否符合单向交通流规则。
    /// <para>
    /// <b>规则模型（交替单向循环网格）：</b>
    /// <list type="bullet">
    ///   <item><b>纵向通道（南北流）：</b>偶数列允许向南行进；奇数列允许向北行进；</item>
    ///   <item><b>横向通道（东西流）：</b>偶数行允许向东行进；奇数行允许向西行进；</item>
    ///   <item><b>终点与近邻容错：</b>当移动的目标格即为最终目标 <paramref name="goal"/>，或处于起点周围时，豁免单向限制以保证“最后一格”随时可达。</item>
    /// </list>
    /// </para>
    /// </summary>
    public static bool IsDirectionAllowed(GridPoint from, GridPoint to, GridPoint? goal = null)
    {
        if (!GlobalOneWayEnabled)
        {
            return true;
        }

        // 工作台工位区豁免：工位是可驶入的作业区，不是主干道。
        // 不豁免的话「从工位正中心直行开出」会被行列奇偶限制判成逆行，
        // 车连门都出不了（工位中心列 0 为偶列只准向南）。
        // 注意：本方法拿到的是格号，无法判断地图尺寸；「禁穿工作台」这条
        // 只属于 36×24 仓储地图的规则，放在 <see cref="IsWorkstationTransitBlocked"/>
        // 里由持有 <see cref="GridDefinition"/> 的调用方判定。
        if (WarehouseLayout.IsWorkstationCell(from) || WarehouseLayout.IsWorkstationCell(to))
        {
            return true;
        }

        // 终点直接进站豁免：无论终点在哪一行哪一列，最后一格都允许开入
        if (goal.HasValue && to == goal.Value)
        {
            return true;
        }

        var dc = to.Column - from.Column;
        var dr = to.Row - from.Row;

        // 纵向移动 (dc == 0)
        if (dc == 0)
        {
            if (dr > 0)
            {
                // 向南移动 (dr = +1)：偶数列允许向南
                return (from.Column % 2) == 0;
            }
            if (dr < 0)
            {
                // 向北移动 (dr = -1)：奇数列允许向北
                return (from.Column % 2) != 0;
            }
        }

        // 横向移动 (dr == 0)
        if (dr == 0)
        {
            if (dc > 0)
            {
                // 向东移动 (dc = +1)：偶数行允许向东
                return (from.Row % 2) == 0;
            }
            if (dc < 0)
            {
                // 向西移动 (dc = -1)：奇数行允许向西
                return (from.Row % 2) != 0;
            }
        }

        return true;
    }
}
