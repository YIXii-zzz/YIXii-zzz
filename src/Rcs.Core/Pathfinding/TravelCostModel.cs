using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// <b>运动时间成本模型</b>：把「走一格」「转一次弯」折算成现实世界的秒数。
/// <para>
/// <b>为什么要换成时间而不是距离？</b>因为距离不是机器人真正的成本。
/// 对一台必须停车才能转弯的差速机器人来说，<b>转一次 90° 比走一格还费时</b>：
/// </para>
/// <list type="bullet">
///   <item>走一格 0.55 m（v=1.5, a=1.0）：1.483 s</item>
///   <item>转一次 90°（ω=90°/s, α=180°/s²）：1.500 s</item>
/// </list>
/// <para>
/// 用「格数」当代价时，这两件事被当成等价（都是 1 个单位），
/// 于是算法会规划出「格数最少但转弯最多」的路径。而实际执行时，
/// 那条路径要多花好几秒。换成时间代价后，算法自然会偏好
/// 「多走两格直路，也不多转一次弯」——这才是真实机器人司机的选择。
/// </para>
/// <para>
/// <b>这个类是纯函数集合，没有状态。</b>这样做的目的是：
/// 寻路算法（离线、可在测试里精确断言）与机器人运动学（在线、被仿真线程推进）
/// 共用同一套参数与同一组公式，但互不依赖对方的运行时状态。
/// </para>
/// </summary>
public sealed class TravelCostModel
{
    private readonly GridDefinition _grid;
    private readonly RobotPhysicalSpec _spec;
    private readonly double _maxSpeed;
    private readonly double _acceleration;

    /// <param name="grid">栅格定义（决定走一格的距离）。</param>
    /// <param name="spec">车体物理参数（决定转弯耗时）。</param>
    /// <param name="maxSpeed">巡航速度上限（m/s）。</param>
    /// <param name="acceleration">加速度（m/s²）。</param>
    public TravelCostModel(
        GridDefinition grid,
        RobotPhysicalSpec spec,
        double maxSpeed,
        double acceleration)
    {
        ArgumentNullException.ThrowIfNull(grid);
        ArgumentNullException.ThrowIfNull(spec);

        _grid = grid;
        _spec = spec;
        _maxSpeed = Math.Max(maxSpeed, 0.01d);
        _acceleration = Math.Max(acceleration, 1e-4d);
    }

    /// <summary>走一格的距离（米）。</summary>
    public double CellMeters => _grid.CellMeters;

    /// <summary>巡航速度上限（m/s）。</summary>
    public double MaxSpeed => _maxSpeed;

    /// <summary>加速度（m/s²）。</summary>
    public double Acceleration => _acceleration;

    /// <summary>
    /// 直线行驶距离 <paramref name="meters"/> 所需的时间（秒），
    /// 按「加速 → （可能的）匀速 → 减速」梯形/三角形曲线计算。
    /// <para>
    /// 与 <see cref="RobotKinematics"/> 的积分是同一套物理，但这里给的是<b>解析解</b>，
    /// 因为寻路需要在上万次边扩展中保持极低开销，不能靠逐帧积分模拟。
    /// </para>
    /// <para>
    /// 两种情况：
    /// </para>
    /// <list type="bullet">
    ///   <item><b>距离太短</b>（加速到 v_max 再减速回来会超过全程）：
    ///         三角形曲线，峰值速度 √(a·d)，耗时 t = 2√(d/a)。</item>
    ///   <item><b>距离够长</b>：梯形曲线，t = d/v_max + v_max/a
    ///         （加速段与减速段各损失 v_max/(2a) 的时间）。</item>
    /// </list>
    /// </summary>
    public double StraightTimeSeconds(double meters)
    {
        if (meters <= 0d)
        {
            return 0d;
        }

        var critical = (_maxSpeed * _maxSpeed) / _acceleration;
        if (meters <= critical)
        {
            return 2d * Math.Sqrt(meters / _acceleration);
        }

        return (meters / _maxSpeed) + (_maxSpeed / _acceleration);
    }

    /// <summary>
    /// 沿直路<b>再多走一格</b>的边际时间（秒）。默认参数下 = 0.55 / 1.5 ≈ 0.3667 s。
    /// <para>
    /// <b>这里曾用 <c>StraightTimeSeconds(格距)</c>（= 1.4832 s），那是个严重错误。</b>
    /// 它把每一格都当成"完整起步再停车"来算，但机器人实际只在<b>需要转弯的格心</b>才停车，
    /// 直行途中是一路加速到巡航速度连续通过的。端到端实测暴露了后果：
    /// </para>
    /// <list type="bullet">
    ///   <item>预估值高估 <b>3.5 倍</b>（58 格直路预估 87.5 s，实际 25.1 s）；</item>
    ///   <item>更严重的是<b>权衡被扭曲 4 倍</b>：转弯 1.5 s 是精确的，但旧模型认为
    ///         它只值 1.5/1.4832 = 1.01 格，而按巡航速度算实际值 1.5/0.3667 = 4.09 格。
    ///         于是寻路仍然倾向于"多转弯"，正好背离了本次改造的目的。</item>
    /// </list>
    /// <para>
    /// <b>为什么边际值取 <c>格距 / v_max</c> 是对的？</b>连续行驶 L 米的解析解是
    /// <c>t(L) = L/v + v/a</c>（梯形区间），对 L 求导正是 <c>1/v</c>。
    /// 也就是说每多走一米的边际代价就是 1/v，而固定项 <c>v/a</c>（加速到巡航的时间）
    /// 是<b>每段起跑一次</b>的开销，所以它被算进"转弯"那条边里
    /// （转弯必然先停车，之后必须重新加速）——见 <see cref="EdgeCostSeconds"/>。
    /// </para>
    /// <para>
    /// <b>已知偏差（刻意保留，已量化）：</b>
    /// </para>
    /// <list type="bullet">
    ///   <item>路径<b>起点</b>从静止起步的加速开销没有被收取（只在转弯后收），
    ///         因此绝对估计会偏低约 <c>v/a</c> = 1.5 s。</item>
    ///   <item><b>短跑段</b>（如每段只走 1 格）会被高估：模型算
    ///         1×0.3667 + 3.0 = 3.37 s，实际是 1.483 + 1.5 = 2.98 s。
    ///         这个方向的偏差恰好是<b>有利</b>的——它进一步压低阶梯形路径的评分，
    ///         而减少转弯正是我们要的。</item>
    /// </list>
    /// </summary>
    public double CellTimeSeconds => _grid.CellMeters / _maxSpeed;

    /// <summary>
    /// 从静止加速到巡航速度所需的时间（秒）。默认参数下 = 1.5 / 1.0 = 1.5 s。
    /// <para>
    /// 它是 <see cref="StraightTimeSeconds"/> 梯形公式里那个 <c>v/a</c> 固定项：
    /// 一段长直路的总时间是 <c>L/v + v/a</c>，后半截就是这里。
    /// 收取方式是把它绑在<b>转弯边</b>上，因为转弯必须先停车，
    /// 停车之后一定得重新加速到巡航——物理上这笔账就发生在那一刻。
    /// </para>
    /// </summary>
    public double SpinUpTimeSeconds => _maxSpeed / _acceleration;


    /// <summary>
    /// 原地旋转 <paramref name="angleRadians"/> 所需的时间（秒）。
    /// <para>
    /// 直接复用 <see cref="RobotPhysicalSpec.RotationTimeSeconds"/>，
    /// 保证与机器人实际转向用的是<b>同一份公式</b>。
    /// 如果两处各写一份，迟早会出现"寻路以为转一次 1.5 秒、实际转了 2 秒"的偏差。
    /// </para>
    /// </summary>
    public double TurnTimeSeconds(double angleRadians)
        => _spec.RotationTimeSeconds(angleRadians);

    /// <summary>
    /// 从朝向 <paramref name="from"/> 转到 <paramref name="to"/> 的耗时。
    /// <para>
    /// 支持 0°、90°、180°、270° 四种情形。转向器总是选择<b>较短的一侧</b>旋转
    /// （270° 等价于反向 90°），因此实际角度取四分之一圈的整数倍中最小的那个。
    /// </para>
    /// </summary>
    public double TurnTimeBetweenSeconds(GridDirection from, GridDirection to)
    {
        var steps = ((int)to - (int)from + 4) % 4;

        // 0→0 不转；1→90°；2→180°；3→270° 等价于反向 90°。
        var quarterTurns = Math.Min(steps, 4 - steps);
        return TurnTimeSeconds(quarterTurns * Math.PI / 2d);
    }

    /// <summary>
    /// 从 <paramref name="from"/> 移动到 <paramref name="to"/> 的边代价（秒）。
    /// <para>
    /// <b>两种边，两套收费：</b>
    /// </para>
    /// <list type="bullet">
    ///   <item><b>移动边</b>（格子变了）：若方向也变→收 <c>T_turn + T_spinup</c>，再收 <c>T_move</c>；
    ///         方向不变→<b>只收 <c>T_move</c></b>（在巡航中无缝衔接）。</item>
    ///   <item><b>纯转向边</b>（格子不变，只改朝向）：收 <c>T_turn + T_spinup</c>，不收 <c>T_move</c>。</item>
    /// </list>
    /// <para>
    /// <b>为什么转弯要额外收 <c>T_spinup</c>（= v/a = 1.5 s）？</b>
    /// 因为转弯必须先停车，而停车之后一定得重新从静止加速到巡航速度。
    /// 这笔时间在物理上是真实存在的，只是它发生时不在"走"而是"加速"，
    /// 所以必须挂在转弯这个动作上，否则会被彻底漏计。
    /// 它也能从公式上验证：连续行驶 L 米的解析解是 <c>L/v + v/a</c>，
    /// 其中 <c>L/v</c> 是逐格收的移动代价，<c>v/a</c> 正是这里的 spin-up 项。
    /// </para>
    /// <para>
    /// <b>曾经的两个错误，都值得记下来：</b>
    /// </para>
    /// <list type="number">
    ///   <item>把 <c>T_move</c> 无条件加到每条边上，于是每个纯转向边都被多收了一个格时间
    ///         （朝东起步只需转 1 次却算出 8.916 s，多出的正好是 1.483 s）。
    ///         这个错误让算法<b>过度惩罚转向</b>，绕出又长又荒唐的路径——
    ///         而它仍然能到达终点，所以“能到达”的断言抓不到。</item>
    ///   <item>反过来，一度把 <c>T_move</c> 按"每格完整起步停车"算（= 1.483 s），
    ///         导致预估值高估 3.5 倍，并把转弯的相对代价<b>低估 4 倍</b>，
    ///         使寻路仍然偏好多转弯。详见 <see cref="CellTimeSeconds"/>。</item>
    /// </list>
    /// </summary>
    public double EdgeCostSeconds(RobotState from, RobotState to)
    {
        var turned = from.Heading != to.Heading;

        // 转向本身的时间 + 转完后从静止重新加速到巡航的时间。
        // 注意 spin-up 只在真的转了的时候收：同向直行不会停车，自然不需要重新加速。
        var turnTime = turned
            ? TurnTimeBetweenSeconds(from.Heading, to.Heading) + SpinUpTimeSeconds
            : 0d;

        var moveTime = to.Cell != from.Cell ? CellTimeSeconds : 0d;

        return turnTime + moveTime;
    }

    /// <summary>
    /// A* 的启发函数：从 <paramref name="state"/> 到终点格的时间<b>下界</b>。
    /// <para>
    /// <b>可采纳性（admissibility）是 A* 正确性的全部前提</b>：h 一旦高估真实剩余代价，
    /// A* 就可能提前认定某条次优路径已是最优，从而给出错误答案。
    /// </para>
    /// <para>
    /// 这里取<b>最乐观</b>的情形：假设剩下的路全程不需要转弯，于是
    /// </para>
    /// <para>
    /// <c>h = 曼哈顿距离 × 边际移动时间</c>（= d × 格距/v_max）
    /// </para>
    /// <para>
    /// 对默认参数 = d × 0.3667 s。<b>为什么这就是合法的下界？</b>
    /// 因为每条移动边的代价<b>恰好等于</b> <c>CellTimeSeconds</c>（转向另算），
    /// 而从这个格到终点最少需要 d 次移动（曼哈顿距离）。所以真实剩余代价
    /// = 移动总时间 + 转向总时间 ≥ d × CellTimeSeconds = h。可采纳性得证。
    /// </para>
    /// <para>
    /// <b>为什么刻意不把转弯时间算进 h？</b>因为从当前格到终点最少要转几次弯是未知的。
    /// 任何"预估转弯次数 × 转弯耗时"都可能高估（例如终点就在正前方，实际不需转弯，
    /// 但公式算了一次），一旦高估就破坏可采纳性。宁可让 h 松一些、扩展节点多一些，
    /// 也绝不能让最优性出错——这是我在"更快"与"更对"之间的明确取舍。
    /// </para>
    /// <para>
    /// <b>历史记录：</b>这条断言我前后改过两次，每次都走错一个方向：
    /// </para>
    /// <list type="number">
    ///   <item>最初用 <c>d × 格距/v_max</c>（即现在的形式），当时把它当"修紧"——
    ///         但那时移动边按 1.483 s 收，于是 h 只有真实代价的 1/4，
    ///         A* 扩展了 Dijkstra 的 99.8% 状态，几乎退化成盲目搜索。</item>
    ///   <item>我把 h 改成 <c>d × 1.483</c> 以获得一个更紧的下界，A* 确实降到 14.3%。
    ///         但那是因为<b>移动边的价定错了</b>（每格起步停车），不是 h 的功劳。</item>
    ///   <item>现在移动边已改回真实的边际成本 0.3667 s，h 随之回到
    ///         <c>d × 0.3667</c>——此时它<b>恰好等于每格移动代价</b>，
    ///         仍然是最紧的合法下界。数字与第 1 条相同，但此时它是对的。</item>
    /// </list>
    /// </summary>
    public double HeuristicSeconds(RobotState state, GridPoint goal)
    {
        var steps = ManhattanDistance(state.Cell, goal);
        return steps * CellTimeSeconds;
    }

    /// <summary>四邻域曼哈顿距离：|Δ列| + |Δ行|。</summary>
    public static int ManhattanDistance(GridPoint from, GridPoint to)
        => Math.Abs(from.Column - to.Column) + Math.Abs(from.Row - to.Row);
}
