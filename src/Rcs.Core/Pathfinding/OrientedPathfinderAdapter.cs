using Rcs.Core.Grid;
using Rcs.Core.Robots;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// 把「朝向感知（时间代价）寻路器」适配成通用的 <see cref="IPathfinder"/>。
/// <para>
/// <b>为什么需要这一层适配？</b>因为 <see cref="IOrientedPathfinder"/> 的入口签名
/// 需要一个<b>起始朝向</b>（<see cref="RobotState"/>），而 <see cref="IPathfinder"/>
/// 只有起点格。两者的信息量不同，无法直接互换。
/// </para>
/// <para>
/// 有两种办法让机器人用上时间代价：
/// </para>
/// <list type="number">
///   <item><b>改接口</b>，给 <see cref="IPathfinder.Search"/> 加一个朝向参数。
///         代价是：4 个已有实现全部要改签名，全部调用点也要跟着改，
///         而其中绝大多数场景（如离线对比两种算法的格数）根本没有朝向概念。</item>
///   <item><b>加一层适配</b>，由适配器在调用时提供起始朝向。旧接口、旧实现、
///         旧调用点<b>一行都不用动</b>，新能力作为可选项插进来。</item>
/// </list>
/// <para>
/// 这里选后者。它符合一条更普遍的判断标准：<b>新增能力时，优先让它成为
/// 「可选项」而不是「必需项」</b>——必需项会强迫所有现存代码跟着变，
/// 而可选项只在真正需要的场合出现。
/// </para>
/// </summary>
/// <remarks>
/// 起始朝向是<b>可变</b>的（<see cref="StartHeading"/> 有 setter），而不是构造时固定。
/// 因为这正是把「机器人当前朝哪」注入寻路的通道：<see cref="Robot"/> 在每次规划前
/// 把实时朝向写进来，于是「同一张地图、同一个起终点，只因当前朝向不同就给出不同路径」
/// 这件事才成立——而它正是时间代价的全部意义所在。
/// </remarks>
public sealed class OrientedPathfinderAdapter : IPathfinder
{
    private readonly IOrientedPathfinder _inner;
    private readonly Func<TravelCostModel> _modelFactory;
    private volatile GridDirection _startHeading;

    /// <param name="inner">被适配的朝向感知寻路器。</param>
    /// <param name="modelFactory">
    /// 成本模型工厂。用工厂而不是直接收一个模型实例，是因为成本模型的参数
    /// （最高速度、加速度）在界面上是<b>可实时调整</b>的。若构造时就把模型固化，
    /// 用户改了速度上限后寻路仍在用旧参数，界面与规划就会不一致。
    /// </param>
    /// <param name="startHeading">初始朝向；默认朝东（与机器人初始朝向一致）。</param>
    public OrientedPathfinderAdapter(
        IOrientedPathfinder inner,
        Func<TravelCostModel> modelFactory,
        GridDirection startHeading = GridDirection.East)
    {
        _inner = inner ?? throw new ArgumentNullException(nameof(inner));
        _modelFactory = modelFactory ?? throw new ArgumentNullException(nameof(modelFactory));
        _startHeading = startHeading;
    }

    /// <inheritdoc />
    public string Name => _inner.Name;

    /// <summary>
    /// 规划时视作机器人的当前朝向。写入线程与规划线程可能不同，因此用 volatile。
    /// </summary>
    public GridDirection StartHeading
    {
        get => _startHeading;
        set => _startHeading = value;
    }

    /// <inheritdoc />
    public PathfindingResult Search(GridObstacleMap map, GridPoint start, GridPoint goal)
    {
        ArgumentNullException.ThrowIfNull(map);

        var oriented = _inner.Search(
            map,
            new RobotState(start, _startHeading),
            goal,
            _modelFactory());

        return PathfindingResult.FromOriented(oriented);
    }

    /// <summary>
    /// 用 robots 规格与运动参数构造一个标准适配器。
    /// <para>
    /// 把「成本模型该怎么建」收在这里，调用方（无论是窗体还是断言）
    /// 就不必各自拼一遍参数，也就不会出现两边参数不一致的偏差。
    /// </para>
    /// </summary>
    /// <param name="inner">被适配的朝向感知寻路器。</param>
    /// <param name="grid">栅格定义。</param>
    /// <param name="spec">车体物理参数。</param>
    /// <param name="maxSpeed">巡航速度上限（m/s），应与机器人实际使用的一致。</param>
    /// <param name="acceleration">加速度（m/s²），应与机器人实际使用的一致。</param>
    /// <param name="startHeading">初始朝向。</param>
    public static OrientedPathfinderAdapter Create(
        IOrientedPathfinder inner,
        GridDefinition grid,
        RobotPhysicalSpec spec,
        double maxSpeed,
        double acceleration,
        GridDirection startHeading = GridDirection.East)
    {
        ArgumentNullException.ThrowIfNull(grid);

        return new OrientedPathfinderAdapter(
            inner,
            () => new TravelCostModel(grid, spec, maxSpeed, acceleration),
            startHeading);
    }
}
