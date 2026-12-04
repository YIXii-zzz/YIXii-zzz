using Xunit;
using Rcs.Core.Grid;
using Rcs.Core.Navigation;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Tests;

/// <summary>
/// 适配器接入的验证：把朝向感知（时间代价）寻路器包成通用 <see cref="IPathfinder"/>，
/// 让机器人不必改动就能用上时间代价。
/// <para>
/// 要验证的三条核心命题，每条都对应一个真实的失败模式：
/// </para>
/// <list type="number">
///   <item><b>语义不串</b>：<c>Cost</c> 仍是格数、<c>CostSeconds</c> 才是秒。
///         两者混淆会让状态栏把 87 秒写成「87 格」。</item>
///   <item><b>朝向真的生效</b>：同一张图、同一起终点，只因朝向不同就必须给出
///         不同的时间代价。否则适配器只是个空壳。</item>
///   <item><b>旧行为不变</b>：几何寻路的结果不受任何影响（这条由既有
///         158 条断言保证，这里额外抽查关键项）。</item>
/// </list>
/// </summary>
public sealed class OrientedAdapterTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    private static readonly GridObstacleMap Map = GridObstacleMap.CreateDemo(Grid);

    private static readonly RobotPhysicalSpec Spec = RobotPhysicalSpec.ForGrid(Grid);

    private static TravelCostModel NewModel() => new(Grid, Spec, maxSpeed: 1.5, acceleration: 1.0);

    private static OrientedPathfinderAdapter NewAdapter(
        IOrientedPathfinder? inner = null,
        GridDirection heading = GridDirection.East)
        => OrientedPathfinderAdapter.Create(
            inner ?? new OrientedAStarPathfinder(),
            Grid,
            Spec,
            1.5,
            1.0,
            heading);

    // ───────────────────────── 语义不串 ─────────────────────────

    /// <summary>
    /// 适配后 <c>Cost</c> 必须仍是「格数」而不是秒。
    /// <para>
    /// 这条断言存在的原因很具体：<c>PathfindingResult.Cost</c> 的语义被状态栏、
    /// 路径配色和十余条既有断言共同依赖。若适配时把秒填进 <c>Cost</c>，
    /// 程序不会报任何错，只会在界面上显示「代价 87 格」——而那是 87 秒。
    /// </para>
    /// </summary>
    [Fact]
    public void 适配后的格数代价必须是移动格数而不是秒()
    {
        var adapter = NewAdapter();
        var from = new GridPoint(0, Grid.Rows - 1);
        var to = new GridPoint(Grid.Columns - 1, 0);

        var result = adapter.Search(Map, from, to);

        Assert.True(result.Found);

        // 走过的格数 = 路径点数 - 1，且都是整数。
        Assert.Equal(result.Path.Length - 1, (int)result.Cost);

        // 【不能断言「秒数 > 格数」】
        // 我最初写的是 `CostSeconds > Cost`，理由是「87 格 vs 87 秒量级不同」。
        // 那是旧模型的产物：当时每格按 1.483 s 收费，秒数必然大于格数。
        // 改成边际成本后每格只要 0.3667 s，这条断言在小目标上会假失败。
        //
        // 真正要守的是「单位没串」，用等式更好：秒数必须能由格数与转弯数精确复算。
        // 一旦有人把秒塞进 Cost，或把格数塞进 CostSeconds，这个等式立刻不成立。
        var model = NewModel();
        var turnCost = model.TurnTimeSeconds(Math.PI / 2) + model.SpinUpTimeSeconds;
        var expected = (result.MoveCount * model.CellTimeSeconds) + (result.TurnCount * turnCost);

        Assert.Equal(expected, result.CostSeconds!.Value, 6);
        Assert.Equal(result.MoveCount, (int)result.Cost);
    }

    [Fact]
    public void 适配后必须同时给出秒数与转弯次数()
    {
        var adapter = NewAdapter();
        var result = adapter.Search(Map, new GridPoint(0, Grid.Rows - 1), new GridPoint(Grid.Columns - 1, 0));

        Assert.True(result.Found);
        Assert.True(result.HasTimeEstimate, "适配器必须给出时间预估");

        var model = NewModel();
        var turnCost = model.TurnTimeSeconds(Math.PI / 2) + model.SpinUpTimeSeconds;
        var expected = (result.MoveCount * model.CellTimeSeconds) + (result.TurnCount * turnCost);

        Assert.Equal(expected, result.CostSeconds!.Value, 6);
    }

    // ───────────────────────── 朝向生效 ─────────────────────────

    /// <summary>
    /// 同一张地图、同一个起终点，仅起始朝向不同，时间代价就必须不同。
    /// <para>
    /// 这是整个改造的立身之本：若这一条不成立，说明适配器没有把朝向传下去，
    /// 时间代价寻路退化成了几何寻路——而它仍能给出正确路径，
    /// 所以「能到达」「路径合法」这类断言全都抓不到。
    /// </para>
    /// </summary>
    [Fact]
    public void 仅起始朝向不同时间代价就必须不同()
    {
        // 起点在左下角，目标在正右方：朝东不用转，朝西要掉头。
        var from = new GridPoint(0, Grid.Rows - 1);
        var to = new GridPoint(Grid.Columns - 1, Grid.Rows - 1);

        var east = NewAdapter(heading: GridDirection.East).Search(Map, from, to);
        var west = NewAdapter(heading: GridDirection.West).Search(Map, from, to);

        Assert.True(east.Found);
        Assert.True(west.Found);
        Assert.True(
            west.CostSeconds > east.CostSeconds,
            $"朝西 {west.CostSeconds:F3}s 不应 ≤ 朝东 {east.CostSeconds:F3}s");
    }

    /// <summary>
    /// 起点朝向由属性写入后，下一次搜索必须立刻生效。
    /// <para>
    /// 这条守的是「实时朝向注入」这条通道：<see cref="Robot"/> 在每次规划前写
    /// <c>StartHeading</c>。若属性写不进内部状态（例如只读了构造时的值），
    /// 寻路就会一直用初始朝向，而那是机器人刚启动时的朝向——早已过时。
    /// </para>
    /// </summary>
    [Fact]
    public void 写入的起始朝向必须在下一次搜索生效()
    {
        var adapter = NewAdapter(heading: GridDirection.East);
        var from = new GridPoint(0, Grid.Rows - 1);
        var to = new GridPoint(Grid.Columns - 1, Grid.Rows - 1);

        var before = adapter.Search(Map, from, to).CostSeconds!.Value;

        adapter.StartHeading = GridDirection.West;
        var after = adapter.Search(Map, from, to).CostSeconds!.Value;

        Assert.True(after > before, $"改写朝向后时间应从 {before:F3}s 增加到更大，实得 {after:F3}s");
    }

    /// <summary>
    /// 朝向差 180°（掉头）应比差 90° 多花时间。
    /// <para>
    /// 转向耗时按旋转角算：90° 为 1.5 s，180° 为 2.5 s。若适配器把朝向
    /// 粗暴地量化成「同/不同」两态，两者就会被算成一样。
    /// </para>
    /// </summary>
    [Fact]
    public void 掉头应比转九十度更耗时()
    {
        var from = new GridPoint(0, Grid.Rows - 1);
        var to = new GridPoint(Grid.Columns - 1, Grid.Rows - 1);

        var north = NewAdapter(heading: GridDirection.North).Search(Map, from, to).CostSeconds!.Value;
        var west = NewAdapter(heading: GridDirection.West).Search(Map, from, to).CostSeconds!.Value;

        // 朝北 → 需右转 90°；朝西 → 需掉头 180°。
        Assert.True(west > north, $"掉头 {west:F3}s 应大于转90° {north:F3}s");
    }

    // ───────────────────────── 与几何寻路的关系 ─────────────────────────

    /// <summary>
    /// 时间最优必须在时间维度上不劣于几何寻路。
    /// <para>
    /// 几何路径按同一时间模型折算后，就是「让机器人真的照那条路开」的耗时。
    /// 时间最优若比它还慢，说明搜索有缺陷。
    /// </para>
    /// </summary>
    [Fact]
    public void 适配后的时间最优不应慢于几何路径折算时间()
    {
        var from = new GridPoint(0, Grid.Rows - 1);
        var to = new GridPoint(Grid.Columns - 1, 0);
        var heading = GridDirection.East;

        var geometric = new AStarPathfinder().Search(Map, from, to);
        var timed = NewAdapter(heading: heading).Search(Map, from, to);

        Assert.True(geometric.Found);
        Assert.True(timed.Found);

        var geometricTime = RouteTime(geometric.Path, heading);
        Assert.True(
            timed.CostSeconds <= geometricTime + 1e-6,
            $"时间最优 {timed.CostSeconds:F3}s 慢于几何路径折算 {geometricTime:F3}s");
    }

    /// <summary>把一条格子路径按时间模型折算成「真的开一遍」的秒数。</summary>
    private static double RouteTime(GridPoint[] path, GridDirection startHeading)
    {
        if (path.Length < 2)
        {
            return 0d;
        }

        var model = NewModel();
        var turnCost = model.TurnTimeSeconds(Math.PI / 2) + model.SpinUpTimeSeconds;
        var heading = startHeading;
        var quarterTurns = 0;

        for (var i = 1; i < path.Length; i++)
        {
            var columnDelta = path[i].Column - path[i - 1].Column;
            var rowDelta = path[i].Row - path[i - 1].Row;
            var direction = columnDelta > 0 ? GridDirection.East
                : columnDelta < 0 ? GridDirection.West
                : rowDelta > 0 ? GridDirection.South
                : GridDirection.North;

            var steps = Math.Abs((int)direction - (int)heading) % 4;
            quarterTurns += Math.Min(steps, 4 - steps);
            heading = direction;
        }

        return ((path.Length - 1) * model.CellTimeSeconds) + (quarterTurns * turnCost);
    }

    // ───────────────────────── 模型参数实时性 ─────────────────────────

    /// <summary>
    /// 成本模型必须按「取用时」的参数构造，而不是构造适配器时固化。
    /// <para>
    /// 界面上的最高速度与加速度是可实时调整的。若模型被固化，用户改完速度后
    /// 寻路仍在用旧参数——两者的不一致不会报错，只会让「预计 N 秒」
    /// 与实际跑出来的时间慢慢脱节。
    /// </para>
    /// <para>
    /// <b>为什么用「改加速度」而不是「改最高速度」来验证？</b>
    /// 我最初写的是提速 10 倍，结果两种速度下总时间<b>完全相同</b>（87.5279 s）。
    /// 起初以为是模型固化了参数，实测发现那是<b>正确的物理</b>：
    /// 单格 0.55 m 远小于临界距离 v²/a（v=1.5 时 2.25 m，v=15 时 225 m），
    /// 全程处于<b>三角形速度曲线</b>区间，此时 <c>t = 2√(d/a)</c> <b>与最高速度无关</b>——
    /// 因为车根本加速不到那个速度就该刹车了。
    /// </para>
    /// <para>
    /// 加速度则始终有效（三角形区间的耗时直接由它决定），因此用它来验证
    /// 「参数是否实时生效」才是可靠的。
    /// </para>
    /// </summary>
    [Fact]
    public void 成本模型应取用时的参数而非构造时固化()
    {
        var acceleration = 1.0;
        var adapter = new OrientedPathfinderAdapter(
            new OrientedAStarPathfinder(),
            () => new TravelCostModel(Grid, Spec, 1.5, acceleration),
            GridDirection.East);

        var from = new GridPoint(0, Grid.Rows - 1);
        var to = new GridPoint(Grid.Columns - 1, 0);

        var slow = adapter.Search(Map, from, to).CostSeconds!.Value;

        // 加速度提到 4 倍：三角形区间耗时 t=2√(d/a) 应缩短到一半（直行部分）。
        acceleration = 4.0;
        var fast = adapter.Search(Map, from, to).CostSeconds!.Value;

        Assert.True(
            fast < slow,
            $"加速度提高后 {fast:F3}s 应小于 {slow:F3}s，模型可能固化了旧参数");
    }

    // ───────────────────────── 名称与不可达 ─────────────────────────

    [Fact]
    public void 适配器名称必须直接透传以便界面配色()
    {
        Assert.Equal("A*·时间", NewAdapter(new OrientedAStarPathfinder()).Name);
        Assert.Equal("Dijkstra·时间", NewAdapter(new OrientedDijkstraPathfinder()).Name);
    }

    [Fact]
    public void 不可达时不得给出时间预估()
    {
        // 手工造一张图：把 (2,2) 四周全封住。
        var map = new GridObstacleMap(5, 5);
        map.SetBlocked(new GridPoint(1, 2));
        map.SetBlocked(new GridPoint(3, 2));
        map.SetBlocked(new GridPoint(2, 1));
        map.SetBlocked(new GridPoint(2, 3));

        var adapter = NewAdapter();
        var result = adapter.Search(map, new GridPoint(0, 0), new GridPoint(2, 2));

        Assert.False(result.Found);
        Assert.False(result.HasTimeEstimate, "不可达时不应报一个时间数字");
    }

    /// <summary>
    /// 起点即终点：时间应为 0，且不得因为没有转向而报 NaN。
    /// </summary>
    [Fact]
    public void 起点即终点时时间应为零()
    {
        var cell = new GridPoint(5, 20);
        var result = NewAdapter().Search(Map, cell, cell);

        Assert.True(result.Found);
        Assert.Equal(0d, result.CostSeconds);
        Assert.Equal(0, result.TurnCount);
    }
}
