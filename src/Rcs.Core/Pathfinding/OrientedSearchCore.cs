using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// 朝向感知的搜索骨架：状态是「格 + 朝向」，边代价由 <see cref="TravelCostModel"/> 给出。
/// <para>
/// <b>为什么不直接改 <see cref="GridSearchCore"/>？</b>
/// 那个类是现有 37 条寻路测试的被测对象。改造它意味着同时改动算法、测试基线
/// 与 UI 显示，三者混在一次提交里，一旦出问题很难定位是哪一层错了。
/// </para>
/// <para>
/// 新建一份骨架带来两个实质好处：
/// </para>
/// <list type="number">
///   <item><b>旧算法零风险。</b>纯格子版 A*/Dijkstra 保持原样，可以继续作为对照组——
///         这非常有用，因为它让我们能直接对比「同一条路径，几何代价 vs 时间代价分别怎么选」。</item>
///   <item><b>职责更清晰。</b>本类的每一次决策都与朝向、转弯、加减速有关，
///         读者不会在通用骨架里看到一堆"仅朝向感知需要"的分支。</item>
/// </list>
/// <para>
/// 代价是两份相似的循环。我认为这个代价可以接受：两份骨架的差异点
/// （状态类型、邻域生成、边代价）恰好就是本次改造的全部内容，
/// 而它们共有的部分（优先队列、惰性删除、前驱回溯）各只有十几行。
/// </para>
/// <para>
/// <b>搜索结构与原版完全一致</b>：<c>gScore</c> 一维数组、<c>cameFrom</c> 前驱数组、
/// <c>closed</c> 已确定集、<see cref="PriorityQueue{TElement,TPriority}"/> + 惰性删除。
/// 唯一改变的是三件事：
/// </para>
/// <list type="number">
///   <item>状态从 <see cref="GridPoint"/> 变成 <see cref="RobotState"/>（含朝向）；</item>
///   <item>数组下标从 <c>row*width+col</c> 变成 <c>(row*width+col)*4+heading</c>；</item>
///   <item>边代价从常量 <c>1</c> 变成 <c>T_move + T_turn</c>（秒）。</item>
/// </list>
/// </summary>
internal static class OrientedSearchCore
{
    /// <summary>
    /// 执行一次朝向感知的最佳优先搜索。
    /// </summary>
    /// <param name="map">含障碍的地图。</param>
    /// <param name="start">起始状态（含起点格与当前车头朝向）。</param>
    /// <param name="goal">终点格（不要求朝向）。</param>
    /// <param name="model">时间代价模型。</param>
    /// <param name="priorityOf">
    /// 优先级函数：给定 <c>g</c>（已花时间）与 <c>h</c>（预计剩余时间），返回排序键。
    /// <b>这是 Dijkstra 与 A* 唯一的差异点</b>：前者返回 <c>g</c>，后者返回 <c>g + h</c>。
    /// </param>
    /// <param name="useHeuristic">是否计算启发值（Dijkstra 传 false 可省掉无用的 h 计算）。</param>
    public static OrientedPathfindingResult Search(
        GridObstacleMap map,
        RobotState start,
        GridPoint goal,
        TravelCostModel model,
        Func<double, double, double> priorityOf,
        bool useHeuristic = true)
    {
        ArgumentNullException.ThrowIfNull(map);
        ArgumentNullException.ThrowIfNull(model);
        ArgumentNullException.ThrowIfNull(priorityOf);

        var stopwatch = System.Diagnostics.Stopwatch.StartNew();

        if (map.IsBlocked(start.Cell) || map.IsBlocked(goal))
        {
            return OrientedPathfindingResult.Failed(0, stopwatch.Elapsed.TotalMilliseconds);
        }

        var columns = map.Columns;
        var stateCount = columns * map.Rows * 4;

        var gScore = new double[stateCount];
        Array.Fill(gScore, double.PositiveInfinity);

        var cameFrom = new RobotState[stateCount];

        // 【必须有独立的"是否已有前驱"标记】
        // 改造中这里只靠 `<c>default</c>` 当哨兵，结果撞了车：
        // <c>default(RobotState)</c> 恰好是 ((0,0), North)，而这是一个完全合法的真实状态。
        // 于是当路径真的经过格 (0,0) 朝北时，回溯会误判"前驱未设置"并截断路径，
        // 实测得到“从 (0,29) 走到 (29,0) 只花了 29 格”这种几何上不可能的结 果
        // （曼哈顿距离是 58）。
        //
        // 用一个 bool 数组显式记录，就不会与任何合法状态冲突，而且成本极低。
        var hasCameFrom = new bool[stateCount];

        var closed = new bool[stateCount];

        // 【扩展格数：只记「第一次入队的几何格」，与朝向无关】
        //
        // 这个数组的长度是「格数」，不是「格数 × 4」。同一格的 4 个朝向
        // 无论谁先入队，都只让计数加 1。于是它满足两条硬边界：
        //   · 上界 = 总格数（一格最多贡献 1，绝不会像状态数那样冲到 3600）；
        //   · 下界 = 路径不同格数（路上每格必然入过队，否则回溯不出这条路）。
        //
        // 曾经用 VisitedCount / 4 折算，得到「走 58 格却只扩展 24 格」——
        // 折算假定每格都展开全部 4 个朝向，而 A* 大量格子只展开 1~2 个朝向。
        // 也曾经把状态数直接当格数打印，得到「扩展 3026 格」而上限只有 900。
        // 两个反常方向相反，根子都是没区分「状态」和「格」。实测就不会有这个问题。
        var enqueuedCell = new bool[columns * map.Rows];
        var expandedCells = 0;

        gScore[start.Index(columns)] = 0d;

        var open = new PriorityQueue<RobotState, double>();
        open.Enqueue(start, priorityOf(0d, useHeuristic ? model.HeuristicSeconds(start, goal) : 0d));
        enqueuedCell[(start.Cell.Row * columns) + start.Cell.Column] = true;
        expandedCells = 1;

        var visited = 0;

        while (open.Count > 0)
        {
            var current = open.Dequeue();
            var currentIndex = current.Index(columns);

            if (closed[currentIndex])
            {
                continue;
            }

            closed[currentIndex] = true;
            visited++;

            // 到达终点：朝向无所谓，任何一个朝向停在目标格都算到达。
            if (current.Cell == goal)
            {
                var states = Reconstruct(cameFrom, hasCameFrom, start, current, columns);

                return new OrientedPathfindingResult(
                    states,
                    OrientedPathfindingResult.ExtractPath(states),
                    gScore[currentIndex],
                    MoveCount: OrientedPathfindingResult.CountMoves(states),
                    TurnCount: OrientedPathfindingResult.CountTurns(states),
                    visited,
                    stopwatch.Elapsed.TotalMilliseconds,
                    expandedCells);
            }

            var currentG = gScore[currentIndex];

            foreach (var neighbor in Neighbors(map, current, goal))
            {
                var neighborIndex = neighbor.Index(columns);
                if (closed[neighborIndex])
                {
                    continue;
                }

                // 边代价 = 转向时间 + 走一格时间。这是本次改造的核心：
                // 代价不再是"一格 = 1"，而是真实的秒数。
                var edge = model.EdgeCostSeconds(current, neighbor);
                var tentativeG = currentG + edge;

                if (tentativeG >= gScore[neighborIndex])
                {
                    continue;
                }

                gScore[neighborIndex] = tentativeG;
                cameFrom[neighborIndex] = current;
                hasCameFrom[neighborIndex] = true;

                var h = useHeuristic ? model.HeuristicSeconds(neighbor, goal) : 0d;
                open.Enqueue(neighbor, priorityOf(tentativeG, h));

                // 按「格」而不是按「格×朝向」去重：这一格只要有任何一个朝向入过队，
                // 就算搜索碰过它，之后另外 3 个朝向入队都不再累加。
                var neighborCellIndex = (neighbor.Cell.Row * columns) + neighbor.Cell.Column;
                if (!enqueuedCell[neighborCellIndex])
                {
                    enqueuedCell[neighborCellIndex] = true;
                    expandedCells++;
                }
            }
        }

        return OrientedPathfindingResult.Failed(
            visited, stopwatch.Elapsed.TotalMilliseconds, expandedCells);
    }

    /// <summary>
    /// 生成 <paramref name="current"/> 的所有可行后继状态。
    /// <para>
    /// <b>候选动作只有三种，而且每种都对应真实机器人的一个动作：</b>
    /// </para>
    /// <list type="number">
    ///   <item><b>直行</b>：保持朝向，前进一格。代价 = 0 转弯 + T_move。</item>
    ///   <item><b>左转</b>：不移动，只把朝向转 90°。代价 = T_turn（约 1.5 s）。</item>
    ///   <item><b>右转</b>：同上，转向另一侧。</item>
    /// </list>
    /// <para>
    /// <b>为什么"转向"单独成为一种边，而不是把转弯并进移动里？</b>
    /// 因为物理上转向与移动是<b>两件独立的事</b>：机器人必须先停在格心、
    /// 原地转到新方向，然后才能起步前进。把它们合成一条边会让代价算不准
    /// （合成的边无法表达"转了弯但还没走"这个中间状态），
    /// 也会让回溯出的路径缺少转向信息，机器人执行时就不知道该在哪一格转。
    /// </para>
    /// <para>
    /// <b>掉头（180°）由两条 90° 转向边组成</b>，代价 1.5 + 1.5 = 3.0 s，
    /// 而 <see cref="TravelCostModel.TurnTimeBetweenSeconds"/> 算 180° 是 2.5 s。
    /// 这两者不一致是<b>有意</b>的：真实机器人原地掉头可以一次转 180°（2.5 s），
    /// 也可以分两次 90°（3.0 s）。搜索里选择"分两步"，是因为 90° 转角
    /// 是唯一的原子动作，这样路径序列与机器人的转向指令一一对应。
    /// 代价上的 0.5 s 差异属于保守估计。
    /// </para>
    /// </summary>
    private static IEnumerable<RobotState> Neighbors(GridObstacleMap map, RobotState current, GridPoint goal)
    {
        // 1) 直行：保持朝向，前进一格（必须在地图内且非障碍，且符合单向流规则）。
        var ahead = current.ForwardCell();
        if (map.Contains(ahead)
            && !map.IsBlocked(ahead)
            && !IsWorkstationTransitBlocked(map, current.Cell, ahead, goal)
            && TrafficFlowRules.IsDirectionAllowed(current.Cell, ahead, goal))
        {
            yield return new RobotState(ahead, current.Heading);
        }

        // 2) 原地左转 / 右转：位置不变，只有朝向改变。
        //    转向本身不需要检查障碍——但需要保证当前格本身可站立，
        //    这在入队时已经由 closed/可达性保证（能到这里就说明站得住）。
        yield return new RobotState(current.Cell, current.Heading.TurnLeft());
        yield return new RobotState(current.Cell, current.Heading.TurnRight());
    }

    /// <summary>
    /// 仓储地图上的<b>工作台禁穿</b>判定：
    /// 工作台虽然在物理上不是硬障碍物，但只有小车交付货物进站和在工位出生出站时才可以经过工作台；
    /// 寻路时绝不可以将工作台视为普通道路从上面走过。
    /// </summary>
    internal static bool IsWorkstationTransitBlocked(
        GridObstacleMap map, GridPoint from, GridPoint to, GridPoint goal)
    {
        if (map.Columns != WarehouseLayout.WarehouseColumns || map.Rows != WarehouseLayout.WarehouseRows)
        {
            return false;
        }

        var toWs = WarehouseLayout.FindWorkstation(to);
        if (toWs is null)
        {
            return false;
        }

        // to 落在某个工作台内部：
        // 只有两种情况合法：
        // 1. 交付货物：本轮目的地 goal 正是该工作台内部，允许进入该目标工位；
        // 2. 出生与驶离：当前所在格 from 就在该工作台内部，允许驶离。
        // 其余任何情况（包括去其他工作台放货而路过本格、或者去货架/泊位普通穿行），一律视为阻挡！
        bool isDeliverToThisWs = toWs.Contains(goal);
        bool isExitFromThisWs = toWs.Contains(from);

        return !(isDeliverToThisWs || isExitFromThisWs);
    }

    /// <summary>
    /// 从终点状态沿 cameFrom 回溯到起点，再反转为「起点 → 终点」顺序。
    /// </summary>
    /// <param name="cameFrom">前驱状态数组。</param>
    /// <param name="hasCameFrom">前驱是否已设置；必须独立于状态值判断（理由见搜索主循环里的注释）。</param>
    private static RobotState[] Reconstruct(
        RobotState[] cameFrom,
        bool[] hasCameFrom,
        RobotState start,
        RobotState goal,
        int columns)
    {
        var reversed = new List<RobotState> { goal };
        var cursor = goal;

        while (cursor != start)
        {
            var index = cursor.Index(columns);

            // 防御：前驱链断裂时返回已收集的部分，而不是无限循环。
            // 正常情况下能到达终点就一定有完整前驱链，这里只是保险。
            if (!hasCameFrom[index])
            {
                break;
            }

            cursor = cameFrom[index];
            reversed.Add(cursor);
        }

        reversed.Reverse();
        return reversed.ToArray();
    }
}
