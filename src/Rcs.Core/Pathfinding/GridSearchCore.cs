using Rcs.Core.Grid;

namespace Rcs.Core.Pathfinding;

/// <summary>
/// Dijkstra 与 A* 共用的搜索骨架。
/// <para>
/// <b>为什么两个算法要共用一份骨架？</b>因为它们的结构完全相同，
/// 唯一区别是「从开放集里先取哪个节点」所依据的排序键：
/// </para>
/// <list type="bullet">
///   <item><b>Dijkstra</b> 只按 <c>g</c>（起点到该点的实际代价）排序 —— 盲目但绝对可靠；</item>
///   <item><b>A*</b> 按 <c>f = g + h</c> 排序，<c>h</c> 是该点到终点的估计代价 —— 有方向感。</item>
/// </list>
/// <para>
/// 把这份「共同骨架」（邻居扩展、松弛、父节点记录、路径回溯）抽出来，
/// 两个算法各自的类就只剩十几行，而且差异点被压缩到<b>一个委托</b>上，
/// 读者能一眼看出「哦，这两个算法唯一的区别就是优先级怎么算」。
/// 这比复制两份几十行的循环更容易看懂，也更不容易改错。
/// </para>
/// </summary>
internal static class GridSearchCore
{
    /// <summary>
    /// 执行一次通用的最佳优先搜索。
    /// </summary>
    /// <param name="map">含障碍的地图。</param>
    /// <param name="start">起点。</param>
    /// <param name="goal">终点。</param>
    /// <param name="priorityOf">
    /// 优先级函数：给定一个节点的 <c>g</c>（实际代价）与 <c>h</c>（启发估计），
    /// 返回该节点在开放集中的排序键。<b>这是两个算法唯一的差异点。</b>
    /// </param>
    /// <param name="heuristicToGoal">
    /// 启发函数：估算某格到终点的代价。Dijkstra 会传入「恒为 0」，
    /// 这样 <c>f = g + 0 = g</c>，自然退化成纯按 g 排序。
    /// </param>
    /// <returns>搜索结果，含路径与统计信息。</returns>
    public static PathfindingResult Search(
        GridObstacleMap map,
        GridPoint start,
        GridPoint goal,
        Func<double, double, double> priorityOf,
        Func<GridPoint, double> heuristicToGoal)
    {
        ArgumentNullException.ThrowIfNull(map);
        ArgumentNullException.ThrowIfNull(priorityOf);
        ArgumentNullException.ThrowIfNull(heuristicToGoal);

        var stopwatch = System.Diagnostics.Stopwatch.StartNew();

        // 起点或终点落在障碍上（或越界）时直接判定不可达。
        // 这类前置校验放在算法入口，比让算法在内部绕圈要清晰得多。
        if (map.IsBlocked(start) || map.IsBlocked(goal))
        {
            return PathfindingResult.Failed(0, stopwatch.Elapsed.TotalMilliseconds);
        }

        // 起点即终点：返回只含起点的路径，代价为 0。
        // 扩展格数记 1——起点确实入过队，不能报 0，否则「扩展格数 ≥ 路径格数」会假失败。
        if (start == goal)
        {
            return new PathfindingResult(
                new[] { start },
                0,
                VisitedCount: 1,
                stopwatch.Elapsed.TotalMilliseconds,
                ExpandedCells: 1);
        }

        var width = map.Columns;

        // gScore 用一维数组而不是字典：栅格地图的节点是稠密的，
        // 数组下标 = row * Columns + column，读写是 O(1) 且没有哈希开销。
        // 初始值 +∞ 表示「尚未发现」。
        var gScore = new double[width * map.Rows];
        Array.Fill(gScore, double.PositiveInfinity);

        // cameFrom 记录每个节点的前驱，用于最后从终点回溯出完整路径。
        // 只存前驱而不是「整条路径列表」，是把内存从 O(路径长²) 降到 O(节点数)。
        var cameFrom = new GridPoint[width * map.Rows];

        // closed 标记「已最终确定最短距离」的节点，防止重复扩展。
        var closed = new bool[width * map.Rows];

        // 【扩展格数：只记「第一次入队的几何格」】
        // 这与 closed（出队去重）是两件不同的事，必须分开：
        //   · closed 决定「这个节点还要不要再扩展」——出队时判定；
        //   · 本数组决定「这个格子算不算被搜索碰过」——入队时判定。
        //
        // 为什么按入队而不是按出队？因为一个格子可能被反复入队
        // （每发现一条更短的路就重新入队一次，这是惰性删除的代价），
        // 若按入队次数计数会超过总格数；若按出队计数则会漏掉
        // 「已入队但搜索提前结束、始终没轮到它」的格子。
        // 按「第一次入队」去重，上界恰好是总格数，下界恰好是路径格数。
        var enqueued = new bool[width * map.Rows];
        var expandedCells = 0;

        gScore[Index(start, width)] = 0;

        // .NET 的 PriorityQueue 是二叉最小堆：出队 O(log n)，入队 O(log n)。
        // 元素是「格子 + 优先级」，优先级小的先出。
        var open = new PriorityQueue<GridPoint, double>();
        open.Enqueue(start, priorityOf(0, heuristicToGoal(start)));
        enqueued[Index(start, width)] = true;
        expandedCells = 1;

        var visited = 0;

        while (open.Count > 0)
        {
            var current = open.Dequeue();
            var currentIndex = Index(current, width);

            // 惰性删除（lazy deletion）：同一个节点可能因为更优路径被发现而多次入队。
            // 这里跳过已经确定过的旧条目，是 Dijkstra/A* 的标准做法，
            // 好处是不需要在 PriorityQueue 里做「修改已有元素优先级」这种昂贵操作。
            if (closed[currentIndex])
            {
                continue;
            }

            closed[currentIndex] = true;
            visited++;

            // 出队时第一次到达终点，其 g 就是最短代价。
            // 这是 Dijkstra 的核心性质：优先队列保证此刻弹出的是全图当前最小 g。
            // 对 A* 而言，只要启发函数是「可采纳的」（不高估），结论同样成立。
            if (current == goal)
            {
                return new PathfindingResult(
                    Reconstruct(cameFrom, start, goal, width),
                    gScore[currentIndex],
                    visited,
                    stopwatch.Elapsed.TotalMilliseconds,
                    ExpandedCells: expandedCells);
            }

            var currentG = gScore[currentIndex];

            foreach (var neighbor in map.Neighbors(current))
            {
                if (OrientedSearchCore.IsWorkstationTransitBlocked(map, current, neighbor, goal))
                {
                    continue;
                }

                if (!TrafficFlowRules.IsDirectionAllowed(current, neighbor, goal))
                {
                    continue;
                }

                var neighborIndex = Index(neighbor, width);
                if (closed[neighborIndex])
                {
                    continue;
                }

                // 四邻域且每步长度相同，所以边的代价恒为 1。
                // 若将来加入「传送带加速」这类机制，把这里换成变量代价即可，骨架不用动。
                var tentativeG = currentG + 1d;

                // 松弛（relaxation）：只有新路径更短时才更新并记录前驱。
                if (tentativeG >= gScore[neighborIndex])
                {
                    continue;
                }

                gScore[neighborIndex] = tentativeG;
                cameFrom[neighborIndex] = current;
                open.Enqueue(neighbor, priorityOf(tentativeG, heuristicToGoal(neighbor)));

                // 只有该格「第一次入队」才计数。后续因为找到更短路而重新入队时
                // enqueued 已为 true，不再累加——这正是上界不超过总格数的保证。
                if (!enqueued[neighborIndex])
                {
                    enqueued[neighborIndex] = true;
                    expandedCells++;
                }
            }
        }

        // 开放集空了还没到终点，说明终点被障碍完全围死。
        return PathfindingResult.Failed(
            visited, stopwatch.Elapsed.TotalMilliseconds, expandedCells);
    }

    /// <summary>
    /// 四邻域下的曼哈顿距离：|Δ列| + |Δ行|。
    /// <para>
    /// <b>为什么用曼哈顿而不是欧氏距离？</b>
    /// 机器人只能上下左右走，每格代价为 1，所以从 A 到 B 至少要走的步数
    /// <b>正好等于</b>横纵距离之和。用欧氏距离会低估（√2 小于 2），
    /// 虽然仍然可采纳但更松散，搜索方向感更弱、扩展的节点更多。
    /// 曼哈顿距离在这里是最紧的可采纳启发函数，因此 A* 效果最好。
    /// </para>
    /// <para>
    /// 「可采纳（admissible）」的含义是估计值<b>永不高估</b>真实代价。
    /// 一旦高估，A* 可能提前认定某条次优路径已经最优，从而给出错误答案。
    /// </para>
    /// </summary>
    public static double ManhattanDistance(GridPoint from, GridPoint to)
        => Math.Abs(from.Column - to.Column) + Math.Abs(from.Row - to.Row);

    /// <summary>把二维坐标摊平成一维下标。</summary>
    private static int Index(GridPoint cell, int width) => (cell.Row * width) + cell.Column;

    /// <summary>
    /// 从终点沿 cameFrom 回溯到起点，再反转成「起点 → 终点」的顺序。
    /// </summary>
    private static GridPoint[] Reconstruct(GridPoint[] cameFrom, GridPoint start, GridPoint goal, int width)
    {
        var reversed = new List<GridPoint> { goal };
        var cursor = goal;

        // 循环必然终止：cameFrom 构成一棵树，不会出现环。
        while (cursor != start)
        {
            cursor = cameFrom[Index(cursor, width)];
            reversed.Add(cursor);
        }

        reversed.Reverse();
        return reversed.ToArray();
    }
}
