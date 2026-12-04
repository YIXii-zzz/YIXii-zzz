using Rcs.Checks;
using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Rcs.Core.Robots;

namespace Rcs.Core.Checks;

/// <summary>
/// 寻路算法的行为验证：对 Dijkstra 与 A* 跑同一批用例，直接对比两者结论。
/// <para>
/// <b>为什么必须两个算法同时跑？</b>因为它们的最优性应该完全一致 ——
/// 只要启发函数可采纳，A* 找到的路径长度必须与 Dijkstra 逐格相同。
/// 这个「两者等价」本身就是最强的正确性证据：任何一方写错都会立刻暴露。
/// </para>
/// </summary>
internal static class PathfindingChecks
{
    public static void Run()
    {
        CheckBasicOptimality();
        CheckBothAlgorithmsAgree();
        CheckObstacleAvoidance();
        CheckForcedDetour();
        CheckUnreachable();
        CheckStartEqualsGoal();
        CheckStartOnObstacle();
        CheckStarSearchIsMoreFocused();
        CheckAlgorithmsTakeDifferentRoutes();
        CheckHeuristicAdmissibility();
        CheckPathIsContiguous();
        CheckMapNotMutated();
        CheckDemoMapScenario();
        CheckRerouteFromMidway();
        CheckCurrentCellTracksAutoPosition();
    }

    /// <summary>无障碍时，最短路径长度应当等于曼哈顿距离（这是下界，且无障碍时可达）。</summary>
    private static void CheckBasicOptimality()
    {
        var map = new GridObstacleMap(20, 20);
        var start = new GridPoint(0, 0);
        var goal = new GridPoint(9, 5);

        foreach (var finder in Finders())
        {
            var result = finder.Search(map, start, goal);
            var expected = 9 + 5;

            Check.True($"{finder.Name} 无障碍时找得到路径", result.Found);
            Check.Near($"{finder.Name} 路径长度 = 曼哈顿距离", expected, result.Cost);
            Check.Equal($"{finder.Name} 路径点数 = 长度+1", expected + 1, result.Path.Length);
            Check.Equal($"{finder.Name} 首点为起点", start, result.Path[0]);
            Check.Equal($"{finder.Name} 末点为终点", goal, result.Path[^1]);
        }
    }

    /// <summary>
    /// 同一张带障碍地图上，两种算法给出的路径长度必须完全相同。
    /// 这是「A* 没有因为贪心而选错路」的核心证据。
    /// </summary>
    private static void CheckBothAlgorithmsAgree()
    {
        var map = GridObstacleMap.CreateDemo(GridDefinition.Default);

        var cases = new (GridPoint From, GridPoint To)[]
        {
            (new GridPoint(0, 29), new GridPoint(29, 0)),
            (new GridPoint(2, 2), new GridPoint(27, 27)),
            (new GridPoint(10, 20), new GridPoint(25, 3)),
            (new GridPoint(29, 29), new GridPoint(0, 0)),
        };

        foreach (var (from, to) in cases)
        {
            var dijkstra = new DijkstraPathfinder().Search(map, from, to);
            var aStar = new AStarPathfinder().Search(map, from, to);

            Check.True($"({from.Column},{from.Row})→({to.Column},{to.Row}) 两算法都找到路径",
                dijkstra.Found && aStar.Found);
            Check.Near(
                $"({from.Column},{from.Row})→({to.Column},{to.Row}) 两算法代价一致",
                dijkstra.Cost,
                aStar.Cost);
        }
    }

    /// <summary>
    /// 路径绝对不能穿过障碍。逐点检查，而不是只看长度 —— 长度对了但仍穿墙是典型错误。
    /// <para>
    /// 这里<b>不能</b>断言「代价必定大于曼哈顿距离」：本演示地图的货架之间留有缺口，
    /// 存在只往目标方向走（不回头）的折线路径，那种情况下代价恰好等于曼哈顿距离。
    /// 两个算法的代价一样就该是下界，比下界小才是错。
    /// </para>
    /// </summary>
    private static void CheckObstacleAvoidance()
    {
        var map = GridObstacleMap.CreateDemo(GridDefinition.Default);
        var start = new GridPoint(0, 29);
        var goal = new GridPoint(29, 0);

        foreach (var finder in Finders())
        {
            var result = finder.Search(map, start, goal);
            var blockedHits = result.Path.Count(map.IsBlocked);

            Check.Equal($"{finder.Name} 路径不穿过任何障碍", 0, blockedHits);

            // 曼哈顿距离是四邻域下的理论下界，任何正确结果都不可能比它更短。
            var lowerBound = AStarPathfinder.Heuristic(start, goal);
            Check.True($"{finder.Name} 代价不低于理论下界（{result.Cost} >= {lowerBound}）",
                result.Cost >= lowerBound);
        }
    }

    /// <summary>
    /// 强制绕行用例：起点与终点在同一行，中间被堵住一格。
    /// <para>
    /// 此时可走的矩形退化成一条线，唯一办法是「离开这一行、绕过去、再回来」，
    /// 必然发生回头路。因此代价必须严格大于曼哈顿距离，且能算出精确值：
    /// 横向 10 步 + 上下各 1 步 = 12。
    /// </para>
    /// </summary>
    private static void CheckForcedDetour()
    {
        var map = new GridObstacleMap(20, 5);
        map.SetBlocked(new GridPoint(5, 0));

        var start = new GridPoint(0, 0);
        var goal = new GridPoint(10, 0);
        var lowerBound = AStarPathfinder.Heuristic(start, goal);

        foreach (var finder in Finders())
        {
            var result = finder.Search(map, start, goal);

            Check.True($"{finder.Name} 堵一格时仍找得到路径", result.Found);
            Check.True($"{finder.Name} 被迫绕行（代价 {result.Cost} > 下界 {lowerBound}）",
                result.Cost > lowerBound);
            Check.Near($"{finder.Name} 绕行代价精确为 12", 12, result.Cost);
            Check.Equal($"{finder.Name} 绕行路径不穿过障碍格", 0, result.Path.Count(map.IsBlocked));
        }
    }

    /// <summary>终点被完全围死时必须判定不可达，而不是返回一条穿墙的假路径。</summary>
    private static void CheckUnreachable()
    {
        var map = new GridObstacleMap(10, 10);

        // 用障碍把 (5,5) 的四邻全部封死。
        var goal = new GridPoint(5, 5);
        foreach (var neighbor in new[]
        {
            new GridPoint(5, 4), new GridPoint(5, 6), new GridPoint(4, 5), new GridPoint(6, 5),
        })
        {
            map.SetBlocked(neighbor);
        }

        foreach (var finder in Finders())
        {
            var result = finder.Search(map, new GridPoint(0, 0), goal);

            Check.True($"{finder.Name} 终点被围死时判定不可达", !result.Found);
            Check.Equal($"{finder.Name} 不可达时路径为空", 0, result.Path.Length);
            Check.True($"{finder.Name} 不可达时代价为无穷", double.IsPositiveInfinity(result.Cost));
            Check.True($"{finder.Name} 不可达时仍然搜索过节点", result.VisitedCount > 0);
        }
    }

    /// <summary>起点等于终点：返回单点路径，不应该跑整套搜索。</summary>
    private static void CheckStartEqualsGoal()
    {
        var map = new GridObstacleMap(10, 10);
        var cell = new GridPoint(4, 7);

        foreach (var finder in Finders())
        {
            var result = finder.Search(map, cell, cell);

            Check.True($"{finder.Name} 起终点相同时算找到路径", result.Found);
            Check.Equal($"{finder.Name} 起终点相同时路径只有一个点", 1, result.Path.Length);
            Check.Near($"{finder.Name} 起终点相同时代价为 0", 0, result.Cost);
        }
    }

    /// <summary>起点落在障碍里属于非法输入，必须安全返回不可达而不是崩溃或死循环。</summary>
    private static void CheckStartOnObstacle()
    {
        var map = new GridObstacleMap(10, 10);
        map.SetBlocked(new GridPoint(2, 2));

        foreach (var finder in Finders())
        {
            var result = finder.Search(map, new GridPoint(2, 2), new GridPoint(8, 8));
            Check.True($"{finder.Name} 起点在障碍上时返回不可达", !result.Found);
        }
    }

    /// <summary>
    /// A* 的核心价值：在同一张地图上，扩展节点数应明显少于 Dijkstra。
    /// <para>
    /// 这是启发函数「有用」的直接证据。若某次重写把 h 弄丢或弄成常数，
    /// A* 的扩展数会退化成和 Dijkstra 一样，这条断言就会失败。
    /// </para>
    /// </summary>
    private static void CheckStarSearchIsMoreFocused()
    {
        var map = GridObstacleMap.CreateDemo(GridDefinition.Default);
        var start = new GridPoint(0, 29);
        var goal = new GridPoint(29, 0);

        var dijkstra = new DijkstraPathfinder().Search(map, start, goal);
        var aStar = new AStarPathfinder().Search(map, start, goal);

        Check.True(
            $"A* 扩展节点少于 Dijkstra（{aStar.VisitedCount} < {dijkstra.VisitedCount}）",
            aStar.VisitedCount < dijkstra.VisitedCount);

        // 留 30% 余量：不同实现细节会影响具体数字，但「明显更少」这个性质必须稳定成立。
        Check.True(
            $"A* 扩展量至少少 30%（省 {100.0 * (dijkstra.VisitedCount - aStar.VisitedCount) / dijkstra.VisitedCount:F1}%）",
            aStar.VisitedCount <= dijkstra.VisitedCount * 0.7);
    }

    /// <summary>
    /// 两个算法在演示地图上应当走出<b>不同</b>的具体路径。
    /// <para>
    /// 这一点常被误解：很多人以为「两个算法结果必然一样」。
    /// 准确的说法是「最短路径<b>长度</b>必然一样」，但等长的最短路径往往有多条，
    /// 两个算法的选哪一条取决于它们扩展节点的顺序。
    /// </para>
    /// <para>
    /// 本断言把实测结论固化下来：演示地图上两者代价都是 58 格，但路径在第 6 步分岔，
    /// A* 倾向于先朝目标（右上）方向贴近，Dijkstra 则按涟漪顺序向四周铺开。
    /// 如果有人把两个算法的差异改掉（比如误让 Dijkstra 也用启发函数），这里会立刻报警。
    /// </para>
    /// </summary>
    private static void CheckAlgorithmsTakeDifferentRoutes()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);
        var start = new GridPoint(0, grid.Rows - 1);
        var goal = new GridPoint(grid.Columns - 1, 0);

        var dijkstra = new DijkstraPathfinder().Search(map, start, goal);
        var aStar = new AStarPathfinder().Search(map, start, goal);

        Check.True("两算法都找到路径", dijkstra.Found && aStar.Found);

        // 代价必须相同 —— 这是最优性的定义，任何一方算错都会暴露。
        Check.Near("两算法最短长度相同（最优性一致）", dijkstra.Cost, aStar.Cost);

        // 路径的具体走法必须不同 —— 这是「可分辨」的前提。
        var identical = dijkstra.Path.SequenceEqual(aStar.Path);
        Check.True("两算法走出的具体路线不同（便于肉眼分辨）", !identical);

        if (identical)
        {
            return;
        }

        // 找出第一个分岔点，输出出来便于人工核对。
        var divergence = 0;
        while (divergence < Math.Min(dijkstra.Path.Length, aStar.Path.Length)
            && dijkstra.Path[divergence] == aStar.Path[divergence])
        {
            divergence++;
        }

        Check.True(
            $"首个分岔点在第 {divergence} 步"
            + $"（Dijkstra={dijkstra.Path[divergence].Column},{dijkstra.Path[divergence].Row}；"
            + $"A*={aStar.Path[divergence].Column},{aStar.Path[divergence].Row}）",
            divergence > 0 && divergence < Math.Min(dijkstra.Path.Length, aStar.Path.Length));

        // 两条路径都必须是合法的（不穿障碍、逐步相邻），否则"不同"没有意义。
        foreach (var (name, result) in new[] { ("Dijkstra", dijkstra), ("A*", aStar) })
        {
            Check.Equal($"{name} 不同路线仍然不穿障碍", 0, result.Path.Count(map.IsBlocked));
        }
    }

    /// <summary>
    /// 直接验证曼哈顿启发函数的可采纳性：对地图上任意空格，h 都不超过真实最短代价。
    /// 这是 A* 能保证最优的数学前提，值得单独断言。
    /// </summary>
    private static void CheckHeuristicAdmissibility()
    {
        var map = GridObstacleMap.CreateDemo(GridDefinition.Default);
        var goal = new GridPoint(29, 0);
        var dijkstra = new DijkstraPathfinder();

        var violations = 0;
        var sampled = 0;

        // 抽样验证：全图 900 格逐个跑 Dijkstra 太慢，取固定步长抽样即可覆盖各类地形。
        for (var row = 0; row < map.Rows; row += 2)
        {
            for (var column = 0; column < map.Columns; column += 2)
            {
                var cell = new GridPoint(column, row);
                if (map.IsBlocked(cell))
                {
                    continue;
                }

                var actual = dijkstra.Search(map, cell, goal);
                if (!actual.Found)
                {
                    continue;
                }

                sampled++;
                if (AStarPathfinder.Heuristic(cell, goal) > actual.Cost + 1e-9)
                {
                    violations++;
                }
            }
        }

        Check.True($"抽样验证 h 可采纳（{sampled} 个格，违规 {violations} 个）", violations == 0);
        Check.True($"抽样数量足够（{sampled} 个格）", sampled > 150);
    }

    /// <summary>
    /// 路径连通性：相邻两点必须恰好相差一格（四邻域）。
    /// 有些实现会「跳格」（比如把中间点省略），那样机器人沿路径走会瞬移。
    /// </summary>
    private static void CheckPathIsContiguous()
    {
        var map = GridObstacleMap.CreateDemo(GridDefinition.Default);

        foreach (var finder in Finders())
        {
            var result = finder.Search(map, new GridPoint(0, 29), new GridPoint(29, 0));

            var broken = 0;
            for (var i = 1; i < result.Path.Length; i++)
            {
                var delta = Math.Abs(result.Path[i].Column - result.Path[i - 1].Column)
                    + Math.Abs(result.Path[i].Row - result.Path[i - 1].Row);

                if (delta != 1)
                {
                    broken++;
                }
            }

            Check.Equal($"{finder.Name} 路径逐步相邻（无跳格）", 0, broken);
        }
    }

    /// <summary>
    /// 算法必须是只读的：不能修改传入的地图。
    /// 否则同一张地图连续算两次，第二次结果就会变。
    /// </summary>
    private static void CheckMapNotMutated()
    {
        var map = GridObstacleMap.CreateDemo(GridDefinition.Default);
        var before = map.BlockedCount;
        var start = new GridPoint(0, 29);
        var goal = new GridPoint(29, 0);

        foreach (var finder in Finders())
        {
            finder.Search(map, start, goal);
        }

        Check.Equal("寻路不改变地图障碍数", before, map.BlockedCount);
        Check.True("演示地图确实有障碍", before > 0);
    }

    /// <summary>
    /// 课题要求的完整场景：左下角出发、右上角为目的、中间有货架。
    /// 这一条是对「用户需求是否真的被满足」的端到端确认。
    /// </summary>
    private static void CheckDemoMapScenario()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);

        // 行号向下增长，所以「左下角」是 (0, Rows-1)，「右上角」是 (Columns-1, 0)。
        var start = new GridPoint(0, grid.Rows - 1);
        var goal = new GridPoint(grid.Columns - 1, 0);

        Check.True("起点（左下角）本身不是障碍", !map.IsBlocked(start));
        Check.True("终点（右上角）本身不是障碍", !map.IsBlocked(goal));

        foreach (var finder in Finders())
        {
            var result = finder.Search(map, start, goal);
            Check.True($"{finder.Name} 能完成课题场景（左下角→右上角）", result.Found);
            Check.True($"{finder.Name} 场景路径不含障碍", result.Path.All(p => !map.IsBlocked(p)));
        }
    }

    /// <summary>
    /// 回归本 bug 的核心：自动巡航走到一半时切换算法，新路径必须从<b>当前位置</b>接上，
    /// 而不是把机器人拽回出发地再重走一遍。
    /// <para>
    /// 复现路径与现场操作完全一致：
    /// 用 A* 从左上角出发去右下角 → 推进一段时间让机器人走到中途 →
    /// 换成 Dijkstra 重新规划 → 检查新路径的首点。
    /// </para>
    /// </summary>
    private static void CheckRerouteFromMidway()
    {
        var grid = GridDefinition.Default;
        var map = GridObstacleMap.CreateDemo(grid);

        using var robot = new Robot(1, grid, new GridPoint(0, grid.Rows - 1), GridDirection.East);
        robot.SetObstacleMap(map);
        robot.Pathfinder = new AStarPathfinder();

        var goal = new GridPoint(grid.Columns - 1, 0);
        robot.NavigateTo(goal);

        // 推进到中途。速度 1.5 m/s、每格 0.55 m，约 0.37 s 走一格；
        // 推进 5 秒足以走十几格，但仍远未到达终点。
        for (var i = 0; i < 500; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
        }

        var cellBeforeSwitch = robot.CurrentCell;
        var snapshotBefore = robot.Snapshot;

        // 关键前提：此时确实已经离开出发地，否则这条用例没有意义。
        Check.True(
            $"机器人已离开出发地（当前格 {cellBeforeSwitch.Column},{cellBeforeSwitch.Row}）",
            cellBeforeSwitch != new GridPoint(0, grid.Rows - 1));

        Check.True("机器人此刻仍在移动", snapshotBefore.IsMoving);

        // 切换算法并重新规划到同一目的地。
        robot.Pathfinder = new DijkstraPathfinder();
        var result = robot.NavigateTo(goal);

        Check.True("改道后仍能找到路径", result.Found);

        var snapshotAfter = robot.Snapshot;

        // (a) 位置本身绝不能因为改道而被瞬移。
        Check.Near("改道不改变机器人坐标 X", snapshotBefore.XMeters, snapshotAfter.XMeters, 1e-6);
        Check.Near("改道不改变机器人坐标 Y", snapshotBefore.YMeters, snapshotAfter.YMeters, 1e-6);

        // (b) 真正的判据是**路径的第二个点**，不是第一个。
        //     快照的第一个点永远等于当前位置（由 CreateSnapshot 直接填入 _x/_y），
        //     它与"寻路从哪一格开始"无关，所以用它做断言是无效的 —— 这一点我踩过。
        //     第二个点才是寻路算法给出的第一个格心，它能直接暴露"起点被算成了原点"。
        var secondWorld = snapshotAfter.RouteWorld[1];
        var secondCell = new GridPoint(
            (int)Math.Round(secondWorld.X / grid.CellMeters, MidpointRounding.AwayFromZero),
            (int)Math.Round(secondWorld.Y / grid.CellMeters, MidpointRounding.AwayFromZero));

        var originCell = new GridPoint(0, grid.Rows - 1);
        Check.True(
            $"改道后路径第二点不是出发地（{secondCell.Column},{secondCell.Row} ≠ {originCell.Column},{originCell.Row}）",
            secondCell != originCell);

        // 它还必须从眼前接上：新路径第一个格心在前方、且距离不超过制动可达范围。
        // 【阈值修订·经用户确认】旧阈值"≤2 格"钉的是"紧邻当前格"，但高速改道时
        // 紧邻格心刹不住（v²/(2a) > 2 格），会瞬停。方案 A 取制动可达的前方格心，
        // 故上限按物理推导：制动距离折算格数 + 当前格到其格心的残余(≤1) + 取整余量(1)。
        // 既排除"从老远拉过来"，也容纳制动可达拐点。
        var gap = Math.Abs(secondCell.Column - cellBeforeSwitch.Column)
            + Math.Abs(secondCell.Row - cellBeforeSwitch.Row);

        var brakeCells = (int)Math.Ceiling(
            (snapshotBefore.SpeedMetersPerSecond * snapshotBefore.SpeedMetersPerSecond)
            / (2d * robot.Acceleration * grid.CellMeters));
        var maxGap = Math.Max(2, brakeCells + 2);

        Check.True(
            $"改道后路径从当前位置接上（第二点距当前格 {gap} 格 ≤ {maxGap}）",
            gap <= maxGap);

        // (c) 最终仍要能到达目的地。
        Check.Equal("改道后路径末点仍是目的地", goal, result.Path[^1]);

        var cellAfter = robot.CurrentCell;
        Check.True(
            $"改道后位置仍在中途（{cellAfter.Column},{cellAfter.Row}），距出发地很远",
            cellAfter != originCell);
    }

    /// <summary>
    /// 直接验证「当前格」这个属性在自动巡航中会跟着位置走。
    /// <para>
    /// 这是上面那个 bug 的根因检查：修复前 <c>CurrentCell</c>（以及它背后的
    /// <c>_train.Cell</c>）在自动模式下永远停在出发格，所以寻路总是从原点开始。
    /// </para>
    /// </summary>
    private static void CheckCurrentCellTracksAutoPosition()
    {
        var grid = GridDefinition.Default;
        using var robot = new Robot(1, grid, new GridPoint(0, grid.Rows - 1), GridDirection.East);

        robot.Pathfinder = new AStarPathfinder();
        var goal = new GridPoint(grid.Columns - 1, 0);
        robot.NavigateTo(goal);

        var start = robot.CurrentCell;
        Check.Equal("自动寻路起步时当前格就是出发格", new GridPoint(0, grid.Rows - 1), start);

        // 走一段后当前格必须前进。
        for (var i = 0; i < 300; i++)
        {
            robot.Advance(Robot.SimulationStepSeconds);
        }

        var midway = robot.CurrentCell;
        Check.True(
            $"自动巡航中当前格随之前进（{start.Column},{start.Row} → {midway.Column},{midway.Row}）",
            midway != start);

        // 当前格必须与快照坐标一致，否则"格"与"米"两个视角会互相矛盾。
        //
        // 【判据不能用 Round，也不该用 GridCellGeometry.CellAt】
        // 用 GridCellGeometry.CellAt 会变成同义反复：Robot 内部就是调它，
        // 测试与实现共用同一份逻辑，实现错了测试也照样绿（反向验证时确认过）。
        // 因此这里用【不变量】而不是重复换算：格心坐标必须落在该格中心的
        // 半个格宽邻域内，即 |x − (c+0.5)·cell| ≤ cell/2。这直接表达了
        // “格号与米坐标描述的是同一个位置”这个业务事实。
        var snapshot = robot.Snapshot;
        var halfCell = grid.CellMeters / 2d;

        Check.True(
            $"当前格列号与快照一致（列 {midway.Column}，格心距 {Math.Abs(snapshot.XMeters - ((midway.Column + 0.5) * grid.CellMeters)):F4}m）",
            Math.Abs(snapshot.XMeters - ((midway.Column + 0.5) * grid.CellMeters)) <= halfCell + 1e-6);

        Check.True(
            $"当前格行号与快照一致（行 {midway.Row}，格心距 {Math.Abs(snapshot.YMeters - ((midway.Row + 0.5) * grid.CellMeters)):F4}m）",
            Math.Abs(snapshot.YMeters - ((midway.Row + 0.5) * grid.CellMeters)) <= halfCell + 1e-6);
    }

    /// <summary>两种算法实例，供每个用例统一遍历。</summary>
    private static IPathfinder[] Finders() => new IPathfinder[]
    {
        new DijkstraPathfinder(),
        new AStarPathfinder(),
    };
}
