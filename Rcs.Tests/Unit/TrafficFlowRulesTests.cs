using Rcs.Core.Grid;
using Rcs.Core.Pathfinding;
using Xunit;

namespace Rcs.Core.Tests;

public sealed class TrafficFlowRulesTests
{
    private static readonly GridDefinition Grid = GridDefinition.Default;

    [Fact]
    public void 未启用单向流时所有方向自由通行()
    {
        TrafficFlowRules.GlobalOneWayEnabled = false;

        var p = new GridPoint(10, 10);
        // 东西南北均合法
        Assert.True(TrafficFlowRules.IsDirectionAllowed(p, new GridPoint(10, 9)));
        Assert.True(TrafficFlowRules.IsDirectionAllowed(p, new GridPoint(10, 11)));
        Assert.True(TrafficFlowRules.IsDirectionAllowed(p, new GridPoint(9, 10)));
        Assert.True(TrafficFlowRules.IsDirectionAllowed(p, new GridPoint(11, 10)));
    }

    [Fact]
    public void 启用单向流时遵循交替单向车道规则()
    {
        try
        {
            TrafficFlowRules.GlobalOneWayEnabled = true;

            // 偶数列 (Col 10)：允许向南 (Row 10 -> 11)，禁止向北 (Row 10 -> 9)
            var pEvenCol = new GridPoint(10, 10);
            Assert.True(TrafficFlowRules.IsDirectionAllowed(pEvenCol, new GridPoint(10, 11)));
            Assert.False(TrafficFlowRules.IsDirectionAllowed(pEvenCol, new GridPoint(10, 9)));

            // 奇数列 (Col 11)：允许向北 (Row 10 -> 9)，禁止向南 (Row 10 -> 11)
            var pOddCol = new GridPoint(11, 10);
            Assert.True(TrafficFlowRules.IsDirectionAllowed(pOddCol, new GridPoint(11, 9)));
            Assert.False(TrafficFlowRules.IsDirectionAllowed(pOddCol, new GridPoint(11, 11)));

            // 偶数行 (Row 10)：允许向东 (Col 10 -> 11)，禁止向西 (Col 10 -> 9)
            Assert.True(TrafficFlowRules.IsDirectionAllowed(pEvenCol, new GridPoint(11, 10)));
            Assert.False(TrafficFlowRules.IsDirectionAllowed(pEvenCol, new GridPoint(9, 10)));

            // 奇数行 (Row 11)：允许向西 (Col 10 -> 9)，禁止向东 (Col 10 -> 11)
            var pOddRow = new GridPoint(10, 11);
            Assert.True(TrafficFlowRules.IsDirectionAllowed(pOddRow, new GridPoint(9, 11)));
            Assert.False(TrafficFlowRules.IsDirectionAllowed(pOddRow, new GridPoint(11, 11)));

            // 终点直接进站豁免：即便逆向，只要目标格就是终点 goal，允许进站
            var goal = new GridPoint(10, 9);
            Assert.True(TrafficFlowRules.IsDirectionAllowed(pEvenCol, goal, goal: goal));
        }
        finally
        {
            TrafficFlowRules.GlobalOneWayEnabled = false;
        }
    }

    [Fact]
    public void 单向流寻路可成功规划出单向循环绕行路径()
    {
        try
        {
            TrafficFlowRules.GlobalOneWayEnabled = true;

            var map = GridObstacleMap.From(Grid);
            var finder = new AStarPathfinder();

            // 从 (10, 10) 到 (10, 6)
            // 在偶数列 (Col 10) 无法直接向北直冲，必须向东进入行循环，绕一圈到达
            var result = finder.Search(map, new GridPoint(10, 10), new GridPoint(10, 6));

            Assert.True(result.Found, "在单向流规则下应能成功寻路到终点");
            Assert.True(result.Path.Length > 1);

            // 验证整条路径严格满足单向流
            for (var i = 0; i < result.Path.Length - 1; i++)
            {
                var cur = result.Path[i];
                var nxt = result.Path[i + 1];
                var ok = TrafficFlowRules.IsDirectionAllowed(cur, nxt, goal: new GridPoint(10, 6));
                Assert.True(ok, $"路径步 {cur} -> {nxt} 违反单向流规则");
            }
        }
        finally
        {
            TrafficFlowRules.GlobalOneWayEnabled = false;
        }
    }
}
