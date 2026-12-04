using Rcs.Core.Grid;
using Rcs.Core.Traffic;
using Xunit;

namespace Rcs.Core.Tests;

public sealed class AtomicReservationTests
{
    private static readonly GridDefinition Grid = new(30, 30, 0.55);

    [Fact]
    public void 全部资源空闲时原子申请必须一次性全部成功()
    {
        var manager = new TrafficResourceManager(Grid);
        var r1 = new TrafficResource(1, "路口 1", TrafficResourceType.Intersection, new HashSet<GridPoint> { new(10, 10) }, new HashSet<GridPoint> { new(9, 10), new(10, 9) });
        var r2 = new TrafficResource(2, "通道 1", TrafficResourceType.NarrowCorridor, new HashSet<GridPoint> { new(10, 11), new(10, 12), new(10, 13) }, new HashSet<GridPoint> { new(10, 10), new(10, 14) });
        manager.AddResource(r1);
        manager.AddResource(r2);

        var req = new AtomicReservationRequest(
            RobotId: 1,
            RequestTimeSeconds: 0d,
            EstimatedArrivalSeconds: 1d,
            EstimatedTotalTransitSeconds: 2d,
            PriorityScore: 10d,
            TravelDirection: GridDirection.South,
            TargetResources: new[] { r1, r2 },
            TrajectoryCells: new GridPoint[] { new(10, 10), new(10, 11), new(10, 12), new(10, 13) });

        var result = manager.TryAcquireAtomically(req);

        Assert.True(result.Succeeded);
        Assert.True(r1.IsHeldBy(1));
        Assert.True(r2.IsHeldBy(1));
        Assert.Contains(1, manager.GetHeldResourceIds(1));
        Assert.Contains(2, manager.GetHeldResourceIds(1));
    }

    [Fact]
    public void 任一资源不可用时原子申请必须全盘回滚不留下任何半持有()
    {
        var manager = new TrafficResourceManager(Grid);
        var r1 = new TrafficResource(1, "路口 1", TrafficResourceType.Intersection, new HashSet<GridPoint> { new(10, 10) }, new HashSet<GridPoint> { new(9, 10) });
        var r2 = new TrafficResource(2, "路口 2", TrafficResourceType.Intersection, new HashSet<GridPoint> { new(10, 12) }, new HashSet<GridPoint> { new(10, 11) });
        manager.AddResource(r1);
        manager.AddResource(r2);

        // 先让 R02 把路口 2 占住
        r2.Grant(new ResourceRequest(2, 0d, 0.5d, 2d, 100d, GridDirection.North, new List<GridPoint> { new(10, 12) }));
        Assert.True(r2.IsHeldBy(2));

        // R01 尝试原子申请 [r1, r2]
        var req = new AtomicReservationRequest(
            RobotId: 1,
            RequestTimeSeconds: 0d,
            EstimatedArrivalSeconds: 1d,
            EstimatedTotalTransitSeconds: 2d,
            PriorityScore: 10d,
            TravelDirection: GridDirection.South,
            TargetResources: new[] { r1, r2 },
            TrajectoryCells: new GridPoint[] { new(10, 10), new(10, 12) });

        var result = manager.TryAcquireAtomically(req);

        // 断言：原子申请失败，且绝不能把 r1 占住！
        Assert.False(result.Succeeded);
        Assert.Equal(2, result.BlockingResourceId);
        Assert.False(r1.IsHeldBy(1), "回滚保证：r1 绝不能处于半持有状态！");
        Assert.Empty(manager.GetHeldResourceIds(1));
    }
}
