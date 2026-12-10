using Rcs.Core.Grid;
using Xunit;

namespace Rcs.Core.Tests;

public class ParkingLayoutTests
{
    [Fact]
    public void ParkingLayout_SlotCoordinates_AreValidSingleDepthBays()
    {
        Assert.NotEmpty(ParkingLayout.TopParkingSlots);
        Assert.NotEmpty(ParkingLayout.BottomParkingSlots);
        Assert.Equal(16, ParkingLayout.AllSlots.Length);

        // 验证全部泊位位于 Row 0 (顶部) 或 Row 23 (底部)，单格深度，正前方直连主干道
        foreach (var slot in ParkingLayout.TopParkingSlots)
        {
            Assert.Equal(0, slot.Row);
            Assert.True(slot.Column >= 4 && slot.Column < 36);
            Assert.True(ParkingLayout.IsParkingSlot(slot));
        }

        foreach (var slot in ParkingLayout.BottomParkingSlots)
        {
            Assert.Equal(23, slot.Row);
            Assert.True(slot.Column >= 4 && slot.Column < 36);
            Assert.True(ParkingLayout.IsParkingSlot(slot));
        }
    }

    [Fact]
    public void ParkingLayout_PickAvailableSlot_PicksNearestAndAvoidsClaimed()
    {
        var current = new GridPoint(5, 1);
        var claimed = new HashSet<GridPoint>
        {
            new GridPoint(4, 0) // 把最近的占掉
        };

        var best = ParkingLayout.PickAvailableSlot(current, claimed);

        Assert.NotNull(best);
        // (4,0) 已被占，次近的应该是 (7,0)
        Assert.Equal(new GridPoint(7, 0), best.Value);
    }
}
