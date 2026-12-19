using RtsPathing.Geometry;
using RtsPathing.Rendering;

namespace RtsPathing.Tests.Rendering;

public class HudLayoutTests
{
    [Theory]
    [InlineData(1280, 720, 1f)]     // design size
    [InlineData(2560, 1440, 2f)]    // double in both directions
    [InlineData(960, 540, 0.75f)]   // smaller in both directions
    [InlineData(2560, 720, 1f)]     // only wider: limited by height
    [InlineData(1280, 1440, 1f)]    // only taller: limited by width
    public void Scale_FollowsWindowSizeProportionally(int width, int height, float expected)
    {
        Assert.Equal(expected, HudLayout.ScaleFor(width, height), 4);
    }

    [Fact]
    public void Scale_NeverShrinksTextBelowReadableSize()
    {
        Assert.Equal(HudLayout.MinScale, HudLayout.ScaleFor(GameConfig.MinScreenW, GameConfig.MinScreenH), 4);
    }

    [Fact]
    public void Scaled_RoundsToWholePixels()
    {
        var layout = new HudLayout(1.5f);
        Assert.Equal(24, layout.Px(16));
        Assert.Equal(15, layout.Px(10));
    }
}

public class LineClippingTests
{
    private static readonly WorldRect View = new(0, 0, 100, 100);

    [Fact]
    public void SegmentInside_IsKeptWhole()
    {
        Assert.True(WorldRenderer.ClipToRect(new Vector2(10, 10), new Vector2(50, 20), View, 0, out float enter, out float exit));
        Assert.Equal(0f, enter);
        Assert.Equal(1f, exit);
    }

    [Fact]
    public void SegmentCrossingTheView_IsCutAtBothEdges()
    {
        // From x = -100 to x = 300 at y = 50: inside for x in [0, 100], i.e. t in [0.25, 0.5].
        Assert.True(WorldRenderer.ClipToRect(new Vector2(-100, 50), new Vector2(400, 0), View, 0, out float enter, out float exit));
        Assert.Equal(0.25f, enter, 5);
        Assert.Equal(0.5f, exit, 5);
    }

    [Fact]
    public void SegmentPassingBeside_IsRejected()
    {
        Assert.False(WorldRenderer.ClipToRect(new Vector2(-100, 150), new Vector2(400, 0), View, 0, out _, out _));
        Assert.False(WorldRenderer.ClipToRect(new Vector2(-50, -10), new Vector2(60, 200), View, 0, out _, out _)); // misses the corner
    }

    [Fact]
    public void Margin_GrowsTheView()
    {
        Assert.False(WorldRenderer.ClipToRect(new Vector2(-100, 105), new Vector2(400, 0), View, 0, out _, out _));
        Assert.True(WorldRenderer.ClipToRect(new Vector2(-100, 105), new Vector2(400, 0), View, 10, out _, out _));
    }
}
