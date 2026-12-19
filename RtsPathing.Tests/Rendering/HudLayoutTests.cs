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
