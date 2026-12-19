namespace RtsPathing.Rendering;

/// <summary>
/// Scales HUD sizes, which are designed for the initial window size, to the current window.
/// The smaller of the width and height ratios is used, so the HUD keeps its proportions.
/// </summary>
public readonly record struct HudLayout(float Scale)
{
    /// <summary>Below this the default font becomes unreadable.</summary>
    public const float MinScale = 0.6f;

    public static HudLayout ForScreen(int width, int height) => new(ScaleFor(width, height));

    public static float ScaleFor(int width, int height)
    {
        float scale = MathF.Min(
            (float)width / GameConfig.InitialScreenW,
            (float)height / GameConfig.InitialScreenH);
        return MathF.Max(scale, MinScale);
    }

    /// <summary>A size in design pixels converted to whole screen pixels.</summary>
    public int Px(float designPixels) => (int)MathF.Round(designPixels * Scale);
}
