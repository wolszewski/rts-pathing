using Raylib_cs;

namespace RtsPathing.Rendering;

public static class Colors
{
    public static Color WithAlpha(Color c, float alpha) => new(c.R, c.G, c.B, (byte)(alpha * 255));
}
