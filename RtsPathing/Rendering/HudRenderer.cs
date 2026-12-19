using System.Numerics;
using Raylib_cs;
using RtsPathing.Geometry;

namespace RtsPathing.Rendering;

/// <summary>
/// Screen-space overlay: help text, stats and the selection rectangle.
/// </summary>
public static class HudRenderer
{
    private const int TextX = 20;
    private const int FontSize = 16;
    private const int LineHeight = 20;

    public static void DrawSelectionBox(Vector2 startScreen, Vector2 endScreen)
    {
        var area = WorldRect.FromCorners(startScreen, endScreen);
        var rect = new Rectangle(area.MinX, area.MinY, area.MaxX - area.MinX, area.MaxY - area.MinY);
        Raylib.DrawRectangleRec(rect, Colors.WithAlpha(Color.Yellow, 0.25f));
        Raylib.DrawRectangleLinesEx(rect, 1.5f, Color.Yellow);
    }

    public static void DrawOverlay(float zoom, long tickCount, int totalUnits, int visibleUnits, int visibleObstacles)
    {
        Raylib.DrawRectangle(10, 10, 470, 140, Colors.WithAlpha(Color.Black, 0.45f));

        int y = 18;
        Raylib.DrawText("Controls:", TextX, y, 18, Color.RayWhite);
        y += 22;

        string[] lines =
        [
            "WASD - pan   Q/E or wheel - zoom   R - reset view",
            "LMB drag - select units   RMB - move selected to point",
            $"Tick dt: {GameConfig.TickDt * 1000f:0.#} ms | Ticks: {tickCount}",
            $"FPS: {Raylib.GetFPS()}   Zoom: {zoom:0.00}   Units: {visibleUnits}/{totalUnits}   Visible Obstacles: {visibleObstacles}",
        ];
        foreach (var line in lines)
        {
            Raylib.DrawText(line, TextX, y, FontSize, Color.RayWhite);
            y += LineHeight;
        }
    }
}
