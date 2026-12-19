using System.Numerics;
using Raylib_cs;
using RtsPathing.Geometry;

namespace RtsPathing.Rendering;

/// <summary>
/// Screen-space overlay: help text, stats and the selection rectangle.
/// </summary>
public static class HudRenderer
{
    // Sizes in design pixels (at the initial window size); HudLayout scales them to the window.
    private const int PanelMargin = 10;
    private const int PanelPadding = 10;
    private const int PanelMinWidth = 470;
    private const int TitleFontSize = 18;
    private const int TitleLineHeight = 22;
    private const int FontSize = 16;
    private const int LineHeight = 20;

    public static void DrawSelectionBox(Vector2 startScreen, Vector2 endScreen)
    {
        var area = WorldRect.FromCorners(startScreen, endScreen);
        var rect = new Rectangle(area.MinX, area.MinY, area.MaxX - area.MinX, area.MaxY - area.MinY);
        Raylib.DrawRectangleRec(rect, Colors.WithAlpha(Color.Yellow, 0.25f));
        Raylib.DrawRectangleLinesEx(rect, 1.5f, Color.Yellow);
    }

    public static void DrawOverlay(float zoom, float gameSpeed, long tickCount, int totalUnits, int visibleUnits, int visibleObstacles)
    {
        var layout = HudLayout.ForScreen(Raylib.GetScreenWidth(), Raylib.GetScreenHeight());
        string[] lines =
        [
            "WASD - pan   Q/E or wheel - zoom   R - reset view",
            "LMB drag - select units   RMB - move selected to point   +/- - game speed",
            $"Game speed: {gameSpeed:0.#}x | Tick dt: {GameConfig.TickDt * 1000f:0.#} ms | Ticks: {tickCount}",
            $"FPS: {Raylib.GetFPS()}   Zoom: {zoom:0.00}   Units: {visibleUnits}/{totalUnits}   Visible Obstacles: {visibleObstacles}",
        ];

        int fontSize = layout.Px(FontSize);
        int padding = layout.Px(PanelPadding);
        int textWidth = lines.Max(line => Raylib.MeasureText(line, fontSize));
        int panelX = layout.Px(PanelMargin);
        int panelWidth = Math.Max(layout.Px(PanelMinWidth), textWidth + 2 * padding);
        int panelHeight = layout.Px(PanelPadding * 2 + TitleLineHeight + LineHeight * lines.Length - 2);
        Raylib.DrawRectangle(panelX, panelX, panelWidth, panelHeight, Colors.WithAlpha(Color.Black, 0.45f));

        int textX = panelX + padding;
        int y = layout.Px(PanelMargin + PanelPadding - 2);
        Raylib.DrawText("Controls:", textX, y, layout.Px(TitleFontSize), Color.RayWhite);
        y += layout.Px(TitleLineHeight);

        foreach (var line in lines)
        {
            Raylib.DrawText(line, textX, y, fontSize, Color.RayWhite);
            y += layout.Px(LineHeight);
        }
    }
}
