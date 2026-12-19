using System.Numerics;
using Raylib_cs;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Rendering;

/// <summary>
/// Draws the world (grid, obstacles, paths, units) inside the camera's 2D mode.
/// Everything outside the visible area is skipped, and details too small to see at the
/// current zoom (waypoint dots, facing arrows, sub-pixel dashes) are left out.
/// </summary>
public sealed class WorldRenderer
{
    private const float ObstacleCullMargin = 50f;
    private const float PathCullMargin = 50f;
    private const float MinTargetLineMargin = 20f;

    // Target line dashes, in world units at zoom 1; when zoomed out they keep at least this many pixels.
    private const float DashLength = 8f;
    private const float DashGap = 4f;
    private const float TargetLineThickness = 2f;

    /// <summary>Below this many pixels of radius a unit is drawn as a plain square, without arrow and dot.</summary>
    private const float DetailedUnitMinPixelRadius = 2f;

    /// <summary>Below this many pixels of radius waypoint dots are not drawn.</summary>
    private const float WaypointDotMinPixelRadius = 1f;

    public int VisibleUnits { get; private set; }
    public int VisibleObstacles { get; private set; }

    public void Draw(Camera2D camera, IReadOnlyList<Unit> units, IReadOnlyList<Segment> obstacles)
    {
        var view = VisibleArea(camera);

        DrawGrid(view, halfCells: GameConfig.GridWidth / 2, GameConfig.GridCellSize);
        VisibleObstacles = DrawObstacles(view, obstacles);
        DrawPaths(view, units, camera.Zoom);
        DrawTargetLines(view, units, camera.Zoom);
        VisibleUnits = DrawUnits(view, units, camera.Zoom);
    }

    private static WorldRect VisibleArea(Camera2D camera)
    {
        // Current size, not the initial one: the window can be resized.
        int width = Raylib.GetScreenWidth();
        int height = Raylib.GetScreenHeight();
        return WorldRect.Enclosing(
            Raylib.GetScreenToWorld2D(new Vector2(0, 0), camera),
            Raylib.GetScreenToWorld2D(new Vector2(width, 0), camera),
            Raylib.GetScreenToWorld2D(new Vector2(0, height), camera),
            Raylib.GetScreenToWorld2D(new Vector2(width, height), camera));
    }

    private static void DrawGrid(WorldRect view, int halfCells, int cellSize)
    {
        int extent = halfCells * cellSize;
        var faint = Colors.WithAlpha(Color.LightGray, 0.5f);

        int firstCol = Math.Max(-halfCells, (int)MathF.Floor(view.MinX / cellSize));
        int lastCol = Math.Min(halfCells, (int)MathF.Ceiling(view.MaxX / cellSize));
        for (int i = firstCol; i <= lastCol; i++)
            Raylib.DrawLine(i * cellSize, -extent, i * cellSize, extent, i == 0 ? Color.LightGray : faint);

        int firstRow = Math.Max(-halfCells, (int)MathF.Floor(view.MinY / cellSize));
        int lastRow = Math.Min(halfCells, (int)MathF.Ceiling(view.MaxY / cellSize));
        for (int j = firstRow; j <= lastRow; j++)
            Raylib.DrawLine(-extent, j * cellSize, extent, j * cellSize, j == 0 ? Color.LightGray : faint);
    }

    private static int DrawObstacles(WorldRect view, IReadOnlyList<Segment> obstacles)
    {
        int drawn = 0;
        foreach (var segment in obstacles)
        {
            if (!view.MayIntersectSegment(segment.A, segment.B, ObstacleCullMargin))
                continue;

            Raylib.DrawLineEx(segment.A, segment.B, 3f, Color.Red);
            drawn++;
        }
        return drawn;
    }

    /// <summary>Draws the remaining part of each unit's path, segment by segment where visible.</summary>
    private static void DrawPaths(WorldRect view, IReadOnlyList<Unit> units, float zoom)
    {
        const float waypointRadius = 3f, endRadius = 4f;
        bool drawDots = waypointRadius * zoom >= WaypointDotMinPixelRadius;

        foreach (var unit in units)
        {
            if (unit.Path is not { Count: > 1 } path)
                continue;

            for (int i = unit.CurrentWaypointIndex; i < path.Count - 1; i++)
            {
                if (!view.MayIntersectSegment(path[i], path[i + 1], PathCullMargin))
                    continue;

                Raylib.DrawLineEx(path[i], path[i + 1], 2f, Color.Green);
                if (drawDots)
                    Raylib.DrawCircleV(path[i], waypointRadius, Color.Lime);
            }

            if (endRadius * zoom >= WaypointDotMinPixelRadius && view.Contains(path[^1], PathCullMargin))
                Raylib.DrawCircleV(path[^1], endRadius, Color.Green);
        }
    }

    /// <summary>Dashed line from each moving unit to its target.</summary>
    private static void DrawTargetLines(WorldRect view, IReadOnlyList<Unit> units, float zoom)
    {
        // Keep dashes visible when zoomed out instead of drawing thousands of sub-pixel ones.
        float dash = MathF.Max(DashLength, DashLength / zoom);
        float gap = MathF.Max(DashGap, DashGap / zoom);

        foreach (var unit in units)
        {
            float margin = MathF.Max(unit.Radius, MinTargetLineMargin);
            if (unit.HasTarget && view.MayIntersectSegment(unit.Pos, unit.Target, margin))
                DrawDashedLine(view, unit.Pos, unit.Target, TargetLineThickness, dash, gap, Color.Yellow);
        }
    }

    private static int DrawUnits(WorldRect view, IReadOnlyList<Unit> units, float zoom)
    {
        int drawn = 0;
        foreach (var unit in units)
        {
            if (!view.Contains(unit.Pos, unit.Radius * 2f))
                continue;

            if (unit.Radius * zoom >= DetailedUnitMinPixelRadius)
                DrawUnit(unit);
            else
                DrawUnitAsDot(unit, zoom);
            drawn++;
        }
        return drawn;
    }

    private static void DrawUnit(Unit unit)
    {
        Raylib.DrawCircleV(unit.Pos, unit.Radius, Color.SkyBlue);
        if (unit.Selected)
            Raylib.DrawCircleLines((int)unit.Pos.X, (int)unit.Pos.Y, unit.Radius + 1.5f, Color.Yellow);

        // Facing arrow
        Raylib.DrawLineV(unit.Pos, unit.Pos + unit.FacingDirection * (unit.Radius * 1.5f), Color.Blue);

        // Velocity dot: shows whether movement matches facing
        if (unit.Vel.LengthSquared() > 1e-6f)
            Raylib.DrawCircleV(unit.Pos + Vector2.Normalize(unit.Vel) * (unit.Radius * 1.2f), 2f, Color.Green);
    }

    /// <summary>
    /// A unit only a pixel or two across: a square, with a yellow border when selected that stays
    /// at least 1.5 pixels wide, so the selection can still be seen.
    /// </summary>
    private static void DrawUnitAsDot(Unit unit, float zoom)
    {
        if (unit.Selected)
            DrawSquare(unit.Pos, unit.Radius + MathF.Max(1.5f, 1.5f / zoom), Color.Yellow);
        DrawSquare(unit.Pos, unit.Radius, Color.SkyBlue);
    }

    private static void DrawSquare(Vector2 centre, float halfSize, Color color) =>
        Raylib.DrawRectangleV(centre - new Vector2(halfSize), new Vector2(halfSize * 2f), color);

    /// <summary>
    /// Draws only the dashes inside <paramref name="view"/>. Dashes are measured from
    /// <paramref name="start"/>, so they stay put as the view moves.
    /// </summary>
    private static void DrawDashedLine(WorldRect view, Vector2 start, Vector2 end, float thickness, float dashLength, float gapLength, Color color)
    {
        Vector2 delta = end - start;
        float length = delta.Length();
        if (length < 0.001f || !ClipToRect(start, delta, view, thickness, out float enter, out float exit))
            return;

        Vector2 dir = delta / length;
        float period = dashLength + gapLength;
        float first = MathF.Floor(enter * length / period) * period;
        for (float d = first; d < exit * length; d += period)
            Raylib.DrawLineEx(start + dir * d, start + dir * MathF.Min(d + dashLength, length), thickness, color);
    }

    /// <summary>
    /// The part of the segment start + t·delta, t in [0, 1], inside the rectangle grown by
    /// <paramref name="margin"/> (Liang–Barsky). False if none of it is inside.
    /// </summary>
    internal static bool ClipToRect(Vector2 start, Vector2 delta, WorldRect rect, float margin, out float enter, out float exit)
    {
        enter = 0f;
        exit = 1f;
        return ClipAxis(-delta.X, start.X - (rect.MinX - margin), ref enter, ref exit)
            && ClipAxis(delta.X, (rect.MaxX + margin) - start.X, ref enter, ref exit)
            && ClipAxis(-delta.Y, start.Y - (rect.MinY - margin), ref enter, ref exit)
            && ClipAxis(delta.Y, (rect.MaxY + margin) - start.Y, ref enter, ref exit);
    }

    private static bool ClipAxis(float p, float q, ref float enter, ref float exit)
    {
        if (p == 0f)
            return q >= 0f; // parallel to this edge: inside or outside entirely

        float t = q / p;
        if (p < 0f)
            enter = MathF.Max(enter, t);
        else
            exit = MathF.Min(exit, t);
        return enter <= exit;
    }
}
