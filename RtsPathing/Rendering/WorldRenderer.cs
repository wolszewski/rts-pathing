using System.Numerics;
using Raylib_cs;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Rendering;

/// <summary>
/// Draws the world (grid, obstacles, paths, units) inside the camera's 2D mode.
/// Everything outside the visible area is skipped.
/// </summary>
public sealed class WorldRenderer
{
    private const float ObstacleCullMargin = 50f;
    private const float PathCullMargin = 50f;
    private const float MinTargetLineMargin = 20f;

    public int VisibleUnits { get; private set; }
    public int VisibleObstacles { get; private set; }

    public void Draw(Camera2D camera, IReadOnlyList<Unit> units, IReadOnlyList<Segment> obstacles)
    {
        var view = VisibleArea(camera);

        DrawGrid(view, halfCells: GameConfig.GridWidth / 2, GameConfig.GridCellSize);
        VisibleObstacles = DrawObstacles(view, obstacles);
        DrawPaths(view, units);
        DrawTargetLines(view, units);
        VisibleUnits = DrawUnits(view, units);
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

    /// <summary>Draws the remaining part of each unit's path.</summary>
    private static void DrawPaths(WorldRect view, IReadOnlyList<Unit> units)
    {
        foreach (var unit in units)
        {
            if (unit.Path is not { Count: > 1 } path)
                continue;

            var remaining = path.Skip(unit.CurrentWaypointIndex).ToList();
            if (!remaining.Any(p => view.Contains(p, PathCullMargin)))
                continue;

            for (int i = 0; i < remaining.Count - 1; i++)
            {
                Raylib.DrawLineEx(remaining[i], remaining[i + 1], 2f, Color.Green);
                Raylib.DrawCircleV(remaining[i], 3f, Color.Lime);
            }
            Raylib.DrawCircleV(path[^1], 4f, Color.Green);
        }
    }

    /// <summary>Dashed line from each moving unit to its target.</summary>
    private static void DrawTargetLines(WorldRect view, IReadOnlyList<Unit> units)
    {
        foreach (var unit in units)
        {
            float margin = MathF.Max(unit.Radius, MinTargetLineMargin);
            if (unit.HasTarget && view.MayIntersectSegment(unit.Pos, unit.Target, margin))
                DrawDashedLine(unit.Pos, unit.Target, 2f, 8f, 4f, Color.Yellow);
        }
    }

    private static int DrawUnits(WorldRect view, IReadOnlyList<Unit> units)
    {
        int drawn = 0;
        foreach (var unit in units)
        {
            if (!view.Contains(unit.Pos, unit.Radius * 2f))
                continue;

            DrawUnit(unit);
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

    private static void DrawDashedLine(Vector2 start, Vector2 end, float thickness, float dashLength, float gapLength, Color color)
    {
        Vector2 delta = end - start;
        float length = delta.Length();
        if (length < 0.001f)
            return;

        Vector2 dir = delta / length;
        for (float d = 0f; d < length; d += dashLength + gapLength)
            Raylib.DrawLineEx(start + dir * d, start + dir * MathF.Min(d + dashLength, length), thickness, color);
    }
}
