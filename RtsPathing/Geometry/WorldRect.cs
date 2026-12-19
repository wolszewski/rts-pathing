using System.Numerics;

namespace RtsPathing.Geometry;

/// <summary>
/// Axis-aligned rectangle. Used for box selection and view culling.
/// </summary>
public readonly record struct WorldRect(float MinX, float MinY, float MaxX, float MaxY)
{
    /// <summary>Builds a rectangle from any two opposite corners, in any order.</summary>
    public static WorldRect FromCorners(Vector2 a, Vector2 b) =>
        new(MathF.Min(a.X, b.X), MathF.Min(a.Y, b.Y), MathF.Max(a.X, b.X), MathF.Max(a.Y, b.Y));

    /// <summary>Smallest rectangle containing all the given points.</summary>
    public static WorldRect Enclosing(params ReadOnlySpan<Vector2> points)
    {
        var rect = FromCorners(points[0], points[0]);
        foreach (var p in points[1..])
            rect = new WorldRect(MathF.Min(rect.MinX, p.X), MathF.Min(rect.MinY, p.Y), MathF.Max(rect.MaxX, p.X), MathF.Max(rect.MaxY, p.Y));
        return rect;
    }

    /// <summary>True if the point lies inside the rectangle grown by <paramref name="margin"/> on every side.</summary>
    public bool Contains(Vector2 point, float margin = 0f) =>
        point.X >= MinX - margin && point.X <= MaxX + margin &&
        point.Y >= MinY - margin && point.Y <= MaxY + margin;

    /// <summary>
    /// Conservative visibility test for a segment: true if either endpoint is inside,
    /// or if the segment's bounding box overlaps the (grown) rectangle.
    /// </summary>
    public bool MayIntersectSegment(Vector2 a, Vector2 b, float margin = 0f)
    {
        if (Contains(a, margin) || Contains(b, margin))
            return true;

        return !(MathF.Max(a.X, b.X) < MinX - margin || MathF.Min(a.X, b.X) > MaxX + margin ||
                 MathF.Max(a.Y, b.Y) < MinY - margin || MathF.Min(a.Y, b.Y) > MaxY + margin);
    }
}
