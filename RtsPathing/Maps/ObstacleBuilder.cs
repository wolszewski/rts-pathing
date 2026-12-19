using System.Numerics;
using RtsPathing.Geometry;

namespace RtsPathing.Maps;

/// <summary>
/// Builds up a list of obstacle segments from simple shapes. Remembers which areas the
/// closed shapes cover, so spawn points can be kept out of them.
/// </summary>
public sealed class ObstacleBuilder
{
    private readonly List<Segment> _segments = [];
    private readonly List<WorldRect> _solidRectangles = [];
    private readonly List<(Vector2 Center, float Radius)> _solidCircles = [];

    public IReadOnlyList<Segment> Build() => _segments.ToArray();

    /// <summary>
    /// True if <paramref name="point"/> is outside every closed shape and at least
    /// <paramref name="clearance"/> away from every segment.
    /// </summary>
    public bool IsClear(Vector2 point, float clearance)
    {
        if (_solidRectangles.Any(r => r.Contains(point, clearance)))
            return false;
        if (_solidCircles.Any(c => Vector2.Distance(c.Center, point) < c.Radius + clearance))
            return false;
        return _segments.All(s => Vector2.Distance(point, s.ClosestPointTo(point)) >= clearance);
    }

    public ObstacleBuilder Line(Vector2 a, Vector2 b)
    {
        _segments.Add(new Segment(a, b));
        return this;
    }

    public ObstacleBuilder HorizontalLine(float y, float xStart, float xEnd) => Line(new(xStart, y), new(xEnd, y));

    public ObstacleBuilder VerticalLine(float x, float yStart, float yEnd) => Line(new(x, yStart), new(x, yEnd));

    /// <summary>Outline of an axis-aligned rectangle: top, right, bottom, left.</summary>
    public ObstacleBuilder Rectangle(Vector2 min, Vector2 max)
    {
        _solidRectangles.Add(WorldRect.FromCorners(min, max));
        return this
            .Line(new(min.X, min.Y), new(max.X, min.Y))
            .Line(new(max.X, min.Y), new(max.X, max.Y))
            .Line(new(max.X, max.Y), new(min.X, max.Y))
            .Line(new(min.X, max.Y), new(min.X, min.Y));
    }

    /// <summary>A circle approximated by a regular polygon with <paramref name="segments"/> sides.</summary>
    public ObstacleBuilder Circle(Vector2 center, float radius, int segments)
    {
        _solidCircles.Add((center, radius));
        for (int i = 0; i < segments; i++)
        {
            float angle1 = (i / (float)segments) * MathF.PI * 2f;
            float angle2 = ((i + 1) / (float)segments) * MathF.PI * 2f;
            Line(center + Angles.ToDirection(angle1) * radius, center + Angles.ToDirection(angle2) * radius);
        }
        return this;
    }

    /// <summary>The walls around the playable area.</summary>
    public ObstacleBuilder BoundaryWalls()
    {
        const float halfWidth = 2500;
        const float halfHeight = 2000;
        return this
            .Line(new(-halfWidth, -halfHeight), new(halfWidth, -halfHeight))
            .Line(new(-halfWidth, halfHeight), new(halfWidth, halfHeight))
            .Line(new(-halfWidth, -halfHeight), new(-halfWidth, halfHeight))
            .Line(new(halfWidth, -halfHeight), new(halfWidth, halfHeight));
    }
}
