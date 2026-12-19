using System.Numerics;

namespace RtsPathing.Geometry;

/// <summary>
/// A line segment in world space. Obstacles are made of segments.
/// </summary>
public readonly record struct Segment(Vector2 A, Vector2 B)
{
    /// <summary>Unit vector pointing from <see cref="A"/> to <see cref="B"/>.</summary>
    public Vector2 Direction => Vector2.Normalize(B - A);

    /// <summary>Unit vector perpendicular to <see cref="Direction"/> (rotated 90° counter-clockwise).</summary>
    public Vector2 Normal
    {
        get
        {
            var dir = Direction;
            return new Vector2(-dir.Y, dir.X);
        }
    }

    public Vector2 ClosestPointTo(Vector2 point)
    {
        Vector2 ab = B - A;
        float t = Vector2.Dot(point - A, ab) / Vector2.Dot(ab, ab);
        t = Math.Clamp(t, 0f, 1f);
        return A + ab * t;
    }
}
