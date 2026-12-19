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

    /// <summary>True if the two segments cross or touch.</summary>
    public bool Intersects(Segment other)
    {
        float d1 = Cross(other.A, other.B, A);
        float d2 = Cross(other.A, other.B, B);
        float d3 = Cross(A, B, other.A);
        float d4 = Cross(A, B, other.B);

        if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)))
            return true;

        // Collinear or touching cases: an endpoint lies on the other segment.
        return (d1 == 0 && other.ContainsCollinear(A)) || (d2 == 0 && other.ContainsCollinear(B)) ||
               (d3 == 0 && ContainsCollinear(other.A)) || (d4 == 0 && ContainsCollinear(other.B));
    }

    /// <summary>Sign tells which side of the line through a, b the point p is on.</summary>
    private static float Cross(Vector2 a, Vector2 b, Vector2 p) => (b.X - a.X) * (p.Y - a.Y) - (b.Y - a.Y) * (p.X - a.X);

    private bool ContainsCollinear(Vector2 p) =>
        p.X >= MathF.Min(A.X, B.X) && p.X <= MathF.Max(A.X, B.X) &&
        p.Y >= MathF.Min(A.Y, B.Y) && p.Y <= MathF.Max(A.Y, B.Y);

    public Vector2 ClosestPointTo(Vector2 point)
    {
        Vector2 ab = B - A;
        float t = Vector2.Dot(point - A, ab) / Vector2.Dot(ab, ab);
        t = Math.Clamp(t, 0f, 1f);
        return A + ab * t;
    }
}
