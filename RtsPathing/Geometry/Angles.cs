using System.Numerics;

namespace RtsPathing.Geometry;

public static class Angles
{
    /// <summary>Wraps an angle (radians) into the range [-π, π].</summary>
    public static float Normalize(float angle)
    {
        while (angle > MathF.PI) angle -= MathF.PI * 2;
        while (angle < -MathF.PI) angle += MathF.PI * 2;
        return angle;
    }

    public static float FromDegrees(float degrees) => degrees * MathF.PI / 180f;

    public static float Of(Vector2 direction) => MathF.Atan2(direction.Y, direction.X);

    public static Vector2 ToDirection(float angle) => new(MathF.Cos(angle), MathF.Sin(angle));
}
