using System.Numerics;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Pushes units out of walls and turns their velocity into a slide along the wall.
/// </summary>
public sealed class ObstacleCollisionResolver(IReadOnlyList<Segment> obstacles)
{
    private const float SlideFriction = 0.9f;

    public void Resolve(Unit unit)
    {
        foreach (var obstacle in obstacles)
            ResolveAgainst(unit, obstacle);
    }

    private static void ResolveAgainst(Unit unit, Segment obstacle)
    {
        Vector2 closest = obstacle.ClosestPointTo(unit.Pos);
        float penetration = unit.Radius - Vector2.Distance(unit.Pos, closest);
        if (penetration <= 0)
            return;

        Vector2 pushDir = AvoidanceForces.AwayFromSegment(unit.Pos, closest, obstacle);
        unit.Pos += pushDir * penetration;

        if (unit.Vel.LengthSquared() > 0.001f)
            unit.Vel = SlideAlong(unit.Vel, obstacle, pushDir);
    }

    /// <summary>
    /// Keeps the velocity component along the wall (with a little friction) and reflects
    /// the component into the wall, damped. Velocity already leaving the wall is unchanged.
    /// </summary>
    private static Vector2 SlideAlong(Vector2 velocity, Segment obstacle, Vector2 pushDir)
    {
        Vector2 along = obstacle.Direction;
        Vector2 normal = obstacle.Normal;
        if (Vector2.Dot(normal, pushDir) < 0)
            normal = -normal;

        float intoWall = Vector2.Dot(velocity, normal);
        if (intoWall >= 0)
            return velocity;

        Vector2 slide = along * Vector2.Dot(velocity, along);
        Vector2 bounce = -normal * intoWall * GameConfig.ObstacleBounceReduction;
        return slide * SlideFriction + bounce;
    }
}
