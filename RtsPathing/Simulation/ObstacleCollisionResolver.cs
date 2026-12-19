using System.Numerics;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Pushes units out of walls and turns their velocity into a slide along the wall.
/// </summary>
public sealed class ObstacleCollisionResolver(ObstacleIndex obstacles)
{
    private const float SlideFriction = 0.9f;

    /// <summary>How far a unit may be pushed out of walls before nearby walls are looked up again.</summary>
    private const float RequeryDistance = 4f;

    private readonly List<int> _nearby = [];

    /// <summary>
    /// After a unit moved: pushes it out of walls and turns its velocity into a slide along them.
    /// Checks the nearby walls in index order, the same order as checking every wall.
    /// </summary>
    public void Resolve(Unit unit) => Resolve(unit, slide: true);

    /// <summary>
    /// After units were shoved by other units: only pushes the unit back out of walls. Its velocity
    /// was already handled when it moved this tick.
    /// </summary>
    public void PushOut(Unit unit) => Resolve(unit, slide: false);

    private void Resolve(Unit unit, bool slide)
    {
        float range = unit.Radius + RequeryDistance;
        Vector2 lookedUpAt = unit.Pos;
        obstacles.Near(lookedUpAt, range, _nearby);

        int lastChecked = -1;
        for (int k = 0; k < _nearby.Count; k++)
        {
            int index = _nearby[k];
            if (index <= lastChecked)
                continue;

            ResolveAgainst(unit, obstacles.Obstacles[index], slide);
            lastChecked = index;

            if (Vector2.DistanceSquared(unit.Pos, lookedUpAt) > RequeryDistance * RequeryDistance)
            {
                lookedUpAt = unit.Pos;
                obstacles.Near(lookedUpAt, range, _nearby);
                k = -1;
            }
        }
    }

    private static void ResolveAgainst(Unit unit, Segment obstacle, bool slide)
    {
        Vector2 closest = obstacle.ClosestPointTo(unit.Pos);
        float penetration = unit.Radius - Vector2.Distance(unit.Pos, closest);
        if (penetration <= 0)
            return;

        Vector2 pushDir = AvoidanceForces.AwayFromSegment(unit.Pos, closest, obstacle);
        unit.Pos += pushDir * penetration;

        if (slide && unit.Vel.LengthSquared() > 0.001f)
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
