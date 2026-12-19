using System.Numerics;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Steering forces that bend a unit's desired direction away from nearby units and walls.
/// </summary>
public sealed class AvoidanceForces(UnitSpatialIndex units, ObstacleIndex obstacles)
{
    private readonly List<int> _nearby = [];

    /// <summary>Units slower than this are treated as standing still and get steered around.</summary>
    private const float SlowUnitSpeed = 10f;

    /// <summary>
    /// Pushes the unit away from stationary neighbours. Moving neighbours are ignored:
    /// they are steering around us too. The force fades as the unit nears its destination
    /// (<paramref name="arrivalFactor"/> close to 1) so it can squeeze into its slot.
    /// </summary>
    public Vector2 FromUnits(Unit unit, float arrivalFactor)
    {
        Vector2 force = Vector2.Zero;
        float avoidanceScale = 1f - arrivalFactor * 0.8f;

        units.Near(unit.Pos, unit.Radius + units.MaxRadius + GameConfig.AvoidanceRange, _nearby);
        foreach (int index in _nearby)
        {
            var other = units.Units[index];
            if (ReferenceEquals(other, unit) || other.Vel.LengthSquared() >= SlowUnitSpeed * SlowUnitSpeed)
                continue;

            Vector2 toOther = other.Pos - unit.Pos;
            float distance = toOther.Length();
            float avoidRadius = unit.Radius + other.Radius + GameConfig.AvoidanceRange;

            if (distance >= avoidRadius || distance <= 0.001f)
                continue;

            Vector2 awayDir = -toOther / distance;
            float strength = 1f - distance / avoidRadius;
            force += awayDir * strength * GameConfig.AvoidanceStrength * avoidanceScale;
        }

        return force;
    }

    /// <summary>
    /// Pushes the unit away from walls it is heading towards. Walls behind it or
    /// running parallel to it have no effect.
    /// </summary>
    public Vector2 FromObstacles(Unit unit)
    {
        if (unit.Vel.LengthSquared() < 0.1f)
            return Vector2.Zero;

        Vector2 velocityDir = Vector2.Normalize(unit.Vel);
        float reach = GameConfig.ObstacleDetectionRange + unit.Radius;
        Vector2 force = Vector2.Zero;

        obstacles.Near(unit.Pos, reach, _nearby);
        foreach (int index in _nearby)
        {
            var obstacle = obstacles.Obstacles[index];
            Vector2 closest = obstacle.ClosestPointTo(unit.Pos);
            float distance = Vector2.Distance(unit.Pos, closest);
            if (distance > reach)
                continue;

            Vector2 awayDir = AwayFromSegment(unit.Pos, closest, obstacle);
            float approach = Vector2.Dot(velocityDir, -awayDir);
            if (approach <= 0)
                continue;

            float proximity = 1f - Math.Clamp(distance / reach, 0f, 1f);
            force += awayDir * (proximity * proximity * approach * GameConfig.ObstacleAvoidanceStrength);
        }

        return force;
    }

    /// <summary>
    /// Unit direction from the closest point on <paramref name="segment"/> towards <paramref name="position"/>.
    /// Falls back to the segment normal when the position lies exactly on the segment.
    /// </summary>
    public static Vector2 AwayFromSegment(Vector2 position, Vector2 closestPoint, Segment segment)
    {
        Vector2 away = position - closestPoint;
        return away.LengthSquared() < 0.001f ? segment.Normal : Vector2.Normalize(away);
    }
}
