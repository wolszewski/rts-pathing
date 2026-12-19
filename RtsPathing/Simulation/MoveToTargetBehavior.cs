using System.Numerics;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Drives a unit that has a move order: follow waypoints, detect arrival and getting stuck,
/// then steer (desired direction + avoidance) and turn before moving.
/// </summary>
public sealed class MoveToTargetBehavior(ArrivalRules arrival, StuckDetector stuckDetector, AvoidanceForces avoidance)
{
    /// <summary>Distance over which avoidance and speed fade out when approaching the destination.</summary>
    private const float ArrivalSlowdownDistance = 50f;
    private const float SlowdownRadius = 30f;
    private const float MinSpeedScale = 0.3f;
    private const float PathWaypointArriveMultiplier = 3f;

    private static readonly float SharpTurnThreshold = Angles.FromDegrees(180f - GameConfig.SharpTurnAngleDeg);

    public void Update(Unit unit, float dt)
    {
        UpdateWaypointProgress(unit);
        if (!unit.HasTarget)
            return;

        Vector2 toWaypoint = unit.CurrentWaypoint - unit.Pos;
        float distance = toWaypoint.Length();

        stuckDetector.Update(unit, distance, dt);

        if (unit.HasTarget && distance > 0.001f)
            Steer(unit, toWaypoint / distance, distance, dt);
    }

    /// <summary>Moves on to the next waypoint, or completes the move at the final one.</summary>
    private void UpdateWaypointProgress(Unit unit)
    {
        float distance = (unit.CurrentWaypoint - unit.Pos).Length();
        float waypointThreshold = unit.Path != null
            ? GameConfig.ArriveDist * PathWaypointArriveMultiplier
            : GameConfig.ArriveDist;

        if (distance > waypointThreshold)
            return;

        if (unit.HasWaypointsAfterCurrent)
            unit.AdvanceWaypoint();
        else if (arrival.HasArrived(unit, distance))
            unit.CompleteMove();
    }

    private void Steer(Unit unit, Vector2 desiredDir, float distance, float dt)
    {
        Vector2 direction = CombineSteering(unit, desiredDir, distance);
        float targetAngle = Angles.Of(direction);
        bool isSharpTurn = MathF.Abs(Angles.Normalize(targetAngle - unit.Facing)) > SharpTurnThreshold;

        unit.RotateTowards(targetAngle, GameConfig.RotationSpeed * dt);

        // Units turn on the spot instead of driving in a wide arc for near-U-turns.
        unit.Vel = isSharpTurn
            ? Vector2.Zero
            : unit.FacingDirection * GameConfig.MaxSpeed * Speed.ScaleForDistance(distance, SlowdownRadius, MinSpeedScale);
    }

    private Vector2 CombineSteering(Unit unit, Vector2 desiredDir, float distance)
    {
        // 0 when far away, rising to 1 at the arrive distance.
        float arrivalFactor = 1f - Math.Clamp((distance - GameConfig.ArriveDist) / ArrivalSlowdownDistance, 0f, 1f);

        Vector2 unitAvoidance = distance > GameConfig.ArriveDist * 2f
            ? avoidance.FromUnits(unit, arrivalFactor)
            : Vector2.Zero;
        Vector2 obstacleAvoidance = avoidance.FromObstacles(unit);

        Vector2 combined = desiredDir + unitAvoidance * (1f - arrivalFactor * 0.9f) + obstacleAvoidance;
        return combined.LengthSquared() > 0.001f ? Vector2.Normalize(combined) : desiredDir;
    }
}
