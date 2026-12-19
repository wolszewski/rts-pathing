using System.Numerics;
using RtsPathing.Geometry;

namespace RtsPathing.Units;

/// <summary>
/// A single unit on the map. The state transitions (move order, arrival, being pushed...)
/// live here so every system changes the unit the same way.
/// </summary>
public sealed class Unit
{
    public Unit(Vector2 position, float radius)
    {
        Pos = position;
        Radius = radius;
        Target = position;
        RestPosition = position;
    }

    public Vector2 Pos { get; set; }
    public Vector2 Vel { get; set; }
    public float Radius { get; }
    public bool Selected { get; set; }

    /// <summary>Angle in radians the unit is facing. Units only move forward, so they turn before moving.</summary>
    public float Facing { get; set; }

    // --- Move order ---
    public bool HasTarget { get; private set; }
    public Vector2 Target { get; private set; }
    public int GroupId { get; private set; }
    public bool IsGroupLeader { get; set; }

    // --- Path following ---
    public List<Vector2>? Path { get; private set; }
    public int CurrentWaypointIndex { get; private set; }

    // --- Stuck detection ---
    public float StuckTimer { get; set; }
    public float LastDistToTarget { get; set; }

    // --- Push recovery (idle units return to where they were pushed from) ---
    public Vector2 RestPosition { get; private set; }
    public bool WasPushed { get; private set; }
    public float TotalPushDistance { get; private set; }
    public float PushRecoveryTimer { get; set; }

    public Vector2 FacingDirection => Angles.ToDirection(Facing);

    /// <summary>True if the unit is actively going somewhere (used to decide who pushes whom).</summary>
    public bool IsMoving => (HasTarget || WasPushed) && Vel.LengthSquared() > 1f;

    public bool IsRecoveringFromPush => WasPushed && !HasTarget;

    public bool IsInGroup => GroupId > 0;

    public bool IsInSameGroupAs(Unit other) => IsInGroup && GroupId == other.GroupId;

    /// <summary>The point the unit is currently heading to: next waypoint, or the target if it has no path.</summary>
    public Vector2 CurrentWaypoint =>
        Path != null && CurrentWaypointIndex < Path.Count ? Path[CurrentWaypointIndex] : Target;

    public bool HasWaypointsAfterCurrent => Path != null && CurrentWaypointIndex < Path.Count - 1;

    public void AdvanceWaypoint() => CurrentWaypointIndex++;

    /// <summary>Starts following the given path (null means: move straight to the target).</summary>
    public void FollowPath(List<Vector2>? path)
    {
        Path = path;
        CurrentWaypointIndex = 0;
    }

    /// <summary>Gives the unit a new destination as part of a group. Clears any push or path state.</summary>
    public void AssignMoveOrder(Vector2 target, int groupId)
    {
        Target = target;
        HasTarget = true;
        GroupId = groupId;
        IsGroupLeader = false;
        StuckTimer = 0f;
        LastDistToTarget = Vector2.Distance(Pos, target);
        ClearPushState();
        FollowPath(null);
    }

    /// <summary>The unit reached its target: stop and make this the new rest position.</summary>
    public void CompleteMove() => StopAndRest();

    /// <summary>The unit could not make progress: stop where it is.</summary>
    public void AbandonMove() => StopAndRest();

    /// <summary>Ends the move order. Pushes taken while moving are forgotten; this spot becomes home.</summary>
    private void StopAndRest()
    {
        HasTarget = false;
        Vel = Vector2.Zero;
        StuckTimer = 0f;
        RestPosition = Pos;
        ClearPushState();
        FollowPath(null);
    }

    /// <summary>The unit hit the edge of the world and drops its order.</summary>
    public void CancelMove() => HasTarget = false;

    public void Idle()
    {
        Vel = Vector2.Zero;
        StuckTimer = 0f;
    }

    /// <summary>A stationary unit was shoved by a unit from another group.</summary>
    public void RegisterPush(float distance)
    {
        TotalPushDistance += distance;
        if (WasPushed || TotalPushDistance <= GameConfig.PushDistanceThreshold)
            return;

        WasPushed = true;
        PushRecoveryTimer = 0f;
    }

    /// <summary>A unit that already arrived was shoved by a group mate: go back to its formation slot.</summary>
    public void ResumeMoveIfDisplaced()
    {
        if (HasTarget)
            return;

        float distToTarget = Vector2.Distance(Pos, Target);
        if (distToTarget <= GameConfig.ArriveDist)
            return;

        HasTarget = true;
        StuckTimer = 0f;
        LastDistToTarget = distToTarget;
        ClearPushState();
    }

    /// <summary>Push recovery reached the rest position.</summary>
    public void FinishPushRecovery()
    {
        Vel = Vector2.Zero;
        ClearPushState();
    }

    /// <summary>Push recovery took too long: accept the current position as the new rest position.</summary>
    public void GiveUpPushRecovery()
    {
        FinishPushRecovery();
        RestPosition = Pos;
    }

    private void ClearPushState()
    {
        WasPushed = false;
        TotalPushDistance = 0f;
        PushRecoveryTimer = 0f;
    }

    /// <summary>Turns towards <paramref name="targetAngle"/> by at most <paramref name="maxStep"/> radians.</summary>
    public void RotateTowards(float targetAngle, float maxStep)
    {
        float diff = Angles.Normalize(targetAngle - Facing);
        Facing = MathF.Abs(diff) <= maxStep
            ? targetAngle
            : Facing + MathF.Sign(diff) * maxStep;
        Facing = Angles.Normalize(Facing);
    }
}
