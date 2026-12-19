using System.Numerics;
using RtsPathing.Formations;
using RtsPathing.Pathfinding;
using RtsPathing.Units;

namespace RtsPathing.Commands;

/// <summary>
/// Sends a group of units to a point: lays out a formation, picks a leader, and gives
/// every unit a path. Only the leader runs the pathfinder, unless the group is split
/// across obstacles; then each follower gets its own path.
/// </summary>
public sealed class GroupMoveCommand(IPathfinder pathfinder, IFormation formation, FormationAssigner assigner)
{
    /// <summary>A follower this many times farther from the leader's first waypoint than the leader is counts as cut off.</summary>
    private const float SplitDistanceRatio = 2f;

    /// <summary>Fraction of the group that must be cut off before the group counts as split.</summary>
    private const float SplitGroupFraction = 0.3f;

    public void Execute(IReadOnlyList<Unit> units, Vector2 destination)
    {
        if (units.Count == 0)
            return;

        var slots = formation.Calculate(destination, units.Select(u => u.Radius).ToArray());
        assigner.Assign(units, slots);

        var leader = ClosestTo(units, destination);
        foreach (var unit in units)
            unit.IsGroupLeader = ReferenceEquals(unit, leader);

        var leaderPath = pathfinder.FindPath(leader.Pos, leader.Target);
        if (leaderPath == null || leaderPath.Count == 0)
        {
            // No path at all: everyone moves straight, relying on local avoidance.
            foreach (var unit in units)
                unit.FollowPath(null);
            return;
        }

        bool isSplit = IsGroupSplit(units, leader, leaderPath);
        foreach (var unit in units)
            unit.FollowPath(ChoosePath(unit, leader, leaderPath, isSplit));
    }

    private List<Vector2>? ChoosePath(Unit unit, Unit leader, List<Vector2> leaderPath, bool isSplit)
    {
        if (ReferenceEquals(unit, leader))
            return leaderPath;

        if (isSplit)
        {
            var ownPath = pathfinder.FindPath(unit.Pos, unit.Target);
            if (ownPath is { Count: > 2 })
                return ownPath;
        }

        return FollowerPathAdapter.Adapt(unit.Pos, unit.Target, leaderPath);
    }

    /// <summary>
    /// Rough check for whether obstacles split the group: are many followers much farther
    /// from the leader's first waypoint than the leader is?
    /// </summary>
    public static bool IsGroupSplit(IReadOnlyList<Unit> units, Unit leader, List<Vector2> leaderPath)
    {
        if (leaderPath.Count <= 1)
            return false;

        Vector2 firstWaypoint = leaderPath[1];
        float leaderDistance = Vector2.Distance(leader.Pos, firstWaypoint);

        int cutOff = units.Count(u =>
            !ReferenceEquals(u, leader) &&
            Vector2.Distance(u.Pos, firstWaypoint) > leaderDistance * SplitDistanceRatio);

        return cutOff > units.Count * SplitGroupFraction;
    }

    /// <summary>The first unit with the smallest distance to <paramref name="point"/>.</summary>
    public static Unit ClosestTo(IReadOnlyList<Unit> units, Vector2 point) =>
        units.MinBy(u => Vector2.DistanceSquared(u.Pos, point))!;
}
