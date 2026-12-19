using System.Numerics;
using RtsPathing.Formations;
using RtsPathing.Pathfinding;
using RtsPathing.Units;

namespace RtsPathing.Commands;

/// <summary>
/// Sends a group of units to a point: lays out a formation where the units can actually
/// stand (moving it out of buildings and walls), picks a leader, and gives
/// every unit a path. Only the leader runs the pathfinder, unless the group is split
/// across obstacles; then followers get their own paths, one search per cluster of units
/// standing together.
/// </summary>
public sealed class GroupMoveCommand(IPathfinder pathfinder, IFormation formation, FormationAssigner assigner)
{
    /// <summary>A follower this many times farther from the leader's first waypoint than the leader is counts as cut off.</summary>
    private const float SplitDistanceRatio = 2f;

    /// <summary>Fraction of the group that must be cut off before the group counts as split.</summary>
    private const float SplitGroupFraction = 0.3f;

    /// <summary>
    /// A follower within this distance of a unit that already searched, with a clear line to it,
    /// adapts that unit's route instead of running its own search. Two grid cells.
    /// </summary>
    private const float SharePathDistance = 100f;

    /// <summary>How many times the formation is enlarged to make up for slots units can't reach.</summary>
    private const int MaxFormationRetries = 4;

    /// <summary>A unit that ran its own search, and what the search returned.</summary>
    private readonly record struct SearchedRoute(Vector2 Start, List<Vector2>? Path);

    public void Execute(IReadOnlyList<Unit> units, Vector2 destination)
    {
        if (units.Count == 0)
            return;

        var leader = ClosestTo(units, destination);
        var centre = pathfinder.ClosestReachablePoint(leader.Pos, destination);
        assigner.Assign(units, ReachableSlots(centre, units.Select(u => u.Radius).ToArray()));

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
        List<SearchedRoute> searched = [new(leader.Pos, leaderPath)];
        foreach (var unit in units)
            unit.FollowPath(ChoosePath(unit, leader, leaderPath, isSplit, searched));
    }

    /// <summary>
    /// Formation slots around <paramref name="centre"/> that a unit can walk to and stand on. Slots inside
    /// buildings or on walls are replaced: the formation is laid out again with extra slots, and the
    /// reachable ones closest to the centre are used. In open ground this is just the formation.
    /// </summary>
    private List<Vector2> ReachableSlots(Vector2 centre, float[] radii)
    {
        float clearance = radii.Max();
        var slots = formation.Calculate(centre, radii);
        var reachable = slots.Where(slot => pathfinder.CanReach(centre, slot, clearance)).ToList();
        if (reachable.Count == radii.Length)
            return reachable;

        for (int retry = 0; retry < MaxFormationRetries && reachable.Count < radii.Length; retry++)
        {
            // Each retry doubles the number of extra slots, sized for the largest unit.
            int extra = (radii.Length - reachable.Count) << (retry + 1);
            var padded = radii.Concat(Enumerable.Repeat(clearance, extra)).ToArray();
            reachable = formation.Calculate(centre, padded)
                .Where(slot => pathfinder.CanReach(centre, slot, clearance))
                .OrderBy(slot => Vector2.DistanceSquared(slot, centre)) // stable: ties keep formation order
                .Take(radii.Length)
                .ToList();
        }

        // Hemmed in on all sides: the rest share the centre and settle by pushing.
        while (reachable.Count < radii.Length)
            reachable.Add(centre);
        return reachable;
    }

    private List<Vector2>? ChoosePath(Unit unit, Unit leader, List<Vector2> leaderPath, bool isSplit, List<SearchedRoute> searched)
    {
        if (ReferenceEquals(unit, leader))
            return leaderPath;

        if (isSplit)
        {
            var ownPath = OwnPath(unit, searched);
            if (ownPath is { Count: > 2 })
                return ownPath;
        }

        return FollowerPathAdapter.Adapt(unit.Pos, unit.Target, leaderPath);
    }

    /// <summary>
    /// The unit's own route: a nearby unit's search result shifted to this unit, or a new search
    /// when no unit it can walk straight to has searched yet.
    /// </summary>
    private List<Vector2>? OwnPath(Unit unit, List<SearchedRoute> searched)
    {
        foreach (var route in searched)
        {
            if (Vector2.DistanceSquared(route.Start, unit.Pos) <= SharePathDistance * SharePathDistance &&
                pathfinder.HasClearLine(route.Start, unit.Pos))
            {
                return route.Path is { Count: > 2 }
                    ? FollowerPathAdapter.Adapt(unit.Pos, unit.Target, route.Path)
                    : route.Path; // no detour needed there, so none here either
            }
        }

        var path = pathfinder.FindPath(unit.Pos, unit.Target);
        searched.Add(new SearchedRoute(unit.Pos, path));
        return path;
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
