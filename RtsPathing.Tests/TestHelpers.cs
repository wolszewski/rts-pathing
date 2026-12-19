using RtsPathing.Geometry;
using RtsPathing.Pathfinding;
using RtsPathing.Simulation;
using RtsPathing.Units;

namespace RtsPathing.Tests;

internal static class TestHelpers
{
    public const float Dt = GameConfig.TickDt;

    /// <summary>A small 20x20 grid of 50-unit cells, spanning -500..500 on both axes.</summary>
    public static PathfindingGrid SmallGrid() => new(20, 20, 50);

    public static World CreateWorld(Unit[] units, Segment[]? obstacles = null, IPathfinder? pathfinder = null)
    {
        obstacles ??= [];
        if (pathfinder == null)
        {
            var astar = new AStarPathfinder(new PathfindingGrid(GameConfig.GridWidth, GameConfig.GridHeight, GameConfig.GridCellSize));
            astar.UpdateObstacles(obstacles);
            pathfinder = astar;
        }
        return new World(units, obstacles, pathfinder, GameConfig.WorldBounds);
    }

    public static void RunFor(World world, float seconds)
    {
        int ticks = (int)(seconds / Dt);
        for (int i = 0; i < ticks; i++)
            world.Step(Dt);
    }

    /// <summary>A unit already moving towards <paramref name="target"/>, as after a move command.</summary>
    public static Unit MovingUnit(Vector2 pos, Vector2 target, float radius = 5f, int groupId = 1)
    {
        var unit = new Unit(pos, radius);
        unit.AssignMoveOrder(target, groupId);
        unit.Facing = Angles.Of(target - pos);
        return unit;
    }

    public static void AssertClose(Vector2 expected, Vector2 actual, float tolerance = 1e-3f)
    {
        Assert.True(Vector2.Distance(expected, actual) <= tolerance, $"Expected {expected} but was {actual}");
    }
}

/// <summary>Pathfinder test double that returns canned paths and records calls.</summary>
internal sealed class FakePathfinder(Func<Vector2, Vector2, List<Vector2>?> findPath) : IPathfinder
{
    public FakePathfinder() : this((s, g) => [s, g]) { }

    public List<(Vector2 Start, Vector2 Goal)> Calls { get; } = [];

    /// <summary>Answers <see cref="HasClearLine"/>; by default there are no walls.</summary>
    public Func<Vector2, Vector2, bool> ClearLine { get; init; } = (_, _) => true;

    public bool HasClearLine(Vector2 from, Vector2 to) => ClearLine(from, to);

    /// <summary>Answers <see cref="CanReach"/>; by default everything is reachable.</summary>
    public Func<Vector2, bool> Reachable { get; init; } = _ => true;

    /// <summary>Answers <see cref="ClosestReachablePoint"/> for unreachable targets; by default the target itself.</summary>
    public Func<Vector2, Vector2> ClosestReachable { get; init; } = target => target;

    public bool CanReach(Vector2 from, Vector2 to, float clearance) => Reachable(to);

    public Vector2 ClosestReachablePoint(Vector2 from, Vector2 target) => Reachable(target) ? target : ClosestReachable(target);

    public List<Vector2>? FindPath(Vector2 start, Vector2 goal)
    {
        Calls.Add((start, goal));
        return findPath(start, goal);
    }

    public void UpdateObstacles(IEnumerable<Segment> obstacles) { }
}
