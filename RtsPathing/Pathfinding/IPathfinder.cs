using System.Numerics;
using RtsPathing.Geometry;

namespace RtsPathing.Pathfinding;

/// <summary>
/// Interface for pathfinding implementations.
/// Allows easy swapping between A*, HPA*, NavMesh, Flow Fields, etc.
/// </summary>
public interface IPathfinder
{
    /// <summary>
    /// Finds a path from start to goal. The first and last waypoints are exactly
    /// <paramref name="start"/> and <paramref name="goal"/>.
    /// If the goal can't be reached, the path should end with the closest reachable point
    /// followed by the goal.
    /// </summary>
    List<Vector2>? FindPath(Vector2 start, Vector2 goal);

    /// <summary>True if a unit can walk in a straight line from <paramref name="from"/> to <paramref name="to"/>.</summary>
    bool HasClearLine(Vector2 from, Vector2 to);

    /// <summary>
    /// Rebuilds the walkability data from the given obstacles.
    /// </summary>
    void UpdateObstacles(IEnumerable<Segment> obstacles);
}
