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
    /// Implementations may return a direct two-point path when no real path exists.
    /// </summary>
    List<Vector2>? FindPath(Vector2 start, Vector2 goal);

    /// <summary>
    /// Rebuilds the walkability data from the given obstacles.
    /// </summary>
    void UpdateObstacles(IEnumerable<Segment> obstacles);
}
