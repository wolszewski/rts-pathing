using System.Numerics;
using RtsPathing.Geometry;

namespace RtsPathing.Simulation;

/// <summary>Finds wall segments near a point without checking every wall. Walls don't move, so it is built once.</summary>
public sealed class ObstacleIndex
{
    private const float CellSize = 64f;

    private readonly SpatialGrid _grid;

    public ObstacleIndex(IReadOnlyList<Segment> obstacles) : this(obstacles, GameConfig.WorldBounds) { }

    public ObstacleIndex(IReadOnlyList<Segment> obstacles, WorldRect bounds)
    {
        Obstacles = obstacles;
        _grid = new SpatialGrid(bounds, CellSize);
        for (int i = 0; i < obstacles.Count; i++)
            _grid.Add(i, obstacles[i].A, obstacles[i].B);
    }

    public IReadOnlyList<Segment> Obstacles { get; }

    /// <summary>Indices of all walls that may come within <paramref name="range"/> of <paramref name="center"/>, ascending.</summary>
    public void Near(Vector2 center, float range, List<int> results) => _grid.Query(center, range, results);
}
