using System.Numerics;

namespace RtsPathing.Pathfinding;

/// <summary>
/// Removes waypoints that can be skipped because there is a clear line of sight past them.
/// </summary>
public sealed class PathSmoother(PathfindingGrid grid)
{
    public List<Vector2> Smooth(List<Vector2> path)
    {
        if (path.Count <= 2)
            return path;

        var smoothed = new List<Vector2> { path[0] };
        int current = 0;

        while (current < path.Count - 1)
        {
            current = FarthestVisibleIndex(path, current);
            smoothed.Add(path[current]);
        }

        return smoothed;
    }

    public bool HasLineOfSight(Vector2 from, Vector2 to) =>
        GridLine.Cells(grid.WorldToGrid(from), grid.WorldToGrid(to)).All(grid.IsWalkable);

    /// <summary>Walks forward from <paramref name="from"/> until line of sight breaks.</summary>
    private int FarthestVisibleIndex(List<Vector2> path, int from)
    {
        int farthest = from + 1;
        for (int i = from + 2; i < path.Count && HasLineOfSight(path[from], path[i]); i++)
            farthest = i;
        return farthest;
    }
}
