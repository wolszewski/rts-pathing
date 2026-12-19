using System.Numerics;

namespace RtsPathing.Pathfinding;

/// <summary>
/// Grid representation for pathfinding, centred on the world origin.
/// Converts world coordinates to grid cells and tracks walkability, and which walkable cells
/// are connected to each other (regions).
/// </summary>
public class PathfindingGrid
{
    private const int NoRegion = -1;

    private readonly bool[,] _walkable;
    private readonly Vector2 _worldMin;

    // Region id per cell (index y * Width + x), recomputed on demand after walkability changes.
    private readonly int[] _regions;
    private bool _regionsStale = true;

    public PathfindingGrid(int width, int height, int cellSize)
    {
        Width = width;
        Height = height;
        CellSize = cellSize;
        _worldMin = new Vector2(-width * cellSize * 0.5f, -height * cellSize * 0.5f);
        _walkable = new bool[width, height];
        _regions = new int[width * height];
        ClearAllBlocked();
    }

    public int Width { get; }
    public int Height { get; }
    public int CellSize { get; }

    public GridCell WorldToGrid(Vector2 worldPos) => new(
        (int)((worldPos.X - _worldMin.X) / CellSize),
        (int)((worldPos.Y - _worldMin.Y) / CellSize));

    /// <summary>World position of the centre of the cell.</summary>
    public Vector2 GridToWorld(GridCell cell) => new(
        _worldMin.X + (cell.X + 0.5f) * CellSize,
        _worldMin.Y + (cell.Y + 0.5f) * CellSize);

    public bool IsInBounds(GridCell cell) => cell.X >= 0 && cell.X < Width && cell.Y >= 0 && cell.Y < Height;

    /// <summary>False for blocked cells and for cells outside the grid.</summary>
    public bool IsWalkable(GridCell cell) => IsInBounds(cell) && _walkable[cell.X, cell.Y];

    /// <summary>Sets a cell's walkability. Cells outside the grid are ignored.</summary>
    public void SetWalkable(GridCell cell, bool walkable)
    {
        if (!IsInBounds(cell) || _walkable[cell.X, cell.Y] == walkable)
            return;

        _walkable[cell.X, cell.Y] = walkable;
        _regionsStale = true;
    }

    /// <summary>True if both cells are walkable and a unit can walk from one to the other.</summary>
    public bool AreConnected(GridCell a, GridCell b)
    {
        int region = RegionOf(a);
        return region != NoRegion && region == RegionOf(b);
    }

    /// <summary>
    /// The cell connected to <paramref name="from"/> that is closest to <paramref name="target"/>:
    /// the target itself if it can be reached, otherwise the nearest point on the way to it.
    /// Of equally close cells, the one nearest to <paramref name="from"/> wins, so a unit doesn't walk
    /// around an obstacle to an equally good spot on its far side. A blocked <paramref name="from"/> is returned as is.
    /// </summary>
    public GridCell ClosestConnectedCell(GridCell from, GridCell target)
    {
        int region = RegionOf(from);
        if (region == NoRegion || region == RegionOf(target))
            return region == NoRegion ? from : target;

        var best = from;
        long bestDistanceSq = long.MaxValue;
        long bestFromStartSq = long.MaxValue;
        for (int y = 0; y < Height; y++)
        for (int x = 0; x < Width; x++)
        {
            if (_regions[y * Width + x] != region)
                continue;

            long dx = x - target.X, dy = y - target.Y;
            long distanceSq = dx * dx + dy * dy;
            if (distanceSq > bestDistanceSq)
                continue;

            long sx = x - from.X, sy = y - from.Y;
            long fromStartSq = sx * sx + sy * sy;
            if (distanceSq < bestDistanceSq || fromStartSq < bestFromStartSq)
            {
                best = new GridCell(x, y);
                bestDistanceSq = distanceSq;
                bestFromStartSq = fromStartSq;
            }
        }
        return best;
    }

    /// <summary>
    /// Blocks every cell the segment crosses, plus <paramref name="thickness"/> cells around each one.
    /// </summary>
    public void MarkLineAsBlocked(Vector2 start, Vector2 end, int thickness = 1)
    {
        foreach (var cell in GridLine.Cells(WorldToGrid(start), WorldToGrid(end)))
            BlockSquare(cell, thickness);
    }

    public void MarkCircleAsBlocked(Vector2 center, float radius)
    {
        var c = WorldToGrid(center);
        int r = (int)Math.Ceiling(radius / CellSize);

        for (int dx = -r; dx <= r; dx++)
        for (int dy = -r; dy <= r; dy++)
        {
            if (dx * dx + dy * dy <= r * r)
                SetWalkable(c.Offset(dx, dy), false);
        }
    }

    public void MarkRectangleAsBlocked(Vector2 min, Vector2 max)
    {
        var lo = WorldToGrid(min);
        var hi = WorldToGrid(max);

        for (int x = lo.X; x <= hi.X; x++)
        for (int y = lo.Y; y <= hi.Y; y++)
            SetWalkable(new GridCell(x, y), false);
    }

    public void ClearAllBlocked()
    {
        for (int x = 0; x < Width; x++)
        for (int y = 0; y < Height; y++)
            _walkable[x, y] = true;
        _regionsStale = true;
    }

    private int RegionOf(GridCell cell)
    {
        if (!IsInBounds(cell))
            return NoRegion;
        if (_regionsStale)
            LabelRegions();
        return _regions[cell.Y * Width + cell.X];
    }

    /// <summary>Flood-fills every group of walkable cells connected in 8 directions, as A* moves.</summary>
    private void LabelRegions()
    {
        Array.Fill(_regions, NoRegion);
        var pending = new Stack<GridCell>();
        int nextRegion = 0;

        for (int y = 0; y < Height; y++)
        for (int x = 0; x < Width; x++)
        {
            if (!_walkable[x, y] || _regions[y * Width + x] != NoRegion)
                continue;

            int region = nextRegion++;
            _regions[y * Width + x] = region;
            pending.Push(new GridCell(x, y));

            while (pending.TryPop(out var cell))
            {
                for (int dx = -1; dx <= 1; dx++)
                for (int dy = -1; dy <= 1; dy++)
                {
                    var next = cell.Offset(dx, dy);
                    if (!IsWalkable(next) || _regions[next.Y * Width + next.X] != NoRegion)
                        continue;
                    _regions[next.Y * Width + next.X] = region;
                    pending.Push(next);
                }
            }
        }

        _regionsStale = false;
    }

    private void BlockSquare(GridCell center, int halfSize)
    {
        for (int dx = -halfSize; dx <= halfSize; dx++)
        for (int dy = -halfSize; dy <= halfSize; dy++)
            SetWalkable(center.Offset(dx, dy), false);
    }
}
