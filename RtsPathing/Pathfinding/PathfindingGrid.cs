using System.Numerics;

namespace RtsPathing.Pathfinding;

/// <summary>
/// Grid representation for pathfinding, centred on the world origin.
/// Converts world coordinates to grid cells and tracks walkability.
/// </summary>
public class PathfindingGrid
{
    private readonly bool[,] _walkable;
    private readonly Vector2 _worldMin;

    public PathfindingGrid(int width, int height, int cellSize)
    {
        Width = width;
        Height = height;
        CellSize = cellSize;
        _worldMin = new Vector2(-width * cellSize * 0.5f, -height * cellSize * 0.5f);
        _walkable = new bool[width, height];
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
        if (IsInBounds(cell))
            _walkable[cell.X, cell.Y] = walkable;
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
    }

    private void BlockSquare(GridCell center, int halfSize)
    {
        for (int dx = -halfSize; dx <= halfSize; dx++)
        for (int dy = -halfSize; dy <= halfSize; dy++)
            SetWalkable(center.Offset(dx, dy), false);
    }
}
