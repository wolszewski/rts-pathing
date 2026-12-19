using System.Numerics;

namespace RtsPathing.Geometry;

/// <summary>
/// Uniform grid of buckets ("spatial hash") holding item ids, usually indices into the caller's array.
/// Answers "which items may be near this point?" by looking only at the cells around it,
/// instead of checking every item.
/// </summary>
/// <remarks>
/// An item occupies every cell its bounding box touches. Items outside <c>bounds</c> are kept in the
/// nearest edge cell, so queries stay correct anywhere. Results are a superset: the caller still
/// does the exact distance check.
/// </remarks>
public sealed class SpatialGrid
{
    private readonly WorldRect _bounds;
    private readonly float _cellSize;
    private readonly int _columns;
    private readonly int _rows;
    private readonly List<int>?[] _cells;

    private CellRange[] _itemCells = [];
    private bool[] _hasItem = [];

    // Marks items already reported by the current query, so items spanning several cells are listed once.
    private int[] _seenInQuery = [];
    private int _queryStamp;

    public SpatialGrid(WorldRect bounds, float cellSize)
    {
        if (cellSize <= 0)
            throw new ArgumentOutOfRangeException(nameof(cellSize));

        _bounds = bounds;
        _cellSize = cellSize;
        _columns = Math.Max(1, (int)MathF.Ceiling((bounds.MaxX - bounds.MinX) / cellSize));
        _rows = Math.Max(1, (int)MathF.Ceiling((bounds.MaxY - bounds.MinY) / cellSize));
        _cells = new List<int>?[_columns * _rows];
    }

    public void Add(int item, Vector2 point) => Add(item, point, point);

    /// <summary>Adds an item covering the box from <paramref name="min"/> to <paramref name="max"/>.</summary>
    public void Add(int item, Vector2 min, Vector2 max)
    {
        EnsureCapacity(item);
        if (_hasItem[item])
            throw new InvalidOperationException($"Item {item} is already in the grid.");

        var range = CellsCovering(Vector2.Min(min, max), Vector2.Max(min, max));
        _itemCells[item] = range;
        _hasItem[item] = true;
        AddToCells(item, range);
    }

    /// <summary>Moves a point item. Cheap when it stays in the same cell, which is the common case.</summary>
    public void Move(int item, Vector2 point)
    {
        var range = CellsCovering(point, point);
        if (range == _itemCells[item])
            return;

        RemoveFromCells(item, _itemCells[item]);
        _itemCells[item] = range;
        AddToCells(item, range);
    }

    /// <summary>
    /// Fills <paramref name="results"/> with every item in a cell that overlaps the square of
    /// half-size <paramref name="radius"/> around <paramref name="center"/>, in ascending id order.
    /// </summary>
    public void Query(Vector2 center, float radius, List<int> results)
    {
        results.Clear();
        int stamp = NextQueryStamp();
        var range = CellsCovering(center - new Vector2(radius), center + new Vector2(radius));

        for (int y = range.MinY; y <= range.MaxY; y++)
        {
            for (int x = range.MinX; x <= range.MaxX; x++)
            {
                var cell = _cells[y * _columns + x];
                if (cell == null)
                    continue;

                foreach (int item in cell)
                {
                    if (_seenInQuery[item] == stamp)
                        continue;
                    _seenInQuery[item] = stamp;
                    results.Add(item);
                }
            }
        }

        // Callers rely on a stable order: it keeps the simulation deterministic and
        // identical to looping over all items by index.
        results.Sort();
    }

    private int NextQueryStamp()
    {
        if (++_queryStamp == int.MaxValue)
        {
            Array.Clear(_seenInQuery);
            _queryStamp = 1;
        }
        return _queryStamp;
    }

    private CellRange CellsCovering(Vector2 min, Vector2 max) => new(
        ColumnOf(min.X), RowOf(min.Y), ColumnOf(max.X), RowOf(max.Y));

    private int ColumnOf(float x) => Math.Clamp((int)MathF.Floor((x - _bounds.MinX) / _cellSize), 0, _columns - 1);

    private int RowOf(float y) => Math.Clamp((int)MathF.Floor((y - _bounds.MinY) / _cellSize), 0, _rows - 1);

    private void AddToCells(int item, CellRange range)
    {
        for (int y = range.MinY; y <= range.MaxY; y++)
        {
            for (int x = range.MinX; x <= range.MaxX; x++)
                (_cells[y * _columns + x] ??= []).Add(item);
        }
    }

    private void RemoveFromCells(int item, CellRange range)
    {
        for (int y = range.MinY; y <= range.MaxY; y++)
        {
            for (int x = range.MinX; x <= range.MaxX; x++)
                _cells[y * _columns + x]!.Remove(item);
        }
    }

    private void EnsureCapacity(int item)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(item);
        if (item < _itemCells.Length)
            return;

        int size = Math.Max(item + 1, _itemCells.Length * 2);
        Array.Resize(ref _itemCells, size);
        Array.Resize(ref _hasItem, size);
        Array.Resize(ref _seenInQuery, size);
    }

    private readonly record struct CellRange(int MinX, int MinY, int MaxX, int MaxY);
}
