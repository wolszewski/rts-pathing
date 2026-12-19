using System.Numerics;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Finds units near a point without checking every unit. Shared by everything in a <see cref="World"/>
/// that asks "who is near me?". Whoever moves a unit calls <see cref="Refresh"/> so the index stays exact.
/// </summary>
public sealed class UnitSpatialIndex
{
    /// <summary>Roughly the largest distance ever queried (avoidance range plus two radii).</summary>
    private const float CellSize = 64f;

    private readonly SpatialGrid _grid;

    public UnitSpatialIndex(IReadOnlyList<Unit> units) : this(units, GameConfig.WorldBounds) { }

    public UnitSpatialIndex(IReadOnlyList<Unit> units, WorldRect bounds)
    {
        Units = units;
        MaxRadius = units.Count > 0 ? units.Max(u => u.Radius) : 0f;
        _grid = new SpatialGrid(bounds, CellSize);
        for (int i = 0; i < units.Count; i++)
            _grid.Add(i, units[i].Pos);
    }

    public IReadOnlyList<Unit> Units { get; }

    /// <summary>Radius of the largest unit; add it to a query range to catch every unit that could touch.</summary>
    public float MaxRadius { get; }

    /// <summary>Call after moving the unit at <paramref name="index"/>.</summary>
    public void Refresh(int index) => _grid.Move(index, Units[index].Pos);

    /// <summary>Picks up positions changed from outside the simulation.</summary>
    public void RefreshAll()
    {
        for (int i = 0; i < Units.Count; i++)
            Refresh(i);
    }

    /// <summary>
    /// Indices of all units that may be within <paramref name="range"/> of <paramref name="center"/>,
    /// ascending, so callers process them in the same order as a loop over all units would.
    /// </summary>
    public void Near(Vector2 center, float range, List<int> results) => _grid.Query(center, range, results);
}
