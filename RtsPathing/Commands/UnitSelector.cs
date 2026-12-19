using System.Numerics;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Commands;

public static class UnitSelector
{
    /// <summary>
    /// Selects only the unit under <paramref name="point"/> (the closest one if several overlap).
    /// Clicking empty ground leaves the selection unchanged.
    /// </summary>
    public static void SelectAt(IReadOnlyList<Unit> units, Vector2 point)
    {
        var hit = units
            .Where(u => Vector2.DistanceSquared(u.Pos, point) <= u.Radius * u.Radius)
            .MinBy(u => Vector2.DistanceSquared(u.Pos, point));

        if (hit == null)
            return;

        foreach (var unit in units)
            unit.Selected = ReferenceEquals(unit, hit);
    }

    /// <summary>Selects exactly the units whose centre lies inside <paramref name="area"/>.</summary>
    public static void SelectInside(IReadOnlyList<Unit> units, WorldRect area)
    {
        foreach (var unit in units)
            unit.Selected = area.Contains(unit.Pos);
    }

    public static List<Unit> Selected(IReadOnlyList<Unit> units) => units.Where(u => u.Selected).ToList();
}
