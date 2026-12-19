using System.Numerics;
using RtsPathing.Units;

namespace RtsPathing.Formations;

/// <summary>
/// Hands out formation slots to units and puts them all in a new group.
/// Greedy: in selection order, each unit takes the closest free slot.
/// </summary>
public sealed class FormationAssigner
{
    private int _nextGroupId = 1;

    /// <returns>The id of the newly created group.</returns>
    public int Assign(IReadOnlyList<Unit> units, IReadOnlyList<Vector2> slots)
    {
        if (units.Count != slots.Count)
            throw new ArgumentException("Number of units must match number of formation slots.");

        int groupId = _nextGroupId++;
        var free = slots.ToList();

        foreach (var unit in units)
        {
            int closest = IndexOfClosest(free, unit.Pos);
            unit.AssignMoveOrder(free[closest], groupId);
            free.RemoveAt(closest);
        }

        return groupId;
    }

    private static int IndexOfClosest(List<Vector2> points, Vector2 from)
    {
        int best = 0;
        float bestDistSq = Vector2.DistanceSquared(from, points[0]);
        for (int i = 1; i < points.Count; i++)
        {
            float distSq = Vector2.DistanceSquared(from, points[i]);
            if (distSq < bestDistSq)
            {
                bestDistSq = distSq;
                best = i;
            }
        }
        return best;
    }
}
