using System.Numerics;
using RtsPathing.Units;

namespace RtsPathing.Formations;

/// <summary>
/// Hands out formation slots to units and puts them all in a new group.
/// Greedy: in selection order, each unit takes the closest free slot (the lowest index on ties).
/// </summary>
public sealed class FormationAssigner
{
    /// <summary>From this many slots the k-d tree beats checking every slot (measured: ~2500).</summary>
    private const int TreeFromSlotCount = 2048;

    private int _nextGroupId = 1;

    /// <returns>The id of the newly created group.</returns>
    public int Assign(IReadOnlyList<Unit> units, IReadOnlyList<Vector2> slots)
    {
        if (units.Count != slots.Count)
            throw new ArgumentException("Number of units must match number of formation slots.");

        int groupId = _nextGroupId++;
        if (units.Count == 0)
            return groupId;

        IFreeSlots free = slots.Count >= TreeFromSlotCount ? new FreeSlotTree(slots) : new FreeSlotList(slots);
        foreach (var unit in units)
            unit.AssignMoveOrder(slots[free.TakeClosest(unit.Pos)], groupId);

        return groupId;
    }
}
