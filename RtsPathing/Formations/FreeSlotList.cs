using System.Numerics;

namespace RtsPathing.Formations;

/// <summary>
/// Free slots in a flat array, checked one by one. A taken slot is replaced by the last free one,
/// so order is lost and ties are settled by slot index instead. Fastest for small formations.
/// </summary>
internal sealed class FreeSlotList : IFreeSlots
{
    private readonly Vector2[] _positions;
    private readonly int[] _indices;
    private int _count;

    public FreeSlotList(IReadOnlyList<Vector2> slots)
    {
        _positions = slots.ToArray();
        _indices = Enumerable.Range(0, slots.Count).ToArray();
        _count = slots.Count;
    }

    public int TakeClosest(Vector2 position)
    {
        int best = 0;
        float bestDistanceSq = Vector2.DistanceSquared(position, _positions[0]);
        for (int i = 1; i < _count; i++)
        {
            float distanceSq = Vector2.DistanceSquared(position, _positions[i]);
            if (distanceSq < bestDistanceSq || (distanceSq == bestDistanceSq && _indices[i] < _indices[best]))
            {
                best = i;
                bestDistanceSq = distanceSq;
            }
        }

        int slot = _indices[best];
        _count--;
        _positions[best] = _positions[_count];
        _indices[best] = _indices[_count];
        return slot;
    }
}
