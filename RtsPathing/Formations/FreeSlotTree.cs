using System.Numerics;

namespace RtsPathing.Formations;

/// <summary>
/// Free slots in a k-d tree whose nodes count their free slots. Finding the closest free slot
/// skips empty branches and branches farther away than the best slot found so far. Slower than
/// <see cref="FreeSlotList"/> for small formations, much faster for large ones.
/// </summary>
internal sealed class FreeSlotTree : IFreeSlots
{
    private const int LeafSize = 8;

    private readonly IReadOnlyList<Vector2> _slots;
    private readonly bool[] _taken;
    private readonly int[] _order;      // slot indices; each node owns a contiguous range of it
    private readonly int[] _leafOfSlot; // node index of the leaf holding each slot
    private readonly Node[] _nodes;

    private struct Node
    {
        public int Start, End;          // range in _order
        public int Left, Right, Parent; // -1 when absent
        public Vector2 Min, Max;        // bounding box of the node's slots
        public int Free;                // slots in this node not yet taken
    }

    public FreeSlotTree(IReadOnlyList<Vector2> slots)
    {
        _slots = slots;
        _taken = new bool[slots.Count];
        _order = Enumerable.Range(0, slots.Count).ToArray();
        _leafOfSlot = new int[slots.Count];

        var nodes = new List<Node>();
        Build(nodes, 0, slots.Count, parent: -1);
        _nodes = nodes.ToArray();
    }

    public int TakeClosest(Vector2 position)
    {
        int best = -1;
        float bestDistanceSq = float.PositiveInfinity;
        Search(0, position, ref best, ref bestDistanceSq);

        _taken[best] = true;
        for (int node = _leafOfSlot[best]; node != -1; node = _nodes[node].Parent)
            _nodes[node].Free--;

        return best;
    }

    private void Search(int nodeIndex, Vector2 position, ref int best, ref float bestDistanceSq)
    {
        ref readonly var node = ref _nodes[nodeIndex];
        if (node.Free == 0)
            return;

        // Distance to the box is never more than to any slot inside it, also after float rounding,
        // so pruning only on "strictly farther" keeps ties (lower index wins) exact.
        if (Vector2.DistanceSquared(position, Vector2.Clamp(position, node.Min, node.Max)) > bestDistanceSq)
            return;

        if (node.Left == -1)
        {
            for (int i = node.Start; i < node.End; i++)
            {
                int slot = _order[i];
                if (_taken[slot])
                    continue;

                float distanceSq = Vector2.DistanceSquared(position, _slots[slot]);
                if (distanceSq < bestDistanceSq || (distanceSq == bestDistanceSq && slot < best))
                {
                    best = slot;
                    bestDistanceSq = distanceSq;
                }
            }
            return;
        }

        // Nearer child first, so the far one is usually pruned.
        ref readonly var left = ref _nodes[node.Left];
        ref readonly var right = ref _nodes[node.Right];
        float toLeft = Vector2.DistanceSquared(position, Vector2.Clamp(position, left.Min, left.Max));
        float toRight = Vector2.DistanceSquared(position, Vector2.Clamp(position, right.Min, right.Max));
        if (toLeft <= toRight)
        {
            Search(node.Left, position, ref best, ref bestDistanceSq);
            Search(node.Right, position, ref best, ref bestDistanceSq);
        }
        else
        {
            Search(node.Right, position, ref best, ref bestDistanceSq);
            Search(node.Left, position, ref best, ref bestDistanceSq);
        }
    }

    /// <summary>Builds the subtree over _order[start..end), splitting at the median of the wider axis.</summary>
    private int Build(List<Node> nodes, int start, int end, int parent)
    {
        var min = new Vector2(float.PositiveInfinity);
        var max = new Vector2(float.NegativeInfinity);
        for (int i = start; i < end; i++)
        {
            min = Vector2.Min(min, _slots[_order[i]]);
            max = Vector2.Max(max, _slots[_order[i]]);
        }

        int index = nodes.Count;
        nodes.Add(new Node { Start = start, End = end, Left = -1, Right = -1, Parent = parent, Min = min, Max = max, Free = end - start });

        if (end - start <= LeafSize)
        {
            for (int i = start; i < end; i++)
                _leafOfSlot[_order[i]] = index;
            return index;
        }

        bool splitX = max.X - min.X >= max.Y - min.Y;
        Array.Sort(_order, start, end - start, Comparer<int>.Create((a, b) =>
            splitX ? _slots[a].X.CompareTo(_slots[b].X) : _slots[a].Y.CompareTo(_slots[b].Y)));

        int middle = (start + end) / 2;
        int left = Build(nodes, start, middle, index);
        int right = Build(nodes, middle, end, index);

        var node = nodes[index];
        node.Left = left;
        node.Right = right;
        nodes[index] = node;
        return index;
    }
}
