using System.Numerics;

namespace RtsPathing.Formations;

/// <summary>The formation slots not yet handed out.</summary>
internal interface IFreeSlots
{
    /// <summary>
    /// Removes and returns the index of the free slot closest to <paramref name="position"/>;
    /// of equally close slots, the one with the lowest index.
    /// </summary>
    int TakeClosest(Vector2 position);
}
