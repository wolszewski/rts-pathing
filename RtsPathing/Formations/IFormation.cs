using System.Numerics;

namespace RtsPathing.Formations;

/// <summary>
/// Lays out destination slots for a group of units around a point.
/// </summary>
public interface IFormation
{
    /// <summary>
    /// Returns one slot per entry in <paramref name="unitRadii"/>. Slots are spaced
    /// so units of the given sizes don't overlap.
    /// </summary>
    Vector2[] Calculate(Vector2 center, IReadOnlyList<float> unitRadii);
}
