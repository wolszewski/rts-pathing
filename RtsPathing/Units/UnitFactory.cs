using System.Numerics;

namespace RtsPathing.Units;

public static class UnitFactory
{
    private const float MinRadius = 4f;
    private const float RadiusRange = 10f;

    /// <summary>Creates one unit per spawn point, with a random radius in [4, 14).</summary>
    public static Unit[] Spawn(IEnumerable<Vector2> positions, int seed)
    {
        var rng = new Random(seed);
        return positions
            .Select(p => new Unit(p, MinRadius + (float)rng.NextDouble() * RadiusRange))
            .ToArray();
    }
}
