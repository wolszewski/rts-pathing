using System.Numerics;

namespace RtsPathing.Formations;

/// <summary>
/// First unit in the centre, the rest in concentric rings of 6, 12, 18... (hexagonal packing).
/// Rings are spaced by unit size, and a ring holds fewer units if its largest unit would not fit otherwise.
/// </summary>
public sealed class CircularFormation(float spacing) : IFormation
{
    private const int UnitsPerRingStep = 6;
    private const float FullCircle = MathF.PI * 2f;
    private const float DefaultUnitRadius = 5f;

    public Vector2[] Calculate(Vector2 center, IReadOnlyList<float> unitRadii)
    {
        int count = unitRadii.Count;
        if (count == 0) return [];
        if (count == 1) return [center];

        var positions = new Vector2[count];
        positions[0] = center;

        // The centre unit acts as ring 0: radius 0, and its own size as the largest unit.
        var previousRing = (Radius: 0f, LargestUnit: unitRadii[0]);
        int placed = 1;
        for (int ring = 1; placed < count; ring++)
        {
            var (ringRadius, largestUnit, unitsPlaced) = PlaceRing(positions, placed, ring, center, previousRing, unitRadii);
            previousRing = (ringRadius, largestUnit);
            placed += unitsPlaced;
        }

        return positions;
    }

    /// <summary>
    /// Places the next ring of units starting at <paramref name="firstIndex"/>, far enough out that
    /// its largest unit clears the previous ring's largest unit by <c>spacing</c>.
    /// </summary>
    private (float RingRadius, float LargestUnit, int UnitsPlaced) PlaceRing(
        Vector2[] positions, int firstIndex, int ring, Vector2 center,
        (float Radius, float LargestUnit) previousRing, IReadOnlyList<float> radii)
    {
        int candidates = Math.Min(ring * UnitsPerRingStep, radii.Count - firstIndex);
        float largestRadius = MaxRadius(radii, firstIndex, candidates);
        float ringRadius = previousRing.Radius + previousRing.LargestUnit + spacing + largestRadius;

        float angleStep = AngleStep(candidates, largestRadius, ringRadius);
        int unitsInRing = Math.Max(1, Math.Min(candidates, (int)(FullCircle / angleStep)));

        for (int i = 0; i < unitsInRing; i++)
        {
            float angle = i * angleStep;
            positions[firstIndex + i] = center + new Vector2(MathF.Cos(angle) * ringRadius, MathF.Sin(angle) * ringRadius);
        }

        return (ringRadius, largestRadius, unitsInRing);
    }

    /// <summary>Even spacing around the ring, widened if neighbours of this size would overlap.</summary>
    private float AngleStep(int unitCount, float largestRadius, float ringRadius)
    {
        float evenStep = FullCircle / unitCount;
        float unitSize = largestRadius > 0 ? largestRadius : DefaultUnitRadius;
        float minStep = (unitSize * 2f + spacing * 0.5f) / ringRadius;
        return MathF.Max(evenStep, minStep);
    }

    private static float MaxRadius(IReadOnlyList<float> radii, int start, int count)
    {
        float max = 0f;
        for (int i = start; i < start + count; i++)
            max = MathF.Max(max, radii[i]);
        return max;
    }
}
