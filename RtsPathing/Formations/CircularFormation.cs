using System.Numerics;

namespace RtsPathing.Formations;

/// <summary>
/// First unit in the centre, the rest in concentric rings of 6, 12, 18... (hexagonal packing).
/// A ring holds fewer units if its largest unit would not fit otherwise.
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

        float firstRingRadius = unitRadii[0] + spacing;
        int placed = 1;
        for (int ring = 1; placed < count; ring++)
            placed += PlaceRing(positions, placed, ring, center, firstRingRadius, unitRadii);

        return positions;
    }

    /// <summary>Places the next ring of units starting at <paramref name="firstIndex"/>; returns how many it placed.</summary>
    private int PlaceRing(Vector2[] positions, int firstIndex, int ring, Vector2 center, float firstRingRadius, IReadOnlyList<float> radii)
    {
        int candidates = Math.Min(ring * UnitsPerRingStep, radii.Count - firstIndex);
        float largestRadius = MaxRadius(radii, firstIndex, candidates);

        float ringRadius = firstRingRadius + (ring - 1) * spacing;
        if (largestRadius > 0)
            ringRadius += largestRadius;

        float angleStep = AngleStep(candidates, largestRadius, ringRadius);
        int unitsInRing = Math.Max(1, Math.Min(candidates, (int)(FullCircle / angleStep)));

        for (int i = 0; i < unitsInRing; i++)
        {
            float angle = i * angleStep;
            positions[firstIndex + i] = center + new Vector2(MathF.Cos(angle) * ringRadius, MathF.Sin(angle) * ringRadius);
        }

        return unitsInRing;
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
