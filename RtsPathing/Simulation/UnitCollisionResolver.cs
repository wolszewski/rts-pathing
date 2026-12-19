using System.Numerics;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Separates overlapping units. A moving unit shoves a stationary one out of its way;
/// otherwise both give way equally.
/// </summary>
public sealed class UnitCollisionResolver(UnitSpatialIndex index)
{
    /// <summary>
    /// How far a unit may be pushed before its list of neighbours is looked up again.
    /// The lookup range includes this slack, so the list stays complete until then.
    /// </summary>
    private const float RequeryDistance = 4f;

    private readonly List<int> _neighbours = [];

    /// <summary>
    /// Resolves every overlapping pair once, in the same order as checking all pairs (i, j) with i &lt; j,
    /// but only looks at units that can actually touch.
    /// </summary>
    public void ResolveAll()
    {
        var units = index.Units;
        for (int i = 0; i < units.Count; i++)
            ResolveWithLaterUnits(i, units);
    }

    private void ResolveWithLaterUnits(int i, IReadOnlyList<Unit> units)
    {
        var unit = units[i];
        float range = unit.Radius + index.MaxRadius + RequeryDistance;
        Vector2 lookedUpAt = unit.Pos;
        index.Near(lookedUpAt, range, _neighbours);

        int lastResolved = i;
        for (int k = 0; k < _neighbours.Count; k++)
        {
            int j = _neighbours[k];
            if (j <= lastResolved)
                continue;

            ResolvePair(unit, units[j]);
            index.Refresh(i);
            index.Refresh(j);
            lastResolved = j;

            // Shoved too far from where we looked: the list may now miss units we touch.
            if (Vector2.DistanceSquared(unit.Pos, lookedUpAt) > RequeryDistance * RequeryDistance)
            {
                lookedUpAt = unit.Pos;
                index.Near(lookedUpAt, range, _neighbours);
                k = -1;
            }
        }
    }

    public static void ResolvePair(Unit a, Unit b)
    {
        Vector2 delta = b.Pos - a.Pos;
        float distSq = delta.LengthSquared();
        float minDist = a.Radius + b.Radius;
        if (distSq >= minDist * minDist)
            return;

        float dist = MathF.Sqrt(distSq);
        // a -> b; units sitting exactly on top of each other have no direction, so pick one.
        Vector2 normal = dist > 1e-5f ? delta / dist : Vector2.UnitX;
        float penetration = minDist - dist;

        bool aMoving = a.IsMoving;
        bool bMoving = b.IsMoving;

        if (aMoving == bMoving)
        {
            a.Pos -= normal * (penetration * 0.5f);
            b.Pos += normal * (penetration * 0.5f);
        }
        else if (aMoving)
        {
            Shove(mover: a, stationary: b, normal, penetration);
        }
        else
        {
            Shove(mover: b, stationary: a, -normal, penetration);
        }
    }

    /// <param name="direction">Unit vector pointing from the mover to the stationary unit.</param>
    private static void Shove(Unit mover, Unit stationary, Vector2 direction, float penetration)
    {
        float moverShare = penetration * (1f - GameConfig.MovingUnitPushRatio);
        float stationaryShare = penetration * GameConfig.MovingUnitPushRatio;

        mover.Pos -= direction * moverShare;
        stationary.Pos += direction * stationaryShare;

        if (mover.IsInSameGroupAs(stationary))
            stationary.ResumeMoveIfDisplaced();
        else
            stationary.RegisterPush(stationaryShare);
    }
}
