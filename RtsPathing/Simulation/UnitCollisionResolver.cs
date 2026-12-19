using System.Numerics;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Separates overlapping units. A moving unit shoves a stationary one out of its way;
/// otherwise both give way equally.
/// </summary>
public sealed class UnitCollisionResolver(IReadOnlyList<Unit> units)
{
    public void ResolveAll()
    {
        for (int i = 0; i < units.Count; i++)
        {
            for (int j = i + 1; j < units.Count; j++)
                ResolvePair(units[i], units[j]);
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
