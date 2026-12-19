using System.Numerics;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Decides when a unit is close enough to its destination. In a crowd the exact spot may be
/// occupied, so the tolerance grows to stop units from jostling forever.
/// </summary>
public sealed class ArrivalRules(IReadOnlyList<Unit> units)
{
    private const float CrowdCheckDistance = 15f;
    private const float NeighborContactMargin = 5f;
    private const int CrowdedNeighborCount = 2;
    private const float CrowdedArriveMultiplier = 2.5f;

    public float GetArriveThreshold(Unit unit, float distanceToDestination)
    {
        if (distanceToDestination >= CrowdCheckDistance)
            return GameConfig.ArriveDist;

        return IsCrowded(unit)
            ? GameConfig.ArriveDist * CrowdedArriveMultiplier
            : GameConfig.ArriveDist;
    }

    public bool HasArrived(Unit unit, float distanceToDestination) =>
        distanceToDestination <= GetArriveThreshold(unit, distanceToDestination);

    private bool IsCrowded(Unit unit)
    {
        int touching = 0;
        foreach (var other in units)
        {
            if (ReferenceEquals(other, unit))
                continue;

            if (Vector2.Distance(unit.Pos, other.Pos) < unit.Radius + other.Radius + NeighborContactMargin)
                touching++;
        }
        return touching >= CrowdedNeighborCount;
    }
}
