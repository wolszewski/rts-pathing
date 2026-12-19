using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Walks an idle unit that was shoved aside back to its rest position.
/// Gives up after a timeout so a unit can't circle forever around a crowded spot.
/// </summary>
public sealed class PushRecoveryBehavior(ArrivalRules arrival)
{
    private const float GiveUpAfterSeconds = 3f;
    private const float SlowdownRadius = 20f;
    private const float MinSpeedScale = 0.4f;

    public void Update(Unit unit, float dt)
    {
        var toRest = unit.RestPosition - unit.Pos;
        float distance = toRest.Length();

        unit.PushRecoveryTimer += dt;
        if (unit.PushRecoveryTimer > GiveUpAfterSeconds)
        {
            unit.GiveUpPushRecovery();
            return;
        }

        if (arrival.HasArrived(unit, distance))
        {
            unit.FinishPushRecovery();
            return;
        }

        unit.RotateTowards(Angles.Of(toRest / distance), GameConfig.RotationSpeed * dt);
        unit.Vel = unit.FacingDirection * GameConfig.ReturnToRestSpeed * Speed.ScaleForDistance(distance, SlowdownRadius, MinSpeedScale);
    }
}
