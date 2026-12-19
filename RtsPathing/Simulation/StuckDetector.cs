using RtsPathing.Pathfinding;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// Watches how fast a unit closes in on its waypoint. If it makes no progress for too long,
/// a group leader asks for a new path and everyone else gives up.
/// </summary>
public sealed class StuckDetector(IPathfinder pathfinder)
{
    public void Update(Unit unit, float distanceToWaypoint, float dt)
    {
        float progressRate = (unit.LastDistToTarget - distanceToWaypoint) / dt;
        unit.LastDistToTarget = distanceToWaypoint;

        if (progressRate >= GameConfig.StuckProgressThreshold)
        {
            unit.StuckTimer = 0f;
            return;
        }

        unit.StuckTimer += dt;
        if (unit.StuckTimer < GameConfig.StuckTimeThreshold)
            return;

        if (unit.IsGroupLeader && unit.Path != null)
        {
            unit.FollowPath(pathfinder.FindPath(unit.Pos, unit.Target));
            unit.StuckTimer = 0f;
        }
        else
        {
            unit.AbandonMove();
        }
    }
}
