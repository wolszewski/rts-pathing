using RtsPathing.Geometry;
using RtsPathing.Pathfinding;
using RtsPathing.Units;

namespace RtsPathing.Simulation;

/// <summary>
/// The simulated game state: units and obstacles, advanced one fixed tick at a time.
/// Knows nothing about rendering or input.
/// </summary>
public sealed class World
{
    private readonly Unit[] _units;
    private readonly MoveToTargetBehavior _moveToTarget;
    private readonly PushRecoveryBehavior _pushRecovery;
    private readonly ObstacleCollisionResolver _obstacleCollisions;
    private readonly UnitCollisionResolver _unitCollisions;
    private readonly UnitSpatialIndex _unitIndex;
    private readonly WorldRect _bounds;

    public World(IEnumerable<Unit> units, IEnumerable<Segment> obstacles, IPathfinder pathfinder, WorldRect bounds)
    {
        _units = units.ToArray();
        Obstacles = obstacles.ToArray();
        Pathfinder = pathfinder;
        _bounds = bounds;

        _unitIndex = new UnitSpatialIndex(_units, bounds);
        var obstacleIndex = new ObstacleIndex(Obstacles, bounds);

        var arrival = new ArrivalRules(_unitIndex);
        var avoidance = new AvoidanceForces(_unitIndex, obstacleIndex);
        _moveToTarget = new MoveToTargetBehavior(arrival, new StuckDetector(pathfinder), avoidance);
        _pushRecovery = new PushRecoveryBehavior(arrival);
        _obstacleCollisions = new ObstacleCollisionResolver(obstacleIndex);
        _unitCollisions = new UnitCollisionResolver(_unitIndex);
    }

    public IReadOnlyList<Unit> Units => _units;
    public IReadOnlyList<Segment> Obstacles { get; }
    public IPathfinder Pathfinder { get; }
    public long TickCount { get; private set; }

    public void Step(float dt)
    {
        _unitIndex.RefreshAll();
        for (int i = 0; i < _units.Length; i++)
        {
            MoveUnit(_units[i], dt);
            _unitIndex.Refresh(i);
        }

        _unitCollisions.ResolveAll();

        // Shoving can push a unit into a wall; walls win.
        for (int i = 0; i < _units.Length; i++)
        {
            _obstacleCollisions.PushOut(_units[i]);
            _unitIndex.Refresh(i);
        }
        TickCount++;
    }

    private void MoveUnit(Unit unit, float dt)
    {
        if (unit.IsRecoveringFromPush)
            _pushRecovery.Update(unit, dt);
        else if (unit.HasTarget)
            _moveToTarget.Update(unit, dt);
        else
            unit.Idle();

        unit.Pos += unit.Vel * dt;
        _obstacleCollisions.Resolve(unit);
        KeepInsideBounds(unit);
    }

    /// <summary>Clamps the unit to the world, stopping it along the axis it crossed and cancelling its order.</summary>
    private void KeepInsideBounds(Unit unit)
    {
        var pos = unit.Pos;
        var vel = unit.Vel;
        bool outX = pos.X < _bounds.MinX || pos.X > _bounds.MaxX;
        bool outY = pos.Y < _bounds.MinY || pos.Y > _bounds.MaxY;
        if (!outX && !outY)
            return;

        if (outX)
        {
            vel.X = 0;
            pos.X = Math.Clamp(pos.X, _bounds.MinX, _bounds.MaxX);
        }
        if (outY)
        {
            vel.Y = 0;
            pos.Y = Math.Clamp(pos.Y, _bounds.MinY, _bounds.MaxY);
        }

        unit.Pos = pos;
        unit.Vel = vel;
        unit.CancelMove();
    }
}
