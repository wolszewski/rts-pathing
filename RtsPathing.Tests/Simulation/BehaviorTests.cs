using RtsPathing.Geometry;
using RtsPathing.Simulation;
using RtsPathing.Units;

namespace RtsPathing.Tests.Simulation;

public class ArrivalRulesTests
{
    [Fact]
    public void AloneUnit_UsesBaseThreshold()
    {
        var unit = new Unit(Vector2.Zero, 5);
        Assert.Equal(GameConfig.ArriveDist, new ArrivalRules(new UnitSpatialIndex([unit])).GetArriveThreshold(unit, 5f));
    }

    [Fact]
    public void CrowdedUnitNearDestination_GetsLargerThreshold()
    {
        var unit = new Unit(Vector2.Zero, 5);
        Unit[] units = [unit, new(new Vector2(12, 0), 5), new(new Vector2(-12, 0), 5)];

        var rules = new ArrivalRules(new UnitSpatialIndex(units));

        Assert.Equal(GameConfig.ArriveDist * 2.5f, rules.GetArriveThreshold(unit, 5f));
        Assert.Equal(GameConfig.ArriveDist, rules.GetArriveThreshold(unit, 20f)); // far away: no crowd bonus
    }
}

public class StuckDetectorTests
{
    [Fact]
    public void MakingProgress_ResetsTimer()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(100, 0));
        unit.StuckTimer = 0.5f;
        unit.LastDistToTarget = 100f;

        new StuckDetector(new FakePathfinder()).Update(unit, 99f, TestHelpers.Dt);

        Assert.Equal(0f, unit.StuckTimer);
        Assert.Equal(99f, unit.LastDistToTarget);
    }

    [Fact]
    public void NoProgressForTooLong_FollowerGivesUp()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(100, 0));
        var detector = new StuckDetector(new FakePathfinder());

        RunWithoutProgress(detector, unit);

        Assert.False(unit.HasTarget);
        Assert.Equal(Vector2.Zero, unit.Vel);
        Assert.Equal(unit.Pos, unit.RestPosition);
    }

    [Fact]
    public void NoProgressForTooLong_LeaderRepaths()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(100, 0));
        unit.IsGroupLeader = true;
        unit.FollowPath([Vector2.Zero, new Vector2(100, 0)]);
        var pathfinder = new FakePathfinder();

        RunWithoutProgress(new StuckDetector(pathfinder), unit);

        Assert.True(unit.HasTarget);
        Assert.Single(pathfinder.Calls);
        Assert.Equal(0, unit.CurrentWaypointIndex);
    }

    private static void RunWithoutProgress(StuckDetector detector, Unit unit)
    {
        int ticks = (int)(GameConfig.StuckTimeThreshold / TestHelpers.Dt) + 2;
        for (int i = 0; i < ticks && unit.HasTarget; i++)
            detector.Update(unit, 100f, TestHelpers.Dt);
    }
}

public class MoveToTargetTests
{
    [Fact]
    public void UnitReachesTargetAndStops()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(200, 100));
        var world = TestHelpers.CreateWorld([unit]);

        TestHelpers.RunFor(world, 4f);

        Assert.False(unit.HasTarget);
        Assert.Equal(Vector2.Zero, unit.Vel);
        Assert.True(Vector2.Distance(unit.Pos, unit.Target) <= GameConfig.ArriveDist);
        Assert.Equal(unit.Pos, unit.RestPosition);
    }

    [Fact]
    public void UnitFollowsWaypointsInOrder()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(0, 200));
        unit.FollowPath([Vector2.Zero, new Vector2(200, 0), new Vector2(200, 200), new Vector2(0, 200)]);
        var world = TestHelpers.CreateWorld([unit]);
        bool passedCorner = false;

        for (int i = 0; i < 2000 && unit.HasTarget; i++)
        {
            world.Step(TestHelpers.Dt);
            passedCorner |= Vector2.Distance(unit.Pos, new Vector2(200, 200)) < 20f;
        }

        Assert.True(passedCorner, "Unit should have gone via the (200, 200) waypoint");
        Assert.False(unit.HasTarget);
    }

    [Fact]
    public void SharpTurn_UnitTurnsOnTheSpotBeforeMoving()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(-200, 0));
        unit.Facing = 0f; // facing directly away from the target
        var world = TestHelpers.CreateWorld([unit]);

        world.Step(TestHelpers.Dt);

        Assert.Equal(Vector2.Zero, unit.Vel);
        Assert.NotEqual(0f, unit.Facing);
    }

    [Fact]
    public void LeavingWorldBounds_CancelsOrder()
    {
        var edge = GameConfig.WorldBounds.MaxX;
        var unit = TestHelpers.MovingUnit(new Vector2(edge - 1, 0), new Vector2(edge + 500, 0));
        var world = TestHelpers.CreateWorld([unit]);

        TestHelpers.RunFor(world, 0.5f);

        Assert.False(unit.HasTarget);
        Assert.True(unit.Pos.X <= edge);
    }
}

public class PushRecoveryTests
{
    [Fact]
    public void PushedUnit_WalksBackToRestPosition()
    {
        var unit = new Unit(Vector2.Zero, 5);
        unit.RegisterPush(1f);
        unit.Pos = new Vector2(30, 0);
        var world = TestHelpers.CreateWorld([unit]);

        TestHelpers.RunFor(world, 2f);

        Assert.False(unit.WasPushed);
        Assert.True(Vector2.Distance(unit.Pos, Vector2.Zero) <= GameConfig.ArriveDist);
    }

    [Fact]
    public void PushedUnit_GivesUpAfterTimeout_AndAcceptsNewSpot()
    {
        var unit = new Unit(Vector2.Zero, 5);
        unit.RegisterPush(1f);
        unit.Pos = new Vector2(30, 0);
        unit.PushRecoveryTimer = 2.999f;
        var behavior = new PushRecoveryBehavior(new ArrivalRules(new UnitSpatialIndex([unit])));

        behavior.Update(unit, 0.01f);

        Assert.False(unit.WasPushed);
        Assert.Equal(new Vector2(30, 0), unit.RestPosition);
    }

    [Fact]
    public void NewPushAfterInterruptedRecovery_GetsFullRecoveryTime()
    {
        var unit = new Unit(Vector2.Zero, 5);
        unit.AssignMoveOrder(Vector2.Zero, groupId: 1);
        unit.CompleteMove();

        // Pushed by another group, recovering for a while...
        unit.RegisterPush(1f);
        unit.PushRecoveryTimer = 2.5f;
        // ...then shoved by a group mate, so it walks back to its slot instead.
        unit.Pos = new Vector2(20, 0);
        unit.ResumeMoveIfDisplaced();
        unit.CompleteMove();

        unit.RegisterPush(1f);

        Assert.True(unit.IsRecoveringFromPush);
        Assert.Equal(0f, unit.PushRecoveryTimer);
    }

    [Fact]
    public void PushesTakenWhileMoving_AreForgottenOnArrival()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(100, 0));
        unit.RegisterPush(GameConfig.PushDistanceThreshold * 0.8f); // nudged while turning on the spot
        unit.CompleteMove();

        unit.RegisterPush(GameConfig.PushDistanceThreshold * 0.4f);

        Assert.False(unit.WasPushed, "A small nudge after arriving must not start push recovery");
    }

    [Fact]
    public void AbandoningMove_ClearsPushState()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(100, 0));
        unit.RegisterPush(5f);

        unit.AbandonMove();

        Assert.False(unit.WasPushed);
        Assert.Equal(0f, unit.TotalPushDistance);
        Assert.Equal(unit.Pos, unit.RestPosition);
    }

    [Fact]
    public void SmallPush_BelowThreshold_DoesNotTriggerRecovery()
    {
        var unit = new Unit(Vector2.Zero, 5);
        unit.RegisterPush(GameConfig.PushDistanceThreshold * 0.5f);
        Assert.False(unit.WasPushed);
    }
}

public class UnitTests
{
    [Theory]
    [InlineData(0f, 1f, 0.1f, 0.1f)]                         // limited by max step
    [InlineData(0f, 0.05f, 0.1f, 0.05f)]                     // snaps when within one step
    [InlineData(3.1f, -3.1f, 0.05f, 3.15f - MathF.PI * 2f)] // takes the short way across ±π
    public void RotateTowards(float facing, float target, float step, float expected)
    {
        var unit = new Unit(Vector2.Zero, 5) { Facing = facing };
        unit.RotateTowards(target, step);
        Assert.Equal(expected, unit.Facing, 4);
    }

    [Fact]
    public void CurrentWaypoint_FallsBackToTargetWithoutPath()
    {
        var unit = TestHelpers.MovingUnit(Vector2.Zero, new Vector2(5, 5));
        Assert.Equal(new Vector2(5, 5), unit.CurrentWaypoint);

        unit.FollowPath([new Vector2(1, 1), new Vector2(5, 5)]);
        Assert.Equal(new Vector2(1, 1), unit.CurrentWaypoint);
        Assert.True(unit.HasWaypointsAfterCurrent);

        unit.AdvanceWaypoint();
        Assert.Equal(new Vector2(5, 5), unit.CurrentWaypoint);
        Assert.False(unit.HasWaypointsAfterCurrent);
    }

    [Fact]
    public void AssignMoveOrder_ClearsPushAndPathState()
    {
        var unit = new Unit(Vector2.Zero, 5);
        unit.RegisterPush(5f);
        unit.FollowPath([Vector2.One]);
        unit.IsGroupLeader = true;

        unit.AssignMoveOrder(new Vector2(30, 40), groupId: 3);

        Assert.True(unit.HasTarget);
        Assert.False(unit.WasPushed);
        Assert.Equal(0f, unit.TotalPushDistance);
        Assert.Null(unit.Path);
        Assert.False(unit.IsGroupLeader);
        Assert.Equal(50f, unit.LastDistToTarget);
    }

    [Fact]
    public void IsMoving_RequiresOrderAndSpeed()
    {
        var unit = new Unit(Vector2.Zero, 5) { Vel = new Vector2(10, 0) };
        Assert.False(unit.IsMoving); // no order: being nudged is not moving

        unit.AssignMoveOrder(Vector2.One * 100, 1);
        Assert.True(unit.IsMoving);

        unit.Vel = Vector2.Zero;
        Assert.False(unit.IsMoving);
    }
}

public class FixedTimestepTests
{
    [Fact]
    public void Advance_ReturnsWholeTicks_AndCarriesRemainder()
    {
        var timestep = new FixedTimestep(0.01f);

        Assert.Equal(0, timestep.Advance(0.005));
        Assert.Equal(1, timestep.Advance(0.006)); // 0.011 accumulated
        Assert.Equal(3, timestep.Advance(0.030)); // 0.001 + 0.030
    }

    [Fact]
    public void Advance_AfterALongStall_RunsAtMostTheCap_AndDropsTheBacklog()
    {
        var timestep = new FixedTimestep(0.01f, maxTicksPerFrame: 5);

        Assert.Equal(5, timestep.Advance(1.0));   // would be 100 ticks
        Assert.Equal(0, timestep.Advance(0.0));   // the rest is not carried over
        Assert.Equal(1, timestep.Advance(0.0101)); // and normal frames work as before
    }

    [Theory]
    [InlineData(40f, 30f, 0.3f, 1f)]
    [InlineData(15f, 30f, 0.3f, 0.5f)]
    [InlineData(3f, 30f, 0.3f, 0.3f)]
    public void Speed_ScaleForDistance(float distance, float radius, float min, float expected)
    {
        Assert.Equal(expected, Speed.ScaleForDistance(distance, radius, min), 5);
    }
}

public class GameSpeedTests
{
    [Fact]
    public void StartsAtOneAndAHalf()
    {
        Assert.Equal(1.5f, new GameSpeed().Multiplier);
    }

    [Fact]
    public void FasterAndSlower_StepThroughTheSpeeds()
    {
        var speed = new GameSpeed();

        speed.Faster();
        Assert.Equal(2f, speed.Multiplier);
        speed.Slower();
        speed.Slower();
        Assert.Equal(1f, speed.Multiplier);
    }

    [Fact]
    public void StopsAtTheSlowestAndFastestSpeed()
    {
        var speed = new GameSpeed();

        for (int i = 0; i < 10; i++) speed.Faster();
        Assert.Equal(3f, speed.Multiplier);

        for (int i = 0; i < 10; i++) speed.Slower();
        Assert.Equal(0.5f, speed.Multiplier);
    }
}
