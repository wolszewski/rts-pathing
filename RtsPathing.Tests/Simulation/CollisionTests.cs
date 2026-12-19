using RtsPathing.Geometry;
using RtsPathing.Simulation;
using RtsPathing.Units;

namespace RtsPathing.Tests.Simulation;

public class UnitCollisionResolverTests
{
    [Fact]
    public void NotOverlapping_NothingChanges()
    {
        var a = new Unit(new Vector2(0, 0), 5);
        var b = new Unit(new Vector2(11, 0), 5);

        UnitCollisionResolver.ResolvePair(a, b);

        Assert.Equal(new Vector2(0, 0), a.Pos);
        Assert.Equal(new Vector2(11, 0), b.Pos);
    }

    [Fact]
    public void BothStationary_SeparateEvenly()
    {
        var a = new Unit(new Vector2(0, 0), 5);
        var b = new Unit(new Vector2(6, 0), 5);

        UnitCollisionResolver.ResolvePair(a, b);

        TestHelpers.AssertClose(new Vector2(-2, 0), a.Pos);
        TestHelpers.AssertClose(new Vector2(8, 0), b.Pos);
    }

    [Fact]
    public void ExactlyOnTopOfEachOther_SeparatesAlongX()
    {
        var a = new Unit(new Vector2(3, 3), 5);
        var b = new Unit(new Vector2(3, 3), 5);

        UnitCollisionResolver.ResolvePair(a, b);

        TestHelpers.AssertClose(new Vector2(-2, 3), a.Pos);
        TestHelpers.AssertClose(new Vector2(8, 3), b.Pos);
    }

    [Fact]
    public void MovingUnit_ShovesStationaryUnitOutOfTheWay()
    {
        var mover = TestHelpers.MovingUnit(new Vector2(0, 0), new Vector2(100, 0), groupId: 1);
        mover.Vel = new Vector2(50, 0);
        var idle = new Unit(new Vector2(6, 0), 5);

        UnitCollisionResolver.ResolvePair(idle, mover); // order must not matter

        Assert.Equal(new Vector2(0, 0), mover.Pos); // MovingUnitPushRatio = 1: mover keeps going
        TestHelpers.AssertClose(new Vector2(10, 0), idle.Pos);
    }

    [Fact]
    public void ShovedByOtherGroup_StartsPushRecovery()
    {
        var mover = TestHelpers.MovingUnit(new Vector2(0, 0), new Vector2(100, 0), groupId: 1);
        mover.Vel = new Vector2(50, 0);
        var idle = new Unit(new Vector2(6, 0), 5);

        UnitCollisionResolver.ResolvePair(mover, idle);

        Assert.True(idle.WasPushed);
        Assert.True(idle.IsRecoveringFromPush);
        Assert.Equal(4f, idle.TotalPushDistance, 3);
    }

    [Fact]
    public void ShovedByGroupMate_ResumesMoveToOwnSlot()
    {
        var mover = TestHelpers.MovingUnit(new Vector2(0, 0), new Vector2(100, 0), groupId: 7);
        mover.Vel = new Vector2(50, 0);
        var idle = new Unit(new Vector2(2, 0), 5);
        idle.AssignMoveOrder(new Vector2(2, 0), groupId: 7);
        idle.CompleteMove(); // arrived at its slot

        UnitCollisionResolver.ResolvePair(mover, idle);

        Assert.True(idle.HasTarget, "Displaced group mate should walk back to its slot");
        Assert.False(idle.WasPushed);
    }
}

public class ObstacleCollisionResolverTests
{
    private static readonly Segment Wall = new(new Vector2(-100, 0), new Vector2(100, 0));

    [Fact]
    public void UnitInsideWall_IsPushedOutToItsRadius()
    {
        var unit = new Unit(new Vector2(10, 2), 5);

        new ObstacleCollisionResolver(new ObstacleIndex([Wall])).Resolve(unit);

        TestHelpers.AssertClose(new Vector2(10, 5), unit.Pos);
    }

    [Fact]
    public void VelocityIntoWall_BecomesSlideAlongIt()
    {
        var unit = new Unit(new Vector2(10, 2), 5) { Vel = new Vector2(30, -40) };

        new ObstacleCollisionResolver(new ObstacleIndex([Wall])).Resolve(unit);

        TestHelpers.AssertClose(new Vector2(30 * 0.9f, 40 * GameConfig.ObstacleBounceReduction), unit.Vel);
    }

    [Fact]
    public void VelocityAwayFromWall_IsKept()
    {
        var unit = new Unit(new Vector2(10, 2), 5) { Vel = new Vector2(0, 40) };

        new ObstacleCollisionResolver(new ObstacleIndex([Wall])).Resolve(unit);

        Assert.Equal(new Vector2(0, 40), unit.Vel);
    }

    [Fact]
    public void UnitClearOfWall_IsUntouched()
    {
        var unit = new Unit(new Vector2(10, 20), 5) { Vel = new Vector2(0, -40) };

        new ObstacleCollisionResolver(new ObstacleIndex([Wall])).Resolve(unit);

        Assert.Equal(new Vector2(10, 20), unit.Pos);
        Assert.Equal(new Vector2(0, -40), unit.Vel);
    }
}

public class AvoidanceForcesTests
{
    [Fact]
    public void FromUnits_PushesAwayFromStationaryNeighbour()
    {
        var unit = new Unit(Vector2.Zero, 5);
        var neighbour = new Unit(new Vector2(10, 0), 5);

        var force = new AvoidanceForces(new UnitSpatialIndex([unit, neighbour]), new ObstacleIndex([])).FromUnits(unit, arrivalFactor: 0f);

        Assert.True(force.X < 0);
        Assert.Equal(0f, force.Y, 5);
    }

    [Fact]
    public void FromUnits_IgnoresMovingNeighbours()
    {
        var unit = new Unit(Vector2.Zero, 5);
        var neighbour = new Unit(new Vector2(10, 0), 5) { Vel = new Vector2(50, 0) };

        Assert.Equal(Vector2.Zero, new AvoidanceForces(new UnitSpatialIndex([unit, neighbour]), new ObstacleIndex([])).FromUnits(unit, 0f));
    }

    [Fact]
    public void FromObstacles_OnlyWhenHeadingTowardsWall()
    {
        var wall = new Segment(new Vector2(-100, 20), new Vector2(100, 20));
        var avoidance = new AvoidanceForces(new UnitSpatialIndex([]), new ObstacleIndex([wall]));

        var towards = new Unit(Vector2.Zero, 5) { Vel = new Vector2(0, 50) };
        var away = new Unit(Vector2.Zero, 5) { Vel = new Vector2(0, -50) };

        Assert.True(avoidance.FromObstacles(towards).Y < 0);
        Assert.Equal(Vector2.Zero, avoidance.FromObstacles(away));
    }
}

public class UnitCollisionResolverAllTests
{
    private static Unit[] Crowd(int seed)
    {
        // Dense enough that most units overlap several others, with a few far-away stragglers.
        var rng = new Random(seed);
        var units = new Unit[300];
        for (int i = 0; i < units.Length; i++)
        {
            float spread = i % 25 == 0 ? 3000f : 150f;
            var pos = new Vector2((float)(rng.NextDouble() * 2 - 1) * spread, (float)(rng.NextDouble() * 2 - 1) * spread);
            units[i] = new Unit(pos, 4f + (float)rng.NextDouble() * 10f);
            if (i % 3 == 0)
                units[i].AssignMoveOrder(Vector2.Zero, groupId: 1 + i % 2);
            if (i % 2 == 0)
                units[i].Vel = new Vector2(50, 0);
        }
        return units;
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void ResolveAll_GivesExactlyTheSameResultAsCheckingEveryPair(int seed)
    {
        var expected = Crowd(seed);
        var actual = Crowd(seed);
        var resolver = new UnitCollisionResolver(new UnitSpatialIndex(actual));

        for (int pass = 0; pass < 5; pass++)
        {
            for (int i = 0; i < expected.Length; i++)
                for (int j = i + 1; j < expected.Length; j++)
                    UnitCollisionResolver.ResolvePair(expected[i], expected[j]);

            resolver.ResolveAll();
        }

        for (int i = 0; i < expected.Length; i++)
        {
            Assert.Equal(expected[i].Pos, actual[i].Pos);
            Assert.Equal(expected[i].WasPushed, actual[i].WasPushed);
            Assert.Equal(expected[i].TotalPushDistance, actual[i].TotalPushDistance);
            Assert.Equal(expected[i].HasTarget, actual[i].HasTarget);
        }
    }
}

public class WorldWallTests
{
    private static readonly Segment Wall = new(new Vector2(0, -100), new Vector2(0, 100));

    [Fact]
    public void IdleUnitShovedTowardsAWall_DoesNotEndTheTickInsideIt()
    {
        var idle = new Unit(new Vector2(6, 0), 5);                                    // 1 unit clear of the wall
        var mover = TestHelpers.MovingUnit(new Vector2(14, 0), new Vector2(-200, 0)); // heading through it

        var world = TestHelpers.CreateWorld([idle, mover], [Wall]);
        world.Step(TestHelpers.Dt);

        float distance = Vector2.Distance(idle.Pos, Wall.ClosestPointTo(idle.Pos));
        Assert.True(distance >= idle.Radius - 1e-3f, $"Idle unit is {idle.Radius - distance:0.00} inside the wall");
    }
}
