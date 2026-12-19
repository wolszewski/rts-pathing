using RtsPathing.Commands;
using RtsPathing.Formations;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Tests.Commands;

public class FollowerPathAdapterTests
{
    [Fact]
    public void ShortLeaderPath_GivesDirectPath()
    {
        var path = FollowerPathAdapter.Adapt(new Vector2(1, 1), new Vector2(9, 9), [Vector2.Zero, new Vector2(10, 10)]);
        Assert.Equal([new Vector2(1, 1), new Vector2(9, 9)], path);
    }

    [Fact]
    public void NullLeaderPath_GivesDirectPath()
    {
        Assert.Equal(2, FollowerPathAdapter.Adapt(Vector2.Zero, Vector2.One, null).Count);
    }

    [Fact]
    public void ShiftsLeaderWaypoints_BlendingStartAndGoalOffsets()
    {
        List<Vector2> leader = [new(0, 0), new(50, 0), new(100, 0)];
        var start = new Vector2(0, 10);  // offset (0, 10)
        var goal = new Vector2(100, 30); // offset (0, 30)

        var path = FollowerPathAdapter.Adapt(start, goal, leader);

        Assert.Equal([start, new Vector2(50, 20), goal], path);
    }
}

public class UnitSelectorTests
{
    private readonly Unit[] _units =
    [
        new(new Vector2(0, 0), 10),
        new(new Vector2(8, 0), 10),
        new(new Vector2(100, 100), 5),
    ];

    [Fact]
    public void SelectAt_PicksClosestUnitUnderCursor_AndDeselectsOthers()
    {
        _units[2].Selected = true;

        UnitSelector.SelectAt(_units, new Vector2(6, 0));

        Assert.Equal([false, true, false], _units.Select(u => u.Selected));
    }

    [Fact]
    public void SelectAt_EmptyGround_KeepsSelection()
    {
        _units[2].Selected = true;

        UnitSelector.SelectAt(_units, new Vector2(-500, -500));

        Assert.Equal([false, false, true], _units.Select(u => u.Selected));
    }

    [Fact]
    public void SelectInside_SelectsExactlyUnitsInRect()
    {
        _units[0].Selected = true;

        UnitSelector.SelectInside(_units, new WorldRect(5, -5, 200, 200));

        Assert.Equal([false, true, true], _units.Select(u => u.Selected));
        Assert.Equal([_units[1], _units[2]], UnitSelector.Selected(_units));
    }
}

public class GroupMoveCommandTests
{
    private static GroupMoveCommand CreateCommand(FakePathfinder pathfinder) =>
        new(pathfinder, new CircularFormation(20f), new FormationAssigner());

    [Fact]
    public void EmptySelection_DoesNothing()
    {
        var pathfinder = new FakePathfinder();
        CreateCommand(pathfinder).Execute([], Vector2.Zero);
        Assert.Empty(pathfinder.Calls);
    }

    [Fact]
    public void UnitClosestToDestination_BecomesLeader_AndIsTheOnlyOneToPathfind()
    {
        var far = new Unit(new Vector2(-100, 0), 5);
        var near = new Unit(new Vector2(-50, 0), 5);
        var pathfinder = new FakePathfinder();

        CreateCommand(pathfinder).Execute([far, near], new Vector2(500, 0));

        Assert.True(near.IsGroupLeader);
        Assert.False(far.IsGroupLeader);
        Assert.Single(pathfinder.Calls);
        Assert.Equal(near.Pos, pathfinder.Calls[0].Start);
    }

    [Fact]
    public void GroupTogether_FollowersReuseLeaderRoute()
    {
        var leader = new Unit(new Vector2(0, 0), 5);
        var follower = new Unit(new Vector2(-30, 0), 5);
        var pathfinder = new FakePathfinder((s, g) => [s, new Vector2(200, 200), g]);

        CreateCommand(pathfinder).Execute([leader, follower], new Vector2(400, 0));

        Assert.Single(pathfinder.Calls);
        Assert.Equal(3, follower.Path!.Count);
        Assert.Equal(follower.Pos, follower.Path[0]);
        Assert.Equal(follower.Target, follower.Path[^1]);
        Assert.Equal(new Vector2(200, 200), leader.Path![1]);
    }

    [Fact]
    public void GroupSplitAcrossObstacle_FollowersGetOwnPaths()
    {
        // Leader is next to its first waypoint; both followers are far away from it, and from each other.
        var leader = new Unit(new Vector2(390, 0), 5);
        var followers = new[] { new Unit(new Vector2(-400, 0), 5), new Unit(new Vector2(-400, 300), 5) };
        var pathfinder = new FakePathfinder((s, g) => [s, new Vector2(400, 10), new Vector2(450, 50), g]);

        CreateCommand(pathfinder).Execute([leader, .. followers], new Vector2(500, 0));

        Assert.Equal(3, pathfinder.Calls.Count);
    }

    /// <summary>The leader's route starts right next to it; followers far behind get a detour of their own.</summary>
    private static List<Vector2> SplitGroupPaths(Vector2 start, Vector2 goal) =>
        start.X > 0 ? [start, new Vector2(400, 10), goal] : [start, new Vector2(0, -300), goal];

    [Fact]
    public void GroupSplit_FollowersStandingTogether_ShareOneSearch()
    {
        var leader = new Unit(new Vector2(390, 0), 5);
        var first = new Unit(new Vector2(-400, 0), 5);
        var second = new Unit(new Vector2(-400, 40), 5);
        var pathfinder = new FakePathfinder(SplitGroupPaths);

        CreateCommand(pathfinder).Execute([leader, first, second], new Vector2(500, 0));

        Assert.Equal(2, pathfinder.Calls.Count); // leader + one follower
        Assert.Equal(first.Path!.Count, second.Path!.Count);
        Assert.Equal(second.Pos, second.Path[0]);
        Assert.Equal(second.Target, second.Path[^1]);
        TestHelpers.AssertClose(new Vector2(0, -300), second.Path[1], tolerance: 60f); // same detour, shifted
    }

    [Fact]
    public void GroupSplit_FollowersWithAWallBetweenThem_DoNotShare()
    {
        var leader = new Unit(new Vector2(390, 0), 5);
        var first = new Unit(new Vector2(-400, 0), 5);
        var second = new Unit(new Vector2(-400, 40), 5);
        var pathfinder = new FakePathfinder(SplitGroupPaths)
        {
            ClearLine = (a, b) => (a.Y < 20) == (b.Y < 20), // a wall along y = 20
        };

        CreateCommand(pathfinder).Execute([leader, first, second], new Vector2(500, 0));

        Assert.Equal(3, pathfinder.Calls.Count);
    }

    private static Unit[] Row(int count) =>
        Enumerable.Range(0, count).Select(i => new Unit(new Vector2(-500 + i * 30, 0), 5)).ToArray();

    [Fact]
    public void AllSlotsReachable_FormationIsUnchanged()
    {
        var units = Row(12);
        var expected = new CircularFormation(20f).Calculate(new Vector2(300, 0), units.Select(u => u.Radius).ToArray());

        CreateCommand(new FakePathfinder()).Execute(units, new Vector2(300, 0));

        Assert.Equal(expected.OrderBy(p => p.X).ThenBy(p => p.Y), units.Select(u => u.Target).OrderBy(p => p.X).ThenBy(p => p.Y));
    }

    [Fact]
    public void UnreachableSlots_AreReplacedByReachableOnes()
    {
        var units = Row(12);
        var pathfinder = new FakePathfinder { Reachable = p => p.X < 310 }; // a wall just right of the destination

        CreateCommand(pathfinder).Execute(units, new Vector2(300, 0));

        Assert.All(units, u => Assert.True(u.Target.X < 310, $"Slot {u.Target} is unreachable"));
        Assert.Equal(units.Length, units.Select(u => u.Target).Distinct().Count());
    }

    [Fact]
    public void UnreachableDestination_FormationGathersAroundTheClosestReachablePoint()
    {
        var units = Row(5);
        var pathfinder = new FakePathfinder
        {
            Reachable = p => p.X < 200,
            ClosestReachable = _ => new Vector2(150, 0),
        };

        CreateCommand(pathfinder).Execute(units, new Vector2(300, 0));

        var centre = units.Aggregate(Vector2.Zero, (sum, u) => sum + u.Target) / units.Length;
        Assert.True(Vector2.Distance(centre, new Vector2(150, 0)) < 40, $"Formation centred at {centre}");
        Assert.All(units, u => Assert.True(u.Target.X < 200));
    }

    [Fact]
    public void NoLeaderPath_EveryoneMovesDirectly()
    {
        var units = new[] { new Unit(Vector2.Zero, 5), new Unit(new Vector2(30, 0), 5) };
        var pathfinder = new FakePathfinder((_, _) => null);

        CreateCommand(pathfinder).Execute(units, new Vector2(300, 0));

        Assert.All(units, u =>
        {
            Assert.True(u.HasTarget);
            Assert.Null(u.Path);
        });
    }

    [Fact]
    public void IsGroupSplit_FalseForShortPath()
    {
        var leader = new Unit(Vector2.Zero, 5);
        Assert.False(GroupMoveCommand.IsGroupSplit([leader], leader, [Vector2.Zero]));
    }
}
