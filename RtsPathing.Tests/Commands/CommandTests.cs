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
        // Leader is next to its first waypoint; both followers are far away from it.
        var leader = new Unit(new Vector2(390, 0), 5);
        var followers = new[] { new Unit(new Vector2(-400, 0), 5), new Unit(new Vector2(-400, 40), 5) };
        var pathfinder = new FakePathfinder((s, g) => [s, new Vector2(400, 10), new Vector2(450, 50), g]);

        CreateCommand(pathfinder).Execute([leader, .. followers], new Vector2(500, 0));

        Assert.Equal(3, pathfinder.Calls.Count);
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
