using RtsPathing.Geometry;
using RtsPathing.Pathfinding;

namespace RtsPathing.Tests.Pathfinding;

public class AStarPathfinderTests
{
    private readonly PathfindingGrid _grid = TestHelpers.SmallGrid(); // -500..500, 50-unit cells
    private readonly AStarPathfinder _pathfinder;

    public AStarPathfinderTests()
    {
        _pathfinder = new AStarPathfinder(_grid);
    }

    [Fact]
    public void OpenGrid_ReturnsStraightTwoPointPath()
    {
        var start = new Vector2(-400, -400);
        var goal = new Vector2(400, 300);

        var path = _pathfinder.FindPath(start, goal);

        Assert.Equal([start, goal], path);
    }

    [Fact]
    public void SameCell_ReturnsDirectPathEndingAtGoal()
    {
        var path = _pathfinder.FindPath(new Vector2(10, 10), new Vector2(20, 20));
        Assert.Equal([new Vector2(10, 10), new Vector2(20, 20)], path);
    }

    [Fact]
    public void WallInTheWay_PathGoesAroundIt()
    {
        // Vertical wall at x=0 from y=-400 to y=400; the gap is at the top and bottom edges.
        _pathfinder.UpdateObstacles([new Segment(new Vector2(0, -400), new Vector2(0, 400))]);
        var start = new Vector2(-300, 0);
        var goal = new Vector2(300, 0);

        var path = _pathfinder.FindPath(start, goal)!;

        Assert.True(path.Count > 2, "Path should have intermediate waypoints");
        Assert.Equal(start, path[0]);
        Assert.Equal(goal, path[^1]);
        AssertSegmentsAvoidBlockedCells(path);
    }

    [Fact]
    public void StartInsideClosedRoom_PathStaysInsideAndEndsAtTheGoal()
    {
        _pathfinder.UpdateObstacles(
        [
            new Segment(new Vector2(-400, -400), new Vector2(-50, -400)),
            new Segment(new Vector2(-50, -400), new Vector2(-50, -50)),
            new Segment(new Vector2(-50, -50), new Vector2(-400, -50)),
            new Segment(new Vector2(-400, -50), new Vector2(-400, -400)),
        ]);
        var start = new Vector2(-225, -225);
        var goal = new Vector2(400, 400);

        var path = _pathfinder.FindPath(start, goal)!;

        Assert.Equal(start, path[0]);
        Assert.Equal(goal, path[^1]);
        Assert.All(path.SkipLast(1), p => Assert.True(p.X < -50 && p.Y < -50, $"{p} left the room"));
    }

    [Fact]
    public void GoalUnreachable_PathLeadsAroundWallsToClosestReachablePoint()
    {
        _pathfinder.UpdateObstacles(
        [
            // Closed box around the goal.
            new Segment(new Vector2(150, 150), new Vector2(400, 150)),
            new Segment(new Vector2(400, 150), new Vector2(400, 400)),
            new Segment(new Vector2(400, 400), new Vector2(150, 400)),
            new Segment(new Vector2(150, 400), new Vector2(150, 150)),
            // Wall between the start and the box, open at the top.
            new Segment(new Vector2(0, -500), new Vector2(0, 100)),
        ]);
        var start = new Vector2(-300, -300);
        var goal = new Vector2(275, 275);

        var path = _pathfinder.FindPath(start, goal)!;

        Assert.True(path.Count > 2, "Expected a route around the wall, not the direct fallback");
        Assert.Equal(start, path[0]);
        Assert.Equal(goal, path[^1]);
        Assert.True(Vector2.Distance(path[^2], goal) < 250f, $"Route should end next to the box, ended at {path[^2]}");
        var smoother = new PathSmoother(_grid);
        for (int i = 0; i < path.Count - 2; i++)
            Assert.True(smoother.HasLineOfSight(path[i], path[i + 1]), $"Leg {i} crosses a wall");
    }

    [Fact]
    public void GoalOnBlockedCell_WithWalkableNeighbour_StillFindsRealPath()
    {
        // A wall forces a detour, and the goal cell itself is blocked: the search snaps
        // the goal to a neighbour instead of falling back to a direct path.
        _pathfinder.UpdateObstacles([new Segment(new Vector2(0, -400), new Vector2(0, 400))]);
        var goalCell = new GridCell(16, 10);
        _grid.SetWalkable(goalCell, false);
        var start = new Vector2(-300, 0);
        var goal = _grid.GridToWorld(goalCell);

        var path = _pathfinder.FindPath(start, goal)!;

        Assert.True(path.Count > 2, "Expected a detour, not the direct fallback");
        Assert.Equal(start, path[0]);
        Assert.Equal(goal, path[^1]); // endpoints are always the requested positions
    }

    [Fact]
    public void GoalOnAnObstacleLine_StillFindsPathAroundWallsInBetween()
    {
        // Obstacles are blocked as 3-cell-wide bands, so a goal right on a wall sits in the
        // middle of a band: its direct neighbours are blocked too.
        _pathfinder.UpdateObstacles(
        [
            new Segment(new Vector2(0, -400), new Vector2(0, 400)),   // wall between start and goal
            new Segment(new Vector2(275, -200), new Vector2(275, 200)), // wall the goal is on
        ]);
        var start = new Vector2(-300, 0);
        var goal = new Vector2(275, 0);

        var path = _pathfinder.FindPath(start, goal)!;

        Assert.True(path.Count > 2, "Expected a detour around the wall, not the direct fallback");
        Assert.Equal(goal, path[^1]);
    }

    [Fact]
    public void StartInsideWallBand_IsMovedOutOnItsOwnSideOfTheWall()
    {
        // Unit stands 15 units above a long wall, inside its blocked band.
        _pathfinder.UpdateObstacles([new Segment(new Vector2(-400, 0), new Vector2(400, 0))]);
        var start = new Vector2(0, 15);
        var goal = new Vector2(0, 300);

        var path = _pathfinder.FindPath(start, goal)!;

        Assert.All(path, p => Assert.True(p.Y >= 0, $"Path crosses to the other side of the wall at {p}"));
    }

    [Fact]
    public void StartDeepInsideBlockedArea_ReturnsDirectPath()
    {
        _grid.MarkRectangleAsBlocked(new Vector2(-450, -450), new Vector2(-50, -50)); // cells 1..9
        var start = new Vector2(-225, -225);                                            // cell 5
        var goal = new Vector2(300, 300);

        Assert.Equal([start, goal], _pathfinder.FindPath(start, goal));
    }

    private static readonly Segment[] ClosedRoom =
    [
        new(new Vector2(-400, -400), new Vector2(-50, -400)),
        new(new Vector2(-50, -400), new Vector2(-50, -50)),
        new(new Vector2(-50, -50), new Vector2(-400, -50)),
        new(new Vector2(-400, -50), new Vector2(-400, -400)),
    ];

    [Fact]
    public void CanReach_OpenGround()
    {
        Assert.True(_pathfinder.CanReach(new Vector2(300, 300), new Vector2(-300, 200), clearance: 10));
    }

    [Fact]
    public void CanReach_FalseIntoAClosedRoom()
    {
        _pathfinder.UpdateObstacles(ClosedRoom);
        Assert.False(_pathfinder.CanReach(new Vector2(300, 300), new Vector2(-225, -225), clearance: 10));
    }

    [Fact]
    public void CanReach_FalseTooCloseToAWall_TrueAtAUnitsDistanceFromIt()
    {
        _pathfinder.UpdateObstacles([new Segment(new Vector2(0, -400), new Vector2(0, 400))]);

        Assert.False(_pathfinder.CanReach(new Vector2(300, 0), new Vector2(5, 100), clearance: 10));
        Assert.True(_pathfinder.CanReach(new Vector2(300, 0), new Vector2(15, 100), clearance: 10));
    }

    [Fact]
    public void ClosestReachablePoint_IsTheTargetWhenReachable()
    {
        Assert.Equal(new Vector2(-300, 200), _pathfinder.ClosestReachablePoint(new Vector2(300, 300), new Vector2(-300, 200)));
    }

    [Fact]
    public void ClosestReachablePoint_InsideAClosedRoom_IsJustOutsideIt()
    {
        _pathfinder.UpdateObstacles(ClosedRoom);

        var point = _pathfinder.ClosestReachablePoint(new Vector2(300, 300), new Vector2(-100, -225));

        // Walls block a 3-cell band in the grid, so the first walkable cell centre outside the
        // east wall (x = -50) is at x = 75, straight out from the target.
        Assert.True(_pathfinder.CanReach(new Vector2(300, 300), point, clearance: 0), $"{point} is not reachable");
        Assert.Equal(new Vector2(75, -225), point);
    }

    [Fact]
    public void UpdateObstacles_ClearsPreviousObstacles()
    {
        var wall = new Segment(new Vector2(0, -400), new Vector2(0, 400));
        _pathfinder.UpdateObstacles([wall]);
        _pathfinder.UpdateObstacles([]);

        var path = _pathfinder.FindPath(new Vector2(-300, 0), new Vector2(300, 0));

        Assert.Equal(2, path!.Count);
    }

    private void AssertSegmentsAvoidBlockedCells(List<Vector2> path)
    {
        var smoother = new PathSmoother(_grid);
        // Inner waypoints are cell centres, so every leg between them must have line of sight.
        for (int i = 1; i < path.Count - 2; i++)
            Assert.True(smoother.HasLineOfSight(path[i], path[i + 1]), $"Leg {i} crosses a blocked cell");
    }
}

public class PathSmootherTests
{
    private readonly PathfindingGrid _grid = TestHelpers.SmallGrid();

    [Fact]
    public void Smooth_RemovesCollinearWaypoints_OnOpenGrid()
    {
        var smoother = new PathSmoother(_grid);
        var path = Enumerable.Range(0, 6).Select(i => new Vector2(-250 + i * 50, 0)).ToList();

        var smoothed = smoother.Smooth(path);

        Assert.Equal([path[0], path[^1]], smoothed);
    }

    [Fact]
    public void Smooth_KeepsCornerAroundObstacle()
    {
        _grid.SetWalkable(_grid.WorldToGrid(new Vector2(25, 25)), false);
        var smoother = new PathSmoother(_grid);
        var path = new List<Vector2> { new(-75, 25), new(-25, 75), new(25, 75), new(75, 75), new(75, 25) };

        var smoothed = smoother.Smooth(path);

        Assert.Equal(path[0], smoothed[0]);
        Assert.Equal(path[^1], smoothed[^1]);
        Assert.True(smoothed.Count >= 3, "A corner waypoint must remain");
    }

    [Fact]
    public void HasLineOfSight_FalseThroughBlockedCell()
    {
        _grid.SetWalkable(new GridCell(10, 10), false);
        var smoother = new PathSmoother(_grid);

        Assert.False(smoother.HasLineOfSight(new Vector2(-100, 25), new Vector2(100, 25)));
        Assert.True(smoother.HasLineOfSight(new Vector2(-100, 125), new Vector2(100, 125)));
    }
}
