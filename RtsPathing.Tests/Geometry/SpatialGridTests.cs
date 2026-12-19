using System.Numerics;
using RtsPathing.Geometry;

namespace RtsPathing.Tests.Geometry;

public class SpatialGridTests
{
    private static readonly WorldRect Bounds = new(-500, -500, 500, 500);

    private static List<int> Query(SpatialGrid grid, Vector2 center, float radius)
    {
        var results = new List<int>();
        grid.Query(center, radius, results);
        return results;
    }

    [Fact]
    public void Query_FindsPointsInRange_AndSkipsFarCells()
    {
        var grid = new SpatialGrid(Bounds, cellSize: 50);
        grid.Add(0, new Vector2(10, 10));
        grid.Add(1, new Vector2(60, 10));     // neighbouring cell, within range
        grid.Add(2, new Vector2(400, 400));   // far away

        var found = Query(grid, new Vector2(20, 10), radius: 45);

        Assert.Equal([0, 1], found);
    }

    [Fact]
    public void Query_ReturnsIdsInAscendingOrder()
    {
        var grid = new SpatialGrid(Bounds, cellSize: 50);
        grid.Add(7, new Vector2(80, 0));
        grid.Add(3, new Vector2(-30, 0));
        grid.Add(5, new Vector2(20, 0));

        Assert.Equal([3, 5, 7], Query(grid, Vector2.Zero, 100));
    }

    [Fact]
    public void Move_UpdatesWhichCellAPointIsFoundIn()
    {
        var grid = new SpatialGrid(Bounds, cellSize: 50);
        grid.Add(0, new Vector2(-400, -400));

        grid.Move(0, new Vector2(300, 300));

        Assert.Empty(Query(grid, new Vector2(-400, -400), 30));
        Assert.Equal([0], Query(grid, new Vector2(300, 300), 30));
    }

    [Fact]
    public void BoxSpanningManyCells_IsFoundFromAnyOfThem_AndListedOnce()
    {
        var grid = new SpatialGrid(Bounds, cellSize: 50);
        grid.Add(4, new Vector2(-300, 0), new Vector2(300, 0)); // a long wall

        Assert.Equal([4], Query(grid, new Vector2(-280, 20), 30));
        Assert.Equal([4], Query(grid, new Vector2(280, -20), 30));
        Assert.Equal([4], Query(grid, Vector2.Zero, 200)); // touches many of its cells, still listed once
        Assert.Empty(Query(grid, new Vector2(0, 200), 30));
    }

    [Fact]
    public void ItemsOutsideTheBounds_AreStillFound()
    {
        var grid = new SpatialGrid(Bounds, cellSize: 50);
        grid.Add(0, new Vector2(900, 0));

        Assert.Equal([0], Query(grid, new Vector2(880, 0), 30));
    }
}
