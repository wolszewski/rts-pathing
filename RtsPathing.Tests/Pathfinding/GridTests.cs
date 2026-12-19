using RtsPathing.Pathfinding;

namespace RtsPathing.Tests.Pathfinding;

public class GridLineTests
{
    [Fact]
    public void Cells_IncludesBothEndpoints()
    {
        var cells = GridLine.Cells(new GridCell(0, 0), new GridCell(3, 0)).ToList();
        Assert.Equal([new(0, 0), new(1, 0), new(2, 0), new(3, 0)], cells);
    }

    [Fact]
    public void Cells_Diagonal_StepsOnBothAxes()
    {
        var cells = GridLine.Cells(new GridCell(2, 2), new GridCell(0, 0)).ToList();
        Assert.Equal([new(2, 2), new(1, 1), new(0, 0)], cells);
    }

    [Fact]
    public void Cells_SinglePoint()
    {
        Assert.Equal([new GridCell(4, 4)], GridLine.Cells(new GridCell(4, 4), new GridCell(4, 4)));
    }

    [Fact]
    public void Cells_ConsecutiveCellsAreAdjacent()
    {
        var cells = GridLine.Cells(new GridCell(0, 0), new GridCell(7, -3)).ToList();
        for (int i = 1; i < cells.Count; i++)
        {
            Assert.InRange(Math.Abs(cells[i].X - cells[i - 1].X), 0, 1);
            Assert.InRange(Math.Abs(cells[i].Y - cells[i - 1].Y), 0, 1);
        }
    }
}

public class PathfindingGridTests
{
    private readonly PathfindingGrid _grid = TestHelpers.SmallGrid(); // -500..500, 50-unit cells

    [Fact]
    public void WorldToGrid_MapsWorldMinToCellZero()
    {
        Assert.Equal(new GridCell(0, 0), _grid.WorldToGrid(new Vector2(-500, -500)));
        Assert.Equal(new GridCell(10, 10), _grid.WorldToGrid(Vector2.Zero));
        Assert.Equal(new GridCell(19, 19), _grid.WorldToGrid(new Vector2(499, 499)));
    }

    [Fact]
    public void GridToWorld_ReturnsCellCentre_ThatMapsBackToSameCell()
    {
        var cell = new GridCell(3, 7);
        var world = _grid.GridToWorld(cell);
        Assert.Equal(new Vector2(-325, -125), world);
        Assert.Equal(cell, _grid.WorldToGrid(world));
    }

    [Fact]
    public void IsWalkable_FalseOutsideGrid()
    {
        Assert.True(_grid.IsWalkable(new GridCell(0, 0)));
        Assert.False(_grid.IsWalkable(new GridCell(-1, 0)));
        Assert.False(_grid.IsWalkable(new GridCell(0, 20)));
    }

    [Fact]
    public void SetWalkable_OutsideGrid_IsIgnored()
    {
        _grid.SetWalkable(new GridCell(100, 100), false); // must not throw
    }

    [Fact]
    public void MarkLineAsBlocked_BlocksLinePlusThickness()
    {
        // Horizontal line through row 10, from column 5 to 8.
        _grid.MarkLineAsBlocked(_grid.GridToWorld(new GridCell(5, 10)), _grid.GridToWorld(new GridCell(8, 10)), thickness: 1);

        for (int x = 4; x <= 9; x++)
        for (int y = 9; y <= 11; y++)
            Assert.False(_grid.IsWalkable(new GridCell(x, y)), $"({x},{y}) should be blocked");

        Assert.True(_grid.IsWalkable(new GridCell(3, 10)));
        Assert.True(_grid.IsWalkable(new GridCell(10, 10)));
        Assert.True(_grid.IsWalkable(new GridCell(6, 12)));
    }

    [Fact]
    public void MarkCircleAsBlocked_BlocksCellsWithinRadius()
    {
        _grid.MarkCircleAsBlocked(Vector2.Zero, 100); // 2 cells
        Assert.False(_grid.IsWalkable(new GridCell(10, 10)));
        Assert.False(_grid.IsWalkable(new GridCell(12, 10)));
        Assert.True(_grid.IsWalkable(new GridCell(12, 12))); // corner is outside the circle
    }

    [Fact]
    public void MarkRectangleAsBlocked_And_ClearAllBlocked()
    {
        _grid.MarkRectangleAsBlocked(new Vector2(-50, -50), new Vector2(49, 49));
        Assert.False(_grid.IsWalkable(new GridCell(9, 9)));
        Assert.False(_grid.IsWalkable(new GridCell(10, 10)));
        Assert.True(_grid.IsWalkable(new GridCell(11, 11)));

        _grid.ClearAllBlocked();
        Assert.True(_grid.IsWalkable(new GridCell(10, 10)));
    }
}
