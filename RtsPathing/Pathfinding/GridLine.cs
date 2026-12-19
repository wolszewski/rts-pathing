namespace RtsPathing.Pathfinding;

public static class GridLine
{
    /// <summary>
    /// Cells crossed by a line from <paramref name="from"/> to <paramref name="to"/>, both included
    /// (Bresenham's algorithm).
    /// </summary>
    public static IEnumerable<GridCell> Cells(GridCell from, GridCell to)
    {
        int x = from.X, y = from.Y;
        int dx = Math.Abs(to.X - x);
        int dy = Math.Abs(to.Y - y);
        int sx = x < to.X ? 1 : -1;
        int sy = y < to.Y ? 1 : -1;
        int err = dx - dy;

        while (true)
        {
            yield return new GridCell(x, y);
            if (x == to.X && y == to.Y)
                yield break;

            int e2 = 2 * err;
            if (e2 > -dy)
            {
                err -= dy;
                x += sx;
            }
            if (e2 < dx)
            {
                err += dx;
                y += sy;
            }
        }
    }
}
