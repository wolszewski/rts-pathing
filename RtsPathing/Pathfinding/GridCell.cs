namespace RtsPathing.Pathfinding;

public readonly record struct GridCell(int X, int Y)
{
    public GridCell Offset(int dx, int dy) => new(X + dx, Y + dy);

    public float DistanceTo(GridCell other)
    {
        int dx = other.X - X;
        int dy = other.Y - Y;
        return MathF.Sqrt(dx * dx + dy * dy);
    }
}
