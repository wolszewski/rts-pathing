using System.Numerics;
using RtsPathing.Geometry;

namespace RtsPathing.Pathfinding;

/// <summary>
/// 8-directional A* on a <see cref="PathfindingGrid"/>, followed by line-of-sight smoothing.
/// When the goal can't be reached, the path leads to the closest reachable cell and then
/// to the goal, so units get as near as the walls allow. Reachability comes from the grid's
/// regions, so an unreachable goal costs one ordinary search rather than a search of the whole map.
/// </summary>
public class AStarPathfinder : IPathfinder
{
    private const float DiagonalCost = 1.414f;

    /// <summary>
    /// How many cells each obstacle line is grown on every side. With 50-unit cells,
    /// 1 gives a 3-cell (150 unit) wide blocked band: clearance without closing gaps.
    /// </summary>
    private const int ObstacleThickness = 1;

    /// <summary>
    /// How far (in cells) a blocked start or goal may be moved to a walkable cell. Must reach past
    /// <see cref="ObstacleThickness"/>, or a goal right on a wall could never be resolved.
    /// </summary>
    private const int BlockedEndpointSearchRadius = ObstacleThickness + 2;

    private static readonly (int Dx, int Dy)[] NeighborOffsets =
    [
        (1, 0), (-1, 0), (0, 1), (0, -1),   // cardinal
        (1, 1), (1, -1), (-1, 1), (-1, -1), // diagonal
    ];

    private readonly PathfindingGrid _grid;
    private readonly PathSmoother _smoother;
    private Segment[] _obstacles = [];
    private SpatialGrid _obstacleGrid;
    private readonly List<int> _nearbyObstacles = [];

    // Search state, one slot per cell, reused between searches. A slot only counts for the
    // current search if its stamp equals _searchStamp, so nothing has to be cleared between searches.
    private readonly PriorityQueue<GridCell, float> _open = new();
    private readonly float[] _costFromStart;
    private readonly int[] _cameFrom;        // cell index, or NoCell for the start
    private readonly int[] _reachedStamp;    // cost/cameFrom are valid for this search
    private readonly int[] _closedStamp;     // expanded in this search
    private int _searchStamp;

    private const int NoCell = -1;

    public AStarPathfinder(PathfindingGrid grid)
    {
        _grid = grid;
        _smoother = new PathSmoother(grid);
        _obstacleGrid = NewObstacleGrid();

        int cells = grid.Width * grid.Height;
        _costFromStart = new float[cells];
        _cameFrom = new int[cells];
        _reachedStamp = new int[cells];
        _closedStamp = new int[cells];
    }

    public List<Vector2>? FindPath(Vector2 start, Vector2 goal)
    {
        var startCell = _grid.WorldToGrid(start);
        var goalCell = _grid.WorldToGrid(goal);

        if (startCell == goalCell)
            return DirectPath(start, goal);

        if (!TryGetWalkableNear(startCell, start, out startCell))
            return DirectPath(start, goal);

        // A goal that can't be reached (deep inside a wall, or in a closed-off area) is replaced by
        // the closest cell that can, so the search never has to explore everything to find out.
        if (TryGetWalkableNear(goalCell, goal, out var walkableGoal))
            goalCell = walkableGoal;
        var searchGoal = _grid.ClosestConnectedCell(startCell, goalCell);

        var reached = Search(startCell, searchGoal);
        if (reached == startCell)
            return DirectPath(start, goal);

        var path = TraceWorldPath(reached);
        path[0] = start;
        if (reached == goalCell)
            path[^1] = goal;
        else
            path.Add(goal);
        return path;
    }

    public bool HasClearLine(Vector2 from, Vector2 to) => _smoother.HasLineOfSight(from, to);

    public bool CanReach(Vector2 from, Vector2 to, float clearance)
    {
        if (!TryGetWalkableNear(_grid.WorldToGrid(from), from, out var fromCell) ||
            !TryGetWalkableNear(_grid.WorldToGrid(to), to, out var toCell) ||
            !_grid.AreConnected(fromCell, toCell))
            return false;

        float clearanceSq = clearance * clearance;
        _obstacleGrid.Query(to, clearance, _nearbyObstacles);
        foreach (int index in _nearbyObstacles)
        {
            var obstacle = _obstacles[index];
            if (Vector2.DistanceSquared(to, obstacle.ClosestPointTo(to)) < clearanceSq)
                return false;
        }
        return true;
    }

    public Vector2 ClosestReachablePoint(Vector2 from, Vector2 target)
    {
        if (!TryGetWalkableNear(_grid.WorldToGrid(from), from, out var fromCell))
            return target; // the unit itself is stuck in a wall; nothing better to offer

        var targetCell = _grid.WorldToGrid(target);
        if (TryGetWalkableNear(targetCell, target, out var walkableTarget))
        {
            if (_grid.AreConnected(fromCell, walkableTarget))
                return target;
            targetCell = walkableTarget;
        }

        return _grid.GridToWorld(_grid.ClosestConnectedCell(fromCell, targetCell));
    }

    public void UpdateObstacles(IEnumerable<Segment> obstacles)
    {
        _obstacles = obstacles.ToArray();
        _obstacleGrid = NewObstacleGrid();
        for (int i = 0; i < _obstacles.Length; i++)
            _obstacleGrid.Add(i, _obstacles[i].A, _obstacles[i].B);
        _grid.ClearAllBlocked();
        foreach (var obstacle in _obstacles)
            _grid.MarkLineAsBlocked(obstacle.A, obstacle.B, ObstacleThickness);
    }

    private static List<Vector2> DirectPath(Vector2 start, Vector2 goal) => [start, goal];

    /// <summary>
    /// Runs A*. Returns the goal if it was reached, otherwise the expanded cell closest to it.
    /// Either way <see cref="_cameFrom"/> holds the route back from the returned cell.
    /// </summary>
    private GridCell Search(GridCell start, GridCell goal)
    {
        BeginSearch();

        Reach(Index(start), cost: 0, from: NoCell);
        _open.Enqueue(start, start.DistanceTo(goal));
        var closest = start;
        float closestDistance = start.DistanceTo(goal);

        while (_open.TryDequeue(out var current, out _))
        {
            int currentIndex = Index(current);
            if (_closedStamp[currentIndex] == _searchStamp)
                continue; // stale queue entry, already expanded with a lower cost
            _closedStamp[currentIndex] = _searchStamp;

            if (current == goal)
                return goal;

            float distance = current.DistanceTo(goal);
            if (distance < closestDistance)
            {
                closest = current;
                closestDistance = distance;
            }

            ExpandNeighbors(current, currentIndex, goal);
        }

        return closest;
    }

    private void ExpandNeighbors(GridCell current, int currentIndex, GridCell goal)
    {
        float currentCost = _costFromStart[currentIndex];

        foreach (var (dx, dy) in NeighborOffsets)
        {
            var neighbor = current.Offset(dx, dy);
            if (!_grid.IsWalkable(neighbor))
                continue;

            int neighborIndex = Index(neighbor);
            if (_closedStamp[neighborIndex] == _searchStamp)
                continue;

            float stepCost = dx != 0 && dy != 0 ? DiagonalCost : 1.0f;
            float cost = currentCost + stepCost;
            if (_reachedStamp[neighborIndex] == _searchStamp && cost >= _costFromStart[neighborIndex])
                continue;

            Reach(neighborIndex, cost, from: currentIndex);
            _open.Enqueue(neighbor, cost + neighbor.DistanceTo(goal));
        }
    }

    private void BeginSearch()
    {
        _open.Clear();
        if (++_searchStamp == int.MaxValue)
        {
            Array.Clear(_reachedStamp);
            Array.Clear(_closedStamp);
            _searchStamp = 1;
        }
    }

    private void Reach(int index, float cost, int from)
    {
        _reachedStamp[index] = _searchStamp;
        _costFromStart[index] = cost;
        _cameFrom[index] = from;
    }

    private int Index(GridCell cell) => cell.Y * _grid.Width + cell.X;

    private GridCell CellAt(int index) => new(index % _grid.Width, index / _grid.Width);

    /// <summary>Traces the route from the start to <paramref name="end"/> as smoothed cell centres.</summary>
    private List<Vector2> TraceWorldPath(GridCell end)
    {
        var cells = new List<GridCell>();
        for (int index = Index(end); index != NoCell; index = _cameFrom[index])
            cells.Add(CellAt(index));
        cells.Reverse();

        return _smoother.Smooth(cells.Select(_grid.GridToWorld).ToList());
    }

    /// <summary>
    /// Returns the cell itself if walkable. Otherwise, the walkable cell within
    /// <see cref="BlockedEndpointSearchRadius"/> rings that is closest to <paramref name="worldPos"/>
    /// and reachable from it in a straight line, so a unit standing next to a wall is never
    /// moved to the wall's far side.
    /// </summary>
    private bool TryGetWalkableNear(GridCell cell, Vector2 worldPos, out GridCell walkable)
    {
        walkable = cell;
        if (_grid.IsWalkable(cell))
            return true;

        for (int radius = 1; radius <= BlockedEndpointSearchRadius; radius++)
        {
            var reachable = RingCells(cell, radius)
                .Where(_grid.IsWalkable)
                .OrderBy(c => Vector2.DistanceSquared(_grid.GridToWorld(c), worldPos))
                .Where(c => !CrossesObstacle(new Segment(worldPos, _grid.GridToWorld(c))));

            foreach (var candidate in reachable)
            {
                walkable = candidate;
                return true;
            }
        }

        return false;
    }

    private bool CrossesObstacle(Segment line)
    {
        // The square around the midpoint with half the larger extent covers the line's bounding box.
        var extent = Vector2.Abs(line.B - line.A);
        _obstacleGrid.Query((line.A + line.B) * 0.5f, MathF.Max(extent.X, extent.Y) * 0.5f, _nearbyObstacles);
        foreach (int index in _nearbyObstacles)
        {
            if (line.Intersects(_obstacles[index]))
                return true;
        }
        return false;
    }

    /// <summary>Walls by location, so reachability checks only look at nearby ones. Cells of two grid cells.</summary>
    private SpatialGrid NewObstacleGrid()
    {
        var size = new Vector2(_grid.Width, _grid.Height) * _grid.CellSize;
        var min = _grid.GridToWorld(new GridCell(0, 0)) - new Vector2(_grid.CellSize * 0.5f);
        return new SpatialGrid(new WorldRect(min.X, min.Y, min.X + size.X, min.Y + size.Y), _grid.CellSize * 2f);
    }

    /// <summary>The cells on the square ring <paramref name="radius"/> cells away from <paramref name="center"/>.</summary>
    private static IEnumerable<GridCell> RingCells(GridCell center, int radius)
    {
        for (int dx = -radius; dx <= radius; dx++)
        for (int dy = -radius; dy <= radius; dy++)
        {
            if (Math.Abs(dx) == radius || Math.Abs(dy) == radius)
                yield return center.Offset(dx, dy);
        }
    }
}
