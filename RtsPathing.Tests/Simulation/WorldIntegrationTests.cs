using RtsPathing.Commands;
using RtsPathing.Formations;
using RtsPathing.Geometry;
using RtsPathing.Maps;
using RtsPathing.Pathfinding;
using RtsPathing.Simulation;
using RtsPathing.Units;

namespace RtsPathing.Tests.Simulation;

/// <summary>
/// End-to-end scenarios on the default map: units are commanded like the game does it.
/// </summary>
public class WorldIntegrationTests
{
    private readonly World _world;
    private readonly GroupMoveCommand _move;

    public WorldIntegrationTests()
    {
        var map = MapBuilder.BuildDefaultMap(unitCount: 100, seed: 42);
        var pathfinder = new AStarPathfinder(new PathfindingGrid(GameConfig.GridWidth, GameConfig.GridHeight, GameConfig.GridCellSize));
        pathfinder.UpdateObstacles(map.Obstacles);
        _world = new World(UnitFactory.Spawn(map.UnitSpawns, seed: 42), map.Obstacles, pathfinder, GameConfig.WorldBounds);
        _move = new GroupMoveCommand(pathfinder, new CircularFormation(GameConfig.FormationSpacing), new FormationAssigner());
    }

    [Fact]
    public void GroupSentAcrossMap_EveryUnitReachesItsSlot()
    {
        // From the bottom-left quarter, past the central block and corridor walls, to open ground.
        var group = SelectArea(new WorldRect(-2000, -2000, 0, 0));
        Assert.NotEmpty(group);

        _move.Execute(group, new Vector2(1000, 1600));
        TestHelpers.RunFor(_world, 55f);

        Assert.All(group, u =>
        {
            Assert.False(u.HasTarget, $"Unit at {u.Pos} is still moving");
            Assert.True(Vector2.Distance(u.Pos, u.Target) <= GameConfig.ArriveDist * 2.5f, $"Unit stopped {Vector2.Distance(u.Pos, u.Target):0} from its slot");
        });
    }

    [Fact]
    public void GroupSentNextToABuilding_EveryUnitReachesItsSlot()
    {
        // Some formation slots around (1500, 1500) would fall inside the building at 1450..1700 x 1200..1500.
        var group = SelectArea(new WorldRect(-2000, -2000, 0, 0));

        _move.Execute(group, new Vector2(1500, 1500));
        TestHelpers.RunFor(_world, 60f);

        AssertEveryUnitAtItsSlot(group);
    }

    [Fact]
    public void GroupSentIntoASolidBlock_EveryUnitReachesASlotOutsideIt()
    {
        var group = SelectArea(new WorldRect(-2000, -2000, 0, 0));

        _move.Execute(group, new Vector2(0, 0)); // centre of the solid central block
        TestHelpers.RunFor(_world, 60f);

        AssertEveryUnitAtItsSlot(group);
    }

    private static void AssertEveryUnitAtItsSlot(List<Unit> group)
    {
        Assert.NotEmpty(group);
        Assert.All(group, u =>
        {
            Assert.False(u.HasTarget, $"Unit at {u.Pos} is still moving");
            Assert.True(Vector2.Distance(u.Pos, u.Target) <= GameConfig.ArriveDist * 2.5f, $"Unit stopped {Vector2.Distance(u.Pos, u.Target):0} from its slot at {u.Target}");
        });
    }

    [Fact]
    public void SmallGroupOnOpenGround_EveryUnitSettlesInItsSlot()
    {
        var spawns = Enumerable.Range(0, 16).Select(i => new Vector2(i % 4 * 40, i / 4 * 40));
        var units = UnitFactory.Spawn(spawns, seed: 1);
        var pathfinder = new AStarPathfinder(new PathfindingGrid(GameConfig.GridWidth, GameConfig.GridHeight, GameConfig.GridCellSize));
        var world = new World(units, [], pathfinder, GameConfig.WorldBounds);
        var move = new GroupMoveCommand(pathfinder, new CircularFormation(GameConfig.FormationSpacing), new FormationAssigner());

        move.Execute(units, new Vector2(600, 300));
        TestHelpers.RunFor(world, 10f);

        Assert.All(units, u =>
        {
            Assert.False(u.HasTarget);
            Assert.True(Vector2.Distance(u.Pos, u.Target) <= GameConfig.ArriveDist * 2.5f, $"Unit is {Vector2.Distance(u.Pos, u.Target)} from its slot");
        });
    }

    [Fact]
    public void AfterMovingAndSettling_UnitsBarelyOverlap()
    {
        _move.Execute(SelectArea(new WorldRect(-2500, -2500, 2500, 2500)), new Vector2(-1000, -1500));
        TestHelpers.RunFor(_world, 30f);

        var units = _world.Units;
        for (int i = 0; i < units.Count; i++)
        for (int j = i + 1; j < units.Count; j++)
        {
            float gap = Vector2.Distance(units[i].Pos, units[j].Pos) - units[i].Radius - units[j].Radius;
            Assert.True(gap > -1f, $"Units {i} and {j} overlap by {-gap}");
        }
    }

    [Fact]
    public void UnitsNeverEndUpInsideObstacles()
    {
        _move.Execute(SelectArea(new WorldRect(-2500, -2500, 2500, 2500)), new Vector2(0, 0)); // centre is a solid block
        TestHelpers.RunFor(_world, 15f);

        foreach (var unit in _world.Units)
        foreach (var obstacle in _world.Obstacles)
        {
            float distance = Vector2.Distance(unit.Pos, obstacle.ClosestPointTo(unit.Pos));
            Assert.True(distance >= unit.Radius * 0.5f, $"Unit at {unit.Pos} is inside obstacle {obstacle}");
        }
    }

    [Fact]
    public void Simulation_IsDeterministic()
    {
        var other = new WorldIntegrationTests();
        foreach (var test in new[] { this, other })
        {
            test._move.Execute(test.SelectArea(new WorldRect(-2000, -2000, 0, 0)), new Vector2(1500, 1500));
            TestHelpers.RunFor(test._world, 5f);
        }

        Assert.Equal(_world.Units.Select(u => u.Pos), other._world.Units.Select(u => u.Pos));
    }

    [Fact]
    public void ShortMoveWithinOneGridCell_UnitReachesTarget()
    {
        // Start and destination are 42 units apart but inside the same 50-unit pathfinding cell.
        var unit = new Unit(new Vector2(10, 10), 5);
        var pathfinder = new AStarPathfinder(new PathfindingGrid(GameConfig.GridWidth, GameConfig.GridHeight, GameConfig.GridCellSize));
        var world = new World([unit], [], pathfinder, GameConfig.WorldBounds);
        var move = new GroupMoveCommand(pathfinder, new CircularFormation(GameConfig.FormationSpacing), new FormationAssigner());

        move.Execute([unit], new Vector2(40, 40));
        TestHelpers.RunFor(world, 3f);

        Assert.False(unit.HasTarget);
        Assert.True(Vector2.Distance(unit.Pos, new Vector2(40, 40)) <= GameConfig.ArriveDist, $"Unit stopped at {unit.Pos}");
    }

    [Fact]
    public void Step_CountsTicks()
    {
        _world.Step(TestHelpers.Dt);
        _world.Step(TestHelpers.Dt);
        Assert.Equal(2, _world.TickCount);
    }

    private List<Unit> SelectArea(WorldRect area)
    {
        UnitSelector.SelectInside(_world.Units, area);
        return UnitSelector.Selected(_world.Units);
    }
}

public class MapBuilderTests
{
    public static TheoryData<string, Func<GameMap>> Maps => new()
    {
        { "default", () => MapBuilder.BuildDefaultMap(25) },
        { "test", () => MapBuilder.BuildTestMap(25) },
        { "maze", () => MapBuilder.BuildMazeMap(25) },
        { "open", () => MapBuilder.BuildOpenMap(25) },
    };

    [Theory]
    [MemberData(nameof(Maps))]
    public void Map_HasRequestedSpawnsInsideWorld_AndObstacles(string name, Func<GameMap> build)
    {
        var map = build();

        Assert.Equal(25, map.UnitSpawns.Count);
        Assert.NotEmpty(map.Obstacles);
        Assert.All(map.UnitSpawns, p => Assert.True(GameConfig.WorldBounds.Contains(p), $"{name}: spawn {p} outside world"));
    }

    [Theory]
    [MemberData(nameof(Maps))]
    public void Spawns_KeepClearOfWalls(string name, Func<GameMap> build)
    {
        var map = build();

        foreach (var spawn in map.UnitSpawns)
        foreach (var obstacle in map.Obstacles)
        {
            float distance = Vector2.Distance(spawn, obstacle.ClosestPointTo(spawn));
            Assert.True(distance >= MapBuilder.SpawnClearance, $"{name}: spawn {spawn} is {distance:0.0} from {obstacle}");
        }
    }

    [Fact]
    public void DefaultMap_NoSpawnsInsideBuildingsOrPillars()
    {
        var map = MapBuilder.BuildDefaultMap(unitCount: 500);
        var buildings = new[] { new WorldRect(-200, -200, 200, 200), new WorldRect(-1800, -1500, -1200, -1300), new WorldRect(1450, 1200, 1700, 1500) };
        var pillars = new[] { (Center: new Vector2(-1500, -700), Radius: 100f), (Center: new Vector2(0, -1000), Radius: 150f) };

        Assert.All(map.UnitSpawns, p =>
        {
            Assert.DoesNotContain(buildings, b => b.Contains(p));
            Assert.DoesNotContain(pillars, c => Vector2.Distance(c.Center, p) < c.Radius);
        });
    }

    [Fact]
    public void ObstacleBuilder_IsClear_DetectsInsideShapesAndNearLines()
    {
        var builder = new ObstacleBuilder()
            .Rectangle(new Vector2(0, 0), new Vector2(100, 100))
            .Circle(new Vector2(500, 0), 50, 12)
            .VerticalLine(-300, -100, 100);

        Assert.False(builder.IsClear(new Vector2(50, 50), clearance: 10));   // inside rectangle
        Assert.False(builder.IsClear(new Vector2(500, 10), clearance: 10));  // inside circle
        Assert.False(builder.IsClear(new Vector2(-295, 0), clearance: 10));  // next to the line
        Assert.True(builder.IsClear(new Vector2(-250, 0), clearance: 10));
        Assert.True(builder.IsClear(new Vector2(300, 300), clearance: 10));
    }

    [Fact]
    public void SameSeed_SameMap()
    {
        Assert.Equal(MapBuilder.BuildOpenMap(10, seed: 3).Obstacles, MapBuilder.BuildOpenMap(10, seed: 3).Obstacles);
        Assert.Equal(MapBuilder.BuildOpenMap(10, seed: 3).UnitSpawns, MapBuilder.BuildOpenMap(10, seed: 3).UnitSpawns);
    }

    [Fact]
    public void ObstacleBuilder_RectangleIsClosedOutline()
    {
        var segments = new ObstacleBuilder().Rectangle(new Vector2(0, 0), new Vector2(10, 5)).Build();

        Assert.Equal(4, segments.Count);
        for (int i = 0; i < 4; i++)
            Assert.Equal(segments[i].B, segments[(i + 1) % 4].A);
    }

    [Fact]
    public void ObstacleBuilder_CirclePointsLieOnRadius()
    {
        var center = new Vector2(100, 100);
        var segments = new ObstacleBuilder().Circle(center, 50, 12).Build();

        Assert.Equal(12, segments.Count);
        Assert.All(segments, s => Assert.Equal(50f, Vector2.Distance(center, s.A), 3));
    }
}
