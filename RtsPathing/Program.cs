using RtsPathing;
using RtsPathing.Maps;
using RtsPathing.Pathfinding;
using RtsPathing.Simulation;
using RtsPathing.Units;

var map = MapBuilder.BuildDefaultMap(unitCount: 100, seed: 42);

var pathfinder = new AStarPathfinder(new PathfindingGrid(GameConfig.GridWidth, GameConfig.GridHeight, GameConfig.GridCellSize));
pathfinder.UpdateObstacles(map.Obstacles);

var units = UnitFactory.Spawn(map.UnitSpawns, seed: 42);
var world = new World(units, map.Obstacles, pathfinder, GameConfig.WorldBounds);

new Game(world).Run();