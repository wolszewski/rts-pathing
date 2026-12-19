using System.Numerics;
using RtsPathing.Commands;
using RtsPathing.Formations;
using RtsPathing.Geometry;
using RtsPathing.Maps;
using RtsPathing.Pathfinding;
using RtsPathing.Simulation;
using RtsPathing.Units;

namespace RtsPathing.Tools;

/// <summary>A world on the default map plus a move command, set up the way the game sets them up.</summary>
internal sealed class Scenario
{
    public Scenario(int unitCount, int seed, IFormation formation)
    {
        var map = MapBuilder.BuildDefaultMap(unitCount, seed);
        Pathfinder = new AStarPathfinder(new PathfindingGrid(GameConfig.GridWidth, GameConfig.GridHeight, GameConfig.GridCellSize));
        Pathfinder.UpdateObstacles(map.Obstacles);
        Units = UnitFactory.Spawn(map.UnitSpawns, seed);
        World = new World(Units, map.Obstacles, Pathfinder, GameConfig.WorldBounds);
        Move = new GroupMoveCommand(Pathfinder, formation, new FormationAssigner());
    }

    public AStarPathfinder Pathfinder { get; }
    public Unit[] Units { get; }
    public World World { get; }
    public GroupMoveCommand Move { get; }

    /// <summary>Selects the units inside the area and orders them to <paramref name="destination"/>.</summary>
    public List<Unit> Order(WorldRect area, Vector2 destination)
    {
        UnitSelector.SelectInside(Units, area);
        var selected = UnitSelector.Selected(Units);
        Move.Execute(selected, destination);
        return selected;
    }

    public void Run(int ticks)
    {
        for (int i = 0; i < ticks; i++)
            World.Step(GameConfig.TickDt);
    }
}
