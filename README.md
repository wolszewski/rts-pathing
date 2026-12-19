# RTS Pathing

A 2D real-time-strategy movement sandbox: select groups of units and send them across a map with
buildings, walls and pillars. Units find paths with A*, move in formation, steer around each
other, and push idle units out of the way. Written in C# with [Raylib-cs](https://github.com/ChrisDill/Raylib-cs).

## Running

Requires the [.NET 10 SDK](https://dotnet.microsoft.com/download).

```sh
dotnet run --project RtsPathing
```

| Control | Action |
|---|---|
| Left drag | Select units |
| Left click | Select the unit under the cursor |
| Right click | Move the selection to the point |
| W A S D | Pan |
| Q / E or mouse wheel | Zoom |
| R | Reset the view |
| + / - | Game speed: 0.5×, 1×, 1.5× (default), 2×, 3× |

The window can be resized. Settings such as unit speed, formation type and avoidance strength
are in [`RtsPathing/GameConfig.cs`](RtsPathing/GameConfig.cs); the map and unit count are set in
[`RtsPathing/Program.cs`](RtsPathing/Program.cs).

## How it works

The simulation advances in fixed 5 ms ticks, independent of the frame rate. Each tick, every unit
picks a behaviour, moves, and is pushed out of walls; then overlapping units are separated.

```text
RtsPathing/
├── Commands/      # a move order: formation slots, group leader, a path for every unit
├── Formations/    # circular and grid layouts, handing out slots to units
├── Pathfinding/   # A* on a 200×200 grid, connected regions, path smoothing
├── Simulation/    # the World and its tick: steering, avoidance, collisions, push recovery
├── Units/         # unit state and its transitions (moving, arrived, pushed...)
├── Maps/          # the four built-in maps
├── Geometry/      # segments, rectangles, the spatial grid used for neighbour lookups
├── Input/         # camera and mouse commands
└── Rendering/     # world and HUD drawing
```

A **move order** lays out a formation around the clicked point, moved out of buildings and walls
if needed, and gives each unit the closest free slot. The unit closest to the destination runs A*;
followers reuse its route, shifted to their own start and slot. If walls split the group, followers
search for their own routes, sharing them with neighbours standing next to them.

**Every tick**, a unit with an order steers towards its next waypoint, bending away from idle units
and walls ahead of it, and turns before it moves. A moving unit that overlaps an idle one pushes it
aside: a group mate walks back to its slot, any other unit walks back to where it stood. Units that
make no progress for a second give up, or for a group leader, look for a new path.

## Tests and tools

```sh
dotnet test
```

[`RtsPathing.Tools`](RtsPathing.Tools/README.md) has commands that check a change against the
behaviour before it (`snapshot`, `paths`, `compare`) and time the hot paths (`bench`).

CI builds and tests every push to `master` and every pull request, on Linux and Windows.
