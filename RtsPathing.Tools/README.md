# RtsPathing.Tools

Command-line tools for checking that a change does what you expect: either *nothing* to the
simulation's behaviour (refactoring, performance work), or only what was intended.

```sh
dotnet run -c Release --project RtsPathing.Tools -- <command>
```

| Command | What it does |
|---|---|
| `snapshot <file>` | Runs fixed scenarios (100 units in small groups; 800 units in two crowds crossing) and writes every unit's full state at checkpoints, floats written exactly. Takes a few seconds. |
| `paths <file>` | Runs 8000 fixed path requests over all four maps and writes the paths. |
| `compare <expected> <actual>` | Says whether two files from the commands above are identical, and if not, where they first differ. Exit code 1 if they differ. |
| `bench` | Times a simulation tick, a move order and formation slot assignment for several unit counts. |
| `bench-render` | Opens a window (vsync off) and times drawing units mid-move, with their paths and target lines, at three zoom levels. |

## Checking that a change doesn't alter behaviour

```sh
git stash                      # or check out the commit before the change
dotnet run -c Release --project RtsPathing.Tools -- snapshot before.txt
git stash pop
dotnet run -c Release --project RtsPathing.Tools -- snapshot after.txt
dotnet run -c Release --project RtsPathing.Tools -- compare before.txt after.txt
```

Compare snapshots taken **on the same machine** only. The simulation is deterministic, but
trigonometry can differ in the last bit between operating systems and CPUs, and the simulation
amplifies such differences over thousands of ticks.
