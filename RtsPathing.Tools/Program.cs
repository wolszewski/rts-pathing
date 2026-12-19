using RtsPathing.Tools;

return args switch
{
    ["snapshot", var file] => Snapshot.Write(file),
    ["paths", var file] => PathSnapshot.Write(file),
    ["compare", var expected, var actual] => Compare.Files(expected, actual),
    ["bench"] => Benchmarks.Run(),
    _ => Usage(),
};

static int Usage()
{
    Console.Error.WriteLine("""
        Usage: dotnet run -c Release --project RtsPathing.Tools -- <command>

          snapshot <file>              Run fixed simulation scenarios and write every unit's full state.
          paths <file>                 Run 8000 fixed path requests over all maps and write the paths.
          compare <expected> <actual>  Report whether two snapshot files match, and where they first differ.
          bench                        Time simulation ticks, move orders and formation slot assignment.
        """);
    return 2;
}
