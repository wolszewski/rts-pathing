using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using System.Text;
using RtsPathing.Maps;
using RtsPathing.Pathfinding;

namespace RtsPathing.Tools;

/// <summary>Golden master for the pathfinder alone: 2000 fixed requests on each map, paths written exactly.</summary>
internal static class PathSnapshot
{
    private const int RequestsPerMap = 2000;

    public static int Write(string file)
    {
        var output = new StringBuilder();
        var searchTime = new Stopwatch();
        (string Name, GameMap Map)[] maps =
        [
            ("default", MapBuilder.BuildDefaultMap(5)),
            ("test", MapBuilder.BuildTestMap(5)),
            ("maze", MapBuilder.BuildMazeMap(5)),
            ("open", MapBuilder.BuildOpenMap(5)),
        ];

        foreach (var (name, map) in maps)
        {
            var pathfinder = new AStarPathfinder(new PathfindingGrid(GameConfig.GridWidth, GameConfig.GridHeight, GameConfig.GridCellSize));
            pathfinder.UpdateObstacles(map.Obstacles);
            var rng = new Random(3);

            output.Append("== ").Append(name).Append('\n');
            for (int i = 0; i < RequestsPerMap; i++)
            {
                var start = new Vector2(rng.Next(-5000, 5000), rng.Next(-5000, 5000));
                var goal = new Vector2(rng.Next(-5000, 5000), rng.Next(-5000, 5000));
                if (i % 4 == 0)
                    goal = start + new Vector2(rng.Next(-400, 400), rng.Next(-400, 400)); // short trips too

                searchTime.Start();
                var path = pathfinder.FindPath(start, goal);
                searchTime.Stop();

                output.Append(path == null ? "-" : string.Join(';', path.Select(p =>
                    p.X.ToString("R", CultureInfo.InvariantCulture) + "," + p.Y.ToString("R", CultureInfo.InvariantCulture))));
                output.Append('\n');
            }
        }

        File.WriteAllText(file, output.ToString());
        Console.WriteLine($"Wrote {file} ({maps.Length * RequestsPerMap} paths, {searchTime.Elapsed.TotalMilliseconds:0} ms searching)");
        return 0;
    }
}
