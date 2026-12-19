using System.Numerics;

namespace RtsPathing.Maps;

/// <summary>
/// Predefined map layouts: obstacles plus random unit spawn points.
/// </summary>
public static class MapBuilder
{
    /// <summary>Rectangles, circles and corridors.</summary>
    public static GameMap BuildDefaultMap(int unitCount, int seed = 42)
    {
        var obstacles = new ObstacleBuilder()
            .BoundaryWalls()
            // Large central block
            .Rectangle(new(-200, -200), new(200, 200))
            // Corner blocks
            .Rectangle(new(-1800, -1500), new(-1200, -1300))
            .Rectangle(new(1200, -1500), new(1800, -1300))
            .Rectangle(new(-1700, 1200), new(-1450, 1500))
            .Rectangle(new(1450, 1200), new(1700, 1500))
            // Vertical corridors
            .VerticalLine(-800, -1000, 1000)
            .VerticalLine(-600, -1000, 1000)
            .VerticalLine(600, -1000, 1000)
            .VerticalLine(800, -1000, 1000)
            // Small scattered squares
            .Rectangle(new(-400, -800), new(-300, -700))
            .Rectangle(new(300, -800), new(400, -700))
            .Rectangle(new(-1000, 400), new(-900, 500))
            .Rectangle(new(900, 400), new(1000, 500))
            .Rectangle(new(-500, 800), new(-400, 900))
            .Rectangle(new(400, 800), new(500, 900))
            // Circles
            .Circle(new(0, -1000), 150, 20)
            .Circle(new(0, 1000), 150, 20)
            .Circle(new(-1200, 0), 120, 18)
            .Circle(new(1200, 0), 120, 18)
            .Circle(new(-1500, 700), 100, 16)
            .Circle(new(1500, 700), 100, 16)
            .Circle(new(-1500, -700), 100, 16)
            .Circle(new(1500, -700), 100, 16)
            .Build();

        return new GameMap(obstacles, RandomSpawns(unitCount, seed));
    }

    /// <summary>Minimal obstacles, for testing basic pathfinding.</summary>
    public static GameMap BuildTestMap(int unitCount, int seed = 42)
    {
        var obstacles = new ObstacleBuilder()
            .BoundaryWalls()
            .Rectangle(new(-300, -300), new(300, 300))
            .Circle(new(-1000, 0), 200, 20)
            .Circle(new(1000, 0), 200, 20)
            .Build();

        return new GameMap(obstacles, RandomSpawns(unitCount, seed));
    }

    /// <summary>Maze of walls with gaps.</summary>
    public static GameMap BuildMazeMap(int unitCount, int seed = 42)
    {
        var builder = new ObstacleBuilder().BoundaryWalls();

        for (int i = -4; i <= 4; i++)
        {
            int y = i * 400;
            if (i % 2 == 0)
            {
                // Wall with a gap in the middle
                builder.HorizontalLine(y, -2000, -200).HorizontalLine(y, 200, 2000);
            }
            else
            {
                builder.HorizontalLine(y, -2000, 2000);
            }
        }

        for (int i = -4; i <= 4; i++)
        {
            if (i % 2 == 0)
                continue;

            int x = i * 400;
            builder.VerticalLine(x, -2000, -200).VerticalLine(x, 200, 2000);
        }

        return new GameMap(builder.Build(), RandomSpawns(unitCount, seed, -1800, 1800));
    }

    /// <summary>Open map with scattered circles, good for testing formations.</summary>
    public static GameMap BuildOpenMap(int unitCount, int seed = 42)
    {
        var builder = new ObstacleBuilder().BoundaryWalls();

        var rng = new Random(seed + 1000);
        for (int i = 0; i < 20; i++)
        {
            float x = rng.Next(-2000, 2001);
            float y = rng.Next(-2000, 2001);
            float radius = rng.Next(80, 151);
            builder.Circle(new(x, y), radius, 16);
        }

        return new GameMap(builder.Build(), RandomSpawns(unitCount, seed));
    }

    private static Vector2[] RandomSpawns(int count, int seed, int minRange = -2000, int maxRange = 2000)
    {
        var rng = new Random(seed);
        var positions = new Vector2[count];
        for (int i = 0; i < count; i++)
            positions[i] = new Vector2(rng.Next(minRange, maxRange + 1), rng.Next(minRange, maxRange + 1));
        return positions;
    }
}
