using System.Numerics;

namespace RtsPathing.Maps;

/// <summary>
/// Predefined map layouts: obstacles plus random unit spawn points.
/// </summary>
public static class MapBuilder
{
    /// <summary>Minimum distance between a spawn point and any wall (larger than the biggest unit).</summary>
    public const float SpawnClearance = 20f;

    private const int MaxSpawnAttemptsPerUnit = 1000;

    /// <summary>Rectangles, circles and corridors.</summary>
    public static GameMap BuildDefaultMap(int unitCount, int seed = 42)
    {
        var builder = new ObstacleBuilder()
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
            .Circle(new(1500, -700), 100, 16);

        return BuildMap(builder, unitCount, seed);
    }

    /// <summary>Minimal obstacles, for testing basic pathfinding.</summary>
    public static GameMap BuildTestMap(int unitCount, int seed = 42)
    {
        var builder = new ObstacleBuilder()
            .BoundaryWalls()
            .Rectangle(new(-300, -300), new(300, 300))
            .Circle(new(-1000, 0), 200, 20)
            .Circle(new(1000, 0), 200, 20);

        return BuildMap(builder, unitCount, seed);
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

        return BuildMap(builder, unitCount, seed, spawnRange: 1800);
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

        return BuildMap(builder, unitCount, seed);
    }

    private static GameMap BuildMap(ObstacleBuilder builder, int unitCount, int seed, int spawnRange = 2000) =>
        new(builder.Build(), RandomSpawns(builder, unitCount, seed, spawnRange));

    /// <summary>Random spawn points in [-range, range]², skipping any inside or too close to an obstacle.</summary>
    private static Vector2[] RandomSpawns(ObstacleBuilder obstacles, int count, int seed, int range)
    {
        var rng = new Random(seed);
        var positions = new Vector2[count];
        for (int i = 0; i < count; i++)
            positions[i] = RandomClearPoint(obstacles, rng, range);
        return positions;
    }

    private static Vector2 RandomClearPoint(ObstacleBuilder obstacles, Random rng, int range)
    {
        for (int attempt = 0; attempt < MaxSpawnAttemptsPerUnit; attempt++)
        {
            var point = new Vector2(rng.Next(-range, range + 1), rng.Next(-range, range + 1));
            if (obstacles.IsClear(point, SpawnClearance))
                return point;
        }
        throw new InvalidOperationException("Could not find a free spawn point; the map is too crowded.");
    }
}
