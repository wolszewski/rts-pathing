using System.Diagnostics;
using System.Numerics;
using RtsPathing.Formations;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Tools;

/// <summary>Timings for the hot paths. Use a Release build; each number is the best of several runs.</summary>
internal static class Benchmarks
{
    private static readonly int[] UnitCounts = [100, 400, 1600, 3200];

    public static int Run()
    {
        Console.WriteLine("Simulation tick and move order, all units on the default map ordered across it:");
        foreach (int n in UnitCounts)
            TickAndMoveOrder(n);

        Console.WriteLine();
        Console.WriteLine("Formation slot assignment, army standing together far from the destination:");
        foreach (int n in UnitCounts.Append(6400))
            SlotAssignment(n);
        return 0;
    }

    private static void TickAndMoveOrder(int unitCount)
    {
        double moveOrder = double.MaxValue, tick = double.MaxValue;
        for (int run = 0; run < 3; run++)
        {
            var s = new Scenario(unitCount, seed: 42, new GridFormation(GameConfig.FormationSpacing));
            s.Run(50); // warm up

            var watch = Stopwatch.StartNew();
            s.Order(new WorldRect(-5000, -5000, 5000, 5000), new Vector2(1000, 1600));
            moveOrder = Math.Min(moveOrder, watch.Elapsed.TotalMilliseconds);

            const int ticks = 200;
            watch.Restart();
            s.Run(ticks);
            tick = Math.Min(tick, watch.Elapsed.TotalMilliseconds / ticks);
        }

        Console.WriteLine($"  {unitCount,5} units: tick {tick,6:0.000} ms ({tick / (GameConfig.TickDt * 1000) * 100,4:0}% of real time) | move order {moveOrder,6:0.0} ms");
    }

    private static void SlotAssignment(int unitCount)
    {
        var rng = new Random(1);
        var radii = Enumerable.Range(0, unitCount).Select(_ => 4 + (float)rng.NextDouble() * 10).ToArray();
        var slots = new GridFormation(GameConfig.FormationSpacing).Calculate(new Vector2(1000, 1600), radii);
        int side = (int)Math.Ceiling(Math.Sqrt(unitCount));

        double best = double.MaxValue;
        for (int run = 0; run < 21; run++)
        {
            var army = radii.Select((r, i) => new Unit(new Vector2(-4200 + i % side * 30, -4200 + i / side * 30), r)).ToArray();
            var watch = Stopwatch.StartNew();
            new FormationAssigner().Assign(army, slots);
            best = Math.Min(best, watch.Elapsed.TotalMilliseconds);
        }

        Console.WriteLine($"  {unitCount,5} units: {best,6:0.00} ms");
    }
}
