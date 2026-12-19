using System.Diagnostics;
using System.Numerics;
using Raylib_cs;
using RtsPathing.Formations;
using RtsPathing.Geometry;
using RtsPathing.Rendering;

namespace RtsPathing.Tools;

/// <summary>
/// Times drawing in a real window, vsync off: units mid-move (paths and target lines visible),
/// at several zoom levels. Reports the CPU time of building the frame and the whole frame.
/// </summary>
internal static class RenderBenchmark
{
    private const int Width = 1280, Height = 720, Frames = 120;

    private static readonly (string Name, float Zoom)[] Views = [("close (zoom 1)", 1f), ("default (zoom 0.15)", 0.15f), ("whole map (zoom 0.05)", 0.05f)];

    public static int Run()
    {
        Raylib.SetTraceLogLevel(TraceLogLevel.Warning);
        Raylib.InitWindow(Width, Height, "render benchmark");

        Console.WriteLine("Frame time with units moving across the map (paths and target lines drawn); best of 3 x 120 frames:");
        foreach (int unitCount in new[] { 100, 400, 1600, 3200 })
        {
            var s = new Scenario(unitCount, seed: 42, new GridFormation(GameConfig.FormationSpacing));
            s.Order(new WorldRect(-5000, -5000, 5000, 5000), new Vector2(1000, 1600));
            s.Run(400); // two seconds in: everyone is on the way

            foreach (var (name, zoom) in Views)
            {
                var (draw, frame, visible) = Measure(s, zoom);
                Console.WriteLine($"  {unitCount,5} units, {name,-22}: draw {draw,6:0.00} ms | whole frame {frame,6:0.00} ms ({1000 / frame,5:0} FPS) | units on screen {visible}");
            }
        }

        Raylib.CloseWindow();
        return 0;
    }

    private static (double Draw, double Frame, int Visible) Measure(Scenario s, float zoom)
    {
        var renderer = new WorldRenderer();
        var centre = s.Units.Aggregate(Vector2.Zero, (sum, u) => sum + u.Pos) / s.Units.Length;
        var camera = new Camera2D { Offset = new Vector2(Width / 2f, Height / 2f), Target = centre, Zoom = zoom };

        double bestDraw = double.MaxValue, bestFrame = double.MaxValue;
        for (int attempt = 0; attempt < 3; attempt++)
        {
            var draw = new Stopwatch();
            var frame = Stopwatch.StartNew();
            for (int i = 0; i < Frames; i++)
            {
                Raylib.BeginDrawing();
                Raylib.ClearBackground(Color.DarkGray);
                draw.Start();
                Raylib.BeginMode2D(camera);
                renderer.Draw(camera, s.Units, s.World.Obstacles);
                Raylib.EndMode2D();
                draw.Stop();
                Raylib.EndDrawing();
            }
            bestDraw = Math.Min(bestDraw, draw.Elapsed.TotalMilliseconds / Frames);
            bestFrame = Math.Min(bestFrame, frame.Elapsed.TotalMilliseconds / Frames);
        }
        return (bestDraw, bestFrame, renderer.VisibleUnits);
    }
}
