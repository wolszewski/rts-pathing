using Raylib_cs;
using RtsPathing.Commands;
using RtsPathing.Formations;
using RtsPathing.Input;
using RtsPathing.Rendering;
using RtsPathing.Simulation;

namespace RtsPathing;

/// <summary>
/// The window and main loop: input, then fixed-step simulation, then rendering.
/// </summary>
public sealed class Game
{
    private readonly World _world;
    private readonly CameraController _camera = new();
    private readonly WorldRenderer _worldRenderer = new();
    private readonly FixedTimestep _timestep = new(GameConfig.TickDt, GameConfig.MaxTicksPerFrame);
    private readonly UnitCommandController _unitCommands;
    private readonly GameSpeed _speed = new();

    public Game(World world)
    {
        _world = world;

        IFormation formation = GameConfig.UseCircularFormation
            ? new CircularFormation(GameConfig.FormationSpacing)
            : new GridFormation(GameConfig.FormationSpacing);
        var moveCommand = new GroupMoveCommand(world.Pathfinder, formation, new FormationAssigner());
        _unitCommands = new UnitCommandController(world.Units, moveCommand, _camera);
    }

    public void Run()
    {
        Raylib.SetConfigFlags(ConfigFlags.VSyncHint | ConfigFlags.ResizableWindow);
        Raylib.InitWindow(GameConfig.InitialScreenW, GameConfig.InitialScreenH, "2D RTS Pathing with A* (200x200 grid)");
        Raylib.SetWindowMinSize(GameConfig.MinScreenW, GameConfig.MinScreenH);
        Raylib.SetTargetFPS(GameConfig.TargetFps);

        double previousTime = Raylib.GetTime();
        while (!Raylib.WindowShouldClose())
        {
            double now = Raylib.GetTime();
            double frameTime = now - previousTime;
            previousTime = now;

            _camera.Update((float)frameTime); // real time: panning speed doesn't follow game speed
            _unitCommands.Update();
            HandleSpeedKeys();

            int ticks = _timestep.Advance(frameTime * _speed.Multiplier);
            for (int i = 0; i < ticks; i++)
                _world.Step(_timestep.TickDt);

            Render();
        }

        Raylib.CloseWindow();
    }

    /// <summary>+ / - change the game speed (main keyboard or numpad).</summary>
    private void HandleSpeedKeys()
    {
        if (Raylib.IsKeyPressed(KeyboardKey.Equal) || Raylib.IsKeyPressed(KeyboardKey.KpAdd))
            _speed.Faster();
        if (Raylib.IsKeyPressed(KeyboardKey.Minus) || Raylib.IsKeyPressed(KeyboardKey.KpSubtract))
            _speed.Slower();
    }

    private void Render()
    {
        Raylib.BeginDrawing();
        Raylib.ClearBackground(Color.DarkGray);

        Raylib.BeginMode2D(_camera.Camera);
        _worldRenderer.Draw(_camera.Camera, _world.Units, _world.Obstacles);
        Raylib.EndMode2D();

        if (_unitCommands.IsDragging)
        {
            var (start, end) = _unitCommands.DragRectangle;
            HudRenderer.DrawSelectionBox(start, end);
        }

        HudRenderer.DrawOverlay(_camera.Camera.Zoom, _speed.Multiplier, _world.TickCount, _world.Units.Count,
            _worldRenderer.VisibleUnits, _worldRenderer.VisibleObstacles);

        Raylib.EndDrawing();
    }
}
