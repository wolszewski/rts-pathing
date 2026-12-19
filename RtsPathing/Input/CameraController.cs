using System.Numerics;
using Raylib_cs;

namespace RtsPathing.Input;

/// <summary>
/// WASD panning, Q/E and mouse-wheel zoom (wheel zooms around the cursor), R to reset.
/// </summary>
public sealed class CameraController
{
    private const float DefaultZoom = 0.15f;
    private const float MinZoom = 0.05f;
    private const float MaxZoom = 2f;
    private const float PanSpeed = 2000f;  // screen pixels per second
    private const float KeyZoomSpeed = 1.0f;
    private const float WheelZoomStep = 0.1f;

    private Camera2D _camera = new()
    {
        Target = Vector2.Zero,
        Offset = ScreenCenter(GameConfig.InitialScreenW, GameConfig.InitialScreenH),
        Rotation = 0f,
        Zoom = DefaultZoom,
    };

    public Camera2D Camera => _camera;

    public Vector2 ScreenToWorld(Vector2 screen) => Raylib.GetScreenToWorld2D(screen, _camera);

    public void Update(float frameTime)
    {
        // Keep the camera target in the middle of the window, whatever its current size.
        _camera.Offset = ScreenCenter(Raylib.GetScreenWidth(), Raylib.GetScreenHeight());
        Pan(frameTime);
        ZoomWithKeys(frameTime);
        if (Raylib.IsKeyPressed(KeyboardKey.R))
            Reset();
        ZoomWithWheel();
    }

    private void Pan(float frameTime)
    {
        float step = PanSpeed * frameTime / _camera.Zoom;
        if (Raylib.IsKeyDown(KeyboardKey.W)) _camera.Target.Y -= step;
        if (Raylib.IsKeyDown(KeyboardKey.S)) _camera.Target.Y += step;
        if (Raylib.IsKeyDown(KeyboardKey.A)) _camera.Target.X -= step;
        if (Raylib.IsKeyDown(KeyboardKey.D)) _camera.Target.X += step;
    }

    private void ZoomWithKeys(float frameTime)
    {
        float zoom = _camera.Zoom;
        if (Raylib.IsKeyDown(KeyboardKey.Q)) zoom *= 1f + KeyZoomSpeed * frameTime;
        if (Raylib.IsKeyDown(KeyboardKey.E)) zoom *= 1f - KeyZoomSpeed * frameTime;
        _camera.Zoom = Math.Clamp(zoom, MinZoom, MaxZoom);
    }

    /// <summary>Zooms while keeping the world point under the cursor fixed on screen.</summary>
    private void ZoomWithWheel()
    {
        float wheel = Raylib.GetMouseWheelMove();
        if (Math.Abs(wheel) <= 0.0001f)
            return;

        var mouse = Raylib.GetMousePosition();
        var before = ScreenToWorld(mouse);
        float factor = wheel > 0 ? 1f + WheelZoomStep : 1f - WheelZoomStep;
        _camera.Zoom = Math.Clamp(_camera.Zoom * factor, MinZoom, MaxZoom);
        _camera.Target += before - ScreenToWorld(mouse);
    }

    private static Vector2 ScreenCenter(int width, int height) => new(width / 2f, height / 2f);

    private void Reset()
    {
        _camera.Target = Vector2.Zero;
        _camera.Zoom = DefaultZoom;
    }
}
