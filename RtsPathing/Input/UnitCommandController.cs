using System.Numerics;
using Raylib_cs;
using RtsPathing.Commands;
using RtsPathing.Geometry;
using RtsPathing.Units;

namespace RtsPathing.Input;

/// <summary>
/// Mouse controls for units: left click/drag selects, right click sends the selection to a point.
/// </summary>
public sealed class UnitCommandController(IReadOnlyList<Unit> units, GroupMoveCommand moveCommand, CameraController camera)
{
    private const float ClickDragThreshold = 5f; // pixels; shorter drags count as a click

    private Vector2 _dragStart;
    private Vector2 _dragEnd;

    public bool IsDragging { get; private set; }

    /// <summary>The current drag rectangle in screen space (only meaningful while <see cref="IsDragging"/>).</summary>
    public (Vector2 Start, Vector2 End) DragRectangle => (_dragStart, _dragEnd);

    public void Update()
    {
        UpdateSelection();
        if (Raylib.IsMouseButtonPressed(MouseButton.Right))
            IssueMove();
    }

    private void UpdateSelection()
    {
        if (Raylib.IsMouseButtonPressed(MouseButton.Left))
        {
            IsDragging = true;
            _dragStart = Raylib.GetMousePosition();
        }

        if (!IsDragging)
            return;

        _dragEnd = Raylib.GetMousePosition();
        if (!Raylib.IsMouseButtonReleased(MouseButton.Left))
            return;

        IsDragging = false;
        if ((_dragEnd - _dragStart).LengthSquared() <= ClickDragThreshold * ClickDragThreshold)
            UnitSelector.SelectAt(units, camera.ScreenToWorld(_dragEnd));
        else
            UnitSelector.SelectInside(units, WorldRect.FromCorners(camera.ScreenToWorld(_dragStart), camera.ScreenToWorld(_dragEnd)));
    }

    private void IssueMove()
    {
        var destination = camera.ScreenToWorld(Raylib.GetMousePosition());
        moveCommand.Execute(UnitSelector.Selected(units), destination);
    }
}
