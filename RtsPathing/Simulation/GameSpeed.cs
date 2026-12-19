namespace RtsPathing.Simulation;

/// <summary>
/// How fast game time runs compared with real time. Scales the whole simulation evenly, so unit
/// behaviour stays as tuned; only the number of ticks per real second changes.
/// </summary>
public sealed class GameSpeed
{
    private static readonly float[] Steps = [0.5f, 1f, 1.5f, 2f, 3f];
    private const int DefaultStep = 2; // 1.5x

    private int _step = DefaultStep;

    public float Multiplier => Steps[_step];

    public void Faster() => _step = Math.Min(_step + 1, Steps.Length - 1);

    public void Slower() => _step = Math.Max(_step - 1, 0);
}
