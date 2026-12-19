namespace RtsPathing.Simulation;

/// <summary>
/// Turns variable frame times into a whole number of fixed simulation ticks,
/// carrying the remainder over to the next frame.
/// </summary>
public sealed class FixedTimestep(float tickDt)
{
    private double _accumulator;

    public float TickDt { get; } = tickDt;

    /// <returns>How many ticks to simulate for this frame.</returns>
    public int Advance(double frameTime)
    {
        _accumulator += frameTime;
        int ticks = 0;
        while (_accumulator >= TickDt)
        {
            _accumulator -= TickDt;
            ticks++;
        }
        return ticks;
    }
}
