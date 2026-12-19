namespace RtsPathing.Simulation;

/// <summary>
/// Turns variable frame times into a whole number of fixed simulation ticks,
/// carrying the remainder over to the next frame.
/// </summary>
/// <remarks>
/// After a long frame (a stall, a debugger pause, a heavy command) at most
/// <c>maxTicksPerFrame</c> ticks are run and the rest is dropped: the game briefly slows down
/// instead of trying to catch up, which would make the next frame even longer.
/// </remarks>
public sealed class FixedTimestep(float tickDt, int maxTicksPerFrame = int.MaxValue)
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
            if (ticks == maxTicksPerFrame)
            {
                _accumulator = 0;
                break;
            }
            _accumulator -= TickDt;
            ticks++;
        }
        return ticks;
    }
}
