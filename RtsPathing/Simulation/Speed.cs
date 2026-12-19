namespace RtsPathing.Simulation;

public static class Speed
{
    /// <summary>
    /// Full speed (1) outside <paramref name="slowdownRadius"/>, then linearly slower,
    /// but never below <paramref name="minScale"/>.
    /// </summary>
    public static float ScaleForDistance(float distance, float slowdownRadius, float minScale) =>
        distance > slowdownRadius ? 1f : Math.Max(minScale, distance / slowdownRadius);
}
