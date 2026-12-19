using System.Numerics;

namespace RtsPathing.Commands;

public static class FollowerPathAdapter
{
    /// <summary>
    /// Builds a follower's path by shifting the leader's waypoints. The shift blends from
    /// (follower start − leader start) to (follower goal − leader goal) along the path, so the
    /// group keeps the same route and shape. Leader paths with no intermediate waypoints
    /// give a direct path.
    /// </summary>
    public static List<Vector2> Adapt(Vector2 followerStart, Vector2 followerGoal, List<Vector2>? leaderPath)
    {
        if (leaderPath == null || leaderPath.Count <= 2)
            return [followerStart, followerGoal];

        Vector2 startOffset = followerStart - leaderPath[0];
        Vector2 goalOffset = followerGoal - leaderPath[^1];
        int last = leaderPath.Count - 1;

        var adapted = new List<Vector2>(leaderPath.Count);
        for (int i = 0; i <= last; i++)
            adapted.Add(leaderPath[i] + Vector2.Lerp(startOffset, goalOffset, i / (float)last));

        adapted[0] = followerStart;
        adapted[^1] = followerGoal;
        return adapted;
    }
}
