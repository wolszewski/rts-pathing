using System.Globalization;
using System.Numerics;
using System.Text;
using RtsPathing.Formations;
using RtsPathing.Geometry;

namespace RtsPathing.Tools;

/// <summary>
/// Golden master for the simulation: runs fixed scenarios and writes every unit's full state at
/// checkpoints, with floats written exactly. Two runs of the same code on the same machine give
/// identical files, so comparing a snapshot taken before a change with one taken after shows
/// whether the change altered behaviour at all. Not portable between machines: trigonometry
/// can differ in the last bit between platforms.
/// </summary>
internal static class Snapshot
{
    public static int Write(string file)
    {
        var output = new StringBuilder();
        SmallGroups(output);
        CrowdsCrossing(output);
        File.WriteAllText(file, output.ToString());
        Console.WriteLine($"Wrote {file}");
        return 0;
    }

    /// <summary>100 units, circular formation: groups ordered around buildings, then everyone together, twice.</summary>
    private static void SmallGroups(StringBuilder output)
    {
        var s = new Scenario(unitCount: 100, seed: 42, new CircularFormation(GameConfig.FormationSpacing));

        s.Order(new WorldRect(-2000, -2000, 0, 0), new Vector2(1500, 1500));
        Dump(output, s, "small/order1");
        s.Run(2000);
        Dump(output, s, "small/after1");

        s.Order(new WorldRect(0, -2000, 2000, 2000), new Vector2(1500, 1400));
        s.Run(2000);
        Dump(output, s, "small/after2");

        s.Order(new WorldRect(-2500, -2500, 2500, 2500), new Vector2(-1000, -1500));
        s.Run(3000);
        Dump(output, s, "small/after3");

        s.Order(new WorldRect(-2500, -2500, 2500, 2500), new Vector2(-1000, -1500));
        s.Run(1000);
        Dump(output, s, "small/after4");
    }

    /// <summary>800 units, grid formation: two crowds sent through each other, then everyone to one point.</summary>
    private static void CrowdsCrossing(StringBuilder output)
    {
        var s = new Scenario(unitCount: 800, seed: 7, new GridFormation(GameConfig.FormationSpacing));

        s.Order(new WorldRect(-2500, -2500, 0, 2500), new Vector2(1200, 300));
        s.Order(new WorldRect(0, -2500, 2500, 2500), new Vector2(-1200, -300));
        for (int t = 0; t < 3000; t += 500)
        {
            s.Run(500);
            Dump(output, s, $"crowds/crossing t={t + 500}");
        }

        s.Order(new WorldRect(-5000, -5000, 5000, 5000), new Vector2(300, -2200));
        for (int t = 0; t < 3000; t += 500)
        {
            s.Run(500);
            Dump(output, s, $"crowds/together t={t + 500}");
        }
    }

    private static void Dump(StringBuilder output, Scenario s, string label)
    {
        output.Append("== ").Append(label).Append('\n');
        foreach (var u in s.Units)
        {
            output.AppendJoin(' ',
                F(u.Pos), F(u.Vel), F(u.Facing), u.HasTarget, F(u.Target), u.GroupId, u.IsGroupLeader,
                u.WasPushed, F(u.TotalPushDistance), F(u.PushRecoveryTimer), F(u.StuckTimer), F(u.RestPosition),
                u.CurrentWaypointIndex, u.Path == null ? "-" : string.Join(';', u.Path.Select(F)));
            output.Append('\n');
        }
    }

    // "R" round-trips the exact float, so any change in the last bit shows up.
    private static string F(float value) => value.ToString("R", CultureInfo.InvariantCulture);

    private static string F(Vector2 value) => F(value.X) + "," + F(value.Y);
}
