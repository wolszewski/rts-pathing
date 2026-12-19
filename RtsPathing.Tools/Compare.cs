namespace RtsPathing.Tools;

internal static class Compare
{
    /// <summary>Exit code 0 if the files are identical, 1 with the first difference otherwise.</summary>
    public static int Files(string expectedFile, string actualFile)
    {
        var expected = File.ReadAllLines(expectedFile);
        var actual = File.ReadAllLines(actualFile);
        string section = "(start)";
        int differing = 0;
        int firstDifference = -1;

        for (int i = 0; i < Math.Max(expected.Length, actual.Length); i++)
        {
            string? e = i < expected.Length ? expected[i] : null;
            string? a = i < actual.Length ? actual[i] : null;
            if (e != a)
            {
                differing++;
                if (firstDifference < 0)
                    firstDifference = i;
            }
            else if (firstDifference < 0 && e!.StartsWith("== "))
            {
                section = e[3..];
            }
        }

        if (differing == 0)
        {
            Console.WriteLine($"Identical ({expected.Length} lines).");
            return 0;
        }

        Console.WriteLine($"{differing} of {Math.Max(expected.Length, actual.Length)} lines differ. First at line {firstDifference + 1}, in section \"{section}\":");
        Console.WriteLine($"  expected: {Shorten(expected.ElementAtOrDefault(firstDifference))}");
        Console.WriteLine($"  actual:   {Shorten(actual.ElementAtOrDefault(firstDifference))}");
        return 1;
    }

    private static string Shorten(string? line) =>
        line == null ? "(missing)" : line.Length <= 160 ? line : line[..160] + "…";
}
