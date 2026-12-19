using RtsPathing.Formations;
using RtsPathing.Units;

namespace RtsPathing.Tests.Formations;

public class FormationLayoutTests
{
    public static TheoryData<IFormation> Formations => [new CircularFormation(20f), new GridFormation(20f)];

    private static readonly Vector2 Center = new(100, -50);

    [Theory]
    [MemberData(nameof(Formations))]
    public void NoUnits_NoSlots(IFormation formation)
    {
        Assert.Empty(formation.Calculate(Center, []));
    }

    [Theory]
    [MemberData(nameof(Formations))]
    public void SingleUnit_GoesToCenter(IFormation formation)
    {
        Assert.Equal([Center], formation.Calculate(Center, [7f]));
    }

    [Theory]
    [MemberData(nameof(Formations))]
    public void ReturnsOneSlotPerUnit(IFormation formation)
    {
        var radii = RandomRadii(37);
        Assert.Equal(radii.Length, formation.Calculate(Center, radii).Length);
    }

    [Fact]
    public void GridFormation_SlotsDoNotOverlap_ForMixedUnitSizes()
    {
        var radii = RandomRadii(50);
        AssertNoOverlap(new GridFormation(20f).Calculate(Center, radii), radii.Max());
    }

    [Fact]
    public void CircularFormation_SlotsDoNotOverlap_ForSmallUnits()
    {
        var radii = Enumerable.Repeat(8f, 50).ToArray();
        AssertNoOverlap(new CircularFormation(20f).Calculate(Center, radii), 8f);
    }

    [Fact]
    public void CircularFormation_SlotsDoNotOverlap_ForLargeUnits()
    {
        var radii = Enumerable.Repeat(14f, 50).ToArray();
        AssertNoOverlap(new CircularFormation(20f).Calculate(Center, radii), 14f);
    }

    /// <summary>Slots are not matched to units yet, so every pair must fit the largest unit.</summary>
    private static void AssertNoOverlap(Vector2[] slots, float largestRadius)
    {
        for (int i = 0; i < slots.Length; i++)
        for (int j = i + 1; j < slots.Length; j++)
            Assert.True(Vector2.Distance(slots[i], slots[j]) >= largestRadius * 2f - 0.01f, $"Slots {i} and {j} overlap");
    }

    [Fact]
    public void GridFormation_IsCenteredOnTarget()
    {
        var slots = new GridFormation(20f).Calculate(Center, Enumerable.Repeat(5f, 9).ToArray());
        var average = slots.Aggregate(Vector2.Zero, (sum, p) => sum + p) / slots.Length;
        TestHelpers.AssertClose(Center, average);
    }

    [Fact]
    public void CircularFormation_FirstRingSurroundsCenterUnit()
    {
        var slots = new CircularFormation(20f).Calculate(Center, Enumerable.Repeat(5f, 7).ToArray());

        Assert.Equal(Center, slots[0]);
        var ringDistances = slots.Skip(1).Select(s => Vector2.Distance(Center, s)).ToArray();
        Assert.All(ringDistances, d => Assert.Equal(ringDistances[0], d, 3));
    }

    private static float[] RandomRadii(int count)
    {
        var rng = new Random(1);
        return Enumerable.Range(0, count).Select(_ => 4f + (float)rng.NextDouble() * 10f).ToArray();
    }
}

public class FormationAssignerTests
{
    [Fact]
    public void Assign_GivesEachUnitAClosestFreeSlot_AndSharedGroup()
    {
        var a = new Unit(new Vector2(0, 0), 5);
        var b = new Unit(new Vector2(100, 0), 5);
        Vector2[] slots = [new(110, 0), new(10, 0)];

        int groupId = new FormationAssigner().Assign([a, b], slots);

        Assert.Equal(new Vector2(10, 0), a.Target);
        Assert.Equal(new Vector2(110, 0), b.Target);
        Assert.All(new[] { a, b }, u =>
        {
            Assert.True(u.HasTarget);
            Assert.Equal(groupId, u.GroupId);
        });
    }

    [Fact]
    public void Assign_EachSlotUsedOnce_EvenIfSameSlotIsClosestForAll()
    {
        var units = new[] { new Unit(Vector2.Zero, 5), new Unit(new Vector2(1, 0), 5) };
        Vector2[] slots = [new(0, 0), new(500, 0)];

        new FormationAssigner().Assign(units, slots);

        Assert.Equal(new Vector2(0, 0), units[0].Target);
        Assert.Equal(new Vector2(500, 0), units[1].Target);
    }

    [Fact]
    public void Assign_NewGroupIdEachTime()
    {
        var assigner = new FormationAssigner();
        var unit = new Unit(Vector2.Zero, 5);

        int first = assigner.Assign([unit], [Vector2.One]);
        int second = assigner.Assign([unit], [Vector2.One]);

        Assert.NotEqual(first, second);
        Assert.True(first > 0, "Group ids must be positive; 0 means no group");
    }

    [Fact]
    public void Assign_MismatchedCounts_Throws()
    {
        Assert.Throws<ArgumentException>(() => new FormationAssigner().Assign([new Unit(Vector2.Zero, 5)], []));
    }
}

public class FormationAssignerEquivalenceTests
{
    /// <summary>The original O(n²) rule: in selection order, take the closest free slot, the lowest index on ties.</summary>
    private static int[] BruteForce(Vector2[] unitPositions, Vector2[] slots)
    {
        var free = Enumerable.Range(0, slots.Length).ToList();
        var result = new int[unitPositions.Length];
        for (int u = 0; u < unitPositions.Length; u++)
        {
            int best = 0;
            for (int i = 1; i < free.Count; i++)
                if (Vector2.DistanceSquared(unitPositions[u], slots[free[i]]) < Vector2.DistanceSquared(unitPositions[u], slots[free[best]]))
                    best = i;
            result[u] = free[best];
            free.RemoveAt(best);
        }
        return result;
    }

    private static int[] TakeAll(IFreeSlots free, Vector2[] unitPositions) =>
        unitPositions.Select(free.TakeClosest).ToArray();

    /// <summary>Both free-slot implementations pick exactly the same slots as the original rule, and so does the assigner.</summary>
    private static void AssertSameAsBruteForce(Vector2[] unitPositions, Vector2[] slots)
    {
        var expected = BruteForce(unitPositions, slots);

        Assert.Equal(expected, TakeAll(new FreeSlotList(slots), unitPositions));
        Assert.Equal(expected, TakeAll(new FreeSlotTree(slots), unitPositions));

        var units = unitPositions.Select(p => new Unit(p, 5)).ToArray();
        new FormationAssigner().Assign(units, slots);
        Assert.Equal(expected.Select(i => slots[i]), units.Select(u => u.Target));
    }

    private static Vector2[] RandomPoints(Random rng, int count, Vector2 center, float spread) =>
        Enumerable.Range(0, count)
            .Select(_ => center + new Vector2((float)(rng.NextDouble() * 2 - 1) * spread, (float)(rng.NextDouble() * 2 - 1) * spread))
            .ToArray();

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void FarAwayArmy_IntoGridFormation(int seed)
    {
        var rng = new Random(seed);
        var radii = Enumerable.Range(0, 400).Select(_ => 4f + (float)rng.NextDouble() * 10f).ToArray();
        var slots = new GridFormation(20f).Calculate(new Vector2(1000, 1600), radii);

        AssertSameAsBruteForce(RandomPoints(rng, 400, new Vector2(-3000, -2000), 400), slots);
    }

    [Theory]
    [InlineData(4)]
    [InlineData(5)]
    public void UnitsScatteredAroundAndInsideACircularFormation(int seed)
    {
        var rng = new Random(seed);
        var radii = Enumerable.Range(0, 300).Select(_ => 4f + (float)rng.NextDouble() * 10f).ToArray();
        var slots = new CircularFormation(20f).Calculate(Vector2.Zero, radii);

        AssertSameAsBruteForce(RandomPoints(rng, 300, Vector2.Zero, 3000), slots);
    }

    [Fact]
    public void ExactTies_GoToTheLowestSlotIndex()
    {
        // A lattice of slots, with units on cell centres and edge midpoints: many equally close slots.
        var slots = new List<Vector2>();
        for (int y = 0; y < 10; y++)
            for (int x = 0; x < 10; x++)
                slots.Add(new Vector2(x * 20, y * 20));
        var units = new List<Vector2>();
        for (int i = 0; i < 100; i++)
            units.Add(new Vector2(i % 10 * 20 + (i % 3 == 0 ? 10 : 0), i / 10 * 20 + (i % 2 == 0 ? 10 : 0)));

        AssertSameAsBruteForce(units.ToArray(), slots.ToArray());
    }

    [Fact]
    public void DuplicateSlotPositions_AndUnitsOnTopOfSlots()
    {
        Vector2[] slots = [new(5, 5), new(5, 5), new(0, 0), new(5, 5), new(-40, 7)];
        Vector2[] units = [new(5, 5), new(5, 5), new(5, 5), new(0, 0), new(1000, 1000)];

        AssertSameAsBruteForce(units, slots);
    }

    [Fact]
    public void LargeFormation_WhereTheAssignerUsesTheTree()
    {
        var rng = new Random(9);
        var radii = Enumerable.Range(0, 3000).Select(_ => 4f + (float)rng.NextDouble() * 10f).ToArray();
        var slots = new GridFormation(20f).Calculate(new Vector2(1000, 1600), radii);

        AssertSameAsBruteForce(RandomPoints(rng, 3000, new Vector2(-2000, -2000), 1500), slots);
    }

    [Fact]
    public void AllSlotsOnOnePoint()
    {
        var slots = Enumerable.Repeat(new Vector2(3, 3), 20).ToArray();
        var units = Enumerable.Range(0, 20).Select(i => new Vector2(i * 7, -i)).ToArray();

        AssertSameAsBruteForce(units, slots);
    }
}

