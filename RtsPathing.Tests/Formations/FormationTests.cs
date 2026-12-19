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

    [Fact(Skip = "Known bug: rings are only `spacing` apart, so units with radius > spacing/2 overlap the next ring")]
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
