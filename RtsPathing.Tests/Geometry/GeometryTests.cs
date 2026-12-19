using RtsPathing.Geometry;

namespace RtsPathing.Tests.Geometry;

public class AnglesTests
{
    [Theory]
    [InlineData(0f, 0f)]
    [InlineData(MathF.PI * 1.5f, -MathF.PI * 0.5f)]
    [InlineData(-MathF.PI * 1.5f, MathF.PI * 0.5f)]
    [InlineData(MathF.PI * 4.25f, MathF.PI * 0.25f)]
    public void Normalize_WrapsIntoMinusPiToPi(float input, float expected)
    {
        Assert.Equal(expected, Angles.Normalize(input), 4);
    }

    [Fact]
    public void Of_And_ToDirection_RoundTrip()
    {
        var dir = Vector2.Normalize(new Vector2(-3, 4));
        TestHelpers.AssertClose(dir, Angles.ToDirection(Angles.Of(dir)));
    }
}

public class SegmentTests
{
    private readonly Segment _segment = new(new Vector2(0, 0), new Vector2(10, 0));

    [Theory]
    [InlineData(5, 3, 5, 0)]    // projects onto the middle
    [InlineData(-4, 2, 0, 0)]   // clamped to A
    [InlineData(15, -2, 10, 0)] // clamped to B
    public void ClosestPointTo_ProjectsAndClamps(float px, float py, float ex, float ey)
    {
        TestHelpers.AssertClose(new Vector2(ex, ey), _segment.ClosestPointTo(new Vector2(px, py)));
    }

    [Theory]
    [InlineData(5, -5, 5, 5, true)]     // crosses in the middle
    [InlineData(10, 0, 20, 5, true)]    // touches at B
    [InlineData(5, 1, 5, 5, false)]     // stops short
    [InlineData(2, 0, 8, 0, true)]      // collinear overlap
    [InlineData(12, 0, 20, 0, false)]   // collinear, no overlap
    [InlineData(0, 3, 10, 3, false)]    // parallel
    public void Intersects(float ax, float ay, float bx, float by, bool expected)
    {
        var other = new Segment(new Vector2(ax, ay), new Vector2(bx, by));
        Assert.Equal(expected, _segment.Intersects(other));
        Assert.Equal(expected, other.Intersects(_segment));
    }

    [Fact]
    public void DirectionAndNormal_ArePerpendicularUnitVectors()
    {
        TestHelpers.AssertClose(Vector2.UnitX, _segment.Direction);
        TestHelpers.AssertClose(Vector2.UnitY, _segment.Normal);
    }
}

public class WorldRectTests
{
    [Fact]
    public void FromCorners_AcceptsCornersInAnyOrder()
    {
        var rect = WorldRect.FromCorners(new Vector2(5, -1), new Vector2(-2, 3));
        Assert.Equal(new WorldRect(-2, -1, 5, 3), rect);
    }

    [Fact]
    public void Enclosing_CoversAllPoints()
    {
        var rect = WorldRect.Enclosing(new Vector2(1, 1), new Vector2(-3, 2), new Vector2(0, -4));
        Assert.Equal(new WorldRect(-3, -4, 1, 2), rect);
    }

    [Theory]
    [InlineData(0, 0, 0, true)]
    [InlineData(10, 10, 0, true)]   // edges are inside
    [InlineData(11, 5, 0, false)]
    [InlineData(11, 5, 1, true)]    // margin grows the rect
    public void Contains_RespectsMargin(float x, float y, float margin, bool expected)
    {
        var rect = new WorldRect(0, 0, 10, 10);
        Assert.Equal(expected, rect.Contains(new Vector2(x, y), margin));
    }

    [Fact]
    public void MayIntersectSegment_TrueForSegmentCrossingWithoutEndpointsInside()
    {
        var rect = new WorldRect(0, 0, 10, 10);
        Assert.True(rect.MayIntersectSegment(new Vector2(-5, 5), new Vector2(15, 5)));
    }

    [Fact]
    public void MayIntersectSegment_FalseForSegmentFarAway()
    {
        var rect = new WorldRect(0, 0, 10, 10);
        Assert.False(rect.MayIntersectSegment(new Vector2(20, 20), new Vector2(30, 25)));
    }
}
