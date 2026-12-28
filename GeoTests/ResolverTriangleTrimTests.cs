
using CSG;
using GeoCore;

namespace GeoTests;

public class ResolverTriangleTrimTests
{
    [Fact]
    public void SharedCutSplitsReversedVerticalSegmentInOriginalOrder()
    {
        var points = new NewPointCreator();
        int a = points.GetIndex(new Rat3Hybrid(0, 0, 0));
        int b = points.GetIndex(new Rat3Hybrid(12, 0, 0));
        int c = points.GetIndex(new Rat3Hybrid(0, 12, 0));
        var forward = new ResolverTriangle(a, b, c, 0, points);
        var reverse = new ResolverTriangle(a, b, c, 1, points);
        var start = new Rat3Hybrid(2, 1, 0);
        var end = new Rat3Hybrid(2, 7, 0);
        var cut = new Rat3Hybrid(new BigRationalHybrid(2), new BigRationalHybrid(10, 3), BigRationalHybrid.Zero);

        forward.AddSegment(new PointPair(start, end));
        forward.AddSegment(new PointPair(new Rat3Hybrid(1, 3, 0), new Rat3Hybrid(4, 4, 0)));
        reverse.AddSegment(new PointPair(end, start));

        ResolverTriangle.ArrangeTrimSegments(new[] { forward, reverse }, points);

        Assert.Collection(reverse.insertedSegments,
            segment =>
            {
                Assert.Equal(end, segment.A);
                Assert.Equal(cut, segment.B);
            },
            segment =>
            {
                Assert.Equal(cut, segment.A);
                Assert.Equal(start, segment.B);
            });
    }
}
