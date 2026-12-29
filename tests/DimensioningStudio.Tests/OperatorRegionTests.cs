using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

/// <summary>The operator ROI must also crop the cloud for the rectangular (Box / Package) pipeline.</summary>
public class OperatorRegionTests
{
    private static readonly CameraIntrinsics Intr = new(848, 480, 430f, 430f, 424f, 240f, "none", []);

    private static PointCloudData Cloud(params Vector3[] pts) => new()
    {
        Points = pts, ColorsRgb = [], SourceWidth = 848, SourceHeight = 480, SampledPixelCount = pts.Length,
        FilteredOutCount = 0, PixelStride = 1, MinBoundsMeters = Vector3.Zero, MaxBoundsMeters = Vector3.Zero,
        MeanDepthMeters = 0, GenerationMilliseconds = 0, TimestampUtc = DateTimeOffset.UtcNow,
        CameraSerialNumber = "test", IsSimulated = true
    };

    // At z = 0.5 m, x = 0 projects to u = 424 (image centre); x = 0.2 m projects to u = 596.
    private static readonly Vector3 Centre = new(0f, 0f, 0.5f);
    private static readonly Vector3 Right = new(0.2f, 0f, 0.5f);
    private static readonly ImageRegion CentreBox = new(400, 220, 50, 40);

    [Fact]
    public void IncludeOnly_keeps_points_inside_the_rectangle()
    {
        var c = CaptureMeasurementService.ApplyOperatorRegion(
            Cloud(Centre, Right), Intr, new OperatorBoundaryCorrection(BoundaryCorrectionMode.IncludeOnly, CentreBox));
        Assert.Equal([Centre], c.Points);
    }

    [Fact]
    public void ExcludeInside_drops_points_inside_the_rectangle()
    {
        var c = CaptureMeasurementService.ApplyOperatorRegion(
            Cloud(Centre, Right), Intr, new OperatorBoundaryCorrection(BoundaryCorrectionMode.ExcludeInside, CentreBox));
        Assert.Equal([Right], c.Points);
    }

    [Fact]
    public void No_correction_returns_the_cloud_unchanged()
    {
        var cloud = Cloud(Centre, Right);
        Assert.Same(cloud, CaptureMeasurementService.ApplyOperatorRegion(cloud, Intr, OperatorBoundaryCorrection.None));
        Assert.Same(cloud, CaptureMeasurementService.ApplyOperatorRegion(
            cloud, null, new OperatorBoundaryCorrection(BoundaryCorrectionMode.IncludeOnly, CentreBox)));
    }
}
