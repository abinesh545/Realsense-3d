using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

public class RegionDepthMaskTests
{
    [Fact]
    public void Crop_box_clears_above_floor_pixels_outside_it_and_keeps_the_floor()
    {
        // Camera 1 m above the floor looking straight down: camera X = world X, camera Y = −world Y, depth = 1 − Z.
        var camToWorld = new Matrix4x4(
            1, 0, 0, 0,
            0, -1, 0, 0,
            0, 0, -1, 0,
            0, 0, 1, 1);
        var intr = new CameraIntrinsics(4, 1, 1f, 1f, 0f, 0f, "none", []);
        // Pixels at x = 0..3 → world X = x · depth. 0: object inside box (z 0.2), 1: object outside box (z 0.2),
        // 2: floor outside box, 3: no depth.
        ushort[] depth = [800, 800, 1000, 0];
        // pixel 1: X = 1 · 0.8 = 0.8 (outside a 0.4 m box centred at 0); pixel 0: X = 0; pixel 2: floor at X = 2.
        var frame = new CapturedFrameSet
        {
            SerialNumber = "S", SourceKind = CameraSourceKind.Simulated, FrameNumber = 1, TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = [], ColorWidth = 0, ColorHeight = 0, ColorStride = 0, ColorFormat = CameraPixelFormat.Bgr24,
            DepthData = depth, DepthWidth = 4, DepthHeight = 1, DepthScaleMeters = 0.001f, IsDepthAlignedToColor = true,
            ColorIntrinsics = intr, DepthIntrinsics = intr, Quality = DepthQualityMetrics.Empty, MeasuredFps = 30
        };
        var region = new MeasurementRegion(true, 0, 0, 0, 0.4, 0.4, 0, 0.5);

        var masked = RegionDepthMask.Apply([frame], camToWorld, region, out int cleared);

        Assert.Equal(1, cleared);
        Assert.Equal((ushort)800, masked[0].DepthData[0]);
        Assert.Equal((ushort)0, masked[0].DepthData[1]);
        Assert.Equal((ushort)1000, masked[0].DepthData[2]);
        Assert.Equal((ushort)800, frame.DepthData[1]); // input untouched
    }
}
