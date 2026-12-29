using System.Numerics;
using DimensioningStudio.Camera;
using DimensioningStudio.Camera.RealSense;
using DimensioningStudio.Camera.Simulation;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Vision;
using Microsoft.Extensions.Logging.Abstractions;
using Xunit;

namespace DimensioningStudio.Tests;

[Collection("RealSenseHardware")]
public sealed class PointCloudGeneratorTests
{
    private static CameraIntrinsics TestIntrinsics(int w = 640, int h = 480) =>
        new(w, h, Fx: 500f, Fy: 500f, Ppx: 320f, Ppy: 240f, "None", []);

    private static CapturedFrameSet BuildSyntheticFrame(
        int w,
        int h,
        ushort[] depth,
        byte[]? bgrColor = null,
        float scale = 0.0001f)
    {
        var color = bgrColor ?? new byte[w * h * 3];
        var intr = new CameraIntrinsics(w, h, Fx: w, Fy: h, Ppx: w / 2f, Ppy: h / 2f, "None", []);
        return new CapturedFrameSet
        {
            SerialNumber = "UNIT-TEST",
            SourceKind = CameraSourceKind.Simulated,
            FrameNumber = 1,
            TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = color,
            ColorWidth = w,
            ColorHeight = h,
            ColorStride = w * 3,
            ColorFormat = CameraPixelFormat.Bgr24,
            DepthData = depth,
            DepthWidth = w,
            DepthHeight = h,
            DepthScaleMeters = scale,
            IsDepthAlignedToColor = true,
            ColorIntrinsics = intr,
            DepthIntrinsics = intr,
            Quality = DepthQualityMetrics.Empty,
            MeasuredFps = 30
        };
    }

    [Fact]
    public void DeprojectPixel_PrincipalPoint_MapsToOpticalAxis()
    {
        var gen = new PointCloudGenerator();
        var intr = TestIntrinsics();
        var pt = gen.DeprojectPixel(320, 240, 0.40f, intr);

        Assert.Equal(0f, pt.X, precision: 5);
        Assert.Equal(0f, pt.Y, precision: 5);
        Assert.Equal(0.40f, pt.Z, precision: 5);
    }

    [Fact]
    public void DeprojectPixel_KnownOffset_MatchesPinholeGeometry()
    {
        var gen = new PointCloudGenerator();
        var intr = TestIntrinsics();
        // dx = +250 px => x = 250 / 500 * 0.40 = +0.20 m
        // dy = -125 px => y = -125 / 500 * 0.40 = -0.10 m
        var pt = gen.DeprojectPixel(570, 115, 0.40f, intr);

        Assert.Equal(0.20f, pt.X, precision: 5);
        Assert.Equal(-0.10f, pt.Y, precision: 5);
        Assert.Equal(0.40f, pt.Z, precision: 5);
    }

    [Fact]
    public void Generate_ClipsOutOfRangeAndInvalidPixels()
    {
        var gen = new PointCloudGenerator();
        ushort[] depth =
        [
            0,      // invalid
            300,    // 0.03 m (too close)
            3500,   // 0.35 m (valid)
            15000   // 1.50 m (too far)
        ];
        var frame = BuildSyntheticFrame(2, 2, depth);
        var cloud = gen.Generate(frame, new PointCloudGenerationOptions(
            PixelStride: 1,
            MinDistanceMeters: 0.07,
            MaxDistanceMeters: 1.00,
            EnableOutlierFilter: false));

        Assert.Equal(1, cloud.PointCount);
        Assert.Equal(3, cloud.FilteredOutCount);
        Assert.InRange(cloud.Points[0].Z, 0.349f, 0.351f);
    }

    [Fact]
    public void Generate_ConvertsBgrToRgbAccurately()
    {
        var gen = new PointCloudGenerator();
        var depth = new ushort[] { 3000 };
        var bgr = new byte[] { 10, 120, 240 }; // B=10, G=120, R=240
        var frame = BuildSyntheticFrame(1, 1, depth, bgr);

        var cloud = gen.Generate(frame, new PointCloudGenerationOptions(PixelStride: 1, EnableOutlierFilter: false));
        Assert.Equal(1, cloud.PointCount);
        Assert.Equal((byte)240, cloud.ColorsRgb[0]); // R
        Assert.Equal((byte)120, cloud.ColorsRgb[1]); // G
        Assert.Equal((byte)10, cloud.ColorsRgb[2]);  // B
    }

    [Fact]
    public void Generate_OutlierFilter_RemovesIsolatedDepthSpike()
    {
        var gen = new PointCloudGenerator();
        const int w = 5, h = 5;
        var depth = Enumerable.Repeat((ushort)4000, w * h).ToArray(); // smooth plane at 0.40 m
        depth[(2 * w) + 2] = 7500; // isolated flying pixel at 0.75 m

        var frame = BuildSyntheticFrame(w, h, depth);
        var cloud = gen.Generate(frame, new PointCloudGenerationOptions(
            PixelStride: 1,
            MinDistanceMeters: 0.07,
            MaxDistanceMeters: 1.20,
            EnableOutlierFilter: true,
            DepthJumpThresholdMeters: 0.04));

        Assert.Equal((w * h) - 1, cloud.PointCount);
        Assert.DoesNotContain(cloud.Points, p => p.Z > 0.50f);
    }

    [Fact]
    public void Colorizer_ProducesExpectedLengthForAllModes()
    {
        var gen = new PointCloudGenerator();
        var depth = Enumerable.Repeat((ushort)3800, 16).ToArray();
        var frame = BuildSyntheticFrame(4, 4, depth);
        var cloud = gen.Generate(frame, new PointCloudGenerationOptions(PixelStride: 1));

        foreach (var mode in Enum.GetValues<PointCloudColorMode>())
        {
            var colors = PointCloudColorizer.ComputeDisplayColors(cloud, mode);
            Assert.Equal(cloud.PointCount * 3, colors.Length);
        }
    }

    [Fact]
    public async Task RealSenseHardware_IfConnected_GeneratesValidMetricPointCloud()
    {
        var settings = new AppSettings { EnableSimulatedCamera = false };
        var rsProvider = new RealSenseCameraProvider(settings, NullLogger<RealSenseCameraProvider>.Instance, NullLoggerFactory.Instance);
        var simProvider = new SimulatedCameraProvider(settings);
        await using var manager = new CameraManager(rsProvider, simProvider, settings, NullLogger<CameraManager>.Instance);

        var hw = manager.RefreshDevices().FirstOrDefault(d => !d.IsSimulated);
        if (hw is null) return;

        var tcs = new TaskCompletionSource<CapturedFrameSet>(TaskCreationOptions.RunContinuationsAsynchronously);
        int count = 0;
        manager.ActiveFrameReceived += (_, f) =>
        {
            if (Interlocked.Increment(ref count) >= 5) tcs.TrySetResult(f);
        };

        await manager.ConnectCameraAsync(hw.SerialNumber, new StreamProfileConfig(848, 480, 848, 480, 30, AlignDepthToColor: true));
        var frame = await tcs.Task.WaitAsync(TimeSpan.FromSeconds(10));
        await manager.DisconnectCameraAsync(hw.SerialNumber);

        var gen = new PointCloudGenerator();
        var cloud = gen.Generate(frame, new PointCloudGenerationOptions(PixelStride: 6, MaxPointCount: 16_000, EnableOutlierFilter: true));

        Assert.True(cloud.SampledPixelCount > 1000);
        Assert.Equal(cloud.PointCount * 3, cloud.ColorsRgb.Length);
        Assert.True(cloud.GenerationMilliseconds >= 0);
    }
}
