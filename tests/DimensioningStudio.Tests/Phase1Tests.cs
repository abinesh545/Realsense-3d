using DimensioningStudio.Camera;
using DimensioningStudio.Camera.RealSense;
using DimensioningStudio.Camera.Simulation;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using Microsoft.Extensions.Logging.Abstractions;
using Xunit;

namespace DimensioningStudio.Tests;

public sealed class DepthQualityAnalyzerTests
{
    [Fact]
    public void EmptyDepth_ReturnsNoData()
    {
        var analyzer = new DepthQualityAnalyzer();
        var result = analyzer.Analyze([], 0, 0, 0.0001f);
        Assert.Equal(DepthQualityStatus.NoData, result.Status);
        Assert.Equal(0, result.ValidPixels);
    }

    [Fact]
    public void ValidD405RangeDepth_ReturnsGoodQuality()
    {
        var analyzer = new DepthQualityAnalyzer(new AppSettings
        {
            IdealMinRangeMeters = 0.07,
            IdealMaxRangeMeters = 0.50,
            ExtendedMaxRangeMeters = 1.00,
            MinValidDepthPercentage = 40.0
        });

        // 0.35 m at 0.0001 m/unit => raw 3500
        var depth = Enumerable.Repeat((ushort)3500, 64 * 48).ToArray();
        var result = analyzer.Analyze(depth, 64, 48, 0.0001f, sampleStride: 1);

        Assert.Equal(DepthQualityStatus.Good, result.Status);
        Assert.Equal(100.0, result.ValidPercentage);
        Assert.InRange(result.MedianDistanceMeters, 0.349, 0.351);
        Assert.InRange(result.CenterDistanceMeters, 0.349, 0.351);
    }

    [Fact]
    public void BeyondExtendedRange_ReturnsOutOfRange()
    {
        var analyzer = new DepthQualityAnalyzer(new AppSettings
        {
            IdealMinRangeMeters = 0.07,
            IdealMaxRangeMeters = 0.50,
            ExtendedMaxRangeMeters = 1.00
        });

        // 1.50 m => raw 15000
        var depth = Enumerable.Repeat((ushort)15000, 32 * 32).ToArray();
        var result = analyzer.Analyze(depth, 32, 32, 0.0001f, sampleStride: 1);

        Assert.Equal(DepthQualityStatus.OutOfRange, result.Status);
    }

    [Fact]
    public void TooClose_ReturnsOutOfRange()
    {
        var analyzer = new DepthQualityAnalyzer();
        // 0.04 m => raw 400 (below D405 7 cm min)
        var depth = Enumerable.Repeat((ushort)400, 32 * 32).ToArray();
        var result = analyzer.Analyze(depth, 32, 32, 0.0001f, sampleStride: 1);

        Assert.Equal(DepthQualityStatus.OutOfRange, result.Status);
    }

    [Fact]
    public void SparseDepthBelowThreshold_ReturnsPoor()
    {
        var analyzer = new DepthQualityAnalyzer(new AppSettings { MinValidDepthPercentage = 40.0 });
        var depth = new ushort[100];
        for (int i = 0; i < 20; i++) depth[i] = 3000;

        var result = analyzer.Analyze(depth, 10, 10, 0.0001f, sampleStride: 1);
        Assert.Equal(DepthQualityStatus.Poor, result.Status);
        Assert.InRange(result.ValidPercentage, 19.5, 20.5);
    }
}

public sealed class MeasurementModelTests
{
    [Fact]
    public void BoundingBoxVolumeLitres_MatchesSpecificationFormula()
    {
        // Example from spec: 750 mm x 500 mm x 300 mm = 112.5 litres
        var result = new MeasurementResult(
            Guid.NewGuid(),
            DateTimeOffset.UtcNow,
            "Suitcase",
            MeasurementMode.ExternalDimensions,
            LengthMm: 750,
            WidthMm: 500,
            HeightMm: 300,
            CameraSerialNumber: "TEST-001",
            CalibrationProfileId: null,
            ValidDepthPercentage: 90,
            IsValid: true,
            ValidationNotes: null);

        Assert.Equal(112.5, result.BoundingBoxVolumeLitres, precision: 6);
    }
}

[Collection("RealSenseHardware")]
public sealed class CameraBackendAndManagerTests
{
    [Fact]
    public void RealSenseProbe_LoadsNativeLibraryCleanly()
    {
        var check = RealSenseDiagnostics.Probe();
        Assert.True(check.IsAvailable, $"RealSense backend failed to initialize: {check.Message}");
        Assert.NotNull(check.SdkVersion);
    }

    [Fact]
    public async Task CameraManager_ConnectsStreamsAndDisconnectsSimulatedDevice()
    {
        var settings = new AppSettings { EnableSimulatedCamera = true };
        var rsProvider = new RealSenseCameraProvider(settings, NullLogger<RealSenseCameraProvider>.Instance, NullLoggerFactory.Instance);
        var simProvider = new SimulatedCameraProvider(settings);
        await using var manager = new CameraManager(rsProvider, simProvider, settings, NullLogger<CameraManager>.Instance);

        var devices = manager.RefreshDevices();
        var sim = Assert.Single(devices, d => d.IsSimulated);

        var frameReceived = new TaskCompletionSource<CapturedFrameSet>(TaskCreationOptions.RunContinuationsAsynchronously);
        manager.ActiveFrameReceived += (_, f) => frameReceived.TrySetResult(f);

        await manager.ConnectCameraAsync(sim.SerialNumber, new StreamProfileConfig(320, 240, 320, 240, 15));
        Assert.NotNull(manager.ActiveCamera);

        var frame = await frameReceived.Task.WaitAsync(TimeSpan.FromSeconds(5));
        Assert.Equal(CameraSourceKind.Simulated, frame.SourceKind);
        Assert.Equal(320, frame.ColorWidth);
        Assert.Equal(240, frame.DepthHeight);
        Assert.True(frame.Quality.ValidPercentage > 80.0);

        await manager.DisconnectCameraAsync(sim.SerialNumber);
        Assert.Null(manager.ActiveCamera);
        Assert.Empty(manager.ConnectedDevices);
    }

    [Fact]
    public async Task RealSenseHardware_IfConnected_StreamsAlignedRgbDepthFrames()
    {
        var settings = new AppSettings { EnableSimulatedCamera = false };
        var rsProvider = new RealSenseCameraProvider(settings, NullLogger<RealSenseCameraProvider>.Instance, NullLoggerFactory.Instance);
        var simProvider = new SimulatedCameraProvider(settings);
        await using var manager = new CameraManager(rsProvider, simProvider, settings, NullLogger<CameraManager>.Instance);

        var devices = manager.RefreshDevices();
        var hw = devices.FirstOrDefault(d => !d.IsSimulated);
        if (hw is null)
        {
            // No physical camera connected; skip hardware streaming check gracefully.
            return;
        }

        var frameTcs = new TaskCompletionSource<CapturedFrameSet>(TaskCreationOptions.RunContinuationsAsynchronously);
        int count = 0;
        manager.ActiveFrameReceived += (_, f) =>
        {
            if (Interlocked.Increment(ref count) >= 5)
            {
                frameTcs.TrySetResult(f);
            }
        };

        await manager.ConnectCameraAsync(hw.SerialNumber, new StreamProfileConfig(848, 480, 848, 480, 30, AlignDepthToColor: true, EnablePostProcessingFilters: true));
        var frame = await frameTcs.Task.WaitAsync(TimeSpan.FromSeconds(10));

        Assert.Equal(CameraSourceKind.RealSenseHardware, frame.SourceKind);
        Assert.Equal(848, frame.ColorWidth);
        Assert.Equal(480, frame.ColorHeight);
        Assert.Equal(848, frame.DepthWidth);
        Assert.Equal(480, frame.DepthHeight);
        Assert.True(frame.DepthScaleMeters > 0f && frame.DepthScaleMeters < 0.01f);
        Assert.True(frame.ColorIntrinsics.Fx > 100f);

        await manager.DisconnectCameraAsync(hw.SerialNumber);
        Assert.Empty(manager.ConnectedDevices);
    }
}
