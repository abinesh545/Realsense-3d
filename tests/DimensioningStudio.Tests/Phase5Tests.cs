using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

public sealed class Phase5MeasurementWorkflowTests
{
    [Fact]
    public void Pipeline_BoxCategory_UsesRectangularEngine_AcrossMultipleFrames()
    {
        var (cloud, calibration) = TestScenes.BuildBoxScene(0.240f, 0.160f, 0.120f, yawDeg: 20f);
        var intrinsics = TestScenes.Intrinsics();
        var pipeline = new MeasurementPipeline();

        Assert.False(MeasurementPipeline.IsIrregularCategory("Box / Package"));
        Assert.True(MeasurementPipeline.IsIrregularCategory("Suitcase / Luggage"));

        var frames = Enumerable.Range(0, 3).Select(_ => new FrameMeasurementInput(cloud)).ToList();
        var result = pipeline.Measure(
            frames, calibration, intrinsics, DepthQualityMetrics.Empty,
            "Box / Package", MeasurementMode.ExternalDimensions);

        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.InRange(result.LengthMm, 236, 244);
        Assert.InRange(result.WidthMm, 156, 164);
        Assert.InRange(result.HeightMm, 116, 124);
        Assert.Null(result.MainBody);
        Assert.False(result.UsesIrregularPipeline);
        Assert.Equal("Box / Package", result.ObjectCategory);
        Assert.Equal(calibration.Id, result.CalibrationProfileId);
        Assert.Equal(0, result.Quality!.RepeatabilitySpreadMm, 2);
    }

    [Fact]
    public void Pipeline_IrregularCategory_UsesIrregularEngine_AndReportsRepeatability()
    {
        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene(yawDeg: 10f);
        var intrinsics = TestScenes.SceneIntrinsics;
        var pipeline = new MeasurementPipeline();

        var frames = Enumerable.Range(0, 3).Select(_ => new FrameMeasurementInput(cloud)).ToList();
        var result = pipeline.Measure(
            frames, calibration, intrinsics, null,
            "Suitcase / Luggage", MeasurementMode.ExternalDimensions);

        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.NotNull(result.MainBody);
        Assert.True(result.UsesIrregularPipeline);
        Assert.False(result.IsAiSegmented);
        Assert.Equal("Geometric depth selection (no mask)", result.SegmentationBackend);
        Assert.Equal(0, result.Quality!.RepeatabilitySpreadMm, 2);
    }

    [Fact]
    public void Pipeline_NoisyFrames_ReportsRepeatabilitySpreadWarning()
    {
        var (cloudA, calibration) = TestScenes.BuildBoxScene(0.240f, 0.160f, 0.120f, yawDeg: 0f);
        var (cloudB, _) = TestScenes.BuildBoxScene(0.256f, 0.160f, 0.120f, yawDeg: 0f);
        var pipeline = new MeasurementPipeline();

        var frames = new List<FrameMeasurementInput>
        {
            new(cloudA),
            new(cloudB),
            new(cloudA)
        };

        var result = pipeline.Measure(
            frames, calibration, TestScenes.Intrinsics(), DepthQualityMetrics.Empty,
            "Box / Package", MeasurementMode.ExternalDimensions);

        Assert.True(result.Quality!.RepeatabilitySpreadMm > 10.0, $"Spread was {result.Quality.RepeatabilitySpreadMm} mm");
        Assert.Contains(result.Quality.Warnings, w => w.Contains("frame-to-frame variation"));
        Assert.InRange(result.LengthMm, 240, 256);
    }

    [Fact]
    public void StabilityEvaluator_ComputesMaxAxisSpread_AndIgnoresInvalidFrames()
    {
        var valid1 = MakeResult(240, 160, 120);
        var valid2 = MakeResult(244, 162, 119);
        var invalid = MakeResult(0, 0, 0, isValid: false);

        double spread = MeasurementStabilityEvaluator.ComputeRepeatabilitySpreadMm([valid1, valid2, invalid]);

        Assert.Equal(4.0, spread, 2);
        Assert.Equal(0.0, MeasurementStabilityEvaluator.ComputeRepeatabilitySpreadMm([valid1]), 2);
    }

    [Fact]
    public void MeasurementResult_UnitConversions_AreConsistent()
    {
        var r = MakeResult(254.0, 101.6, 100.0);

        Assert.Equal(25.4, r.LengthCm, 6);
        Assert.Equal(10.0, r.LengthInches, 6);
        Assert.Equal(4.0, r.WidthInches, 6);
        Assert.Equal(2.58064, r.BoundingBoxVolumeLitres, 4); // 254 * 101.6 * 100 / 1e6
    }

    private static MeasurementResult MakeResult(double l, double w, double h, bool isValid = true) => new(
        Guid.NewGuid(), DateTimeOffset.UtcNow, "Box / Package", MeasurementMode.ExternalDimensions,
        l, w, h, "TEST", null, 99.0, isValid, null);
}
