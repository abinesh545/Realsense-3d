using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using Xunit;
using Xunit.Abstractions;

namespace DimensioningStudio.Tests;

public sealed class LuggageBoundFitTests
{
    private readonly ITestOutputHelper _output;

    public LuggageBoundFitTests(ITestOutputHelper output) => _output = output;

    private static List<Vector3> BuildFloorBox(float l, float w, float h, float yawDeg)
    {
        var points = new List<Vector3>();
        var yaw = Matrix4x4.CreateRotationZ(yawDeg * MathF.PI / 180f);
        TestScenes.AddBoxSurface(
            points,
            new Vector3(0f, 0f, h * 0.5f),
            new Vector3(l, w, h),
            spacing: 0.008f,
            includeTop: true,
            includeSides: true,
            includeBottom: false,
            yawRotation: yaw);
        return points;
    }

    [Fact]
    public void BoxFit_RecoversDimensionsAndYawOfRotatedBox()
    {
        var points = BuildFloorBox(0.50f, 0.30f, 0.22f, 27f);

        var fit = LuggageObjectFitter.Fit(points, LuggageFitMode.Box, seed: 7);

        _output.WriteLine($"box fit: ok={fit.Ok} mode={fit.Mode} L={fit.L:F4} B={fit.B:F4} H={fit.H:F4} yaw={fit.YawRadians * 180 / Math.PI:F2} reason={fit.Reason}");
        foreach (var (k, v) in fit.Diagnostics) _output.WriteLine($"  {k} = {v}");

        Assert.True(fit.Ok, fit.Reason);
        Assert.Equal("box", fit.Mode);
        Assert.InRange(fit.L, 0.495, 0.505);
        Assert.InRange(fit.B, 0.295, 0.305);
        Assert.InRange(fit.H, 0.215, 0.225);
        Assert.InRange(fit.YawRadians * 180.0 / Math.PI, 25.0, 29.0);
        Assert.InRange(fit.VolumeLitres, 32.0, 34.0);
        Assert.Equal(4, fit.CornersXy.Count);
        Assert.Equal(8, fit.CornersFloor.Count);
    }

    [Fact]
    public void BoxFit_RejectsTooFewPoints()
    {
        var fit = LuggageObjectFitter.Fit(
            [new Vector3(0, 0, 0.1f), new Vector3(0.1f, 0, 0.1f)],
            LuggageFitMode.Box);

        Assert.False(fit.Ok);
        Assert.Contains("too few", fit.Reason, StringComparison.OrdinalIgnoreCase);
    }

    [Fact]
    public void SoftFit_OnSoftBagScene_SuppressesTopHandles()
    {
        var (_, _, objectFloorPoints) = TestScenes.BuildSoftBagScene(yawDeg: -18f);

        var fit = LuggageObjectFitter.Fit(objectFloorPoints, LuggageFitMode.Soft);

        _output.WriteLine($"soft fit: ok={fit.Ok} mode={fit.Mode} L={fit.L:F4} B={fit.B:F4} H={fit.H:F4} yaw={fit.YawRadians * 180 / Math.PI:F2} reason={fit.Reason}");
        foreach (var (k, v) in fit.Diagnostics) _output.WriteLine($"  {k} = {v}");
        foreach (var w in fit.Warnings) _output.WriteLine($"  warning: {w}");

        Assert.True(fit.Ok, fit.Reason);
        Assert.Equal("soft", fit.Mode);
        // Body is 520×300×280 mm; the handles rise to 370 mm and must not inflate the height.
        Assert.InRange(fit.L, 0.512, 0.532);
        Assert.InRange(fit.B, 0.292, 0.308);
        Assert.InRange(fit.H, 0.270, 0.288);
        Assert.InRange(fit.YawRadians * 180.0 / Math.PI, -21.0, -15.0);
        Assert.True(fit.Diagnostics.ContainsKey("handle_removal_m"));
    }

    [Fact]
    public void SoftFit_OnFlatTopDuffel_RemovesHandlesButKeepsWideStrap()
    {
        // The duffel scene's shoulder strap is 35 mm wide and attached along the body side, so the
        // 28 mm XY opening cannot remove it; the 36 mm height opening still removes the handles.
        var (_, _, objectFloorPoints) = TestScenes.BuildDuffelScene(yawDeg: 10f);

        var fit = LuggageObjectFitter.Fit(objectFloorPoints, LuggageFitMode.Soft);

        _output.WriteLine($"soft duffel: ok={fit.Ok} L={fit.L:F4} B={fit.B:F4} H={fit.H:F4} yaw={fit.YawRadians * 180 / Math.PI:F2}");

        Assert.True(fit.Ok, fit.Reason);
        Assert.Equal("soft", fit.Mode);
        Assert.InRange(fit.L, 0.590, 0.610);
        Assert.InRange(fit.B, 0.325, 0.345);
        Assert.InRange(fit.H, 0.270, 0.290);
    }

    [Fact]
    public void AutoFit_OnFlatBox_SelectsBox()
    {
        var points = BuildFloorBox(0.40f, 0.28f, 0.18f, 12f);

        var fit = LuggageObjectFitter.Fit(points, LuggageFitMode.Auto, seed: 11);

        _output.WriteLine($"auto fit: ok={fit.Ok} mode={fit.Mode} L={fit.L:F4} B={fit.B:F4} H={fit.H:F4} reason={fit.Reason}");
        foreach (var (k, v) in fit.Diagnostics) _output.WriteLine($"  {k} = {v}");

        Assert.True(fit.Ok, fit.Reason);
        Assert.Equal("box", fit.Mode);
        Assert.InRange(fit.L, 0.395, 0.405);
        Assert.InRange(fit.B, 0.275, 0.285);
        Assert.InRange(fit.H, 0.175, 0.185);
    }

    [Fact]
    public void AutoFit_OnSoftBag_SelectsSoft()
    {
        var (_, _, objectFloorPoints) = TestScenes.BuildSoftBagScene(yawDeg: 18f);

        var fit = LuggageObjectFitter.Fit(objectFloorPoints, LuggageFitMode.Auto, seed: 5);

        _output.WriteLine($"auto soft bag: ok={fit.Ok} mode={fit.Mode} L={fit.L:F4} B={fit.B:F4} H={fit.H:F4} yaw={fit.YawRadians * 180 / Math.PI:F2} reason={fit.Reason}");
        foreach (var (k, v) in fit.Diagnostics) _output.WriteLine($"  {k} = {v}");

        Assert.True(fit.Ok, fit.Reason);
        Assert.Equal("soft", fit.Mode);
        Assert.InRange(fit.L, 0.512, 0.532);
        Assert.InRange(fit.B, 0.292, 0.308);
        Assert.InRange(fit.H, 0.270, 0.288);
    }

    [Fact]
    public void DimensionEngine_AutoFitMode_MeasuresBoxScene()
    {
        var (cloud, calibration) = TestScenes.BuildBoxScene(0.24f, 0.16f, 0.12f, yawDeg: 35f);
        var options = new MeasurementEngineOptions(FitMode: MeasurementFitMode.Auto);

        var result = new DimensionMeasurementEngine().MeasureObject(
            cloud, calibration, TestScenes.Intrinsics(), null, options: options);

        _output.WriteLine($"engine box: valid={result.IsValid} L={result.LengthMm:F1} W={result.WidthMm:F1} H={result.HeightMm:F1} notes={result.ValidationNotes}");

        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.InRange(result.LengthMm, 236, 244);
        Assert.InRange(result.WidthMm, 156, 164);
        Assert.InRange(result.HeightMm, 116, 124);
        Assert.Contains("Surface fit", result.ValidationNotes);
    }

    [Fact]
    public void IrregularEngine_SoftFitMode_MeasuresSoftBagScene()
    {
        var (cloud, calibration, _) = TestScenes.BuildSoftBagScene(yawDeg: 12f);
        var options = new IrregularMeasurementOptions(FitMode: MeasurementFitMode.Soft);

        var result = new IrregularObjectMeasurementEngine().MeasureObject(
            cloud, calibration, TestScenes.SceneIntrinsics, null,
            "Duffel Bag", MeasurementMode.ExternalDimensions, options: options);

        _output.WriteLine($"engine soft bag: valid={result.IsValid} L={result.LengthMm:F1} W={result.WidthMm:F1} H={result.HeightMm:F1} notes={result.ValidationNotes}");

        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.InRange(result.LengthMm, 512, 532);
        Assert.InRange(result.WidthMm, 292, 308);
        Assert.InRange(result.HeightMm, 270, 288);
        Assert.NotNull(result.MainBody);
        Assert.Contains("Surface fit", result.ValidationNotes);
    }

    [Fact]
    public void Engine_LegacyPcaMode_IsStillTheDefault()
    {
        var (cloud, calibration, _) = TestScenes.BuildDuffelScene(yawDeg: 0f);
        var result = new IrregularObjectMeasurementEngine().MeasureObject(
            cloud, calibration, TestScenes.SceneIntrinsics, null, "Duffel Bag");

        // Legacy external dimensions include the shoulder strap and top handles.
        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.DoesNotContain("Surface fit", result.ValidationNotes);
        Assert.InRange(result.LengthMm, 580, 618);
    }
}
