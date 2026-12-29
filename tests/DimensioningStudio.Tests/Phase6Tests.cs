using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

public sealed class Phase6IrregularObjectTests
{
    // ------------------------------------------------------------------ main-body vs external (suitcase)

    [Theory]
    [InlineData(0f)]
    [InlineData(25f)]
    public void Suitcase_MeasuresExternalAndMainBodyDimensions(float yawDeg)
    {
        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene(yawDeg);
        var engine = new IrregularObjectMeasurementEngine();

        var result = engine.MeasureObject(
            cloud, calibration, TestScenes.SceneIntrinsics, null,
            "Suitcase / Luggage", MeasurementMode.ExternalDimensions);

        Assert.True(result.IsValid, result.ValidationNotes);

        // External: includes wheels, telescopic handle (top 600 mm) and the 22 mm side carry handle (length 382 mm).
        Assert.InRange(result.LengthMm, 365, 400);
        Assert.InRange(result.WidthMm, 208, 234);
        Assert.InRange(result.HeightMm, 580, 610);

        // Main body: shell only — 360 × 220 × 420 mm.
        Assert.NotNull(result.MainBody);
        var mb = result.MainBody!;
        Assert.InRange(mb.LengthMm, 342, 378);
        Assert.InRange(mb.WidthMm, 208, 232);
        Assert.InRange(mb.HeightMm, 395, 440);
        Assert.InRange(mb.BaseHeightMm, 30, 55);
        Assert.True(mb.PointCount > 1000);
        Assert.Equal("Suitcase / Luggage", result.ObjectCategory);
        Assert.True(result.UsesIrregularPipeline);
        Assert.False(result.IsAiSegmented);
        Assert.False(result.OperatorCorrected);
        Assert.NotNull(result.BoundingBox);
        Assert.Equal(8, result.BoundingBox!.CornersCameraMeters.Length);
    }

    [Fact]
    public void Suitcase_ModeMainBody_IsValidAndRetainsExternalDimensions()
    {
        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene(yawDeg: 12f);
        var engine = new IrregularObjectMeasurementEngine();

        var result = engine.MeasureObject(
            cloud, calibration, TestScenes.SceneIntrinsics, null,
            "Suitcase / Luggage", MeasurementMode.MainBodyDimensions);

        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.Equal(MeasurementMode.MainBodyDimensions, result.Mode);
        Assert.NotNull(result.MainBody);
        Assert.True(result.MainBody!.HeightMm < result.HeightMm - 100, "Main-body height must exclude wheels and telescopic handle.");
        Assert.True(result.MainBody.LengthMm < result.LengthMm - 10, "Main-body length must exclude the side handle.");
    }

    // ------------------------------------------------------------------ duffel bag (soft body + straps)

    [Theory]
    [InlineData(0f)]
    [InlineData(18f)]
    public void DuffelBag_MainBodyExcludesTopHandlesAndShoulderStrap(float yawDeg)
    {
        var (cloud, calibration, _) = TestScenes.BuildDuffelScene(yawDeg);
        var engine = new IrregularObjectMeasurementEngine();

        var result = engine.MeasureObject(
            cloud, calibration, TestScenes.SceneIntrinsics, null,
            "Duffel Bag", MeasurementMode.ExternalDimensions);

        Assert.True(result.IsValid, result.ValidationNotes);

        // External includes the shoulder strap (600 mm long, 335 mm wide) and top handles (370 mm tall).
        Assert.InRange(result.LengthMm, 580, 618);
        Assert.InRange(result.WidthMm, 318, 350);
        Assert.InRange(result.HeightMm, 352, 385);

        // Main body is the 520 × 300 × 280 mm bag itself.
        Assert.NotNull(result.MainBody);
        var mb = result.MainBody!;
        Assert.InRange(mb.LengthMm, 495, 540);
        Assert.InRange(mb.WidthMm, 280, 318);
        Assert.InRange(mb.HeightMm, 255, 298);
        Assert.InRange(mb.BaseHeightMm, 0, 25);
    }

    // ------------------------------------------------------------------ operator boundary correction

    [Fact]
    public void OperatorCorrection_ExcludeInside_RemovesSideHandleProtrusion()
    {
        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene(yawDeg: 0f);
        var intrinsics = TestScenes.SceneIntrinsics;
        var floorToCamera = TestScenes.FloorToCamera();

        // ROI tightly covering the side carry handle region (x 0.17..0.21, y -0.06..0.06, z 0.24..0.30).
        var handleRegionPoints = new List<Vector3>();
        foreach (float x in new[] { 0.17f, 0.21f })
            foreach (float y in new[] { -0.06f, 0.06f })
                foreach (float z in new[] { 0.24f, 0.30f })
                    handleRegionPoints.Add(new Vector3(x, y, z));
        var roi = TestScenes.ProjectFloorPointsToRegion(handleRegionPoints, floorToCamera, intrinsics, pad: 0);
        var correction = new OperatorBoundaryCorrection(BoundaryCorrectionMode.ExcludeInside, roi);

        var engine = new IrregularObjectMeasurementEngine();
        var baseline = engine.MeasureObject(cloud, calibration, intrinsics, null, "Suitcase / Luggage");
        var corrected = engine.MeasureObject(cloud, calibration, intrinsics, null, "Suitcase / Luggage",
            correction: correction);

        Assert.True(baseline.IsValid, baseline.ValidationNotes);
        Assert.True(corrected.IsValid, corrected.ValidationNotes);
        Assert.True(corrected.OperatorCorrected);
        Assert.Contains("Operator boundary correction applied", corrected.ValidationNotes);
        Assert.True(baseline.LengthMm > 372, $"Baseline length was {baseline.LengthMm}");
        Assert.InRange(corrected.LengthMm, 345, 372); // handle removed → shell length 360 mm
        Assert.True(corrected.LengthMm < baseline.LengthMm - 10, $"Corrected {corrected.LengthMm} vs baseline {baseline.LengthMm}");
        Assert.NotNull(corrected.MainBody);
        Assert.InRange(corrected.MainBody!.LengthMm, 342, 378);
        Assert.True(corrected.ObjectPointCount < baseline.ObjectPointCount);
    }

    [Fact]
    public void OperatorCorrection_IncludeOnly_IsolatesLeftHalfOfObject()
    {
        var (cloud, calibration, objectFloorPoints) = TestScenes.BuildSuitcaseScene(yawDeg: 0f);
        var intrinsics = TestScenes.SceneIntrinsics;
        var floorToCamera = TestScenes.FloorToCamera();

        // Project the left half of the object (floor X <= 0) to obtain an image ROI around it.
        var leftHalf = objectFloorPoints.Where(p => p.X <= 0.0001f).ToList();
        var leftRegion = TestScenes.ProjectFloorPointsToRegion(leftHalf, floorToCamera, intrinsics, pad: 0);

        // Clamp the right ROI edge to the image column of the X = 0 plane so right-half points are excluded.
        var midPlane = new List<Vector3>();
        foreach (float y in new[] { -0.12f, 0.12f })
            foreach (float z in new[] { 0.0f, 0.46f, 0.60f })
                midPlane.Add(new Vector3(0f, y, z));
        var midRegion = TestScenes.ProjectFloorPointsToRegion(midPlane, floorToCamera, intrinsics, pad: 0);
        var roi = new ImageRegion(
            leftRegion.X,
            Math.Max(0, leftRegion.Y - 20),
            Math.Max(1, midRegion.X - leftRegion.X),
            leftRegion.Height + 40);

        var correction = new OperatorBoundaryCorrection(BoundaryCorrectionMode.IncludeOnly, roi);
        var engine = new IrregularObjectMeasurementEngine();
        var baseline = engine.MeasureObject(cloud, calibration, intrinsics, null, "Suitcase / Luggage");
        var corrected = engine.MeasureObject(cloud, calibration, intrinsics, null, "Suitcase / Luggage",
            correction: correction);

        Assert.True(corrected.IsValid, corrected.ValidationNotes);
        Assert.True(corrected.OperatorCorrected);
        Assert.Contains("IncludeOnly", corrected.ValidationNotes);

        // Only the left half (floor X <= 0) of the object remains: its footprint is 180 × 220 mm, so the
        // oriented box reports L >= W around 220-250 × 160-215 mm and uses roughly half the points.
        Assert.True(corrected.ObjectPointCount < baseline.ObjectPointCount * 0.62, $"Corrected points {corrected.ObjectPointCount} vs baseline {baseline.ObjectPointCount}");
        Assert.True(corrected.ObjectPointCount > baseline.ObjectPointCount * 0.35, $"Corrected points {corrected.ObjectPointCount} vs baseline {baseline.ObjectPointCount}");
        Assert.InRange(corrected.LengthMm, 200, 250);
        Assert.InRange(corrected.WidthMm, 160, 215);
        Assert.True(corrected.LengthMm + corrected.WidthMm < baseline.LengthMm + baseline.WidthMm - 100,
            $"Corrected footprint {corrected.LengthMm}+{corrected.WidthMm} vs baseline {baseline.LengthMm}+{baseline.WidthMm}");
    }

    // ------------------------------------------------------------------ segmentation backends

    [Fact]
    public void GeometricSegmenter_MasksObjectAboveFloor_AndAppliesRoiCorrection()
    {
        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene(yawDeg: 0f);
        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);
        var request = TestScenes.BuildSegmentationRequest(cloud, camToFloor, width: 160, height: 120);

        var segmenter = new GeometricObjectSegmenter();
        var result = segmenter.Segment(request);

        Assert.Equal(160, result.Width);
        Assert.Equal(120, result.Height);
        Assert.Equal(160 * 120, result.Mask.Length);
        Assert.False(result.IsAiModel);
        Assert.False(result.UsedFallback);
        Assert.True(result.MaskPixelCount > 150, $"Mask had only {result.MaskPixelCount} pixels");

        // A pixel on the shell top centre must be foreground; a floor pixel far from the suitcase must not.
        var floorToCam = TestScenes.FloorToCamera();
        var topCam = Vector3.Transform(new Vector3(0f, 0f, 0.46f), floorToCam);
        Assert.True(TestScenes.TryProject(topCam, request.Intrinsics, out float uTop, out float vTop));
        Assert.True(result.Mask[((int)MathF.Round(vTop) * 160) + (int)MathF.Round(uTop)], "Shell-top pixel should be in the foreground mask.");

        var floorCam = Vector3.Transform(new Vector3(0.45f, 0.25f, 0f), floorToCam);
        Assert.True(TestScenes.TryProject(floorCam, request.Intrinsics, out float uFloor, out float vFloor));
        if (uFloor >= 0 && uFloor < 160 && vFloor >= 0 && vFloor < 120)
        {
            Assert.False(result.Mask[((int)MathF.Round(vFloor) * 160) + (int)MathF.Round(uFloor)], "Floor pixel should not be in the foreground mask.");
        }

        // Operator correction on the segmentation mask itself.
        var centreRoi = new ImageRegion((int)uTop - 12, (int)vTop - 12, 24, 24);
        var include = segmenter.Segment(request with { Correction = new OperatorBoundaryCorrection(BoundaryCorrectionMode.IncludeOnly, centreRoi) });
        var exclude = segmenter.Segment(request with { Correction = new OperatorBoundaryCorrection(BoundaryCorrectionMode.ExcludeInside, centreRoi) });

        Assert.True(include.MaskPixelCount > 0 && include.MaskPixelCount < result.MaskPixelCount);
        Assert.True(exclude.MaskPixelCount > 0 && exclude.MaskPixelCount < result.MaskPixelCount);
        Assert.Equal(include.MaskPixelCount + exclude.MaskPixelCount, result.MaskPixelCount);
    }

    [Fact]
    public void OnnxSegmenter_WithMissingModel_FallsBackToGeometric_AndSaysSo()
    {
        string missingPath = Path.Combine(Path.GetTempPath(), $"missing-model-{Guid.NewGuid():N}.onnx");
        using var segmenter = new OnnxSaliencySegmenter(missingPath);

        Assert.False(segmenter.IsAvailable);
        Assert.Contains("not found", segmenter.StatusMessage);

        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene();
        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);
        var request = TestScenes.BuildSegmentationRequest(cloud, camToFloor);

        var result = segmenter.Segment(request);

        Assert.True(result.UsedFallback);
        Assert.False(result.IsAiModel);
        Assert.Contains("fallback", result.BackendName, StringComparison.OrdinalIgnoreCase);
        Assert.Contains("AI segmentation unavailable", result.Notes);
        Assert.True(result.MaskPixelCount > 100);

        using var service = new ObjectSegmentationService(missingPath, preferAi: true);
        Assert.False(service.IsAiAvailable);
        Assert.False(service.ActiveSegmenter.IsAiModel);
        Assert.Contains("not found", service.StatusText);
        var serviceResult = service.Segment(request);
        Assert.False(serviceResult.IsAiModel);
    }

    [Fact]
    public void SegmentationService_WithRepositoryModel_IsAvailable_AndRunsInference()
    {
        string modelPath = TestScenes.FindRepositoryFile(Path.Combine("models", "u2netp.onnx"));
        Assert.True(File.Exists(modelPath), $"Expected ONNX model at {modelPath}");

        using var service = new ObjectSegmentationService(modelPath, preferAi: true);
        Assert.True(service.IsAiAvailable, service.StatusText);
        Assert.True(service.ActiveSegmenter.IsAiModel);
        Assert.Equal(Path.GetFullPath(modelPath), service.ResolvedModelPath);

        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene();
        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);
        var request = TestScenes.BuildSegmentationRequest(cloud, camToFloor, width: 160, height: 120);

        var result = service.Segment(request);

        Assert.Equal(160, result.Width);
        Assert.Equal(120, result.Height);
        Assert.Equal(160 * 120, result.Mask.Length);
        Assert.True(result.MaskPixelCount > 0, "Segmentation produced an empty mask.");

        // The bundled u2netp.onnx model must actually run inference and produce an AI saliency mask
        // (not a silent fallback) on the synthetic suitcase frame.
        Assert.True(result.IsAiModel, $"Expected AI segmentation but got: {result.BackendName} ({result.Notes})");
        Assert.False(result.UsedFallback);
        Assert.Contains("ONNX", result.BackendName);
        Assert.True(result.SaliencyCoveragePercent > 0);
        Assert.Contains("AI saliency", result.Notes);

        // Disabling AI in settings must select the geometric backend.
        service.Configure(modelPath, preferAi: false);
        Assert.False(service.IsAiAvailable);
        Assert.False(service.ActiveSegmenter.IsAiModel);
    }

    [Fact]
    public void Suitcase_EndToEnd_WithSegmentationMask_ProducesValidMeasurement()
    {
        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene(yawDeg: 8f);
        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);

        // Render a full-resolution synthetic RGB-D frame and segment it with the AI backend when the model is present.
        var request = TestScenes.BuildSegmentationRequest(cloud, camToFloor, width: 848, height: 480, splatRadius: 3);
        string modelPath = TestScenes.FindRepositoryFile(Path.Combine("models", "u2netp.onnx"));
        using var service = new ObjectSegmentationService(File.Exists(modelPath) ? modelPath : null, preferAi: true);
        var segmentation = service.Segment(request);

        var engine = new IrregularObjectMeasurementEngine();
        var result = engine.MeasureObject(
            cloud, calibration, request.Intrinsics, null,
            "Suitcase / Luggage", MeasurementMode.ExternalDimensions,
            segmentation: segmentation);

        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.InRange(result.LengthMm, 360, 400);
        Assert.InRange(result.HeightMm, 570, 615);
        Assert.NotNull(result.MainBody);
        Assert.InRange(result.MainBody!.LengthMm, 330, 380);
        Assert.Equal(segmentation.BackendName, result.SegmentationBackend);
        Assert.True(result.IsAiSegmented, $"Expected AI-segmented result, backend was: {result.SegmentationBackend} ({segmentation.Notes})");
        Assert.Contains("ONNX", result.SegmentationBackend);
    }

    [Fact]
    public void IrregularEngine_WithoutCalibration_RefusesToProduceDimensions()
    {
        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene();
        var engine = new IrregularObjectMeasurementEngine();

        var result = engine.MeasureObject(
            cloud, calibration with { Status = CalibrationStatus.NotCalibrated }, TestScenes.SceneIntrinsics, null,
            "Suitcase / Luggage");

        Assert.False(result.IsValid);
        Assert.Null(result.MainBody);
        Assert.Equal(0, result.LengthMm);
    }
}
