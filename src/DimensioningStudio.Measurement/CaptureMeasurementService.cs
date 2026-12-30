using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>Everything needed to turn a burst of captured frames into one measurement.</summary>
public sealed record CaptureMeasurementRequest(
    IReadOnlyList<CapturedFrameSet> Frames,
    CalibrationProfile Calibration,
    string ObjectCategory,
    MeasurementMode Mode,
    MeasurementFitMode FitMode,
    OperatorBoundaryCorrection? Correction,
    AppSettings Settings);

/// <summary>
/// Single implementation of the "captured frames → measurement result" step. Measurement Studio and the
/// realtime probe both call this, so a live probe run exercises exactly the code the operator uses.
/// Steps: per-frame metric point cloud → (irregular categories) segmentation → per-frame + merged
/// measurement in the calibrated world/floor frame.
/// </summary>
public sealed class CaptureMeasurementService
{
    private readonly IPointCloudGenerator _pointCloudGenerator;
    private readonly ObjectSegmentationService? _segmentation;
    private readonly MeasurementPipeline _pipeline;

    public CaptureMeasurementService(
        IPointCloudGenerator pointCloudGenerator,
        ObjectSegmentationService? segmentation,
        MeasurementPipeline pipeline)
    {
        _pointCloudGenerator = pointCloudGenerator;
        _segmentation = segmentation;
        _pipeline = pipeline;
    }

    /// <summary>Point-cloud options used for measurement (shared with the PLY export so files match results).</summary>
    public static PointCloudGenerationOptions MeasurementCloudOptions(AppSettings s) => new(
        PixelStride: 4,
        MinDistanceMeters: s.IdealMinRangeMeters,
        MaxDistanceMeters: Math.Max(1.0, s.ExtendedMaxRangeMeters * 1.4),
        MaxPointCount: 30_000,
        EnableOutlierFilter: true);

    /// <summary>
    /// Checks that the live floor still lies on world Z = 0. Returns a warning when the camera (or the floor
    /// under it) appears to have moved since calibration, otherwise null.
    /// </summary>
    public string? CheckCalibrationDrift(CapturedFrameSet frame, CalibrationProfile calibration, AppSettings settings)
    {
        if (calibration.CameraToFloorTransform4x4.Length != 16) return null;
        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);
        var cloud = _pointCloudGenerator.Generate(frame, MeasurementCloudOptions(settings) with { PixelStride = 8, MaxPointCount = 8000 });
        if (cloud.PointCount < 200) return null;

        var near = new List<float>(cloud.PointCount);
        int below = 0;
        foreach (var p in cloud.Points)
        {
            float z = System.Numerics.Vector3.Transform(p, camToFloor).Z;
            if (z < -0.020f) below++;
            if (MathF.Abs(z) <= 0.030f) near.Add(z);
        }

        double belowPct = below * 100.0 / cloud.PointCount;
        double floorPct = near.Count * 100.0 / cloud.PointCount;
        near.Sort();
        double medianMm = near.Count > 0 ? near[near.Count / 2] * 1000.0 : double.NaN;

        if (belowPct > 5.0 || floorPct < 10.0 || Math.Abs(medianMm) > 6.0)
        {
            return $"Calibration check failed: the floor no longer sits at Z = 0 (median {medianMm:+0.0;-0.0} mm, " +
                   $"{belowPct:F0}% of points below the floor, {floorPct:F0}% on it). The camera or floor has probably moved — " +
                   "re-run Master Calibration.";
        }
        return null;
    }

    public MeasurementResult Measure(CaptureMeasurementRequest request)
    {
        if (request.Frames.Count == 0)
            throw new ArgumentException("At least one captured frame is required.", nameof(request));
        var calibration = request.Calibration;
        if (calibration.FloorPlane is null || calibration.CameraToFloorTransform4x4.Length != 16)
            throw new InvalidOperationException("No active floor/world calibration. Run Master Calibration first.");

        var s = request.Settings;
        var pcOpts = MeasurementCloudOptions(s);
        bool irregular = MeasurementPipeline.IsIrregularCategory(request.ObjectCategory);
        var correction = request.Correction ?? OperatorBoundaryCorrection.None;

        var engOpts = new MeasurementEngineOptions(
            IdealMinRangeMeters: s.IdealMinRangeMeters,
            IdealMaxRangeMeters: s.IdealMaxRangeMeters,
            ExtendedMaxRangeMeters: s.ExtendedMaxRangeMeters,
            MinValidDepthPercentage: s.MinValidDepthPercentage,
            FitMode: request.FitMode);

        var irrOpts = new IrregularMeasurementOptions(
            IdealMinRangeMeters: s.IdealMinRangeMeters,
            IdealMaxRangeMeters: s.IdealMaxRangeMeters,
            ExtendedMaxRangeMeters: s.ExtendedMaxRangeMeters,
            MinValidDepthPercentage: s.MinValidDepthPercentage,
            FitMode: request.FitMode);

        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);
        var inputs = new List<FrameMeasurementInput>(request.Frames.Count);

        foreach (var frame in request.Frames)
        {
            var cloud = CalibrationTargetMask.RemoveBoard(
                _pointCloudGenerator.Generate(frame, pcOpts), camToFloor, calibration.WorldPose);
            // The irregular engine applies the operator ROI itself (together with the segmentation mask);
            // the rectangular engine has no ROI input, so the cloud is cropped here.
            if (!irregular)
            {
                cloud = ApplyOperatorRegion(cloud, frame.DepthIntrinsics, correction);
            }
            SegmentationResult? segmentation = null;
            if (irregular && _segmentation is not null)
            {
                segmentation = _segmentation.Segment(new SegmentationRequest(
                    ColorBgr24: frame.ColorData,
                    ColorWidth: frame.ColorWidth,
                    ColorHeight: frame.ColorHeight,
                    ColorStride: frame.ColorStride,
                    DepthData: frame.DepthData,
                    DepthWidth: frame.DepthWidth,
                    DepthHeight: frame.DepthHeight,
                    DepthScaleMeters: frame.DepthScaleMeters,
                    Intrinsics: frame.DepthIntrinsics,
                    CameraToFloor: camToFloor,
                    MinHeightMeters: irrOpts.MinObjectHeightAboveFloorMeters,
                    MaxHeightMeters: irrOpts.MaxObjectHeightAboveFloorMeters,
                    Correction: correction));
            }

            inputs.Add(new FrameMeasurementInput(cloud, segmentation));
        }

        var last = request.Frames[^1];
        var result = _pipeline.Measure(
            inputs, calibration, last.DepthIntrinsics, last.Quality,
            request.ObjectCategory, request.Mode, engOpts, irrOpts, correction);

        if (!irregular && correction.IsActive && last.DepthIntrinsics is { Fx: > 1e-4f })
        {
            result = result with { OperatorCorrected = true };
        }
        return result;
    }

    /// <summary>
    /// Keeps (Include only) or drops (Exclude inside) the points whose colour-image pixel falls in the
    /// operator rectangle. Depth is aligned to colour, so the depth intrinsics project into the same pixels
    /// the operator drew on. Returns the cloud unchanged when no correction is active.
    /// </summary>
    public static PointCloudData ApplyOperatorRegion(PointCloudData cloud, CameraIntrinsics? intrinsics, OperatorBoundaryCorrection? correction)
    {
        if (correction is not { IsActive: true } || intrinsics is not { Fx: > 1e-4f, Fy: > 1e-4f, Width: > 0, Height: > 0 })
            return cloud;

        var region = correction.Region!.Clamp(intrinsics.Width, intrinsics.Height);
        if (region.IsEmpty) return cloud;
        bool includeOnly = correction.Mode == BoundaryCorrectionMode.IncludeOnly;
        bool hasColors = cloud.ColorsRgb.Length >= cloud.Points.Length * 3;

        var pts = new List<System.Numerics.Vector3>(cloud.Points.Length);
        var cols = new List<byte>(hasColors ? cloud.ColorsRgb.Length : 0);
        for (int i = 0; i < cloud.Points.Length; i++)
        {
            var p = cloud.Points[i];
            if (p.Z <= 0.01f) continue;
            float u = ((p.X / p.Z) * intrinsics.Fx) + intrinsics.Ppx;
            float v = ((p.Y / p.Z) * intrinsics.Fy) + intrinsics.Ppy;
            if (region.Contains(u, v) != includeOnly) continue;

            pts.Add(p);
            if (hasColors)
            {
                cols.Add(cloud.ColorsRgb[(i * 3) + 0]);
                cols.Add(cloud.ColorsRgb[(i * 3) + 1]);
                cols.Add(cloud.ColorsRgb[(i * 3) + 2]);
            }
        }

        return new PointCloudData
        {
            Points = pts.ToArray(),
            ColorsRgb = hasColors ? cols.ToArray() : [],
            SourceWidth = cloud.SourceWidth,
            SourceHeight = cloud.SourceHeight,
            SampledPixelCount = cloud.SampledPixelCount,
            FilteredOutCount = cloud.FilteredOutCount + (cloud.Points.Length - pts.Count),
            PixelStride = cloud.PixelStride,
            MinBoundsMeters = cloud.MinBoundsMeters,
            MaxBoundsMeters = cloud.MaxBoundsMeters,
            MeanDepthMeters = cloud.MeanDepthMeters,
            GenerationMilliseconds = cloud.GenerationMilliseconds,
            TimestampUtc = cloud.TimestampUtc,
            CameraSerialNumber = cloud.CameraSerialNumber,
            IsSimulated = cloud.IsSimulated
        };
    }
}
