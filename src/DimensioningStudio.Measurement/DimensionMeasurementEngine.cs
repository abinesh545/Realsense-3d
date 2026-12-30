using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Full AI-independent rectangular object measurement pipeline:
/// Floor transform -> Object separation -> Radius outlier removal -> Voxel clustering ->
/// 2D PCA Oriented Bounding Box -> Quality & completeness validation.
/// </summary>
public sealed class DimensionMeasurementEngine : IDimensionMeasurementEngine
{
    public MeasurementResult MeasureObject(
        PointCloudData cloud,
        CalibrationProfile calibration,
        CameraIntrinsics? intrinsics,
        DepthQualityMetrics? depthQuality,
        string objectCategory = "Box / Package",
        MeasurementMode mode = MeasurementMode.ExternalDimensions,
        MeasurementEngineOptions? options = null,
        double repeatabilitySpreadMm = 0)
    {
        var opts = options ?? new MeasurementEngineOptions();
        var warnings = new List<string>();
        var info = new List<string>();
        double validPct = depthQuality is { TotalPixels: > 0 }
            ? depthQuality.ValidPercentage
            : (cloud.SampledPixelCount > 0 ? (cloud.PointCount * 100.0) / cloud.SampledPixelCount : 0.0);

        if (calibration.FloorPlane is null || calibration.CameraToFloorTransform4x4.Length != 16)
        {
            warnings.Add("Missing or invalid floor calibration profile.");
            return BuildInvalidResult(calibration, objectCategory, mode, validPct, 0, warnings);
        }

        if (calibration.Status is CalibrationStatus.NotCalibrated or CalibrationStatus.Invalid)
        {
            warnings.Add($"Calibration status is {calibration.Status}. Calibrate the empty floor first.");
            return BuildInvalidResult(calibration, objectCategory, mode, validPct, 0, warnings);
        }

        if (calibration.Status is CalibrationStatus.FloorDetectedOnly or CalibrationStatus.RequiresRevalidation)
        {
            warnings.Add($"Calibration is {calibration.Status} (not yet validated against a known reference object).");
        }

        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);

        var separation = ObjectFloorSeparator.IsolatePrimaryObject(
            cloud,
            camToFloor,
            minHeightMeters: opts.MinObjectHeightAboveFloorMeters,
            maxHeightMeters: opts.MaxObjectHeightAboveFloorMeters,
            outlierRadiusMeters: opts.OutlierRadiusMeters,
            outlierMinNeighbors: opts.OutlierMinNeighbors,
            clusterVoxelMeters: opts.ClusterVoxelMeters);

        int objPts = separation.ObjectPointsFloor.Length;
        if (objPts < opts.MinObjectPoints)
        {
            warnings.Add($"Insufficient object points above floor ({objPts} found, minimum {opts.MinObjectPoints}). Check visibility, lighting, and object height.");
            return BuildInvalidResult(calibration, objectCategory, mode, validPct, objPts, warnings);
        }

        OrientedBoundingBox3D obb;
        if (opts.FitMode == MeasurementFitMode.PcaOrientedBox)
        {
            obb = OrientedBoundingBoxCalculator.Compute(
                separation.ObjectPointsFloor,
                camToFloor,
                opts.HeightPercentile);
        }
        else
        {
            var fitConfig = new LuggageFitConfig(MinObjectPoints: opts.MinObjectPoints);
            var surfaceFit = LuggageObjectFitter.Fit(
                separation.ObjectPointsFloor, opts.FitMode.ToLuggageMode(), fitConfig);

            if (!surfaceFit.Ok)
            {
                warnings.Add($"Surface fit ({opts.FitMode}) failed: {surfaceFit.Reason}");
                return BuildInvalidResult(calibration, objectCategory, mode, validPct, objPts, warnings);
            }

            obb = LuggageFitMapper.ToOrientedBoundingBox(surfaceFit, camToFloor);
            warnings.AddRange(surfaceFit.Warnings);
            info.Add($"Surface fit: {surfaceFit.Describe()} ({separation.ClusterCount} cluster(s), largest kept).");
        }

        // Compute median camera-to-object distance for working-range validation.
        var dists = new float[separation.ObjectPointsCamera.Length];
        for (int i = 0; i < dists.Length; i++) dists[i] = separation.ObjectPointsCamera[i].Z;
        Array.Sort(dists);
        double medianDist = dists[dists.Length / 2];

        bool inRange = medianDist >= opts.IdealMinRangeMeters && medianDist <= opts.ExtendedMaxRangeMeters;
        if (medianDist < opts.IdealMinRangeMeters)
        {
            warnings.Add($"Object too close ({medianDist * 100:F1} cm < {opts.IdealMinRangeMeters * 100:F0} cm D405 minimum).");
        }
        else if (medianDist > opts.ExtendedMaxRangeMeters)
        {
            warnings.Add($"Object beyond extended working range ({medianDist * 100:F1} cm > {opts.ExtendedMaxRangeMeters * 100:F0} cm).");
        }
        else if (medianDist > opts.IdealMaxRangeMeters)
        {
            warnings.Add($"Object distance ({medianDist * 100:F1} cm) exceeds ideal D405 range ({opts.IdealMaxRangeMeters * 100:F0} cm). Expect higher uncertainty.");
        }

        if (validPct < opts.MinValidDepthPercentage)
        {
            warnings.Add($"Low valid depth coverage ({validPct:F1}% < {opts.MinValidDepthPercentage:F0}% minimum).");
        }

        bool boundaryComplete = CheckBoundaryCompleteness(separation.ObjectPointsCamera, intrinsics, marginPixels: 12);
        if (!boundaryComplete)
        {
            warnings.Add("Object touches or extends near the camera frame boundary — dimensions may be truncated.");
        }

        if (separation.ClusterCount > 1)
        {
            warnings.Add($"Detected {separation.ClusterCount} separate clusters above the floor; measured the largest cluster.");
        }

        if (repeatabilitySpreadMm > 10.0)
        {
            warnings.Add($"High frame-to-frame variation ({repeatabilitySpreadMm:F1} mm spread). Stabilize camera or lighting.");
        }

        // Conservative geometric uncertainty estimate based on D405 range spec (<2% at 50 cm) + observed spread.
        // Always explicitly labeled as an estimate — actual accuracy must be established experimentally.
        double rangePct = medianDist <= 0.50 ? 0.02 : Math.Min(0.08, 0.02 + (medianDist - 0.50) * 0.08);
        double maxDimMm = Math.Max(obb.LengthMm, Math.Max(obb.WidthMm, obb.HeightMm));
        double estUncertaintyMm = Math.Round(Math.Max(2.0, (maxDimMm * rangePct * 0.5) + (repeatabilitySpreadMm * 0.5)), 1);

        bool isAcceptable = inRange &&
                            boundaryComplete &&
                            validPct >= opts.MinValidDepthPercentage &&
                            objPts >= opts.MinObjectPoints;

        var quality = new MeasurementQualityReport(
            ValidDepthPercentage: Math.Round(validPct, 1),
            ObjectPointCount: objPts,
            IsBoundaryComplete: boundaryComplete,
            IsWithinWorkingRange: inRange,
            MedianObjectDistanceMeters: Math.Round(medianDist, 4),
            RepeatabilitySpreadMm: Math.Round(repeatabilitySpreadMm, 2),
            CalibrationStatus: calibration.Status,
            EstimatedUncertaintyMm: estUncertaintyMm,
            IsAcceptable: isAcceptable,
            Warnings: warnings);

        string notes = warnings.Count == 0
            ? "Measurement passed automated geometric quality checks (verify experimentally with calibrated tools)." +
              (info.Count > 0 ? " " + string.Join(" ", info) : string.Empty)
            : string.Join(" | ", warnings) +
              (info.Count > 0 ? " || " + string.Join(" ", info) : string.Empty);

        return new MeasurementResult(
            MeasurementId: Guid.NewGuid(),
            TimestampUtc: DateTimeOffset.UtcNow,
            ObjectCategory: objectCategory,
            Mode: mode,
            LengthMm: Math.Round(obb.LengthMm, 1),
            WidthMm: Math.Round(obb.WidthMm, 1),
            HeightMm: Math.Round(obb.HeightMm, 1),
            CameraSerialNumber: cloud.CameraSerialNumber,
            CalibrationProfileId: calibration.Id,
            ValidDepthPercentage: Math.Round(validPct, 1),
            IsValid: isAcceptable,
            ValidationNotes: notes,
            BoundingBox: obb,
            Quality: quality,
            ObjectPointCount: objPts);
    }

    private static bool CheckBoundaryCompleteness(
        Vector3[] cameraPoints,
        CameraIntrinsics? intrinsics,
        int marginPixels)
    {
        if (intrinsics is null || intrinsics.Fx <= 1e-4f || intrinsics.Fy <= 1e-4f || intrinsics.Width <= 0 || intrinsics.Height <= 0)
        {
            return true;
        }

        int minX = marginPixels;
        int maxX = intrinsics.Width - marginPixels;
        int minY = marginPixels;
        int maxY = intrinsics.Height - marginPixels;

        for (int i = 0; i < cameraPoints.Length; i++)
        {
            var p = cameraPoints[i];
            if (p.Z <= 0.01f) continue;
            float u = (p.X / p.Z * intrinsics.Fx) + intrinsics.Ppx;
            float v = (p.Y / p.Z * intrinsics.Fy) + intrinsics.Ppy;
            if (u < minX || u > maxX || v < minY || v > maxY)
            {
                return false;
            }
        }

        return true;
    }

    private static MeasurementResult BuildInvalidResult(
        CalibrationProfile calibration,
        string category,
        MeasurementMode mode,
        double validPct,
        int objPts,
        List<string> warnings)
    {
        var quality = new MeasurementQualityReport(
            ValidDepthPercentage: Math.Round(validPct, 1),
            ObjectPointCount: objPts,
            IsBoundaryComplete: false,
            IsWithinWorkingRange: false,
            MedianObjectDistanceMeters: 0,
            RepeatabilitySpreadMm: 0,
            CalibrationStatus: calibration.Status,
            EstimatedUncertaintyMm: 0,
            IsAcceptable: false,
            Warnings: warnings);

        return new MeasurementResult(
            MeasurementId: Guid.NewGuid(),
            TimestampUtc: DateTimeOffset.UtcNow,
            ObjectCategory: category,
            Mode: mode,
            LengthMm: 0,
            WidthMm: 0,
            HeightMm: 0,
            CameraSerialNumber: calibration.CameraSerialNumber,
            CalibrationProfileId: calibration.Id,
            ValidDepthPercentage: Math.Round(validPct, 1),
            IsValid: false,
            ValidationNotes: string.Join(" | ", warnings),
            BoundingBox: null,
            Quality: quality,
            ObjectPointCount: objPts);
    }
}
