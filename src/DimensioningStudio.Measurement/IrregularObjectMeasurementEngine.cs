using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Phase 6 measurement pipeline for irregular objects (suitcases, bags, backpacks):
/// segmentation mask (+ optional operator boundary correction) -> masked 3D points ->
/// floor separation, outlier removal &amp; dominant cluster -> external OBB (everything) and
/// main-body dimensions (dense bulk excluding wheels/handles/straps) -> quality validation.
/// </summary>
public sealed class IrregularObjectMeasurementEngine : IIrregularObjectMeasurementEngine
{
    public MeasurementResult MeasureObject(
        PointCloudData cloud,
        CalibrationProfile calibration,
        CameraIntrinsics? intrinsics,
        DepthQualityMetrics? depthQuality,
        string objectCategory = "Suitcase / Luggage",
        MeasurementMode mode = MeasurementMode.ExternalDimensions,
        SegmentationResult? segmentation = null,
        OperatorBoundaryCorrection? correction = null,
        IrregularMeasurementOptions? options = null,
        double repeatabilitySpreadMm = 0)
    {
        var opts = options ?? new IrregularMeasurementOptions();
        var warnings = new List<string>();
        var info = new List<string>();
        double validPct = depthQuality is { TotalPixels: > 0 }
            ? depthQuality.ValidPercentage
            : (cloud.SampledPixelCount > 0 ? (cloud.PointCount * 100.0) / cloud.SampledPixelCount : 0.0);

        string? backendName = segmentation?.BackendName;
        bool isAiSegmented = segmentation is { IsAiModel: true, UsedFallback: false };
        bool operatorCorrected = correction is { IsActive: true };

        if (calibration.FloorPlane is null || calibration.CameraToFloorTransform4x4.Length != 16)
        {
            warnings.Add("Missing or invalid floor calibration profile.");
            return BuildInvalidResult(calibration, objectCategory, mode, validPct, 0, warnings, backendName, isAiSegmented, operatorCorrected);
        }

        if (calibration.Status is CalibrationStatus.NotCalibrated or CalibrationStatus.Invalid)
        {
            warnings.Add($"Calibration status is {calibration.Status}. Calibrate the empty floor first.");
            return BuildInvalidResult(calibration, objectCategory, mode, validPct, 0, warnings, backendName, isAiSegmented, operatorCorrected);
        }

        if (calibration.Status is CalibrationStatus.FloorDetectedOnly or CalibrationStatus.RequiresRevalidation)
        {
            warnings.Add($"Calibration is {calibration.Status} (not yet validated against a known reference object).");
        }

        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);

        // ---------- 1. Segmentation mask + operator correction selection ----------
        var usableIntrinsics = intrinsics is { Fx: > 1e-4f, Fy: > 1e-4f, Width: > 0, Height: > 0 };
        bool hasMask = segmentation is { Width: > 0, Height: > 0 } &&
                       segmentation.Mask.Length >= segmentation.Width * segmentation.Height;

        if (!usableIntrinsics && (hasMask || operatorCorrected))
        {
            warnings.Add("Camera intrinsics unavailable — segmentation mask/operator ROI could not be projected onto points; all foreground points were used.");
            hasMask = false;
            operatorCorrected = false;
        }

        PointCloudData workingCloud = cloud;
        var region = operatorCorrected && usableIntrinsics
            ? correction!.Region!.Clamp(intrinsics!.Width, intrinsics!.Height)
            : null;

        if (hasMask || (operatorCorrected && region is { IsEmpty: false }))
        {
            var keptPoints = new List<Vector3>(cloud.Points.Length);
            var keptColors = new List<byte>(cloud.ColorsRgb.Length);
            bool hasColors = cloud.ColorsRgb.Length >= cloud.Points.Length * 3;
            bool includeOnly = operatorCorrected && correction!.Mode == BoundaryCorrectionMode.IncludeOnly;
            bool excludeInside = operatorCorrected && correction!.Mode == BoundaryCorrectionMode.ExcludeInside;

            for (int i = 0; i < cloud.Points.Length; i++)
            {
                var p = cloud.Points[i];
                if (p.Z <= 0.01f) continue;

                float u = ((p.X / p.Z) * intrinsics!.Fx) + intrinsics.Ppx;
                float v = ((p.Y / p.Z) * intrinsics.Fy) + intrinsics.Ppy;

                if (hasMask)
                {
                    int px = (int)MathF.Round(u);
                    int py = (int)MathF.Round(v);
                    if (px < 0 || py < 0 || px >= segmentation!.Width || py >= segmentation.Height) continue;
                    if (!segmentation.Mask[(py * segmentation.Width) + px]) continue;
                }

                if (region is { IsEmpty: false })
                {
                    bool inside = region.Contains(u, v);
                    if (includeOnly && !inside) continue;
                    if (excludeInside && inside) continue;
                }

                keptPoints.Add(p);
                if (hasColors)
                {
                    keptColors.Add(cloud.ColorsRgb[(i * 3) + 0]);
                    keptColors.Add(cloud.ColorsRgb[(i * 3) + 1]);
                    keptColors.Add(cloud.ColorsRgb[(i * 3) + 2]);
                }
            }

            workingCloud = new PointCloudData
            {
                Points = keptPoints.ToArray(),
                ColorsRgb = hasColors ? keptColors.ToArray() : [],
                SourceWidth = cloud.SourceWidth,
                SourceHeight = cloud.SourceHeight,
                SampledPixelCount = cloud.SampledPixelCount,
                FilteredOutCount = cloud.FilteredOutCount,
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

        // ---------- 2. Floor separation, outlier removal, dominant cluster ----------
        var separation = ObjectFloorSeparator.IsolatePrimaryObject(
            workingCloud,
            camToFloor,
            minHeightMeters: opts.MinObjectHeightAboveFloorMeters,
            maxHeightMeters: opts.MaxObjectHeightAboveFloorMeters,
            outlierRadiusMeters: opts.OutlierRadiusMeters,
            outlierMinNeighbors: opts.OutlierMinNeighbors,
            clusterVoxelMeters: opts.ClusterVoxelMeters);

        int objPts = separation.ObjectPointsFloor.Length;
        if (objPts < opts.MinObjectPoints)
        {
            warnings.Add($"Insufficient segmented object points above floor ({objPts} found, minimum {opts.MinObjectPoints}). Check segmentation, visibility, and object height.");
            if (segmentation is { UsedFallback: true })
                warnings.Add($"AI segmentation fallback was used: {segmentation.Notes}");
            if (operatorCorrected)
                warnings.Add($"Operator boundary correction ({correction!.Describe()}) may have removed too much of the object.");
            return BuildInvalidResult(calibration, objectCategory, mode, validPct, objPts, warnings, backendName, isAiSegmented, operatorCorrected);
        }

        // ---------- 3. External OBB + main-body dimensions ----------
        OrientedBoundingBox3D obb;
        if (opts.FitMode == MeasurementFitMode.PcaOrientedBox)
        {
            obb = OrientedBoundingBoxCalculator.Compute(
                separation.ObjectPointsFloor,
                camToFloor,
                opts.ExternalHeightPercentile);
        }
        else
        {
            var fitConfig = new LuggageFitConfig(MinObjectPoints: opts.MinObjectPoints);
            var surfaceFit = LuggageObjectFitter.Fit(
                separation.ObjectPointsFloor, opts.FitMode.ToLuggageMode(), fitConfig);

            if (!surfaceFit.Ok)
            {
                warnings.Add($"Surface fit ({opts.FitMode}) failed: {surfaceFit.Reason}");
                return BuildInvalidResult(calibration, objectCategory, mode, validPct, objPts, warnings, backendName, isAiSegmented, operatorCorrected);
            }

            obb = LuggageFitMapper.ToOrientedBoundingBox(surfaceFit, camToFloor);
            warnings.AddRange(surfaceFit.Warnings);
            info.Add($"Surface fit: {surfaceFit.Describe()} ({separation.ClusterCount} cluster(s), largest kept).");
        }

        var mainBody = MainBodyExtractor.Extract(separation.ObjectPointsFloor, obb, opts);

        // ---------- 4. Quality & completeness ----------
        var dists = new float[separation.ObjectPointsCamera.Length];
        for (int i = 0; i < dists.Length; i++) dists[i] = separation.ObjectPointsCamera[i].Z;
        Array.Sort(dists);
        double medianDist = dists[dists.Length / 2];

        bool inRange = medianDist >= opts.IdealMinRangeMeters && medianDist <= opts.ExtendedMaxRangeMeters;
        if (medianDist < opts.IdealMinRangeMeters)
            warnings.Add($"Object too close ({medianDist * 100:F1} cm < {opts.IdealMinRangeMeters * 100:F0} cm D405 minimum).");
        else if (medianDist > opts.ExtendedMaxRangeMeters)
            warnings.Add($"Object beyond extended working range ({medianDist * 100:F1} cm > {opts.ExtendedMaxRangeMeters * 100:F0} cm).");
        else if (medianDist > opts.IdealMaxRangeMeters)
            warnings.Add($"Object distance ({medianDist * 100:F1} cm) exceeds ideal D405 range ({opts.IdealMaxRangeMeters * 100:F0} cm). Expect higher uncertainty.");

        if (validPct < opts.MinValidDepthPercentage)
            warnings.Add($"Low valid depth coverage ({validPct:F1}% < {opts.MinValidDepthPercentage:F0}% minimum).");

        bool boundaryComplete = CheckBoundaryCompleteness(separation.ObjectPointsCamera, intrinsics, marginPixels: 12);
        if (!boundaryComplete)
            warnings.Add("Segmented object touches or extends near the camera frame boundary — dimensions may be truncated.");

        if (separation.ClusterCount > 1)
            warnings.Add($"Detected {separation.ClusterCount} separate clusters above the floor; measured the largest cluster.");

        if (repeatabilitySpreadMm > 10.0)
            warnings.Add($"High frame-to-frame variation ({repeatabilitySpreadMm:F1} mm spread). Stabilize camera, object, or lighting.");

        bool mainBodyMissing = mode == MeasurementMode.MainBodyDimensions && mainBody is null;
        if (mode == MeasurementMode.MainBodyDimensions && mainBody is null)
            warnings.Add("Main-body dimensions could not be isolated for this shape (no stable dense bulk found); external dimensions are reported instead.");

        if (segmentation is { UsedFallback: true })
            warnings.Add($"AI segmentation was not used for this capture: {segmentation.Notes}");

        // Informational notes (not warnings).
        if (segmentation is null)
            info.Add("No segmentation mask supplied; geometric foreground selection used.");
        else
        {
            info.Add($"Segmentation backend: {segmentation.BackendName} ({(segmentation.IsAiModel && !segmentation.UsedFallback ? "AI saliency gated by depth" : "geometric depth fallback")}).");
            if (segmentation.SaliencyCoveragePercent > 0)
                info.Add($"AI saliency coverage: {segmentation.SaliencyCoveragePercent:F1}% of frame.");
        }

        if (operatorCorrected)
            info.Add($"Operator boundary correction applied: {correction!.Describe()}.");

        if (mainBody is not null)
            info.Add($"Main body isolated at height {mainBody.BaseHeightMm:F0}–{mainBody.BaseHeightMm + mainBody.HeightMm:F0} mm ({mainBody.PointCount:N0} pts).");

        info.Add("Irregular-object note: external dimensions bound the segmented cloud including protrusions; main-body dimensions are an automated estimate excluding thin protrusions. Verify against physical measurements.");

        double rangePct = medianDist <= 0.50 ? 0.02 : Math.Min(0.08, 0.02 + ((medianDist - 0.50) * 0.08));
        double maxDimMm = Math.Max(obb.LengthMm, Math.Max(obb.WidthMm, obb.HeightMm));
        double estUncertaintyMm = Math.Round(Math.Max(2.0, (maxDimMm * rangePct * 0.5) + (repeatabilitySpreadMm * 0.5)), 1);

        bool isAcceptable = inRange &&
                            boundaryComplete &&
                            validPct >= opts.MinValidDepthPercentage &&
                            objPts >= opts.MinObjectPoints &&
                            !mainBodyMissing;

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
            ? "Measurement passed automated geometric quality checks. " + string.Join(" ", info)
            : string.Join(" | ", warnings) + " || " + string.Join(" ", info);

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
            ObjectPointCount: objPts,
            MainBody: mainBody,
            SegmentationBackend: backendName ?? "Geometric depth selection (no mask)",
            IsAiSegmented: isAiSegmented,
            OperatorCorrected: operatorCorrected);
    }

    internal static bool CheckBoundaryCompleteness(Vector3[] cameraPoints, CameraIntrinsics? intrinsics, int marginPixels)
    {
        if (intrinsics is null || intrinsics.Fx <= 1e-4f || intrinsics.Fy <= 1e-4f || intrinsics.Width <= 0 || intrinsics.Height <= 0)
            return true;

        int minX = marginPixels;
        int maxX = intrinsics.Width - marginPixels;
        int minY = marginPixels;
        int maxY = intrinsics.Height - marginPixels;

        for (int i = 0; i < cameraPoints.Length; i++)
        {
            var p = cameraPoints[i];
            if (p.Z <= 0.01f) continue;
            float u = ((p.X / p.Z) * intrinsics.Fx) + intrinsics.Ppx;
            float v = ((p.Y / p.Z) * intrinsics.Fy) + intrinsics.Ppy;
            if (u < minX || u > maxX || v < minY || v > maxY) return false;
        }

        return true;
    }

    private static MeasurementResult BuildInvalidResult(
        CalibrationProfile calibration,
        string category,
        MeasurementMode mode,
        double validPct,
        int objPts,
        List<string> warnings,
        string? backendName,
        bool isAiSegmented,
        bool operatorCorrected)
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
            ObjectPointCount: objPts,
            MainBody: null,
            SegmentationBackend: backendName,
            IsAiSegmented: isAiSegmented,
            OperatorCorrected: operatorCorrected);
    }
}
