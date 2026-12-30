using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>
/// One captured frame's point cloud plus (for irregular objects) its segmentation mask.
/// </summary>
public sealed record FrameMeasurementInput(PointCloudData Cloud, SegmentationResult? Segmentation = null);

/// <summary>
/// Orchestrates the operator-triggered measurement workflow shared by Measurement Studio:
/// routes rectangular vs. irregular object categories to the appropriate engine, measures each
/// captured frame to estimate repeatability spread, merges the captured clouds, and produces the
/// final measurement result.
/// </summary>
public sealed class MeasurementPipeline
{
    private readonly IDimensionMeasurementEngine _rectangularEngine;
    private readonly IIrregularObjectMeasurementEngine _irregularEngine;

    public static readonly string[] IrregularCategories =
    [
        "Suitcase / Luggage",
        "Trolley Bag",
        "Backpack",
        "Handbag",
        "Duffel Bag",
        "Irregular Object"
    ];

    public MeasurementPipeline(
        IDimensionMeasurementEngine? rectangularEngine = null,
        IIrregularObjectMeasurementEngine? irregularEngine = null)
    {
        _rectangularEngine = rectangularEngine ?? new DimensionMeasurementEngine();
        _irregularEngine = irregularEngine ?? new IrregularObjectMeasurementEngine();
    }

    public static bool IsIrregularCategory(string? category) =>
        !string.IsNullOrWhiteSpace(category) &&
        IrregularCategories.Any(c => string.Equals(c, category, StringComparison.OrdinalIgnoreCase));

    public MeasurementResult Measure(
        IReadOnlyList<FrameMeasurementInput> frames,
        CalibrationProfile calibration,
        CameraIntrinsics? intrinsics,
        DepthQualityMetrics? depthQuality,
        string objectCategory,
        MeasurementMode mode,
        MeasurementEngineOptions? rectangularOptions = null,
        IrregularMeasurementOptions? irregularOptions = null,
        OperatorBoundaryCorrection? correction = null)
    {
        if (frames.Count == 0)
            throw new ArgumentException("At least one captured frame is required.", nameof(frames));

        bool irregular = IsIrregularCategory(objectCategory);
        var perFrameResults = new List<MeasurementResult>(frames.Count);
        var mergedPoints = new List<Vector3>(frames.Sum(f => f.Cloud.Points.Length));
        var mergedColors = new List<byte>(frames.Sum(f => f.Cloud.ColorsRgb.Length));
        int sampledTotal = 0, filteredTotal = 0;
        double meanDepthSum = 0;

        SegmentationResult? mergedSegmentation = null;
        int bestMaskPixels = -1;

        foreach (var frame in frames)
        {
            var cloud = frame.Cloud;
            mergedPoints.AddRange(cloud.Points);
            mergedColors.AddRange(cloud.ColorsRgb);
            sampledTotal += cloud.SampledPixelCount;
            filteredTotal += cloud.FilteredOutCount;
            meanDepthSum += cloud.MeanDepthMeters;

            if (frame.Segmentation is not null)
            {
                int px = frame.Segmentation.MaskPixelCount;
                if (px > bestMaskPixels)
                {
                    bestMaskPixels = px;
                    mergedSegmentation = frame.Segmentation;
                }
            }

            if (irregular)
            {
                perFrameResults.Add(_irregularEngine.MeasureObject(
                    cloud, calibration, intrinsics, depthQuality,
                    objectCategory, mode, frame.Segmentation, correction, irregularOptions));
            }
            else
            {
                perFrameResults.Add(_rectangularEngine.MeasureObject(
                    cloud, calibration, intrinsics, depthQuality,
                    objectCategory, mode, rectangularOptions));
            }
        }

        double spreadMm = MeasurementStabilityEvaluator.ComputeRepeatabilitySpreadMm(perFrameResults);

        var first = frames[0].Cloud;
        var mergedCloud = new PointCloudData
        {
            Points = mergedPoints.ToArray(),
            ColorsRgb = mergedColors.ToArray(),
            SourceWidth = first.SourceWidth,
            SourceHeight = first.SourceHeight,
            SampledPixelCount = sampledTotal,
            FilteredOutCount = filteredTotal,
            PixelStride = first.PixelStride,
            MinBoundsMeters = Vector3.Zero,
            MaxBoundsMeters = Vector3.Zero,
            MeanDepthMeters = frames.Count > 0 ? (float)(meanDepthSum / frames.Count) : 0,
            GenerationMilliseconds = 0,
            TimestampUtc = DateTimeOffset.UtcNow,
            CameraSerialNumber = first.CameraSerialNumber,
            IsSimulated = first.IsSimulated
        };

        if (irregular)
        {
            return _irregularEngine.MeasureObject(
                mergedCloud, calibration, intrinsics, depthQuality,
                objectCategory, mode, mergedSegmentation, correction, irregularOptions,
                repeatabilitySpreadMm: spreadMm);
        }

        return _rectangularEngine.MeasureObject(
            mergedCloud, calibration, intrinsics, depthQuality,
            objectCategory, mode, rectangularOptions,
            repeatabilitySpreadMm: spreadMm);
    }
}
