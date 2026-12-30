using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Core.Measurement;

/// <summary>
/// How the operator's image-space region-of-interest rectangle modifies the segmentation mask.
/// </summary>
public enum BoundaryCorrectionMode
{
    None,
    /// <summary>Keep only segmented pixels/points inside the rectangle (trims over-segmentation).</summary>
    IncludeOnly,
    /// <summary>Remove segmented pixels/points inside the rectangle (cuts out clutter or unwanted parts).</summary>
    ExcludeInside
}

/// <summary>
/// Pixel-space rectangle (origin top-left, width/height in pixels) used for operator boundary correction.
/// </summary>
public sealed record ImageRegion(int X, int Y, int Width, int Height)
{
    public bool IsEmpty => Width <= 0 || Height <= 0;

    public bool Contains(double u, double v) =>
        u >= X && u <= X + Width && v >= Y && v <= Y + Height;

    public ImageRegion Clamp(int imageWidth, int imageHeight)
    {
        int x0 = Math.Clamp(X, 0, Math.Max(0, imageWidth));
        int y0 = Math.Clamp(Y, 0, Math.Max(0, imageHeight));
        int x1 = Math.Clamp(X + Width, 0, Math.Max(0, imageWidth));
        int y1 = Math.Clamp(Y + Height, 0, Math.Max(0, imageHeight));
        return new ImageRegion(x0, y0, Math.Max(0, x1 - x0), Math.Max(0, y1 - y0));
    }
}

/// <summary>
/// Operator boundary correction applied on top of automatic (AI or geometric) segmentation.
/// </summary>
public sealed record OperatorBoundaryCorrection(BoundaryCorrectionMode Mode, ImageRegion? Region)
{
    public static OperatorBoundaryCorrection None { get; } = new(BoundaryCorrectionMode.None, null);

    public bool IsActive => Mode != BoundaryCorrectionMode.None && Region is { IsEmpty: false };

    public string Describe() => !IsActive
        ? "None"
        : $"{Mode} [{Region!.X},{Region.Y} {Region.Width}×{Region.Height} px]";
}

/// <summary>
/// Input bundle for a segmentation backend (one RGB-D frame plus calibration context).
/// </summary>
public sealed record SegmentationRequest(
    byte[] ColorBgr24,
    int ColorWidth,
    int ColorHeight,
    int ColorStride,
    ushort[] DepthData,
    int DepthWidth,
    int DepthHeight,
    float DepthScaleMeters,
    CameraIntrinsics Intrinsics,
    Matrix4x4 CameraToFloor,
    double MinHeightMeters = 0.012,
    double MaxHeightMeters = 1.50,
    OperatorBoundaryCorrection? Correction = null);

/// <summary>
/// Binary foreground mask produced by a segmentation backend, in depth-image pixel space.
/// </summary>
public sealed record SegmentationResult(
    int Width,
    int Height,
    bool[] Mask,
    string BackendName,
    bool IsAiModel,
    string? Notes = null,
    double SaliencyCoveragePercent = 0,
    bool UsedFallback = false)
{
    public int MaskPixelCount
    {
        get
        {
            int n = 0;
            for (int i = 0; i < Mask.Length; i++)
            {
                if (Mask[i]) n++;
            }
            return n;
        }
    }

    public bool IsEmpty => MaskPixelCount == 0;
}

/// <summary>
/// Pluggable segmentation backend contract (AI ONNX saliency model or deterministic geometric fallback).
/// </summary>
public interface IObjectSegmenter
{
    string Name { get; }
    bool IsAiModel { get; }
    bool IsAvailable { get; }
    string StatusMessage { get; }
    SegmentationResult Segment(SegmentationRequest request);
}

/// <summary>
/// Main-body dimensions for irregular objects (excludes thin protrusions such as handles, wheels, straps).
/// </summary>
public sealed record MainBodyDimensions(
    double LengthMm,
    double WidthMm,
    double HeightMm,
    double BaseHeightMm,
    int PointCount)
{
    public double VolumeLitres => (LengthMm * WidthMm * HeightMm) / 1_000_000.0;
}

/// <summary>
/// Configurable parameters for irregular object (suitcase / bag) measurement.
/// </summary>
public sealed record IrregularMeasurementOptions(
    double MinObjectHeightAboveFloorMeters = 0.012,
    double MaxObjectHeightAboveFloorMeters = 1.50,
    double OutlierRadiusMeters = 0.025,
    int OutlierMinNeighbors = 4,
    double ClusterVoxelMeters = 0.025,
    int MinObjectPoints = 40,
    double ExternalHeightPercentile = 0.999,
    double MainBodySliceMeters = 0.01,
    double MainBodyCellMeters = 0.01,
    double MainBodyMinSliceCoverage = 0.60,
    int MainBodyFootprintCloseRadiusCells = 1,
    double MainBodyHeightPercentile = 0.99,
    double IdealMinRangeMeters = 0.07,
    double IdealMaxRangeMeters = 0.50,
    double ExtendedMaxRangeMeters = 1.00,
    double MinValidDepthPercentage = 40.0,
    MeasurementFitMode FitMode = MeasurementFitMode.PcaOrientedBox);

/// <summary>
/// Measures irregular objects (suitcases, bags) from a segmented point cloud:
/// external dimensions (everything) and main-body dimensions (dense bulk only).
/// </summary>
public interface IIrregularObjectMeasurementEngine
{
    MeasurementResult MeasureObject(
        PointCloudData cloud,
        CalibrationProfile calibration,
        CameraIntrinsics? intrinsics,
        DepthQualityMetrics? depthQuality,
        string objectCategory = "Suitcase / Luggage",
        MeasurementMode mode = MeasurementMode.ExternalDimensions,
        SegmentationResult? segmentation = null,
        OperatorBoundaryCorrection? correction = null,
        IrregularMeasurementOptions? options = null,
        double repeatabilitySpreadMm = 0);
}
