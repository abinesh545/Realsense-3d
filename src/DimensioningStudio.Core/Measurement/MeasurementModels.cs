using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.Core.Measurement;

/// <summary>
/// Explicit measurement modes defined by the system specification.
/// </summary>
public enum MeasurementMode
{
    ExternalDimensions,
    MainBodyDimensions
}

/// <summary>
/// Envelope fitting method used to turn a floor-frame point cloud into L × W × H.
/// <para>
/// <see cref="PcaOrientedBox"/> is the original Phase 4–6 hull/PCA fit.
/// <see cref="Box"/>, <see cref="Soft"/> and <see cref="Auto"/> are the robust surface-fit
/// algorithms ported from LuggageBound3D: a RANSAC top plane plus top-face minimum-area
/// rectangle and vertical-wall peaks for hard luggage, and morphological opening of the
/// XY occupancy / height map for soft bags with handles and straps.
/// </para>
/// </summary>
public enum MeasurementFitMode
{
    PcaOrientedBox,
    Auto,
    Box,
    Soft
}

/// <summary>
/// State machine for manual Measurement Studio operations (Phase 5).
/// </summary>
public enum MeasurementState
{
    Idle,
    CameraReady,
    Capturing,
    Processing,
    MeasurementAvailable,
    MeasurementInvalid,
    Saved
}

/// <summary>
/// Supported display units for dimensional outputs.
/// </summary>
public enum DimensionUnit
{
    Millimeters,
    Centimeters,
    Inches
}

/// <summary>
/// 3D Oriented Bounding Box aligned to the floor plane (Z=0, +Z up).
/// Holds 8 corners both in floor space and back-projected into camera space for 3D rendering.
/// </summary>
public sealed record OrientedBoundingBox3D(
    Vector3 CenterFloorMeters,
    Vector3 AxisLengthFloor,
    Vector3 AxisWidthFloor,
    double LengthMeters,
    double WidthMeters,
    double HeightMeters,
    double YawRadians,
    Vector3[] CornersFloorMeters,
    Vector3[] CornersCameraMeters)
{
    public double LengthMm => LengthMeters * 1000.0;
    public double WidthMm => WidthMeters * 1000.0;
    public double HeightMm => HeightMeters * 1000.0;
    public double BoundingBoxVolumeLitres => (LengthMm * WidthMm * HeightMm) / 1_000_000.0;
}

/// <summary>
/// Detailed quality & validation assessment for a dimensional measurement.
/// Does not conflate AI confidence with physical dimensional accuracy.
/// </summary>
public sealed record MeasurementQualityReport(
    double ValidDepthPercentage,
    int ObjectPointCount,
    bool IsBoundaryComplete,
    bool IsWithinWorkingRange,
    double MedianObjectDistanceMeters,
    double RepeatabilitySpreadMm,
    CalibrationStatus CalibrationStatus,
    double EstimatedUncertaintyMm,
    bool IsAcceptable,
    IReadOnlyList<string> Warnings);

/// <summary>
/// Configurable parameters for rectangular object measurement (Phase 4).
/// </summary>
public sealed record MeasurementEngineOptions(
    double MinObjectHeightAboveFloorMeters = 0.012,
    double MaxObjectHeightAboveFloorMeters = 1.50,
    double OutlierRadiusMeters = 0.025,
    int OutlierMinNeighbors = 4,
    double ClusterVoxelMeters = 0.025,
    int MinObjectPoints = 40,
    double HeightPercentile = 0.99,
    double IdealMinRangeMeters = 0.07,
    double IdealMaxRangeMeters = 0.50,
    double ExtendedMaxRangeMeters = 1.00,
    double MinValidDepthPercentage = 40.0,
    MeasurementFitMode FitMode = MeasurementFitMode.PcaOrientedBox);

/// <summary>
/// Summary of a dimensional measurement result (used by Phases 4–7).
/// Bounding-box volume = (L * W * H) / 1,000,000 litres when L, W, H are in mm.
/// </summary>
public sealed record MeasurementResult(
    Guid MeasurementId,
    DateTimeOffset TimestampUtc,
    string ObjectCategory,
    MeasurementMode Mode,
    double LengthMm,
    double WidthMm,
    double HeightMm,
    string CameraSerialNumber,
    Guid? CalibrationProfileId,
    double ValidDepthPercentage,
    bool IsValid,
    string? ValidationNotes,
    OrientedBoundingBox3D? BoundingBox = null,
    MeasurementQualityReport? Quality = null,
    int ObjectPointCount = 0,
    string? RgbSnapshotPath = null,
    string? DepthSnapshotPath = null,
    string? PointCloudPath = null,
    MainBodyDimensions? MainBody = null,
    string? SegmentationBackend = null,
    bool IsAiSegmented = false,
    bool OperatorCorrected = false,
    FusedVolumeSummary? Fused = null)
{
    /// <summary>True when the result came from the dual-camera fused method.</summary>
    public bool IsDualCamera => Fused is not null;

    public double BoundingBoxVolumeLitres => (LengthMm * WidthMm * HeightMm) / 1_000_000.0;
    public double LengthCm => LengthMm / 10.0;
    public double WidthCm => WidthMm / 10.0;
    public double HeightCm => HeightMm / 10.0;
    public double LengthInches => LengthMm / 25.4;
    public double WidthInches => WidthMm / 25.4;
    public double HeightInches => HeightMm / 25.4;

    /// <summary>True when the measurement used the irregular-object pipeline (segmentation / main body analysis).</summary>
    public bool UsesIrregularPipeline => !string.IsNullOrWhiteSpace(SegmentationBackend) || MainBody is not null;
}

/// <summary>What one camera contributed to a dual-camera fused measurement.</summary>
public sealed record FusedCameraContribution(
    string SerialNumber,
    string Label,
    int FramesUsed,
    double ValidDepthPercentage,
    int ScenePoints,
    int ObjectPoints,
    int RejectedByOtherViews);

/// <summary>
/// Volumes and diagnostics of a dual-camera (fused point cloud) measurement, all in the shared ArUco world frame.
/// <list type="bullet">
/// <item><see cref="BoxVolumeLitres"/>: L × W × H of the gravity-aligned bounding box (handling / shipping envelope).</item>
/// <item><see cref="EnvelopeVolumeLitres"/>: space under the observed top surface (2.5D height map), i.e. the object
/// as if it were solid down to the floor.</item>
/// <item><see cref="OccupiedVolumeLitres"/>: the envelope minus every voxel that one of the cameras sees straight through
/// (space carving), so open frames, gaps between wheels and the space under a trolley deck that a camera can see are removed.</item>
/// </list>
/// </summary>
public sealed record FusedVolumeSummary(
    int CameraCount,
    double BoxVolumeLitres,
    double EnvelopeVolumeLitres,
    double OccupiedVolumeLitres,
    double FootprintAreaM2,
    double VoxelSizeMm,
    double FloorCutMm,
    double CameraBaselineMm,
    double BothCamerasPercentage,
    double CrossViewResidualMm,
    IReadOnlyList<FusedCameraContribution> Cameras,
    string? AlignmentNote = null,
    int DetachedVoxels = 0,
    string? ModelName = null,
    IReadOnlyList<ObjectFeature>? Features = null,
    double ModelFitScore = double.NaN,
    string? ModelNote = null,
    int NoisePointsRemoved = 0,
    bool RegionApplied = false,
    int BackgroundPointsRemoved = 0,
    bool BackgroundApplied = false)
{
    /// <summary>Occupied volume as a fraction of the box volume (1 = a solid box, low = an open frame such as a trolley).</summary>
    public double FillRatio => BoxVolumeLitres > 1e-9 ? OccupiedVolumeLitres / BoxVolumeLitres : 0;
}

/// <summary>
/// Computes oriented bounding-box dimensions and quality diagnostics from a point cloud
/// and calibrated camera-to-floor transform, independent of any AI detector.
/// </summary>
public interface IDimensionMeasurementEngine
{
    MeasurementResult MeasureObject(
        Vision.PointCloudData cloud,
        CalibrationProfile calibration,
        CameraIntrinsics? intrinsics,
        DepthQualityMetrics? depthQuality,
        string objectCategory = "Box / Package",
        MeasurementMode mode = MeasurementMode.ExternalDimensions,
        MeasurementEngineOptions? options = null,
        double repeatabilitySpreadMm = 0);
}

/// <summary>
/// Broadcasts the latest measured bounding box so the 3D Viewer can render it live.
/// </summary>
public interface IActiveMeasurementService
{
    MeasurementResult? ActiveResult { get; }

    /// <summary>World-frame points of the active result with a role per point (dual-camera results only).</summary>
    LabeledPointCloud? ActiveLabeledCloud { get; }

    event EventHandler<MeasurementResult?>? ActiveResultChanged;
    void SetActiveResult(MeasurementResult? result, LabeledPointCloud? labeledCloud = null);
}
