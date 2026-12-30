namespace DimensioningStudio.Core.Logging;

/// <summary>Which measuring method a logged result came from.</summary>
public enum LoggedMethod
{
    /// <summary>RealSense stereo depth only (single camera or dual-camera fused point cloud).</summary>
    RealSense,

    /// <summary>Depth Anything V3 only (monocular AI depth scaled to metres).</summary>
    DepthAnythingV3,

    /// <summary>Depth Anything V3 + RealSense pixel fusion.</summary>
    Combined,

    /// <summary>Combined "best of each" final answer (per dimension from fusion / RealSense / Depth Anything).</summary>
    CombinedFinal,

    /// <summary>Silhouette method: outlines of every camera intersected in 3D (visual hull) + RealSense free space.</summary>
    Silhouette
}

/// <summary>
/// One measurement event in the measurement log: what was measured, how, by which methods, with which calibration.
/// Everything is plain data (JSON-serialisable) so it can be stored, reloaded and exported to Excel / CSV.
/// Lengths are stored in millimetres; exports add centimetres.
/// </summary>
public sealed class MeasurementLogEntry
{
    public Guid Id { get; set; } = Guid.NewGuid();
    public DateTimeOffset TimestampUtc { get; set; } = DateTimeOffset.UtcNow;

    /// <summary>Page the measurement was taken on: "Measurement Studio", "Depth Anything V3", "DA V3 + RealSense Fusion".</summary>
    public string SourcePage { get; set; } = string.Empty;

    /// <summary>Object type chosen by the operator (Box / Package, Suitcase / Luggage, Duffel Bag, …).</summary>
    public string ObjectCategory { get; set; } = string.Empty;

    /// <summary>Selected measurement mode: "External" or "Main body (internal)".</summary>
    public string MeasurementMode { get; set; } = string.Empty;

    public string? FitMode { get; set; }
    public string? DepthAnchorMode { get; set; }
    public int CaptureFrames { get; set; }
    public bool ImageSubtractionEnabled { get; set; }
    public bool CropBoxApplied { get; set; }
    public string? CropBoxDescription { get; set; }
    public string? DepthAnythingModel { get; set; }
    public string AppVersion { get; set; } = string.Empty;
    public string MachineName { get; set; } = string.Empty;

    /// <summary>Results of every method that ran on this capture (RealSense, Depth Anything V3, Combined, …).</summary>
    public List<MethodLogRecord> Methods { get; set; } = [];

    /// <summary>ArUco / world calibration of every camera used.</summary>
    public List<CameraCalibrationLog> Cameras { get; set; } = [];

    /// <summary>Distances and angles between every pair of cameras.</summary>
    public List<CameraPairLog> CameraPairs { get; set; } = [];

    /// <summary>Depth Anything V3 per-camera diagnostics (inference, metric scale fit, pixel fusion).</summary>
    public List<DepthAnythingCameraLog> DepthAnything { get; set; } = [];

    /// <summary>Silhouette method per-camera diagnostics.</summary>
    public List<SilhouetteCameraLog> Silhouette { get; set; } = [];

    /// <summary>Findings of the combined method (why each dimension was taken from where).</summary>
    public List<string> Findings { get; set; } = [];

    // ------------------------------------------------------------ operator annotations (editable afterwards)

    public string? OperatorNote { get; set; }
    public List<string> Tags { get; set; } = [];

    /// <summary>Known true dimensions of the object (e.g. tape-measured), used to compute each method's error.</summary>
    public KnownDimensions? Known { get; set; }

    public MethodLogRecord? Method(LoggedMethod m) => Methods.FirstOrDefault(x => x.Method == m);

    /// <summary>The method shown as the page's answer (Combined final, else Combined, else the first method).</summary>
    public MethodLogRecord? Primary =>
        Methods.FirstOrDefault(m => m.IsPrimary) ?? Method(LoggedMethod.CombinedFinal) ?? Method(LoggedMethod.Combined) ?? Methods.FirstOrDefault();
}

/// <summary>Reference (ground-truth) dimensions entered by the operator, in millimetres.</summary>
public sealed record KnownDimensions(double LengthMm, double WidthMm, double HeightMm, string? Source = null)
{
    public double VolumeLitres => LengthMm * WidthMm * HeightMm / 1_000_000.0;
}

/// <summary>Result of one method in a logged measurement. External and main-body ("internal") dimensions together.</summary>
public sealed class MethodLogRecord
{
    public LoggedMethod Method { get; set; }
    public string MethodName { get; set; } = string.Empty;

    /// <summary>True for the result the page showed as its answer.</summary>
    public bool IsPrimary { get; set; }

    public bool Succeeded { get; set; } = true;
    public string? FailureReason { get; set; }
    public bool IsValid { get; set; }

    // External dimensions (gravity-aligned bounding box)
    public double LengthMm { get; set; }
    public double WidthMm { get; set; }
    public double HeightMm { get; set; }
    public double BoxVolumeLitres { get; set; }
    public double EnvelopeVolumeLitres { get; set; } = double.NaN;
    public double OccupiedVolumeLitres { get; set; } = double.NaN;
    public double FootprintAreaM2 { get; set; } = double.NaN;

    /// <summary>Where each dimension came from (Combined final only), e.g. "Pixel fusion — default".</summary>
    public string? LengthSource { get; set; }
    public string? WidthSource { get; set; }
    public string? HeightSource { get; set; }

    // Main body ("internal") dimensions: shell without wheels, handles, straps
    public bool HasMainBody { get; set; }
    public double MainBodyLengthMm { get; set; } = double.NaN;
    public double MainBodyWidthMm { get; set; } = double.NaN;
    public double MainBodyHeightMm { get; set; } = double.NaN;
    public double MainBodyBaseHeightMm { get; set; } = double.NaN;
    public double MainBodyVolumeLitres { get; set; } = double.NaN;

    // Quality
    public int ObjectPointCount { get; set; }
    public double ValidDepthPercentage { get; set; } = double.NaN;
    public double EstimatedUncertaintyMm { get; set; } = double.NaN;
    public double MedianObjectDistanceMm { get; set; } = double.NaN;
    public double CrossViewResidualMm { get; set; } = double.NaN;
    public double BothCamerasPercentage { get; set; } = double.NaN;
    public string? ObjectModel { get; set; }
    public double ModelFitScore { get; set; } = double.NaN;
    public bool BackgroundApplied { get; set; }
    public int BackgroundPointsRemoved { get; set; }
    public int NoisePointsRemoved { get; set; }
    public List<string> ObjectFeatures { get; set; } = [];
    public List<string> Warnings { get; set; } = [];
    public string? Notes { get; set; }

    /// <summary>Point cloud of the measured object (world frame, mm), relative to the entry folder; null when not saved.</summary>
    public string? PointCloudFile { get; set; }
    public int PointCloudPoints { get; set; }
}

/// <summary>
/// ArUco world calibration of one camera. Physical values in mm (exports add cm); image values in pixels.
/// <para>Pixel quantities at the board: a marker of size s at distance d is imaged f·s/d pixels wide, and one pixel
/// covers d/f mm (ground sampling distance, GSD).</para>
/// </summary>
public sealed class CameraCalibrationLog
{
    public string SerialNumber { get; set; } = string.Empty;
    public string Label { get; set; } = string.Empty;
    public string? ProfileName { get; set; }
    public Guid? ProfileId { get; set; }
    public DateTimeOffset? CalibratedUtc { get; set; }
    public string? CalibrationStatus { get; set; }
    public bool HasWorldPose { get; set; }

    // ---- ArUco sheet parameters
    public string? BoardPreset { get; set; }
    public string? Dictionary { get; set; }
    public int MarkersX { get; set; }
    public int MarkersY { get; set; }
    public int FirstMarkerId { get; set; }
    public int LastMarkerId { get; set; }
    public double MarkerSizeMm { get; set; } = double.NaN;
    public double MarkerGapMm { get; set; } = double.NaN;
    public double BoardWidthMm { get; set; } = double.NaN;
    public double BoardHeightMm { get; set; } = double.NaN;
    public double BoardPlacementXMm { get; set; }
    public double BoardPlacementYMm { get; set; }
    public double BoardPlacementYawDeg { get; set; }

    // ---- camera intrinsics (pixels)
    public int ImageWidthPx { get; set; }
    public int ImageHeightPx { get; set; }
    public double FocalLengthXPx { get; set; } = double.NaN;
    public double FocalLengthYPx { get; set; } = double.NaN;
    public double PrincipalPointXPx { get; set; } = double.NaN;
    public double PrincipalPointYPx { get; set; } = double.NaN;

    // ---- camera distance / pose (mm, degrees)
    public double CameraHeightAboveFloorMm { get; set; } = double.NaN;
    public double BoardDistanceMm { get; set; } = double.NaN;
    public double CameraPositionXMm { get; set; } = double.NaN;
    public double CameraPositionYMm { get; set; } = double.NaN;
    public double CameraPositionZMm { get; set; } = double.NaN;
    public double CameraYawDeg { get; set; } = double.NaN;
    public double TiltFromNadirDeg { get; set; } = double.NaN;
    public double TiltTowardXDeg { get; set; } = double.NaN;
    public double TiltTowardYDeg { get; set; } = double.NaN;

    // ---- the sheet as seen in the image (pixels)
    public double MarkerSizePx { get; set; } = double.NaN;
    public double BoardWidthPx { get; set; } = double.NaN;
    public double BoardHeightPx { get; set; } = double.NaN;
    /// <summary>Millimetres covered by one pixel at the board distance (ground sampling distance).</summary>
    public double MmPerPixelAtBoard { get; set; } = double.NaN;
    public double PixelsPerMmAtBoard { get; set; } = double.NaN;

    // ---- calibration quality
    public double ReprojectionErrorPx { get; set; } = double.NaN;
    /// <summary>Reprojection error converted to millimetres at the board distance.</summary>
    public double ReprojectionErrorMm { get; set; } = double.NaN;
    public int MarkersDetected { get; set; }
    public int MarkersTotal { get; set; }
    public string? DetectedMarkerIds { get; set; }
    public int FramesCaptured { get; set; }
    public int FramesUsed { get; set; }
    public double TranslationSpreadMm { get; set; } = double.NaN;
    public double RotationSpreadDeg { get; set; } = double.NaN;
    public double FloorPlaneRmsMm { get; set; } = double.NaN;
    public double FloorInlierPercentage { get; set; } = double.NaN;
    public List<string> Warnings { get; set; } = [];
}

/// <summary>Geometry between two calibrated cameras (from their ArUco world poses).</summary>
public sealed class CameraPairLog
{
    public string CameraA { get; set; } = string.Empty;
    public string CameraB { get; set; } = string.Empty;
    /// <summary>Straight-line distance between the two optical centres.</summary>
    public double BaselineMm { get; set; }
    public double HorizontalDistanceMm { get; set; }
    public double HeightDifferenceMm { get; set; }
    public double OpticalAxisAngleDeg { get; set; }
    /// <summary>The baseline expressed in camera A / camera B pixels at their board distance (baseline / GSD).</summary>
    public double BaselinePxAtBoardA { get; set; } = double.NaN;
    public double BaselinePxAtBoardB { get; set; } = double.NaN;
}

/// <summary>Depth Anything V3 diagnostics of one camera.</summary>
public sealed class DepthAnythingCameraLog
{
    public string Label { get; set; } = string.Empty;
    public string SerialNumber { get; set; } = string.Empty;
    /// <summary>"Depth Anything V3" page or "DA V3 + RealSense Fusion".</summary>
    public string Context { get; set; } = string.Empty;
    public double InferenceMs { get; set; }
    public int InputWidthPx { get; set; }
    public int InputHeightPx { get; set; }
    public bool ScaleOk { get; set; }
    public string? ScaleDescription { get; set; }
    public string? ScaleFailure { get; set; }
    public double ScaleA { get; set; } = double.NaN;
    public double ScaleB { get; set; } = double.NaN;
    public double FitErrorMm { get; set; } = double.NaN;
    public double FitErrorPercent { get; set; } = double.NaN;
    public double InlierPercentage { get; set; } = double.NaN;
    // pixel fusion (combined page)
    public double AgreementPercentage { get; set; } = double.NaN;
    public int EdgePixelsReplaced { get; set; }
    public int HolesFilled { get; set; }
    public int DepthAnythingEdgePixels { get; set; }
}

/// <summary>Silhouette method diagnostics of one camera.</summary>
public sealed class SilhouetteCameraLog
{
    public string Label { get; set; } = string.Empty;
    public string SerialNumber { get; set; } = string.Empty;
    public double SilhouettePercentage { get; set; }
    public int RealSensePixels { get; set; }
    public int HullFilledPixels { get; set; }
    public bool UsedColor { get; set; }
    public bool TouchesImageBorder { get; set; }
    public double VoxelSizeMm { get; set; }
    public int HullVoxels { get; set; }
    public double HullVolumeLitres { get; set; }
}
