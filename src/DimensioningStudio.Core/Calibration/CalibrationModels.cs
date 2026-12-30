using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Core.Calibration;

/// <summary>
/// Validation status of a saved camera-to-floor calibration profile.
/// </summary>
public enum CalibrationStatus
{
    NotCalibrated,
    FloorDetectedOnly,
    Validated,
    RequiresRevalidation,
    Invalid,

    /// <summary>ArUco board world frame + depth-refined floor plane (the standard calibration).</summary>
    WorldCalibrated
}

/// <summary>
/// Identifies how the horizontal XY world origin/yaw is established beyond the floor plane alone.
/// </summary>
public enum WorldReferenceKind
{
    FloorPlaneOnly,
    ArUcoMarker,
    ReferenceFixture
}

/// <summary>
/// Plane equation ax + by + cz + d = 0 in camera coordinates (meters).
/// Normal (A, B, C) is unit-length and oriented toward the camera origin.
/// </summary>
public sealed record FloorPlaneParameters(
    double A,
    double B,
    double C,
    double D,
    double InlierRatio,
    double RmsErrorMeters,
    int InlierCount = 0,
    int TotalPoints = 0)
{
    public Vector3 Normal => new((float)A, (float)B, (float)C);

    public double SignedDistance(Vector3 p) => (A * p.X) + (B * p.Y) + (C * p.Z) + D;

    /// <summary>
    /// Distance from camera optical center (0,0,0) to the floor plane in meters.
    /// </summary>
    public double CameraHeightMeters => Math.Abs(D);
}

/// <summary>
/// Known physical dimensions of a reference calibration object (in millimetres).
/// </summary>
public sealed record ReferenceObjectDimensions(
    double LengthMm,
    double WidthMm,
    double HeightMm,
    string Description = "Reference Box");

/// <summary>
/// Separate validation record comparing actual vs. measured dimensions of a reference object.
/// Never applies arbitrary global depth scaling.
/// </summary>
public sealed record ReferenceValidationResult(
    DateTimeOffset TimestampUtc,
    ReferenceObjectDimensions ActualMm,
    double MeasuredLengthMm,
    double MeasuredWidthMm,
    double MeasuredHeightMm,
    double LengthErrorMm,
    double WidthErrorMm,
    double HeightErrorMm,
    double LengthErrorPercent,
    double WidthErrorPercent,
    double HeightErrorPercent,
    int ObjectPointCount,
    bool Passed,
    string Summary);

/// <summary>
/// Full saved calibration profile linking a specific camera serial number to a floor plane
/// and optional separate reference-object validation result.
/// </summary>
public sealed record CalibrationProfile(
    Guid Id,
    string Name,
    string CameraSerialNumber,
    DateTimeOffset CreatedUtc,
    CalibrationStatus Status,
    FloorPlaneParameters? FloorPlane,
    double[] CameraToFloorTransform4x4,
    string? MountingNotes,
    CameraIntrinsics? Intrinsics = null,
    StreamProfileConfig? DepthConfig = null,
    WorldReferenceKind WorldReference = WorldReferenceKind.FloorPlaneOnly,
    string? FiducialNotes = null,
    ReferenceValidationResult? ValidationResult = null,
    int FramesAveraged = 0,
    WorldPoseCalibration? WorldPose = null);

/// <summary>
/// Options controlling RANSAC plane estimation.
/// </summary>
public sealed record RansacPlaneOptions(
    int MaxIterations = 400,
    double DistanceThresholdMeters = 0.008,
    double MinInlierRatio = 0.35,
    int MinPointsRequired = 100,
    int? RandomSeed = 42);

/// <summary>
/// Detects a dominant floor plane and builds the camera-to-floor coordinate transform.
/// </summary>
public interface IFloorCalibrator
{
    FloorPlaneParameters EstimateFloorPlane(PointCloudData cloud, RansacPlaneOptions? options = null);
    Matrix4x4 BuildCameraToFloorTransform(FloorPlaneParameters plane);
    Vector3 TransformToFloor(Vector3 cameraPoint, Matrix4x4 cameraToFloor);
}

/// <summary>
/// Manages the currently active calibration profile across Calibration, 3D Viewer, and Measurement Studio.
/// </summary>
public interface IActiveCalibrationService
{
    /// <summary>The primary (active) camera's profile — what measurement uses.</summary>
    CalibrationProfile? ActiveProfile { get; }
    event EventHandler<CalibrationProfile?>? ActiveProfileChanged;

    /// <summary>Makes <paramref name="profile"/> the active profile and registers it for its camera serial.</summary>
    void SetActiveProfile(CalibrationProfile? profile);

    /// <summary>World calibration of every camera calibrated in this session, keyed by serial.</summary>
    IReadOnlyDictionary<string, CalibrationProfile> ProfilesByCamera { get; }
    /// <summary>Raised whenever any camera's profile is added, replaced or removed.</summary>
    event EventHandler? ProfilesChanged;
    CalibrationProfile? GetProfile(string? serialNumber);
    /// <summary>Registers a camera's profile; it becomes active only if that camera is the selected one.</summary>
    void SetProfile(string serialNumber, CalibrationProfile? profile);
    /// <summary>Follows the active camera: the active profile becomes that camera's profile (or none).</summary>
    void SelectCamera(string? serialNumber);
}
