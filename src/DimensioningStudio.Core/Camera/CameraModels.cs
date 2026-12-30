namespace DimensioningStudio.Core.Camera;

/// <summary>
/// Connection state of a depth camera device.
/// </summary>
public enum CameraConnectionState
{
    Disconnected,
    Connecting,
    Connected,
    Streaming,
    Faulted
}

/// <summary>
/// Identifies whether a camera device is physical hardware or a synthetic simulation source.
/// </summary>
public enum CameraSourceKind
{
    RealSenseHardware,
    Simulated
}

/// <summary>
/// Pixel format for video streams.
/// </summary>
public enum CameraPixelFormat
{
    Rgb24,
    Bgr24,
    Z16
}

/// <summary>
/// Supported stream display modes in Live Vision and Camera Management.
/// </summary>
public enum VisionFeedMode
{
    Color,
    Depth,
    AlignedOverlay,
    SideBySide
}

/// <summary>
/// Health classification of D405 depth data against its validated working range.
/// </summary>
public enum DepthQualityStatus
{
    Unknown,
    NoData,
    Good,
    Marginal,
    OutOfRange,
    Poor
}

/// <summary>
/// Immutable metadata describing a discovered camera device.
/// </summary>
public sealed record CameraDeviceInfo(
    string DeviceId,
    string SerialNumber,
    string ModelName,
    string FirmwareVersion,
    string UsbTypeDescriptor,
    CameraSourceKind SourceKind,
    int SlotIndex = 0)
{
    public bool IsSimulated => SourceKind == CameraSourceKind.Simulated;
    public string DisplayName => IsSimulated
        ? $"[SIMULATED] {ModelName} ({SerialNumber})"
        : $"{ModelName} ({SerialNumber})";
}

/// <summary>
/// Desired RGB and depth stream configuration.
/// </summary>
public sealed record StreamProfileConfig(
    int ColorWidth = 848,
    int ColorHeight = 480,
    int DepthWidth = 848,
    int DepthHeight = 480,
    int FramesPerSecond = 30,
    bool AlignDepthToColor = true,
    bool AutoExposureEnabled = true,
    double ManualExposureMicroseconds = 10000,
    double ManualGain = 16,
    bool EnablePostProcessingFilters = true)
{
    public static readonly (int Width, int Height)[] StandardResolutions =
    [
        (1280, 720),
        (848, 480),
        (640, 480),
        (480, 270)
    ];

    public static readonly int[] StandardFrameRates = [5, 15, 30, 60, 90];
}

/// <summary>
/// Pinhole camera intrinsics for metric 3D deprojection.
/// </summary>
public sealed record CameraIntrinsics(
    int Width,
    int Height,
    float Fx,
    float Fy,
    float Ppx,
    float Ppy,
    string DistortionModel,
    float[] Coefficients);

/// <summary>
/// Supported camera sensor control ranges reported by hardware.
/// </summary>
public sealed record CameraControlRange(
    bool IsSupported,
    float Min,
    float Max,
    float Step,
    float DefaultValue);

/// <summary>
/// Summary of hardware control capabilities for the connected camera.
/// </summary>
public sealed record CameraCapabilities(
    CameraControlRange Exposure,
    CameraControlRange Gain,
    bool SupportsAutoExposure,
    bool SupportsEmitter,
    float DepthScaleMeters);

/// <summary>
/// Computed depth quality diagnostics for a single depth frame.
/// </summary>
public sealed record DepthQualityMetrics(
    int TotalPixels,
    int ValidPixels,
    double ValidPercentage,
    double MinDistanceMeters,
    double MaxDistanceMeters,
    double MeanDistanceMeters,
    double MedianDistanceMeters,
    double InIdealRangePercentage,
    double CenterDistanceMeters,
    DepthQualityStatus Status,
    string StatusMessage)
{
    public static readonly DepthQualityMetrics Empty = new(
        0, 0, 0, 0, 0, 0, 0, 0, 0, DepthQualityStatus.NoData, "No depth frames received.");
}

/// <summary>
/// A synchronized RGB-D frame bundle transferred from acquisition to vision/UI layers.
/// Buffers are owned snapshots safe for cross-thread reading.
/// </summary>
public sealed class CapturedFrameSet
{
    public required string SerialNumber { get; init; }
    public required CameraSourceKind SourceKind { get; init; }
    public required long FrameNumber { get; init; }
    public required DateTimeOffset TimestampUtc { get; init; }

    public required byte[] ColorData { get; init; }
    public required int ColorWidth { get; init; }
    public required int ColorHeight { get; init; }
    public required int ColorStride { get; init; }
    public required CameraPixelFormat ColorFormat { get; init; }

    public required ushort[] DepthData { get; init; }
    public required int DepthWidth { get; init; }
    public required int DepthHeight { get; init; }
    public required float DepthScaleMeters { get; init; }
    public required bool IsDepthAlignedToColor { get; init; }

    public required CameraIntrinsics ColorIntrinsics { get; init; }
    public required CameraIntrinsics DepthIntrinsics { get; init; }
    public required DepthQualityMetrics Quality { get; init; }
    public required double MeasuredFps { get; init; }

    /// <summary>Actual exposure of this frame in µs (frame metadata), when the camera reports it.</summary>
    public double? ExposureMicroseconds { get; init; }

    /// <summary>Actual gain of this frame (frame metadata), when the camera reports it.</summary>
    public double? Gain { get; init; }
}

/// <summary>
/// Runtime status snapshot of a managed camera device.
/// </summary>
public sealed record CameraStatusSnapshot(
    CameraDeviceInfo Info,
    CameraConnectionState State,
    StreamProfileConfig? ActiveConfig,
    float DepthScaleMeters,
    double MeasuredFps,
    long TotalFramesCaptured,
    long DroppedFrames,
    string? LastError,
    DepthQualityMetrics LatestQuality,
    DateTimeOffset? ConnectedSinceUtc);
