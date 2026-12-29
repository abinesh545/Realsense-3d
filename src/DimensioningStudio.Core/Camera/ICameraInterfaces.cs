namespace DimensioningStudio.Core.Camera;

/// <summary>
/// Discovers available depth cameras from a specific backend (RealSense SDK or Simulator).
/// </summary>
public interface ICameraProvider
{
    CameraSourceKind SourceKind { get; }
    bool IsBackendAvailable { get; }
    string BackendStatusMessage { get; }
    string? NativeLibraryVersion { get; }

    IReadOnlyList<CameraDeviceInfo> EnumerateDevices();
    ICameraDevice CreateDevice(CameraDeviceInfo info);
}

/// <summary>
/// Represents an individual controllable RGB-D camera device.
/// </summary>
public interface ICameraDevice : IAsyncDisposable
{
    CameraDeviceInfo Info { get; }
    CameraConnectionState State { get; }
    StreamProfileConfig? ActiveConfig { get; }
    CameraIntrinsics? ColorIntrinsics { get; }
    CameraIntrinsics? DepthIntrinsics { get; }
    CameraCapabilities? Capabilities { get; }
    float DepthScaleMeters { get; }
    double MeasuredFps { get; }
    long TotalFramesCaptured { get; }
    long DroppedFrames { get; }
    string? LastError { get; }
    DepthQualityMetrics LatestQuality { get; }

    event EventHandler<CapturedFrameSet>? FrameReceived;
    event EventHandler<CameraConnectionState>? StateChanged;
    event EventHandler<string>? ErrorOccurred;

    Task ConnectAndStartAsync(StreamProfileConfig config, CancellationToken cancellationToken = default);
    Task ReconfigureAsync(StreamProfileConfig config, CancellationToken cancellationToken = default);
    Task ApplyExposureSettingsAsync(bool autoExposure, double exposureMicroseconds, double gain, CancellationToken cancellationToken = default);
    Task StopAndDisconnectAsync(CancellationToken cancellationToken = default);
    CameraStatusSnapshot GetStatusSnapshot();
}

/// <summary>
/// Manages one or more camera devices (architected for dual-camera D405 support)
/// and tracks the currently active camera for Live Vision and Measurement Studio.
/// </summary>
public interface ICameraManager : IAsyncDisposable
{
    int MaxSupportedCameras { get; }
    bool IsRealSenseBackendAvailable { get; }
    string RealSenseBackendMessage { get; }
    string? RealSenseSdkVersion { get; }

    IReadOnlyList<CameraDeviceInfo> DiscoveredDevices { get; }
    IReadOnlyDictionary<string, ICameraDevice> ConnectedDevices { get; }
    ICameraDevice? ActiveCamera { get; }
    string? ActiveCameraSerialNumber { get; }
    bool IncludeSimulatedDevice { get; set; }

    event EventHandler? DevicesChanged;
    event EventHandler<ICameraDevice?>? ActiveCameraChanged;
    event EventHandler<CapturedFrameSet>? ActiveFrameReceived;
    /// <summary>Frames from every connected camera (multi-camera calibration, previews and fused 3D view).</summary>
    event EventHandler<CapturedFrameSet>? FrameReceived;
    event EventHandler<string>? CameraErrorOccurred;

    IReadOnlyList<CameraDeviceInfo> RefreshDevices();
    /// <summary>
    /// Connects one camera without touching any other connected camera. The active (primary) camera only changes
    /// when <paramref name="makeActive"/> is true or no camera is active yet.
    /// </summary>
    Task ConnectCameraAsync(string serialNumber, StreamProfileConfig config, bool makeActive, CancellationToken cancellationToken = default);
    Task ApplyConfigAsync(string serialNumber, StreamProfileConfig config, CancellationToken cancellationToken = default);
    Task ApplyExposureAsync(string serialNumber, bool autoExposure, double exposureMicroseconds, double gain, CancellationToken cancellationToken = default);
    Task ConnectCameraAsync(string serialNumber, StreamProfileConfig config, CancellationToken cancellationToken = default);
    Task DisconnectCameraAsync(string serialNumber, CancellationToken cancellationToken = default);
    Task DisconnectAllAsync(CancellationToken cancellationToken = default);
    Task ApplyConfigToActiveAsync(StreamProfileConfig config, CancellationToken cancellationToken = default);
    Task ApplyExposureToActiveAsync(bool autoExposure, double exposureMicroseconds, double gain, CancellationToken cancellationToken = default);
    void SetActiveCamera(string? serialNumber);
    IReadOnlyList<CameraStatusSnapshot> GetAllStatuses();
}
