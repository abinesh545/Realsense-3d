using System.Diagnostics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;

namespace DimensioningStudio.Camera.Simulation;

/// <summary>
/// Explicitly labeled synthetic camera source for UI and pipeline verification
/// when no physical Intel RealSense D405 camera is attached.
/// Generates a tilted floor plane with a centered rectangular parcel in valid D405 depth units.
/// </summary>
public sealed class SimulatedCameraProvider : ICameraProvider
{
    private readonly AppSettings _settings;

    public SimulatedCameraProvider(AppSettings settings)
    {
        _settings = settings;
    }

    public CameraSourceKind SourceKind => CameraSourceKind.Simulated;
    public bool IsBackendAvailable => true;
    public string BackendStatusMessage => "Synthetic D405 simulator available (offline UI testing only).";
    public string? NativeLibraryVersion => "SIM";

    public IReadOnlyList<CameraDeviceInfo> EnumerateDevices() =>
    [
        new CameraDeviceInfo(
            DeviceId: "sim:D405-SIM-001",
            SerialNumber: "SIM-D405-001",
            ModelName: "RealSense D405 Simulator",
            FirmwareVersion: "SIM-1.0",
            UsbTypeDescriptor: "Virtual",
            SourceKind: CameraSourceKind.Simulated,
            SlotIndex: 0)
    ];

    public ICameraDevice CreateDevice(CameraDeviceInfo info) =>
        new SimulatedCameraDevice(info, new DepthQualityAnalyzer(_settings));
}

internal sealed class SimulatedCameraDevice : ICameraDevice
{
    private readonly DepthQualityAnalyzer _qualityAnalyzer;
    private CancellationTokenSource? _cts;
    private Task? _loopTask;
    private long _frameCounter;
    private double _measuredFps;
    private DateTimeOffset? _connectedSinceUtc;
    private DepthQualityMetrics _latestQuality = DepthQualityMetrics.Empty;
    private CameraConnectionState _state = CameraConnectionState.Disconnected;

    public SimulatedCameraDevice(CameraDeviceInfo info, DepthQualityAnalyzer qualityAnalyzer)
    {
        Info = info;
        _qualityAnalyzer = qualityAnalyzer;
        Capabilities = new CameraCapabilities(
            Exposure: new CameraControlRange(true, 100, 100000, 100, 10000),
            Gain: new CameraControlRange(true, 16, 248, 1, 16),
            SupportsAutoExposure: true,
            SupportsEmitter: false,
            DepthScaleMeters: 0.0001f);
    }

    public CameraDeviceInfo Info { get; }
    public CameraConnectionState State => _state;
    public StreamProfileConfig? ActiveConfig { get; private set; }
    public CameraIntrinsics? ColorIntrinsics { get; private set; }
    public CameraIntrinsics? DepthIntrinsics { get; private set; }
    public CameraCapabilities? Capabilities { get; }
    public float DepthScaleMeters => 0.0001f; // D405 standard 0.1 mm depth unit
    public double MeasuredFps => _measuredFps;
    public long TotalFramesCaptured => Interlocked.Read(ref _frameCounter);
    public long DroppedFrames => 0;
    public string? LastError => null;
    public DepthQualityMetrics LatestQuality => _latestQuality;

    public event EventHandler<CapturedFrameSet>? FrameReceived;
    public event EventHandler<CameraConnectionState>? StateChanged;
    public event EventHandler<string>? ErrorOccurred;

    public async Task ConnectAndStartAsync(StreamProfileConfig config, CancellationToken cancellationToken = default)
    {
        await StopAndDisconnectAsync(cancellationToken).ConfigureAwait(false);
        ActiveConfig = config;
        ColorIntrinsics = CreateIntrinsics(config.ColorWidth, config.ColorHeight);
        DepthIntrinsics = CreateIntrinsics(config.DepthWidth, config.DepthHeight);
        _connectedSinceUtc = DateTimeOffset.UtcNow;
        Interlocked.Exchange(ref _frameCounter, 0);

        _cts = new CancellationTokenSource();
        SetState(CameraConnectionState.Streaming);
        _loopTask = Task.Run(() => RunLoop(config, _cts.Token), _cts.Token);
    }

    public Task ReconfigureAsync(StreamProfileConfig config, CancellationToken cancellationToken = default)
        => ConnectAndStartAsync(config, cancellationToken);

    public Task ApplyExposureSettingsAsync(bool autoExposure, double exposureMicroseconds, double gain, CancellationToken cancellationToken = default)
    {
        if (ActiveConfig is not null)
        {
            ActiveConfig = ActiveConfig with
            {
                AutoExposureEnabled = autoExposure,
                ManualExposureMicroseconds = exposureMicroseconds,
                ManualGain = gain
            };
        }
        return Task.CompletedTask;
    }

    public async Task StopAndDisconnectAsync(CancellationToken cancellationToken = default)
    {
        if (_cts is not null)
        {
            await _cts.CancelAsync().ConfigureAwait(false);
        }
        if (_loopTask is not null)
        {
            try { await _loopTask.ConfigureAwait(false); } catch { }
            _loopTask = null;
        }
        _cts?.Dispose();
        _cts = null;
        _measuredFps = 0;
        _connectedSinceUtc = null;
        SetState(CameraConnectionState.Disconnected);
    }

    public CameraStatusSnapshot GetStatusSnapshot() => new(
        Info, _state, ActiveConfig, DepthScaleMeters, _measuredFps,
        TotalFramesCaptured, 0, null, _latestQuality, _connectedSinceUtc);

    public ValueTask DisposeAsync() => new(StopAndDisconnectAsync());

    private async Task RunLoop(StreamProfileConfig config, CancellationToken ct)
    {
        int w = config.ColorWidth;
        int h = config.ColorHeight;
        int stride = w * 3;
        int delayMs = Math.Max(16, 1000 / Math.Clamp(config.FramesPerSecond, 5, 60));

        var rng = new Random(42);
        var fpsWatch = Stopwatch.StartNew();
        int fpsFrames = 0;

        // Precompute synthetic scene: floor at ~0.44m (tilted slightly) + parcel box raised by 0.11m.
        var baseColor = new byte[stride * h];
        var baseDepth = new ushort[w * h];
        BuildSyntheticScene(w, h, baseColor, baseDepth);

        while (!ct.IsCancellationRequested)
        {
            var frameStart = Stopwatch.StartNew();
            var colorCopy = new byte[baseColor.Length];
            Buffer.BlockCopy(baseColor, 0, colorCopy, 0, baseColor.Length);
            var depthCopy = new ushort[baseDepth.Length];

            // Subtle realistic sensor noise (~0.5 mm)
            for (int i = 0; i < baseDepth.Length; i++)
            {
                ushort d = baseDepth[i];
                if (d == 0) continue;
                int jitter = rng.Next(-4, 5);
                depthCopy[i] = (ushort)Math.Clamp(d + jitter, 700, 12000);
            }

            long frameNo = Interlocked.Increment(ref _frameCounter);
            fpsFrames++;
            if (fpsWatch.ElapsedMilliseconds >= 500)
            {
                _measuredFps = Math.Round(fpsFrames / fpsWatch.Elapsed.TotalSeconds, 1);
                fpsFrames = 0;
                fpsWatch.Restart();
            }

            // Moving scan bar indicator so operator unmistakably sees live synthetic frames.
            int scanY = (int)((frameNo * 4) % h);
            int scanOffset = scanY * stride;
            for (int x = 0; x < w; x++)
            {
                int p = scanOffset + (x * 3);
                colorCopy[p] = 20;
                colorCopy[p + 1] = 175;
                colorCopy[p + 2] = 245;
            }

            var quality = _qualityAnalyzer.Analyze(depthCopy, w, h, DepthScaleMeters);
            _latestQuality = quality;
            var intrinsics = CreateIntrinsics(w, h);

            FrameReceived?.Invoke(this, new CapturedFrameSet
            {
                SerialNumber = Info.SerialNumber,
                SourceKind = CameraSourceKind.Simulated,
                FrameNumber = frameNo,
                TimestampUtc = DateTimeOffset.UtcNow,
                ColorData = colorCopy,
                ColorWidth = w,
                ColorHeight = h,
                ColorStride = stride,
                ColorFormat = CameraPixelFormat.Bgr24,
                DepthData = depthCopy,
                DepthWidth = w,
                DepthHeight = h,
                DepthScaleMeters = DepthScaleMeters,
                IsDepthAlignedToColor = config.AlignDepthToColor,
                ColorIntrinsics = intrinsics,
                DepthIntrinsics = intrinsics,
                Quality = quality,
                MeasuredFps = _measuredFps
            });

            int wait = Math.Max(1, delayMs - (int)frameStart.ElapsedMilliseconds);
            try { await Task.Delay(wait, ct).ConfigureAwait(false); }
            catch (OperationCanceledException) { break; }
        }
    }

    private static void BuildSyntheticScene(int w, int h, byte[] color, ushort[] depth)
    {
        int boxMinX = (int)(w * 0.30);
        int boxMaxX = (int)(w * 0.68);
        int boxMinY = (int)(h * 0.28);
        int boxMaxY = (int)(h * 0.74);

        for (int y = 0; y < h; y++)
        {
            double ny = (double)y / h;
            for (int x = 0; x < w; x++)
            {
                double nx = (double)x / w;
                int p = ((y * w) + x) * 3;
                bool inBox = x >= boxMinX && x <= boxMaxX && y >= boxMinY && y <= boxMaxY;

                // Floor plane gently sloping 0.42m..0.48m in D405 ideal range.
                double floorZ = 0.42 + (ny * 0.06);
                if (inBox)
                {
                    double boxZ = floorZ - 0.11; // 110 mm tall synthetic box
                    depth[(y * w) + x] = (ushort)(boxZ / 0.0001);

                    // Cardboard-toned RGB surface with subtle grid.
                    bool edge = x <= boxMinX + 3 || x >= boxMaxX - 3 || y <= boxMinY + 3 || y >= boxMaxY - 3;
                    color[p] = edge ? (byte)65 : (byte)112;
                    color[p + 1] = edge ? (byte)98 : (byte)154;
                    color[p + 2] = edge ? (byte)138 : (byte)196;
                }
                else
                {
                    // Leave a small 3% border dropout to mimic real passive stereo edge noise.
                    bool dropout = (x < 6 || y < 6) && ((x + y) % 3 == 0);
                    depth[(y * w) + x] = dropout ? (ushort)0 : (ushort)(floorZ / 0.0001);

                    // Subtle dark concrete tile pattern.
                    bool tileLine = ((int)(nx * 10) != (int)((nx + 0.004) * 10)) ||
                                    ((int)(ny * 8) != (int)((ny + 0.004) * 8));
                    byte baseVal = tileLine ? (byte)42 : (byte)58;
                    color[p] = baseVal;
                    color[p + 1] = (byte)(baseVal + 3);
                    color[p + 2] = (byte)(baseVal + 5);
                }
            }
        }
    }

    private static CameraIntrinsics CreateIntrinsics(int w, int h)
    {
        // Representative D405 nominal FOV (87° H x 58° V) for simulator projection only.
        float fx = (float)(w / (2.0 * Math.Tan(87.0 * Math.PI / 360.0)));
        float fy = (float)(h / (2.0 * Math.Tan(58.0 * Math.PI / 360.0)));
        return new CameraIntrinsics(w, h, fx, fy, w * 0.5f, h * 0.5f, "None", [0, 0, 0, 0, 0]);
    }

    private void SetState(CameraConnectionState newState)
    {
        _state = newState;
        StateChanged?.Invoke(this, newState);
    }

    private void RaiseUnusedError(string message) => ErrorOccurred?.Invoke(this, message);
}
