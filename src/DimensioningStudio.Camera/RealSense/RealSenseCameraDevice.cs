using System.Diagnostics;
using System.Runtime.InteropServices;
using DimensioningStudio.Core.Camera;
using Intel.RealSense;
using Microsoft.Extensions.Logging;
using RsStream = Intel.RealSense.Stream;

namespace DimensioningStudio.Camera.RealSense;

/// <summary>
/// Manages an individual Intel RealSense D405/D400 device pipeline asynchronously.
/// Handles deterministic unmanaged frame disposal, alignment, intrinsics, depth scale,
/// post-processing filters, and safe disconnect/re-connect recovery.
/// </summary>
public sealed class RealSenseCameraDevice : ICameraDevice
{
    private readonly DepthQualityAnalyzer _qualityAnalyzer;
    private readonly ILogger<RealSenseCameraDevice> _logger;
    private readonly SemaphoreSlim _lifecycleLock = new(1, 1);

    private Pipeline? _pipeline;
    private Sensor? _depthSensor;
    private CancellationTokenSource? _captureCts;
    private Task? _captureTask;

    private CameraConnectionState _state = CameraConnectionState.Disconnected;
    private long _frameCounter;
    private long _droppedFrames;
    private double _measuredFps;
    private DateTimeOffset? _connectedSinceUtc;
    private string? _lastError;
    private DepthQualityMetrics _latestQuality = DepthQualityMetrics.Empty;

    public RealSenseCameraDevice(
        CameraDeviceInfo info,
        DepthQualityAnalyzer qualityAnalyzer,
        ILogger<RealSenseCameraDevice> logger)
    {
        Info = info;
        _qualityAnalyzer = qualityAnalyzer;
        _logger = logger;
    }

    public CameraDeviceInfo Info { get; }
    public CameraConnectionState State => _state;
    public StreamProfileConfig? ActiveConfig { get; private set; }
    public CameraIntrinsics? ColorIntrinsics { get; private set; }
    public CameraIntrinsics? DepthIntrinsics { get; private set; }
    public CameraCapabilities? Capabilities { get; private set; }
    public float DepthScaleMeters { get; private set; } = 0.0001f;
    public double MeasuredFps => _measuredFps;
    public long TotalFramesCaptured => Interlocked.Read(ref _frameCounter);
    public long DroppedFrames => Interlocked.Read(ref _droppedFrames);
    public string? LastError => _lastError;
    public DepthQualityMetrics LatestQuality => _latestQuality;

    public event EventHandler<CapturedFrameSet>? FrameReceived;
    public event EventHandler<CameraConnectionState>? StateChanged;
    public event EventHandler<string>? ErrorOccurred;

    public async Task ConnectAndStartAsync(StreamProfileConfig config, CancellationToken cancellationToken = default)
    {
        await _lifecycleLock.WaitAsync(cancellationToken).ConfigureAwait(false);
        try
        {
            await StopInternalAsync().ConfigureAwait(false);
            SetState(CameraConnectionState.Connecting);
            _lastError = null;

            config = await Task.Run(() => StartPipelineWithFallback(config), cancellationToken).ConfigureAwait(false);

            ActiveConfig = config;
            _connectedSinceUtc = DateTimeOffset.UtcNow;
            Interlocked.Exchange(ref _frameCounter, 0);
            Interlocked.Exchange(ref _droppedFrames, 0);
            _measuredFps = 0;

            _captureCts = new CancellationTokenSource();
            var ct = _captureCts.Token;
            SetState(CameraConnectionState.Streaming);

            _captureTask = Task.Run(() => CaptureLoop(config, ct), ct);
            _logger.LogInformation("Started RealSense camera {Serial} at {CW}x{CH}/{DW}x{DH}@{Fps}fps.",
                Info.SerialNumber, config.ColorWidth, config.ColorHeight, config.DepthWidth, config.DepthHeight, config.FramesPerSecond);
        }
        catch (Exception ex)
        {
            _lastError = ex.Message;
            SetState(CameraConnectionState.Faulted);
            ErrorOccurred?.Invoke(this, $"[{Info.SerialNumber}] Failed to start camera: {ex.Message}");
            _logger.LogError(ex, "Failed to start RealSense camera {Serial}.", Info.SerialNumber);
            await StopInternalAsync(keepErrorState: true).ConfigureAwait(false);
            throw new CameraOperationException($"Failed to connect to {Info.DisplayName}: {ex.Message}", Info.SerialNumber, ex);
        }
        finally
        {
            _lifecycleLock.Release();
        }
    }

    public async Task ReconfigureAsync(StreamProfileConfig config, CancellationToken cancellationToken = default)
    {
        await ConnectAndStartAsync(config, cancellationToken).ConfigureAwait(false);
    }

    public Task ApplyExposureSettingsAsync(bool autoExposure, double exposureMicroseconds, double gain, CancellationToken cancellationToken = default)
    {
        if (_depthSensor is null)
        {
            return Task.CompletedTask;
        }

        try
        {
            if (_depthSensor.Options.Supports(Option.EnableAutoExposure))
            {
                _depthSensor.Options[Option.EnableAutoExposure].Value = autoExposure ? 1f : 0f;
            }

            if (!autoExposure)
            {
                if (_depthSensor.Options.Supports(Option.Exposure))
                {
                    var opt = _depthSensor.Options[Option.Exposure];
                    opt.Value = Math.Clamp((float)exposureMicroseconds, opt.Min, opt.Max);
                }
                if (_depthSensor.Options.Supports(Option.Gain))
                {
                    var opt = _depthSensor.Options[Option.Gain];
                    opt.Value = Math.Clamp((float)gain, opt.Min, opt.Max);
                }
            }

            ActiveConfig = ActiveConfig is not null
                ? ActiveConfig with
                {
                    AutoExposureEnabled = autoExposure,
                    ManualExposureMicroseconds = exposureMicroseconds,
                    ManualGain = gain
                }
                : null;
        }
        catch (Exception ex)
        {
            _logger.LogWarning(ex, "Failed to apply exposure settings on {Serial}.", Info.SerialNumber);
            ErrorOccurred?.Invoke(this, $"[{Info.SerialNumber}] Exposure setting rejected: {ex.Message}");
        }

        return Task.CompletedTask;
    }

    public async Task StopAndDisconnectAsync(CancellationToken cancellationToken = default)
    {
        await _lifecycleLock.WaitAsync(cancellationToken).ConfigureAwait(false);
        try
        {
            await StopInternalAsync().ConfigureAwait(false);
            SetState(CameraConnectionState.Disconnected);
            _logger.LogInformation("Disconnected RealSense camera {Serial}.", Info.SerialNumber);
        }
        finally
        {
            _lifecycleLock.Release();
        }
    }

    public CameraStatusSnapshot GetStatusSnapshot() => new(
        Info: Info,
        State: _state,
        ActiveConfig: ActiveConfig,
        DepthScaleMeters: DepthScaleMeters,
        MeasuredFps: _measuredFps,
        TotalFramesCaptured: TotalFramesCaptured,
        DroppedFrames: DroppedFrames,
        LastError: _lastError,
        LatestQuality: _latestQuality,
        ConnectedSinceUtc: _connectedSinceUtc);

    public async ValueTask DisposeAsync()
    {
        await StopAndDisconnectAsync().ConfigureAwait(false);
        _lifecycleLock.Dispose();
    }

    /// <summary>
    /// Starts the requested profile; if the camera rejects it (typically because the D405 enumerated on a
    /// USB 2 link, which cannot carry 848×480 colour + depth at 30 fps) it tries progressively lighter profiles
    /// and returns the one that actually started.
    /// </summary>
    private StreamProfileConfig StartPipelineWithFallback(StreamProfileConfig requested)
    {
        var candidates = new List<StreamProfileConfig> { requested };
        foreach (var (w, h, fps) in new[] { (848, 480, 15), (848, 480, 5), (640, 480, 15), (640, 480, 5), (480, 270, 15), (480, 270, 5) })
        {
            var c = requested with { ColorWidth = w, ColorHeight = h, DepthWidth = w, DepthHeight = h, FramesPerSecond = fps };
            if (!candidates.Contains(c)) candidates.Add(c);
        }

        Exception? first = null;
        foreach (var candidate in candidates)
        {
            try
            {
                StartPipeline(candidate);
                if (!ReferenceEquals(candidate, requested))
                {
                    string msg = $"[{Info.SerialNumber}] Requested {requested.ColorWidth}×{requested.ColorHeight}@{requested.FramesPerSecond} was rejected " +
                                 $"(USB link: {Info.UsbTypeDescriptor}). Running at {candidate.ColorWidth}×{candidate.ColorHeight}@{candidate.FramesPerSecond} instead" +
                                 (Info.UsbTypeDescriptor.StartsWith('2') ? " — plug the D405 into a USB 3 port/cable for full speed." : ".");
                    _logger.LogWarning("{Message}", msg);
                    ErrorOccurred?.Invoke(this, msg);
                }
                return candidate;
            }
            catch (Exception ex)
            {
                first ??= ex;
                try { _pipeline?.Stop(); } catch { }
                _pipeline?.Dispose();
                _pipeline = null;
            }
        }

        throw first ?? new InvalidOperationException("No stream profile could be started.");
    }

    private void StartPipeline(StreamProfileConfig config)
    {
        var pipeline = new Pipeline();
        var rsConfig = new Config();
        rsConfig.EnableDevice(Info.SerialNumber);
        rsConfig.EnableStream(RsStream.Color, config.ColorWidth, config.ColorHeight, Format.Bgr8, config.FramesPerSecond);
        rsConfig.EnableStream(RsStream.Depth, config.DepthWidth, config.DepthHeight, Format.Z16, config.FramesPerSecond);

        PipelineProfile profile;
        try
        {
            profile = pipeline.Start(rsConfig);
        }
        catch
        {
            pipeline.Dispose();
            rsConfig.Dispose();
            throw;
        }

        using var profileScope = profile;
        using var device = profile.Device;

        // Locate depth sensor for depth scale & exposure controls.
        foreach (var sensor in device.Sensors)
        {
            if (sensor.Is(Extension.DepthSensor))
            {
                _depthSensor = sensor;
                DepthScaleMeters = sensor.DepthScale;
                break;
            }
            sensor.Dispose();
        }

        // Retrieve intrinsics.
        using (var colorStream = profile.GetStream<VideoStreamProfile>(RsStream.Color))
        {
            ColorIntrinsics = ToCoreIntrinsics(colorStream.GetIntrinsics());
        }
        using (var depthStream = profile.GetStream<VideoStreamProfile>(RsStream.Depth))
        {
            DepthIntrinsics = ToCoreIntrinsics(depthStream.GetIntrinsics());
        }

        Capabilities = ReadCapabilities(_depthSensor, DepthScaleMeters);
        _pipeline = pipeline;

        ApplyExposureSettingsAsync(
            config.AutoExposureEnabled,
            config.ManualExposureMicroseconds,
            config.ManualGain).GetAwaiter().GetResult();
    }

    private sealed class FrameProcessingBlocks : IDisposable
    {
        public Align? Align { get; }
        public SpatialFilter? Spatial { get; }
        public TemporalFilter? Temporal { get; }
        public HoleFillingFilter? HoleFilling { get; }

        private FrameProcessingBlocks(Align? align, SpatialFilter? spatial, TemporalFilter? temporal, HoleFillingFilter? holeFilling)
        {
            Align = align;
            Spatial = spatial;
            Temporal = temporal;
            HoleFilling = holeFilling;
        }

        public static FrameProcessingBlocks Create(StreamProfileConfig config) => new(
            config.AlignDepthToColor ? new Align(RsStream.Color) : null,
            config.EnablePostProcessingFilters ? new SpatialFilter() : null,
            config.EnablePostProcessingFilters ? new TemporalFilter() : null,
            config.EnablePostProcessingFilters ? new HoleFillingFilter() : null);

        public void Dispose()
        {
            HoleFilling?.Dispose();
            Temporal?.Dispose();
            Spatial?.Dispose();
            Align?.Dispose();
        }
    }

    private void CaptureLoop(StreamProfileConfig config, CancellationToken ct)
    {
        var blocks = FrameProcessingBlocks.Create(config);

        var fpsWatch = Stopwatch.StartNew();
        int fpsFrames = 0;
        int consecutiveProcessingFailures = 0;
        long lastProcessingWarningTick = 0;

        byte[]? colorBuffer = null;
        ushort[]? depthBuffer = null;
        int consecutiveTimeouts = 0;
        int restarts = 0;

        try
        {
            while (!ct.IsCancellationRequested)
            {
                FrameSet rawFrames;
                try
                {
                    var pipeline = _pipeline;
                    if (pipeline is null) break;

                    if (!pipeline.TryWaitForFrames(out rawFrames, timeout_ms: 2500))
                    {
                        Interlocked.Increment(ref _droppedFrames);
                        // ~7.5 s without a single frame: the stream has stalled. Restart it instead of
                        // leaving the live view frozen.
                        if (++consecutiveTimeouts >= 3)
                        {
                            consecutiveTimeouts = 0;
                            if (!TryRestartPipeline(config, ct, ref restarts, "no frames for 7.5 s")) break;
                            blocks.Dispose();
                            blocks = FrameProcessingBlocks.Create(config);
                        }
                        continue;
                    }
                    consecutiveTimeouts = 0;
                }
                catch (OperationCanceledException)
                {
                    break;
                }
                catch (Exception ex)
                {
                    // Waiting for frames failed (USB hiccup, SDK frame-pool exhaustion, ...). Restart the pipeline
                    // a few times before giving up; previously the loop stopped here and the live feed froze.
                    _logger.LogError(ex, "Capture loop error on RealSense camera {Serial}.", Info.SerialNumber);
                    if (!TryRestartPipeline(config, ct, ref restarts, ex.Message)) break;
                    blocks.Dispose();
                    blocks = FrameProcessingBlocks.Create(config);
                    continue;
                }

                try
                {
                    using (rawFrames)
                    {
                        var bundle = ProcessRawFrames(
                            rawFrames, blocks, config,
                            ref colorBuffer, ref depthBuffer, ref fpsFrames, fpsWatch);
                        if (bundle is null)
                        {
                            Interlocked.Increment(ref _droppedFrames);
                            continue;
                        }

                        consecutiveProcessingFailures = 0;
                        restarts = 0;
                        try
                        {
                            FrameReceived?.Invoke(this, bundle);
                        }
                        catch (Exception subscriberEx)
                        {
                            // A faulty subscriber must never kill acquisition.
                            _logger.LogWarning(subscriberEx, "Frame subscriber threw on {Serial}; frame skipped.", Info.SerialNumber);
                        }
                    }
                }
                catch (OperationCanceledException)
                {
                    break;
                }
                catch (Exception ex)
                {
                    // A processing-block failure (Align/filters) is recoverable: skip this frame and keep
                    // streaming instead of faulting the whole camera. Recreate the blocks if it repeats.
                    Interlocked.Increment(ref _droppedFrames);
                    consecutiveProcessingFailures++;

                    long now = Environment.TickCount64;
                    if (now - lastProcessingWarningTick >= 2000)
                    {
                        lastProcessingWarningTick = now;
                        _logger.LogWarning(ex,
                            "Skipped frame on RealSense camera {Serial} after processing error (dropped {Dropped}, consecutive {Consecutive}).",
                            Info.SerialNumber, DroppedFrames, consecutiveProcessingFailures);
                    }

                    if (consecutiveProcessingFailures >= 3)
                    {
                        blocks.Dispose();
                        blocks = FrameProcessingBlocks.Create(config);
                        consecutiveProcessingFailures = 0;
                    }
                }
            }
        }
        finally
        {
            blocks.Dispose();
        }
    }

    /// <summary>Stops and restarts the RealSense pipeline from inside the capture loop. Returns false when giving up.</summary>
    private bool TryRestartPipeline(StreamProfileConfig config, CancellationToken ct, ref int restarts, string reason)
    {
        const int maxRestarts = 5;
        while (!ct.IsCancellationRequested && restarts < maxRestarts)
        {
            restarts++;
            ErrorOccurred?.Invoke(this, $"[{Info.SerialNumber}] Stream interrupted ({reason}) — restarting camera (attempt {restarts}/{maxRestarts})...");
            _logger.LogWarning("Restarting RealSense pipeline on {Serial} (attempt {Attempt}): {Reason}", Info.SerialNumber, restarts, reason);
            try
            {
                try { _pipeline?.Stop(); } catch { /* already stopped */ }
                _pipeline?.Dispose();
                _pipeline = null;
                _depthSensor?.Dispose();
                _depthSensor = null;

                if (ct.WaitHandle.WaitOne(TimeSpan.FromMilliseconds(500 * restarts))) return false;
                StartPipeline(config);
                SetState(CameraConnectionState.Streaming);
                ErrorOccurred?.Invoke(this, $"[{Info.SerialNumber}] Stream recovered.");
                return true;
            }
            catch (Exception ex)
            {
                reason = ex.Message;
            }
        }

        if (ct.IsCancellationRequested) return false;
        _lastError = reason;
        string usbHint = Info.UsbTypeDescriptor.StartsWith('2')
            ? " The D405 is on a USB 2 link, which cannot carry colour + depth reliably: plug it into a USB 3 port with a USB 3 cable, then reconnect."
            : " Reconnect the camera in Camera Management.";
        ErrorOccurred?.Invoke(this, $"[{Info.SerialNumber}] Stream lost: {reason}.{usbHint}");
        SetState(CameraConnectionState.Faulted);
        return false;
    }

    private CapturedFrameSet? ProcessRawFrames(
        FrameSet rawFrames,
        FrameProcessingBlocks blocks,
        StreamProfileConfig config,
        ref byte[]? colorBuffer,
        ref ushort[]? depthBuffer,
        ref int fpsFrames,
        Stopwatch fpsWatch)
    {
        Frame? alignedFrame = null;
        FrameSet? alignedSet = null;
        try
        {
            FrameSet workingFrames = rawFrames;
            if (blocks.Align is not null)
            {
                // ProcessingBlock.Process returns a pooled frame that owns a native reference.
                // FrameSet.FromFrame adds its own reference, so dispose the Process result once the
                // set wrapper exists; otherwise one frame set leaks per captured frame and the SDK
                // eventually runs out of frame resources ("Error while running Align processing block").
                alignedFrame = blocks.Align.Process(rawFrames);
                alignedSet = FrameSet.FromFrame(alignedFrame);
                workingFrames = alignedSet;
            }

            using var colorFrame = workingFrames.ColorFrame;
            using var rawDepthFrame = workingFrames.DepthFrame;
            if (colorFrame is null || rawDepthFrame is null)
            {
                return null;
            }

            Frame depthFrame = rawDepthFrame;
            Frame? filtered1 = null;
            Frame? filtered2 = null;
            Frame? filtered3 = null;

            try
            {
                if (blocks.Spatial is not null)
                {
                    filtered1 = blocks.Spatial.Process(depthFrame);
                    depthFrame = filtered1;
                }
                if (blocks.Temporal is not null)
                {
                    filtered2 = blocks.Temporal.Process(depthFrame);
                    depthFrame = filtered2;
                }
                if (blocks.HoleFilling is not null)
                {
                    filtered3 = blocks.HoleFilling.Process(depthFrame);
                    depthFrame = filtered3;
                }

                // Typed clone for the managed pixel copy; disposed with the using (never leaks a ref).
                using var depthView = depthFrame.As<VideoFrame>();

                int cWidth = colorFrame.Width;
                int cHeight = colorFrame.Height;
                int cStride = colorFrame.Stride;
                int cBytes = cStride * cHeight;

                int dWidth = depthView.Width;
                int dHeight = depthView.Height;
                int dCount = dWidth * dHeight;

                // Copy straight into owned snapshot arrays so subscribers can read them asynchronously.
                var colorSnap = new byte[cBytes];
                Marshal.Copy(colorFrame.Data, colorSnap, 0, cBytes);
                var depthSnap = new ushort[dCount];
                depthView.CopyTo(depthSnap);

                var quality = _qualityAnalyzer.Analyze(depthSnap, dWidth, dHeight, DepthScaleMeters);
                _latestQuality = quality;

                fpsFrames++;
                if (fpsWatch.ElapsedMilliseconds >= 500)
                {
                    _measuredFps = Math.Round(fpsFrames / fpsWatch.Elapsed.TotalSeconds, 1);
                    fpsFrames = 0;
                    fpsWatch.Restart();
                }

                long frameNumber = Interlocked.Increment(ref _frameCounter);
                var (exposureUs, gainLevel) = ReadExposureMetadata(rawDepthFrame);

                return new CapturedFrameSet
                {
                    SerialNumber = Info.SerialNumber,
                    SourceKind = CameraSourceKind.RealSenseHardware,
                    FrameNumber = frameNumber,
                    TimestampUtc = DateTimeOffset.UtcNow,
                    ColorData = colorSnap,
                    ColorWidth = cWidth,
                    ColorHeight = cHeight,
                    ColorStride = cStride,
                    ColorFormat = CameraPixelFormat.Bgr24,
                    DepthData = depthSnap,
                    DepthWidth = dWidth,
                    DepthHeight = dHeight,
                    DepthScaleMeters = DepthScaleMeters,
                    IsDepthAlignedToColor = config.AlignDepthToColor,
                    ColorIntrinsics = ColorIntrinsics ?? CreateFallbackIntrinsics(cWidth, cHeight),
                    DepthIntrinsics = config.AlignDepthToColor
                        ? (ColorIntrinsics ?? CreateFallbackIntrinsics(dWidth, dHeight))
                        : (DepthIntrinsics ?? CreateFallbackIntrinsics(dWidth, dHeight)),
                    Quality = quality,
                    MeasuredFps = _measuredFps,
                    ExposureMicroseconds = exposureUs,
                    Gain = gainLevel
                };
            }
            finally
            {
                filtered3?.Dispose();
                filtered2?.Dispose();
                filtered1?.Dispose();
            }
        }
        finally
        {
            alignedSet?.Dispose();
            alignedFrame?.Dispose();
        }
    }

    private async Task StopInternalAsync(bool keepErrorState = false)
    {
        if (_captureCts is not null)
        {
            await _captureCts.CancelAsync().ConfigureAwait(false);
        }

        if (_captureTask is not null)
        {
            try
            {
                await _captureTask.ConfigureAwait(false);
            }
            catch
            {
                // Expected on cancellation or hardware disconnect.
            }
            _captureTask = null;
        }

        _captureCts?.Dispose();
        _captureCts = null;

        try
        {
            _pipeline?.Stop();
        }
        catch (Exception ex)
        {
            _logger.LogDebug(ex, "Ignoring error while stopping pipeline for {Serial}.", Info.SerialNumber);
        }

        _pipeline?.Dispose();
        _pipeline = null;

        _depthSensor?.Dispose();
        _depthSensor = null;

        _measuredFps = 0;
        _connectedSinceUtc = null;
        if (!keepErrorState)
        {
            _latestQuality = DepthQualityMetrics.Empty;
        }
    }

    private void SetState(CameraConnectionState newState)
    {
        _state = newState;
        StateChanged?.Invoke(this, newState);
    }

    private static CameraIntrinsics ToCoreIntrinsics(Intrinsics rs) => new(
        Width: rs.width,
        Height: rs.height,
        Fx: rs.fx,
        Fy: rs.fy,
        Ppx: rs.ppx,
        Ppy: rs.ppy,
        DistortionModel: rs.model.ToString(),
        Coefficients: rs.coeffs is not null ? (float[])rs.coeffs.Clone() : []);

    /// <summary>
    /// Actual exposure (µs) and gain of the frame, from the frame metadata, so the empty-scene capture can lock the
    /// exposure the auto-exposure had chosen. Null when the metadata is not available (e.g. Windows without the
    /// RealSense metadata registry patch).
    /// </summary>
    private static (double? ExposureUs, double? Gain) ReadExposureMetadata(Frame frame)
    {
        double? exposure = null, gain = null;
        try
        {
            if (frame.SupportsFrameMetaData(FrameMetadataValue.ActualExposure))
                exposure = frame.GetFrameMetadata(FrameMetadataValue.ActualExposure);
            if (frame.SupportsFrameMetaData(FrameMetadataValue.GainLevel))
                gain = frame.GetFrameMetadata(FrameMetadataValue.GainLevel);
        }
        catch
        {
            // Metadata is optional.
        }
        return (exposure is > 0 ? exposure : null, gain is > 0 ? gain : null);
    }

    private static CameraIntrinsics CreateFallbackIntrinsics(int w, int h) =>
        new(w, h, w * 0.6f, w * 0.6f, w * 0.5f, h * 0.5f, "None", []);

    private static CameraCapabilities ReadCapabilities(Sensor? sensor, float depthScale)
    {
        if (sensor is null)
        {
            var none = new CameraControlRange(false, 0, 0, 0, 0);
            return new CameraCapabilities(none, none, false, false, depthScale);
        }

        CameraControlRange ReadRange(Option opt)
        {
            try
            {
                if (!sensor.Options.Supports(opt))
                    return new CameraControlRange(false, 0, 0, 0, 0);
                var o = sensor.Options[opt];
                return new CameraControlRange(true, o.Min, o.Max, o.Step, o.Default);
            }
            catch
            {
                return new CameraControlRange(false, 0, 0, 0, 0);
            }
        }

        bool supportsAutoExp = false;
        bool supportsEmitter = false;
        try { supportsAutoExp = sensor.Options.Supports(Option.EnableAutoExposure); } catch { }
        try { supportsEmitter = sensor.Options.Supports(Option.EmitterEnabled); } catch { }

        return new CameraCapabilities(
            Exposure: ReadRange(Option.Exposure),
            Gain: ReadRange(Option.Gain),
            SupportsAutoExposure: supportsAutoExp,
            SupportsEmitter: supportsEmitter,
            DepthScaleMeters: depthScale);
    }
}
