using System.Collections.Concurrent;
using DimensioningStudio.Camera.RealSense;
using DimensioningStudio.Camera.Simulation;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using Microsoft.Extensions.Logging;

namespace DimensioningStudio.Camera;

/// <summary>
/// Central registry managing up to MaxSupportedCameras (default 2 for dual-D405 architecture).
/// Isolates hardware providers, handles individual connect/disconnect, and routes the active feed.
/// </summary>
public sealed class CameraManager : ICameraManager
{
    private readonly ICameraProvider _realSenseProvider;
    private readonly ICameraProvider _simulatedProvider;
    private readonly ILogger<CameraManager> _logger;
    private readonly AppSettings _settings;

    private readonly List<CameraDeviceInfo> _discovered = [];
    private readonly ConcurrentDictionary<string, ICameraDevice> _connected = new(StringComparer.OrdinalIgnoreCase);
    private readonly object _sync = new();

    private string? _activeSerial;
    private bool _includeSimulated;

    public CameraManager(
        RealSenseCameraProvider realSenseProvider,
        SimulatedCameraProvider simulatedProvider,
        AppSettings settings,
        ILogger<CameraManager> logger)
    {
        _realSenseProvider = realSenseProvider;
        _simulatedProvider = simulatedProvider;
        _settings = settings;
        _logger = logger;
        _includeSimulated = settings.EnableSimulatedCamera;
    }

    public int MaxSupportedCameras => Math.Max(1, _settings.MaxSupportedCameras);
    public bool IsRealSenseBackendAvailable => _realSenseProvider.IsBackendAvailable;
    public string RealSenseBackendMessage => _realSenseProvider.BackendStatusMessage;
    public string? RealSenseSdkVersion => _realSenseProvider.NativeLibraryVersion;

    public IReadOnlyList<CameraDeviceInfo> DiscoveredDevices
    {
        get
        {
            lock (_sync)
            {
                return _discovered.ToList();
            }
        }
    }

    public IReadOnlyDictionary<string, ICameraDevice> ConnectedDevices => _connected;

    public ICameraDevice? ActiveCamera =>
        _activeSerial is not null && _connected.TryGetValue(_activeSerial, out var dev) ? dev : null;

    public string? ActiveCameraSerialNumber => _activeSerial;

    public bool IncludeSimulatedDevice
    {
        get => _includeSimulated;
        set
        {
            if (_includeSimulated == value) return;
            _includeSimulated = value;
            RefreshDevices();
        }
    }

    public event EventHandler? DevicesChanged;
    public event EventHandler<ICameraDevice?>? ActiveCameraChanged;
    public event EventHandler<CapturedFrameSet>? ActiveFrameReceived;
    public event EventHandler<string>? CameraErrorOccurred;

    public IReadOnlyList<CameraDeviceInfo> RefreshDevices()
    {
        var results = new List<CameraDeviceInfo>();
        results.AddRange(_realSenseProvider.EnumerateDevices());

        if (_includeSimulated)
        {
            results.AddRange(_simulatedProvider.EnumerateDevices());
        }

        lock (_sync)
        {
            _discovered.Clear();
            _discovered.AddRange(results);
        }

        _logger.LogInformation("Refreshed cameras: {Count} discovered (simulated included: {Sim}).",
            results.Count, _includeSimulated);
        DevicesChanged?.Invoke(this, EventArgs.Empty);
        return results;
    }

    public Task ConnectCameraAsync(string serialNumber, StreamProfileConfig config, CancellationToken cancellationToken = default) =>
        ConnectCameraAsync(serialNumber, config, makeActive: true, cancellationToken);

    public async Task ConnectCameraAsync(string serialNumber, StreamProfileConfig config, bool makeActive, CancellationToken cancellationToken = default)
    {
        if (_connected.TryGetValue(serialNumber, out var existing))
        {
            await existing.ReconfigureAsync(config, cancellationToken).ConfigureAwait(false);
            if (makeActive) SetActiveCamera(serialNumber);
            return;
        }

        if (_connected.Count >= MaxSupportedCameras)
        {
            throw new CameraOperationException(
                $"Maximum supported cameras ({MaxSupportedCameras}) are already connected. Disconnect one first.",
                serialNumber);
        }

        CameraDeviceInfo? info;
        lock (_sync)
        {
            info = _discovered.FirstOrDefault(d =>
                string.Equals(d.SerialNumber, serialNumber, StringComparison.OrdinalIgnoreCase));
        }

        if (info is null)
        {
            RefreshDevices();
            lock (_sync)
            {
                info = _discovered.FirstOrDefault(d =>
                    string.Equals(d.SerialNumber, serialNumber, StringComparison.OrdinalIgnoreCase));
            }
        }

        if (info is null)
        {
            throw new CameraNotConnectedException(serialNumber,
                $"Camera '{serialNumber}' was not found. Refresh devices and check USB 3.x connection.");
        }

        var provider = info.SourceKind == CameraSourceKind.Simulated ? _simulatedProvider : _realSenseProvider;
        var device = provider.CreateDevice(info);

        device.FrameReceived += OnDeviceFrameReceived;
        device.ErrorOccurred += OnDeviceError;
        device.StateChanged += OnDeviceStateChanged;

        try
        {
            await device.ConnectAndStartAsync(config, cancellationToken).ConfigureAwait(false);
            _connected[serialNumber] = device;

            if (makeActive || _activeSerial is null || !_connected.ContainsKey(_activeSerial))
            {
                SetActiveCamera(serialNumber);
            }

            DevicesChanged?.Invoke(this, EventArgs.Empty);
        }
        catch
        {
            device.FrameReceived -= OnDeviceFrameReceived;
            device.ErrorOccurred -= OnDeviceError;
            device.StateChanged -= OnDeviceStateChanged;
            await device.DisposeAsync().ConfigureAwait(false);
            throw;
        }
    }

    public async Task DisconnectCameraAsync(string serialNumber, CancellationToken cancellationToken = default)
    {
        if (!_connected.TryRemove(serialNumber, out var device))
        {
            return;
        }

        device.FrameReceived -= OnDeviceFrameReceived;
        device.ErrorOccurred -= OnDeviceError;
        device.StateChanged -= OnDeviceStateChanged;

        await device.StopAndDisconnectAsync(cancellationToken).ConfigureAwait(false);
        await device.DisposeAsync().ConfigureAwait(false);

        if (string.Equals(_activeSerial, serialNumber, StringComparison.OrdinalIgnoreCase))
        {
            var next = _connected.Keys.FirstOrDefault();
            SetActiveCamera(next);
        }

        DevicesChanged?.Invoke(this, EventArgs.Empty);
    }

    public async Task DisconnectAllAsync(CancellationToken cancellationToken = default)
    {
        var serials = _connected.Keys.ToList();
        foreach (var serial in serials)
        {
            await DisconnectCameraAsync(serial, cancellationToken).ConfigureAwait(false);
        }
    }

    public async Task ApplyConfigToActiveAsync(StreamProfileConfig config, CancellationToken cancellationToken = default)
    {
        var active = ActiveCamera
            ?? throw new CameraNotConnectedException(string.Empty, "No active camera is connected.");
        await active.ReconfigureAsync(config, cancellationToken).ConfigureAwait(false);
    }

    public async Task ApplyExposureToActiveAsync(bool autoExposure, double exposureMicroseconds, double gain, CancellationToken cancellationToken = default)
    {
        var active = ActiveCamera
            ?? throw new CameraNotConnectedException(string.Empty, "No active camera is connected.");
        await active.ApplyExposureSettingsAsync(autoExposure, exposureMicroseconds, gain, cancellationToken).ConfigureAwait(false);
    }

    public async Task ApplyConfigAsync(string serialNumber, StreamProfileConfig config, CancellationToken cancellationToken = default)
    {
        if (!_connected.TryGetValue(serialNumber, out var device))
            throw new CameraNotConnectedException(serialNumber, $"Camera '{serialNumber}' is not connected.");
        await device.ReconfigureAsync(config, cancellationToken).ConfigureAwait(false);
        DevicesChanged?.Invoke(this, EventArgs.Empty);
    }

    public async Task ApplyExposureAsync(string serialNumber, bool autoExposure, double exposureMicroseconds, double gain, CancellationToken cancellationToken = default)
    {
        if (!_connected.TryGetValue(serialNumber, out var device))
            throw new CameraNotConnectedException(serialNumber, $"Camera '{serialNumber}' is not connected.");
        await device.ApplyExposureSettingsAsync(autoExposure, exposureMicroseconds, gain, cancellationToken).ConfigureAwait(false);
    }

    public void SetActiveCamera(string? serialNumber)
    {
        _activeSerial = serialNumber;
        ActiveCameraChanged?.Invoke(this, ActiveCamera);
    }

    public IReadOnlyList<CameraStatusSnapshot> GetAllStatuses() =>
        _connected.Values.Select(d => d.GetStatusSnapshot()).ToList();

    public async ValueTask DisposeAsync()
    {
        await DisconnectAllAsync().ConfigureAwait(false);
    }

    public event EventHandler<CapturedFrameSet>? FrameReceived;

    private void OnDeviceFrameReceived(object? sender, CapturedFrameSet frame)
    {
        FrameReceived?.Invoke(this, frame);
        if (string.Equals(frame.SerialNumber, _activeSerial, StringComparison.OrdinalIgnoreCase))
        {
            ActiveFrameReceived?.Invoke(this, frame);
        }
    }

    private void OnDeviceError(object? sender, string message)
    {
        CameraErrorOccurred?.Invoke(this, message);
    }

    private void OnDeviceStateChanged(object? sender, CameraConnectionState state)
    {
        DevicesChanged?.Invoke(this, EventArgs.Empty);
    }
}
