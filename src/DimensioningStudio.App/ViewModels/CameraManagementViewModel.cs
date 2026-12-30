using System.Collections.ObjectModel;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;

namespace DimensioningStudio.App.ViewModels;

public sealed record ResolutionOption(int Width, int Height)
{
    public string Label => $"{Width} × {Height}";
    public override string ToString() => Label;
}

/// <summary>
/// One physical camera: its "in use" switch, primary flag, its own stream / exposure settings and live preview.
/// Slots are kept for the lifetime of the page (updated in place) so toggling one camera never disturbs another.
/// </summary>
public sealed partial class CameraSlotViewModel : ObservableObject
{
    private readonly CameraManagementViewModel _owner;
    internal bool SuppressToggle;
    internal readonly LiveFrameGate Gate = new(minIntervalMs: 90);
    internal WriteableBitmap? ColorBitmap;
    internal WriteableBitmap? DepthBitmap;
    internal byte[]? DepthScratch;

    public CameraSlotViewModel(CameraManagementViewModel owner, CameraDeviceInfo info, CameraPreference pref, int index)
    {
        _owner = owner;
        Info = info;
        Preference = pref;
        _index = index;
        _label = pref.Label;
        _isInUse = false;
        _selectedColorResolution = owner.ResolutionOptions.FirstOrDefault(r => r.Width == pref.ColorWidth && r.Height == pref.ColorHeight) ?? owner.ResolutionOptions[1];
        _selectedDepthResolution = owner.ResolutionOptions.FirstOrDefault(r => r.Width == pref.DepthWidth && r.Height == pref.DepthHeight) ?? owner.ResolutionOptions[1];
        _selectedFps = owner.FrameRateOptions.Contains(pref.Fps) ? pref.Fps : 30;
        _alignDepthToColor = pref.AlignDepthToColor;
        _enablePostProcessing = pref.EnablePostProcessingFilters;
        _autoExposure = pref.AutoExposure;
        _manualExposureUs = pref.ManualExposureUs;
        _manualGain = pref.ManualGain;
    }

    public CameraDeviceInfo Info { get; private set; }
    public CameraPreference Preference { get; }

    /// <summary>Re-reads the exposure fields from the saved preference (changed by the empty-scene exposure lock).</summary>
    internal void ReloadExposure()
    {
        AutoExposure = Preference.AutoExposure;
        ManualExposureUs = Preference.ManualExposureUs;
        ManualGain = Preference.ManualGain;
    }
    public string SerialNumber => Info.SerialNumber;
    public string DisplayName => Info.DisplayName;
    public string FirmwareVersion => Info.FirmwareVersion;
    public string UsbDescriptor => Info.UsbTypeDescriptor;
    public bool IsSimulated => Info.IsSimulated;
    public bool IsUsb3 => Info.UsbTypeDescriptor.StartsWith('3');
    public SolidColorBrush AccentBrush => CameraIdentity.BrushFor(Index);

    [ObservableProperty] [NotifyPropertyChangedFor(nameof(AccentBrush))] private int _index;
    [ObservableProperty] [NotifyPropertyChangedFor(nameof(DisplayText))] private string _label;

    /// <summary>"CAM 1  •  S/N …" for dropdowns.</summary>
    public string DisplayText => $"{Label}  •  S/N {SerialNumber}";
    [ObservableProperty] [NotifyPropertyChangedFor(nameof(OnOffText))] private bool _isInUse;
    [ObservableProperty] private bool _isPrimary;
    [ObservableProperty] private bool _isPresent = true;
    [ObservableProperty] [NotifyPropertyChangedFor(nameof(StateText))] private CameraConnectionState _connectionState;
    [ObservableProperty] private bool _isBusy;
    [ObservableProperty] private string _calibrationText = "Not calibrated";
    [ObservableProperty] private bool _isCalibrated;

    [ObservableProperty] private ResolutionOption _selectedColorResolution;
    [ObservableProperty] private ResolutionOption _selectedDepthResolution;
    [ObservableProperty] private int _selectedFps;
    [ObservableProperty] private bool _alignDepthToColor;
    [ObservableProperty] private bool _enablePostProcessing;
    [ObservableProperty] private bool _autoExposure;
    [ObservableProperty] private double _manualExposureUs;
    [ObservableProperty] private double _manualGain;
    [ObservableProperty] private string _exposureRangeText = "Range shown once connected";
    [ObservableProperty] private string _gainRangeText = string.Empty;

    [ObservableProperty] private WriteableBitmap? _previewColorImage;
    [ObservableProperty] private WriteableBitmap? _previewDepthImage;
    [ObservableProperty] private double _measuredFps;
    [ObservableProperty] private string _depthScaleText = "—";
    [ObservableProperty] private string _intrinsicsText = "—";
    [ObservableProperty] private string _liveQualityText = "Not streaming";
    [ObservableProperty] private DepthQualityStatus _liveQualityStatus = DepthQualityStatus.Unknown;

    public string StateText => IsPresent ? ConnectionState switch
    {
        CameraConnectionState.Streaming => "Streaming",
        CameraConnectionState.Connected => "Connected",
        CameraConnectionState.Connecting => "Connecting…",
        CameraConnectionState.Faulted => "Faulted",
        _ => "Off"
    } : "Not detected";

    partial void OnIsPresentChanged(bool value) => OnPropertyChanged(nameof(StateText));

    partial void OnIsInUseChanged(bool value)
    {
        if (SuppressToggle) return;
        _ = _owner.SetInUseAsync(this, value);
    }

    partial void OnLabelChanged(string value)
    {
        Preference.Label = string.IsNullOrWhiteSpace(value) ? $"CAM {Index + 1}" : value.Trim();
        _owner.SavePreferencesSoon();
    }

    internal void UpdateInfo(CameraDeviceInfo info) => Info = info;

    internal void ResetPreview()
    {
        ColorBitmap = null;
        DepthBitmap = null;
        PreviewColorImage = null;
        PreviewDepthImage = null;
        MeasuredFps = 0;
        DepthScaleText = "—";
        IntrinsicsText = "—";
        LiveQualityText = "Not streaming";
        LiveQualityStatus = DepthQualityStatus.Unknown;
    }

    public StreamProfileConfig BuildStreamConfig() => new(
        ColorWidth: SelectedColorResolution.Width,
        ColorHeight: SelectedColorResolution.Height,
        DepthWidth: SelectedDepthResolution.Width,
        DepthHeight: SelectedDepthResolution.Height,
        FramesPerSecond: SelectedFps,
        AlignDepthToColor: AlignDepthToColor,
        AutoExposureEnabled: AutoExposure,
        ManualExposureMicroseconds: ManualExposureUs,
        ManualGain: ManualGain,
        EnablePostProcessingFilters: EnablePostProcessing);

    /// <summary>Copies the editable settings back into the persisted preference.</summary>
    internal void StoreSettings()
    {
        Preference.ColorWidth = SelectedColorResolution.Width;
        Preference.ColorHeight = SelectedColorResolution.Height;
        Preference.DepthWidth = SelectedDepthResolution.Width;
        Preference.DepthHeight = SelectedDepthResolution.Height;
        Preference.Fps = SelectedFps;
        Preference.AlignDepthToColor = AlignDepthToColor;
        Preference.EnablePostProcessingFilters = EnablePostProcessing;
        Preference.AutoExposure = AutoExposure;
        Preference.ManualExposureUs = ManualExposureUs;
        Preference.ManualGain = ManualGain;
    }

    [RelayCommand] private Task ApplyStreamConfigAsync() => _owner.ApplyStreamConfigAsync(this);
    [RelayCommand] private Task ApplyExposureAsync() => _owner.ApplyExposureAsync(this);

    /// <summary>"ON" while the camera is switched on, else "OFF" (sidebar list).</summary>
    public string OnOffText => IsInUse ? "ON" : "OFF";
    [RelayCommand] private void MakePrimary() => _owner.MakePrimary(this);
    [RelayCommand] private void Select() => _owner.SelectedSlot = this;
}

public sealed partial class CameraManagementViewModel : ObservableObject, IPageLifecycle
{
    private readonly ICameraManager _cameraManager;
    private readonly ISettingsService _settingsService;
    private readonly IActiveCalibrationService _calibration;
    private bool _pageActive;
    private int _saveQueued;

    public ObservableCollection<CameraSlotViewModel> Slots { get; } = [];
    /// <summary>Slots that are switched on — one preview row each.</summary>
    public ObservableCollection<CameraSlotViewModel> InUseSlots { get; } = [];

    public ObservableCollection<ResolutionOption> ResolutionOptions { get; } =
    [
        new(1280, 720),
        new(848, 480),
        new(640, 480),
        new(480, 270)
    ];
    public ObservableCollection<int> FrameRateOptions { get; } = [5, 15, 30, 60, 90];

    [ObservableProperty] [NotifyPropertyChangedFor(nameof(HasSelectedSlot))] private CameraSlotViewModel? _selectedSlot;
    [ObservableProperty] private bool _includeSimulatedDevice;
    [ObservableProperty] private bool _isBusy;
    [ObservableProperty] private string _statusBanner = "Switch a camera on to start streaming it. Each camera is controlled independently.";
    [ObservableProperty] private string _backendMessage = string.Empty;
    [ObservableProperty] private string _summaryText = "No cameras in use";
    /// <summary>Last failure (start/stop/apply). Empty when the last action succeeded; only this is shown on the page.</summary>
    [ObservableProperty] [NotifyPropertyChangedFor(nameof(HasError))] private string _errorMessage = string.Empty;

    public bool HasError => !string.IsNullOrWhiteSpace(ErrorMessage);
    public bool HasSelectedSlot => SelectedSlot is not null;
    public int MaxSupportedCameras => _cameraManager.MaxSupportedCameras;

    public CameraManagementViewModel(ICameraManager cameraManager, ISettingsService settingsService, IActiveCalibrationService calibration)
    {
        _cameraManager = cameraManager;
        _settingsService = settingsService;
        _calibration = calibration;

        _includeSimulatedDevice = cameraManager.IncludeSimulatedDevice;
        _backendMessage = cameraManager.RealSenseBackendMessage;

        _cameraManager.DevicesChanged += (_, _) => RunOnUi(SyncSlots);
        _cameraManager.ActiveCameraChanged += (_, _) => RunOnUi(SyncSlots);
        _cameraManager.CameraErrorOccurred += (_, msg) => RunOnUi(() => { StatusBanner = msg; ErrorMessage = msg; });
        _cameraManager.FrameReceived += OnFrameReceived;
        _calibration.ProfilesChanged += (_, _) => RunOnUi(SyncCalibration);
        // The empty-scene capture locks / unlocks the exposure in the saved preferences: follow it here so a later
        // "Apply" on this page does not silently undo the lock.
        _settingsService.SettingsChanged += (_, _) => RunOnUi(() => { foreach (var slot in Slots) slot.ReloadExposure(); });

        SyncSlots();
    }

    partial void OnIncludeSimulatedDeviceChanged(bool value)
    {
        _cameraManager.IncludeSimulatedDevice = value;
        BackendMessage = _cameraManager.RealSenseBackendMessage;
        StatusBanner = value
            ? "Simulated D405 enabled (offline UI testing only — clearly labeled [SIMULATED])."
            : "Simulated D405 hidden. Showing physical RealSense USB hardware only.";
    }

    /// <summary>
    /// Re-detects the cameras. A camera that is no longer detected is switched off (if it was streaming) and
    /// removed from the list; newly plugged cameras are added.
    /// </summary>
    [RelayCommand]
    private async Task RefreshDevicesAsync()
    {
        ErrorMessage = string.Empty;
        var list = await Task.Run(_cameraManager.RefreshDevices);
        var missingConnected = _cameraManager.ConnectedDevices.Keys
            .Where(serial => !list.Any(d => string.Equals(d.SerialNumber, serial, StringComparison.OrdinalIgnoreCase)))
            .ToList();
        if (missingConnected.Count > 0)
        {
            // Enumeration can briefly miss a busy device: look once more before dropping a streaming camera.
            await Task.Delay(500);
            list = await Task.Run(_cameraManager.RefreshDevices);
            foreach (var serial in missingConnected)
            {
                if (list.Any(d => string.Equals(d.SerialNumber, serial, StringComparison.OrdinalIgnoreCase))) continue;
                Serilog.Log.Warning("Camera {Serial} no longer detected: switching it off and removing it.", serial);
                try { await Task.Run(() => _cameraManager.DisconnectCameraAsync(serial)); }
                catch (Exception ex) { Serilog.Log.Warning(ex, "Disconnect of missing camera {Serial} failed.", serial); }
            }
        }
        BackendMessage = _cameraManager.RealSenseBackendMessage;
        SyncSlots();
        Serilog.Log.Information("Refresh Devices: {Count} camera(s) detected.", list.Count);
    }

    [RelayCommand]
    private async Task TurnAllOffAsync()
    {
        foreach (var slot in Slots.Where(s => s.IsInUse).ToList())
        {
            SetToggleSilently(slot, false);
            await SetInUseAsync(slot, false);
        }
    }

    /// <summary>Connect or disconnect exactly one camera.</summary>
    internal async Task SetInUseAsync(CameraSlotViewModel slot, bool inUse)
    {
        if (slot.IsBusy)
        {
            Serilog.Log.Information("Camera {Serial}: switch ignored while busy.", slot.SerialNumber);
            SetToggleSilently(slot, _cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber));
            return;
        }
        slot.IsBusy = true;
        ErrorMessage = string.Empty;
        try
        {
            if (inUse)
            {
                int connected = _cameraManager.ConnectedDevices.Count;
                if (connected >= _cameraManager.MaxSupportedCameras)
                {
                    Fail($"Only {_cameraManager.MaxSupportedCameras} cameras can stream at once. Switch another camera off first.");
                    SetToggleSilently(slot, false);
                    return;
                }

                StatusBanner = $"Starting {slot.Label} (S/N {slot.SerialNumber})…";
                slot.ConnectionState = CameraConnectionState.Connecting;
                var config = slot.BuildStreamConfig();
                bool makePrimary = _cameraManager.ActiveCamera is null;
                // A D405 that was just stopped can take a moment to be released by the driver: retry briefly.
                for (int attempt = 1; ; attempt++)
                {
                    try
                    {
                        await Task.Run(() => _cameraManager.ConnectCameraAsync(slot.SerialNumber, config, makePrimary));
                        break;
                    }
                    catch (Exception ex) when (attempt < 3)
                    {
                        Serilog.Log.Warning("Camera {Serial} start attempt {Attempt} failed: {Message}. Retrying.", slot.SerialNumber, attempt, ex.Message);
                        StatusBanner = $"Starting {slot.Label}… (retry {attempt}: {ex.Message})";
                        await Task.Delay(800 * attempt);
                        await Task.Run(_cameraManager.RefreshDevices);
                    }
                }
                Serilog.Log.Information("Camera {Serial} ({Label}) switched on.", slot.SerialNumber, slot.Label);
                slot.Preference.InUse = true;
                StatusBanner = $"{slot.Label} streaming ({config.ColorWidth}×{config.ColorHeight} @ {config.FramesPerSecond} fps)." +
                               (slot.IsUsb3 ? string.Empty : " Warning: not on a USB 3 link — two cameras need USB 3.");
            }
            else
            {
                StatusBanner = $"Stopping {slot.Label}…";
                await Task.Run(() => _cameraManager.DisconnectCameraAsync(slot.SerialNumber));
                Serilog.Log.Information("Camera {Serial} ({Label}) switched off.", slot.SerialNumber, slot.Label);
                slot.Preference.InUse = false;
                slot.ResetPreview();
                StatusBanner = $"{slot.Label} switched off. Other cameras keep streaming.";
            }
            SavePreferencesSoon();
        }
        catch (Exception ex)
        {
            Serilog.Log.Warning(ex, "Camera {Serial} {Action} failed.", slot.SerialNumber, inUse ? "start" : "stop");
            Fail($"{slot.Label}: {(inUse ? "start" : "stop")} failed — {ex.Message}" +
                 (inUse ? " If the camera is stuck, unplug and replug it, then click Refresh Devices." : string.Empty));
            SetToggleSilently(slot, _cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber));
        }
        finally
        {
            slot.IsBusy = false;
            SyncSlots();
        }
    }

    internal void MakePrimary(CameraSlotViewModel slot)
    {
        if (!_cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber))
        {
            Fail($"Switch {slot.Label} on before making it the primary camera.");
            return;
        }
        _cameraManager.SetActiveCamera(slot.SerialNumber);
        StatusBanner = $"{slot.Label} is now the primary camera (Live Vision and Measurement Studio use it).";
    }

    internal async Task<bool> ApplyStreamConfigAsync(CameraSlotViewModel slot)
    {
        ErrorMessage = string.Empty;
        slot.StoreSettings();
        SavePreferencesSoon();
        if (!_cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber))
        {
            StatusBanner = $"{slot.Label}: stream settings saved — they apply when the camera is switched on.";
            return true;
        }
        if (slot.IsBusy)
        {
            Fail($"{slot.Label} is busy — settings saved, apply again in a moment.");
            return false;
        }
        slot.IsBusy = true;
        try
        {
            var config = slot.BuildStreamConfig();
            await _cameraManager.ApplyConfigAsync(slot.SerialNumber, config);
            slot.ResetPreview();
            StatusBanner = $"{slot.Label} reconfigured to {config.ColorWidth}×{config.ColorHeight} @ {config.FramesPerSecond} fps. " +
                           (_calibration.GetProfile(slot.SerialNumber) is not null ? "Re-run world calibration if the resolution changed." : string.Empty);
            return true;
        }
        catch (Exception ex)
        {
            Fail($"{slot.Label}: failed to apply stream settings — {ex.Message}");
            return false;
        }
        finally
        {
            slot.IsBusy = false;
        }
    }

    internal async Task<bool> ApplyExposureAsync(CameraSlotViewModel slot)
    {
        ErrorMessage = string.Empty;
        slot.StoreSettings();
        SavePreferencesSoon();
        if (!_cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber))
        {
            StatusBanner = $"{slot.Label}: exposure saved — applied when the camera is switched on.";
            return true;
        }
        try
        {
            await _cameraManager.ApplyExposureAsync(slot.SerialNumber, slot.AutoExposure, slot.ManualExposureUs, slot.ManualGain);
            StatusBanner = slot.AutoExposure
                ? $"{slot.Label}: auto exposure enabled."
                : $"{slot.Label}: manual exposure {slot.ManualExposureUs:F0} µs, gain {slot.ManualGain:F0}.";
        }
        catch (Exception ex)
        {
            Fail($"{slot.Label}: exposure update failed — {ex.Message}");
            return false;
        }
        return true;
    }

    private void Fail(string message)
    {
        StatusBanner = message;
        ErrorMessage = message;
    }

    /// <summary>Reconnects the cameras that were in use last time (called once at start-up).</summary>
    public async Task<int> RestoreInUseCamerasAsync()
    {
        int started = 0;
        foreach (var pref in _settingsService.Current.CameraPreferences.Where(p => p.InUse).ToList())
        {
            var slot = Slots.FirstOrDefault(s => string.Equals(s.SerialNumber, pref.SerialNumber, StringComparison.OrdinalIgnoreCase));
            if (slot is null || !slot.IsPresent || _cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber)) continue;
            SetToggleSilently(slot, true);
            await SetInUseAsync(slot, true);
            if (_cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber)) started++;
        }
        return started;
    }

    internal void SavePreferencesSoon()
    {
        if (Interlocked.Exchange(ref _saveQueued, 1) == 1) return;
        _ = Task.Run(async () =>
        {
            await Task.Delay(400);
            Interlocked.Exchange(ref _saveQueued, 0);
            try { await _settingsService.SaveAsync(_settingsService.Current); } catch { /* best effort */ }
        });
    }

    private static void SetToggleSilently(CameraSlotViewModel slot, bool value)
    {
        slot.SuppressToggle = true;
        try { slot.IsInUse = value; }
        finally { slot.SuppressToggle = false; }
    }

    /// <summary>Updates slots in place from the manager state (never rebuilds them, so selection is stable).</summary>
    private void SyncSlots()
    {
        var settings = _settingsService.Current;
        var discovered = _cameraManager.DiscoveredDevices;
        var connected = _cameraManager.ConnectedDevices;
        bool prefsAdded = false;

        foreach (var info in discovered)
        {
            int before = settings.CameraPreferences.Count;
            var pref = settings.GetOrAddCamera(info.SerialNumber);
            prefsAdded |= settings.CameraPreferences.Count != before;
            var slot = Slots.FirstOrDefault(s => string.Equals(s.SerialNumber, info.SerialNumber, StringComparison.OrdinalIgnoreCase));
            if (slot is null)
            {
                slot = new CameraSlotViewModel(this, info, pref, settings.CameraIndexOf(info.SerialNumber));
                slot.Gate.SetActive(_pageActive);
                int insertAt = 0;
                while (insertAt < Slots.Count && Slots[insertAt].Index < slot.Index) insertAt++;
                Slots.Insert(insertAt, slot);
            }
            else
            {
                slot.UpdateInfo(info);
            }
        }

        // Cameras that are no longer detected (and not streaming) leave the list.
        foreach (var gone in Slots.Where(s => !s.IsBusy
                     && !connected.ContainsKey(s.SerialNumber)
                     && !discovered.Any(d => string.Equals(d.SerialNumber, s.SerialNumber, StringComparison.OrdinalIgnoreCase)))
                     .ToList())
        {
            gone.Gate.SetActive(false);
            gone.ResetPreview();
            InUseSlots.Remove(gone);
            Slots.Remove(gone);
            if (ReferenceEquals(SelectedSlot, gone)) SelectedSlot = null;
            Serilog.Log.Information("Camera {Serial} ({Label}) removed from the list: not detected.", gone.SerialNumber, gone.Label);
        }

        foreach (var slot in Slots)
        {
            bool present = discovered.Any(d => string.Equals(d.SerialNumber, slot.SerialNumber, StringComparison.OrdinalIgnoreCase));
            bool isConnected = connected.TryGetValue(slot.SerialNumber, out var dev);
            slot.IsPresent = present || isConnected;
            slot.ConnectionState = isConnected ? dev!.State : CameraConnectionState.Disconnected;
            slot.IsPrimary = string.Equals(_cameraManager.ActiveCameraSerialNumber, slot.SerialNumber, StringComparison.OrdinalIgnoreCase);
            if (!slot.IsBusy && slot.IsInUse != isConnected) SetToggleSilently(slot, isConnected);
            if (isConnected && !slot.Preference.InUse)
            {
                // Connected from elsewhere (start-up auto-connect): remember it as in use.
                slot.Preference.InUse = true;
                prefsAdded = true;
            }

            var caps = isConnected ? dev!.Capabilities : null;
            if (caps is not null)
            {
                slot.ExposureRangeText = caps.Exposure.IsSupported ? $"Range {caps.Exposure.Min:F0} – {caps.Exposure.Max:F0} µs" : "Exposure not adjustable";
                slot.GainRangeText = caps.Gain.IsSupported ? $"Range {caps.Gain.Min:F0} – {caps.Gain.Max:F0}" : "Gain not adjustable";
            }

            if (isConnected && !InUseSlots.Contains(slot))
            {
                int insertAt = 0;
                while (insertAt < InUseSlots.Count && InUseSlots[insertAt].Index < slot.Index) insertAt++;
                InUseSlots.Insert(insertAt, slot);
            }
            else if (!isConnected && InUseSlots.Contains(slot))
            {
                InUseSlots.Remove(slot);
            }
        }

        SelectedSlot ??= Slots.FirstOrDefault(s => s.IsPrimary) ?? Slots.FirstOrDefault();
        int inUse = InUseSlots.Count;
        var primary = Slots.FirstOrDefault(s => s.IsPrimary);
        SummaryText = inUse == 0
            ? $"{Slots.Count(s => s.IsPresent)} detected • none in use"
            : $"{inUse} of {_cameraManager.MaxSupportedCameras} in use • primary {primary?.Label ?? "—"}";
        SyncCalibration();
        if (prefsAdded) SavePreferencesSoon();
    }

    private void SyncCalibration()
    {
        foreach (var slot in Slots)
        {
            var profile = _calibration.GetProfile(slot.SerialNumber);
            var pose = profile?.WorldPose;
            slot.IsCalibrated = pose is not null;
            slot.CalibrationText = pose is null
                ? "World pose: not calibrated"
                : $"World pose: X {pose.CameraPositionWorldMeters.X * 100:F1}  Y {pose.CameraPositionWorldMeters.Y * 100:F1}  Z {pose.CameraPositionWorldMeters.Z * 100:F1} cm";
        }
    }

    public void OnNavigatedTo()
    {
        _pageActive = true;
        foreach (var s in Slots) s.Gate.SetActive(true);
        SyncSlots();
    }

    public void OnNavigatedFrom()
    {
        _pageActive = false;
        foreach (var s in Slots) s.Gate.SetActive(false);
    }

    private void OnFrameReceived(object? sender, CapturedFrameSet frame)
    {
        if (!_pageActive) return;
        CameraSlotViewModel? slot = null;
        foreach (var s in Slots.ToArray())
        {
            if (string.Equals(s.SerialNumber, frame.SerialNumber, StringComparison.OrdinalIgnoreCase)) { slot = s; break; }
        }
        if (slot is null || !slot.Gate.TryEnter())
            return;

        double minM = _settingsService.Current.IdealMinRangeMeters;
        double maxM = _settingsService.Current.ExtendedMaxRangeMeters;

        Application.Current?.Dispatcher.BeginInvoke(() =>
        {
            try
            {
                FrameToBitmapConverter.UpdateColorBitmap(ref slot.ColorBitmap, frame);
                FrameToBitmapConverter.UpdateDepthBitmap(ref slot.DepthBitmap, ref slot.DepthScratch, frame, minM, maxM);
                slot.PreviewColorImage = slot.ColorBitmap;
                slot.PreviewDepthImage = slot.DepthBitmap;
                slot.MeasuredFps = frame.MeasuredFps;
                slot.DepthScaleText = $"{frame.DepthScaleMeters * 1000:F2} mm/unit";
                slot.IntrinsicsText = $"fx {frame.ColorIntrinsics.Fx:F1}  fy {frame.ColorIntrinsics.Fy:F1}  cx {frame.ColorIntrinsics.Ppx:F1}  cy {frame.ColorIntrinsics.Ppy:F1}";
                slot.LiveQualityStatus = frame.Quality.Status;
                slot.LiveQualityText = $"{frame.Quality.ValidPercentage:F0}% valid • centre {frame.Quality.CenterDistanceMeters * 100:F1} cm";
            }
            finally
            {
                slot.Gate.Complete();
            }
        });
    }

    private static void RunOnUi(Action action)
    {
        var disp = Application.Current?.Dispatcher;
        if (disp is null || disp.CheckAccess()) action();
        else disp.BeginInvoke(action);
    }
}
