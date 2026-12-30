using System.Windows;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Measurement;

namespace DimensioningStudio.App.ViewModels;

/// <summary>
/// Image subtraction controls, shared by Measurement Studio and the 3D Viewer: capture the empty scene (depth + colour)
/// of every camera that is on — one capture for every method (RealSense, Depth Anything V3, Fusion) — switch the
/// subtraction on or off, clear it.
/// </summary>
public sealed partial class BackgroundSubtractionViewModel : ObservableObject
{
    private const int CaptureFrames = 30;

    private readonly IBackgroundService _service;
    private readonly ICameraManager _cameraManager;
    private readonly ISettingsService _settingsService;
    private string? _message;
    private bool _syncing;

    [ObservableProperty] private bool _isEnabled;
    [ObservableProperty] private bool _hasBackground;
    [ObservableProperty] private bool _isCapturing;
    [ObservableProperty] private string _statusText = string.Empty;

    public BackgroundSubtractionViewModel(IBackgroundService service, ICameraManager cameraManager, ISettingsService settingsService)
    {
        _service = service;
        _cameraManager = cameraManager;
        _settingsService = settingsService;
        _service.Changed += (_, _) => RunOnUi(Refresh);
        _cameraManager.DevicesChanged += (_, _) => RunOnUi(Refresh);
        Refresh();
    }

    partial void OnIsEnabledChanged(bool value)
    {
        if (_syncing) return;
        _message = null;
        _service.SetEnabled(value);
    }

    partial void OnIsCapturingChanged(bool value) => CaptureCommand.NotifyCanExecuteChanged();

    private bool CanCapture() => !IsCapturing;

    [RelayCommand(CanExecute = nameof(CanCapture))]
    private async Task CaptureAsync()
    {
        var serials = _cameraManager.ConnectedDevices.Keys.ToList();
        if (serials.Count == 0)
        {
            Show("No camera is on. Switch the cameras on in Camera Management first.");
            return;
        }

        IsCapturing = true;
        StatusText = "Capturing the empty scene… keep the area clear.";
        string? exposureNote = null;
        try
        {
            if (_settingsService.Current.LockExposureWithEmptyScene)
            {
                StatusText = "Fixing the camera exposure… keep the area clear.";
                exposureNote = await LockExposureAsync(serials);
                StatusText = "Capturing the empty scene… keep the area clear.";
            }

            var bursts = await Task.WhenAll(serials.Select(s =>
                FrameCapture.CaptureFromCameraAsync(_cameraManager, s, CaptureFrames, skipFrames: 8, TimeSpan.FromSeconds(12))));
            // All or nothing: a reference for only one of the cameras would leave the other one's clutter in the cloud.
            for (int i = 0; i < serials.Count; i++)
            {
                if (bursts[i].Count >= BackgroundModel.MinFrames) continue;
                Show($"No frames from {Label(serials[i])}. Check the camera, then capture again.");
                return;
            }

            var models = await Task.Run(() =>
            {
                var built = bursts.Select(b => BackgroundModel.Build(b)).ToList();
                _service.SetModels(built);
                return built;
            });
            _message = exposureNote;
            _service.SetEnabled(true);
            foreach (var m in models)
                Serilog.Log.Information("Background captured for {Serial}: {Frames} frames, {Valid:F0}% valid depth.", m.SerialNumber, m.FramesUsed, m.ValidPercentage);
        }
        catch (Exception ex)
        {
            Serilog.Log.Warning(ex, "Background capture failed.");
            Show($"Capture failed: {ex.Message}");
        }
        finally
        {
            IsCapturing = false;
            Refresh();
        }
    }

    /// <summary>
    /// Fixes each camera's exposure and gain at the values the auto exposure has chosen for the empty scene, so a dark
    /// or bright bag cannot change the brightness of the background around it (the colour test of the subtraction
    /// compares against the empty scene). Cameras the operator set to manual exposure are left alone.
    /// Returns a note for the status line, or null.
    /// </summary>
    private async Task<string?> LockExposureAsync(IReadOnlyList<string> serials)
    {
        var settings = _settingsService.Current;
        var locked = new List<string>();
        var noMetadata = new List<string>();
        try
        {
            // A camera locked by an earlier empty scene goes back to auto first, so the new lock fits today's light.
            var relock = serials.Where(s => settings.GetOrAddCamera(s) is { ExposureLockedByEmptyScene: true }).ToList();
            foreach (var s in relock)
                await _cameraManager.ApplyExposureAsync(s, true, settings.GetOrAddCamera(s).ManualExposureUs, settings.GetOrAddCamera(s).ManualGain);
            if (relock.Count > 0) await Task.Delay(TimeSpan.FromSeconds(2));

            foreach (var serial in serials)
            {
                var pref = settings.GetOrAddCamera(serial);
                if (!pref.AutoExposure && !pref.ExposureLockedByEmptyScene) continue; // operator's own manual exposure
                var frames = await FrameCapture.CaptureFromCameraAsync(_cameraManager, serial, 6, skipFrames: 4, TimeSpan.FromSeconds(5));
                var exposures = frames.Where(f => f.ExposureMicroseconds is > 0).Select(f => f.ExposureMicroseconds!.Value).OrderBy(v => v).ToList();
                var gains = frames.Where(f => f.Gain is > 0).Select(f => f.Gain!.Value).OrderBy(v => v).ToList();
                if (exposures.Count == 0)
                {
                    noMetadata.Add(Label(serial));
                    continue;
                }
                double exposure = exposures[exposures.Count / 2];
                double gain = gains.Count > 0 ? gains[gains.Count / 2] : pref.ManualGain;
                await _cameraManager.ApplyExposureAsync(serial, false, exposure, gain);
                pref.AutoExposure = false;
                pref.ManualExposureUs = Math.Round(exposure);
                pref.ManualGain = Math.Round(gain);
                pref.ExposureLockedByEmptyScene = true;
                locked.Add($"{Label(serial)} {exposure:F0} µs / gain {gain:F0}");
                Serilog.Log.Information("Exposure of {Serial} locked for the empty scene: {Exposure:F0} µs, gain {Gain:F0}.", serial, exposure, gain);
            }
            if (locked.Count > 0) await Task.Delay(TimeSpan.FromMilliseconds(600)); // let the new exposure reach the frames
        }
        catch (Exception ex)
        {
            Serilog.Log.Warning(ex, "Exposure lock failed.");
            return $"Empty scene captured, but the exposure could not be fixed: {ex.Message}";
        }
        finally
        {
            try { await _settingsService.SaveAsync(settings); } catch { /* best effort */ }
        }

        if (noMetadata.Count > 0)
            return $"Empty scene captured. Exposure not fixed for {string.Join(", ", noMetadata)}: the camera does not report its exposure " +
                   "(install the RealSense metadata support, or set a manual exposure in Camera Management).";
        return null;
    }

    [RelayCommand]
    private async Task ClearAsync()
    {
        try
        {
            _message = null;
            _service.Clear();
        }
        catch (Exception ex) when (ex is System.IO.IOException or UnauthorizedAccessException)
        {
            Show($"Could not delete the saved empty scene: {ex.Message}");
        }
        await UnlockExposureAsync();
    }

    /// <summary>Gives the cameras locked by the empty scene their auto exposure back.</summary>
    private async Task UnlockExposureAsync()
    {
        var settings = _settingsService.Current;
        var lockedPrefs = settings.CameraPreferences.Where(p => p.ExposureLockedByEmptyScene).ToList();
        if (lockedPrefs.Count == 0) return;
        foreach (var pref in lockedPrefs)
        {
            pref.AutoExposure = true;
            pref.ExposureLockedByEmptyScene = false;
            if (!_cameraManager.ConnectedDevices.ContainsKey(pref.SerialNumber)) continue;
            try { await _cameraManager.ApplyExposureAsync(pref.SerialNumber, true, pref.ManualExposureUs, pref.ManualGain); }
            catch (Exception ex) { Serilog.Log.Warning(ex, "Could not switch auto exposure back on for {Serial}.", pref.SerialNumber); }
        }
        try { await _settingsService.SaveAsync(settings); } catch { /* best effort */ }
    }

    private void Show(string message)
    {
        _message = message;
        Refresh();
    }

    private void Refresh()
    {
        if (IsCapturing) return;
        var models = _service.Models;
        _syncing = true;
        HasBackground = models.Count > 0;
        IsEnabled = _service.Enabled;
        _syncing = false;

        if (_message is not null)
        {
            StatusText = _message;
            return;
        }
        if (models.Count == 0)
        {
            StatusText = "Clear the area, then capture the empty scene.";
            return;
        }
        var missing = _cameraManager.ConnectedDevices.Keys.Where(s => !models.ContainsKey(s)).Select(Label).ToList();
        StatusText = missing.Count > 0
            ? $"No empty scene for {string.Join(", ", missing)}. Capture again with all cameras on."
            : $"Empty scene: {string.Join(", ", models.Values.OrderBy(m => Label(m.SerialNumber)).Select(m => $"{Label(m.SerialNumber)} {m.CapturedUtc.ToLocalTime():dd MMM HH:mm}"))}" +
              (models.Values.Any(m => !m.HasColor)
                  ? ". Depth only (older capture): click Capture Empty Scene again so Depth Anything V3 and Fusion can use the colour image too."
                  : ". Used by every method: RealSense, Depth Anything V3, Fusion and Silhouette.") +
              (_cameraManager.ConnectedDevices.Keys.Any(s => _settingsService.Current.GetOrAddCamera(s).ExposureLockedByEmptyScene)
                  ? " Exposure fixed to the empty scene (Clear switches auto exposure back on)."
                  : string.Empty);
    }

    private string Label(string serial) => _settingsService.Current.CameraLabelOf(serial);

    private static void RunOnUi(Action action)
    {
        var disp = Application.Current?.Dispatcher;
        if (disp is null || disp.CheckAccess()) action();
        else disp.BeginInvoke(action);
    }
}
