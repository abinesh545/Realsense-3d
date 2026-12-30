using System.Collections.ObjectModel;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.App.ViewModels;

public sealed partial class SettingsViewModel : ObservableObject, IPageLifecycle
{
    private readonly ISettingsService _settingsService;
    private readonly ICameraManager _cameraManager;
    private readonly CameraManagementViewModel _cameras;

    /// <summary>The detected cameras (same list as the sidebar).</summary>
    public ObservableCollection<CameraSlotViewModel> Cameras => _cameras.Slots;
    public ObservableCollection<ResolutionOption> ResolutionOptions => _cameras.ResolutionOptions;
    public ObservableCollection<int> FrameRateOptions => _cameras.FrameRateOptions;

    [ObservableProperty] [NotifyPropertyChangedFor(nameof(HasSelectedCamera))] private CameraSlotViewModel? _selectedCamera;
    [ObservableProperty] private ResolutionOption? _selectedResolution;
    [ObservableProperty] private int _selectedFps = 30;
    [ObservableProperty] private bool _alignDepthToColor;
    [ObservableProperty] private bool _enablePostProcessing;
    [ObservableProperty] private bool _autoExposure = true;
    [ObservableProperty] private double _manualExposureUs = 10000;
    [ObservableProperty] private double _manualGain = 16;

    [ObservableProperty] private double _idealMinRangeCm;
    [ObservableProperty] private double _idealMaxRangeCm;
    [ObservableProperty] private double _extendedMaxRangeCm;
    [ObservableProperty] private double _minValidDepthPct;
    [ObservableProperty] private bool _enableSimulatedCamera;
    [ObservableProperty] private DimensionUnit _preferredUnit;
    [ObservableProperty] private MeasurementMode _defaultMode;
    [ObservableProperty] private bool _useAiSegmentation;
    [ObservableProperty] private string _segmentationModelPath = "models/u2netp.onnx";
    [ObservableProperty] private string _segmentationModelStatus = string.Empty;
    [ObservableProperty] private string _saveStatus = string.Empty;
    [ObservableProperty] private bool _saveFailed;

    public bool HasSelectedCamera => SelectedCamera is not null;

    public ObservableCollection<DimensionUnit> Units { get; } = [DimensionUnit.Millimeters, DimensionUnit.Centimeters, DimensionUnit.Inches];
    public ObservableCollection<MeasurementMode> Modes { get; } = [MeasurementMode.ExternalDimensions, MeasurementMode.MainBodyDimensions];

    public SettingsViewModel(ISettingsService settingsService, ICameraManager cameraManager, CameraManagementViewModel cameras)
    {
        _settingsService = settingsService;
        _cameraManager = cameraManager;
        _cameras = cameras;
        _cameras.Slots.CollectionChanged += (_, _) => EnsureCameraSelected();
        LoadFromCurrent();
        EnsureCameraSelected();
    }

    public void OnNavigatedTo()
    {
        EnsureCameraSelected();
        LoadCameraFields();
    }

    public void OnNavigatedFrom() { }

    /// <summary>Keeps the dropdown on a camera that is still detected.</summary>
    private void EnsureCameraSelected()
    {
        if (SelectedCamera is not null && Cameras.Contains(SelectedCamera)) return;
        SelectedCamera = Cameras.FirstOrDefault(c => c.IsPrimary) ?? Cameras.FirstOrDefault();
    }

    partial void OnSelectedCameraChanged(CameraSlotViewModel? value) => LoadCameraFields();

    /// <summary>Shows the selected camera's own settings (or the defaults used for new cameras when none is detected).</summary>
    private void LoadCameraFields()
    {
        var cam = SelectedCamera;
        if (cam is not null)
        {
            SelectedResolution = cam.SelectedColorResolution;
            SelectedFps = cam.SelectedFps;
            AlignDepthToColor = cam.AlignDepthToColor;
            EnablePostProcessing = cam.EnablePostProcessing;
            AutoExposure = cam.AutoExposure;
            ManualExposureUs = cam.ManualExposureUs;
            ManualGain = cam.ManualGain;
        }
        else
        {
            var s = _settingsService.Current;
            SelectedResolution = ResolutionOptions.FirstOrDefault(r => r.Width == s.DefaultColorWidth && r.Height == s.DefaultColorHeight) ?? ResolutionOptions[1];
            SelectedFps = FrameRateOptions.Contains(s.DefaultFps) ? s.DefaultFps : 30;
            AlignDepthToColor = s.AlignDepthToColor;
            EnablePostProcessing = s.EnablePostProcessingFilters;
        }
    }

    private void LoadFromCurrent()
    {
        var s = _settingsService.Current;
        IdealMinRangeCm = Math.Round(s.IdealMinRangeMeters * 100.0, 1);
        IdealMaxRangeCm = Math.Round(s.IdealMaxRangeMeters * 100.0, 1);
        ExtendedMaxRangeCm = Math.Round(s.ExtendedMaxRangeMeters * 100.0, 1);
        MinValidDepthPct = s.MinValidDepthPercentage;
        EnableSimulatedCamera = s.EnableSimulatedCamera;
        PreferredUnit = s.PreferredUnit;
        DefaultMode = s.DefaultMeasurementMode;
        UseAiSegmentation = s.UseAiSegmentation;
        SegmentationModelPath = s.SegmentationModelPath;
        LoadCameraFields();
        RefreshSegmentationModelStatus();
    }

    private void RefreshSegmentationModelStatus()
    {
        string? resolved = Measurement.ObjectSegmentationService.ResolveModelPath(SegmentationModelPath);
        SegmentationModelStatus = resolved is not null
            ? "Model file found."
            : "Model file not found — the geometric depth fallback is used.";
    }

    [RelayCommand]
    private async Task SaveSettingsAsync()
    {
        SaveFailed = false;
        // Update the live settings object in place so per-camera preferences, calibration board, crop box etc. are kept.
        var s = _settingsService.Current;
        s.IdealMinRangeMeters = Math.Max(0.03, IdealMinRangeCm / 100.0);
        s.IdealMaxRangeMeters = Math.Max(0.10, IdealMaxRangeCm / 100.0);
        s.ExtendedMaxRangeMeters = Math.Max(0.20, ExtendedMaxRangeCm / 100.0);
        s.MinValidDepthPercentage = Math.Clamp(MinValidDepthPct, 5, 99);
        s.EnableSimulatedCamera = EnableSimulatedCamera;
        s.PreferredUnit = PreferredUnit;
        s.DefaultMeasurementMode = DefaultMode;
        s.UseAiSegmentation = UseAiSegmentation;
        s.SegmentationModelPath = string.IsNullOrWhiteSpace(SegmentationModelPath) ? "models/u2netp.onnx" : SegmentationModelPath.Trim();

        var resolution = SelectedResolution ?? ResolutionOptions[1];
        var cam = SelectedCamera;
        string cameraResult = string.Empty;
        if (cam is null)
        {
            // No camera detected: these become the defaults for cameras added later.
            s.DefaultColorWidth = s.DefaultDepthWidth = resolution.Width;
            s.DefaultColorHeight = s.DefaultDepthHeight = resolution.Height;
            s.DefaultFps = SelectedFps;
            s.AlignDepthToColor = AlignDepthToColor;
            s.EnablePostProcessingFilters = EnablePostProcessing;
        }
        else
        {
            bool streamChanged = !Equals(cam.SelectedColorResolution, resolution) || !Equals(cam.SelectedDepthResolution, resolution)
                                 || cam.SelectedFps != SelectedFps || cam.AlignDepthToColor != AlignDepthToColor
                                 || cam.EnablePostProcessing != EnablePostProcessing;
            bool exposureChanged = cam.AutoExposure != AutoExposure
                                   || (!AutoExposure && (cam.ManualExposureUs != ManualExposureUs || cam.ManualGain != ManualGain));
            cam.SelectedColorResolution = resolution;
            cam.SelectedDepthResolution = resolution;
            cam.SelectedFps = SelectedFps;
            cam.AlignDepthToColor = AlignDepthToColor;
            cam.EnablePostProcessing = EnablePostProcessing;
            cam.AutoExposure = AutoExposure;
            cam.ManualExposureUs = ManualExposureUs;
            cam.ManualGain = ManualGain;

            bool ok = true;
            if (streamChanged) ok &= await _cameras.ApplyStreamConfigAsync(cam);
            if (exposureChanged) ok &= await _cameras.ApplyExposureAsync(cam);
            if (!streamChanged && !exposureChanged) cam.StoreSettings();
            if (!ok)
            {
                SaveFailed = true;
                cameraResult = $" {cam.Label}: {_cameras.ErrorMessage}";
            }
            else
            {
                cameraResult = $" {cam.Label} updated.";
            }
        }

        await _settingsService.SaveAsync(s);
        _cameraManager.IncludeSimulatedDevice = s.EnableSimulatedCamera;
        RefreshSegmentationModelStatus();
        SaveStatus = $"Saved at {DateTime.Now:HH:mm:ss}.{cameraResult}";
    }

    [RelayCommand]
    private void ResetDefaults()
    {
        var def = new AppSettings();
        SelectedResolution = ResolutionOptions.FirstOrDefault(r => r.Width == def.DefaultColorWidth && r.Height == def.DefaultColorHeight) ?? ResolutionOptions[1];
        SelectedFps = def.DefaultFps;
        AlignDepthToColor = def.AlignDepthToColor;
        EnablePostProcessing = def.EnablePostProcessingFilters;
        AutoExposure = true;
        IdealMinRangeCm = def.IdealMinRangeMeters * 100.0;
        IdealMaxRangeCm = def.IdealMaxRangeMeters * 100.0;
        ExtendedMaxRangeCm = def.ExtendedMaxRangeMeters * 100.0;
        MinValidDepthPct = def.MinValidDepthPercentage;
        EnableSimulatedCamera = def.EnableSimulatedCamera;
        PreferredUnit = def.PreferredUnit;
        DefaultMode = def.DefaultMeasurementMode;
        UseAiSegmentation = def.UseAiSegmentation;
        SegmentationModelPath = def.SegmentationModelPath;
        RefreshSegmentationModelStatus();
        SaveFailed = false;
        SaveStatus = "Defaults loaded — click Save Settings to apply.";
    }
}
