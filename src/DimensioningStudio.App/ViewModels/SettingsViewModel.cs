using System.Collections.ObjectModel;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.App.ViewModels;

public sealed partial class SettingsViewModel : ObservableObject
{
    private readonly ISettingsService _settingsService;
    private readonly ICameraManager _cameraManager;

    [ObservableProperty] private int _defaultWidth;
    [ObservableProperty] private int _defaultHeight;
    [ObservableProperty] private int _defaultFps;
    [ObservableProperty] private bool _alignDepthToColor;
    [ObservableProperty] private bool _enablePostProcessing;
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

    public ObservableCollection<DimensionUnit> Units { get; } = [DimensionUnit.Millimeters, DimensionUnit.Centimeters, DimensionUnit.Inches];
    public ObservableCollection<MeasurementMode> Modes { get; } = [MeasurementMode.ExternalDimensions, MeasurementMode.MainBodyDimensions];

    public SettingsViewModel(ISettingsService settingsService, ICameraManager cameraManager)
    {
        _settingsService = settingsService;
        _cameraManager = cameraManager;
        LoadFromCurrent();
    }

    private void LoadFromCurrent()
    {
        var s = _settingsService.Current;
        DefaultWidth = s.DefaultColorWidth;
        DefaultHeight = s.DefaultColorHeight;
        DefaultFps = s.DefaultFps;
        AlignDepthToColor = s.AlignDepthToColor;
        EnablePostProcessing = s.EnablePostProcessingFilters;
        IdealMinRangeCm = Math.Round(s.IdealMinRangeMeters * 100.0, 1);
        IdealMaxRangeCm = Math.Round(s.IdealMaxRangeMeters * 100.0, 1);
        ExtendedMaxRangeCm = Math.Round(s.ExtendedMaxRangeMeters * 100.0, 1);
        MinValidDepthPct = s.MinValidDepthPercentage;
        EnableSimulatedCamera = s.EnableSimulatedCamera;
        PreferredUnit = s.PreferredUnit;
        DefaultMode = s.DefaultMeasurementMode;
        UseAiSegmentation = s.UseAiSegmentation;
        SegmentationModelPath = s.SegmentationModelPath;
        RefreshSegmentationModelStatus();
    }

    private void RefreshSegmentationModelStatus()
    {
        string? resolved = Measurement.ObjectSegmentationService.ResolveModelPath(SegmentationModelPath);
        SegmentationModelStatus = resolved is not null
            ? $"Model file found: {resolved}"
            : $"Model file not found (searched absolute path, app directory and %LocalAppData%\\DimensioningStudio). Irregular objects will use the geometric depth fallback.";
    }

    [RelayCommand]
    private async Task SaveSettingsAsync()
    {
        var updated = new AppSettings
        {
            MaxSupportedCameras = _settingsService.Current.MaxSupportedCameras,
            DefaultColorWidth = Math.Max(320, DefaultWidth),
            DefaultColorHeight = Math.Max(240, DefaultHeight),
            DefaultDepthWidth = Math.Max(320, DefaultWidth),
            DefaultDepthHeight = Math.Max(240, DefaultHeight),
            DefaultFps = Math.Clamp(DefaultFps, 5, 90),
            AlignDepthToColor = AlignDepthToColor,
            EnablePostProcessingFilters = EnablePostProcessing,
            IdealMinRangeMeters = Math.Max(0.03, IdealMinRangeCm / 100.0),
            IdealMaxRangeMeters = Math.Max(0.10, IdealMaxRangeCm / 100.0),
            ExtendedMaxRangeMeters = Math.Max(0.20, ExtendedMaxRangeCm / 100.0),
            MinValidDepthPercentage = Math.Clamp(MinValidDepthPct, 5, 99),
            EnableSimulatedCamera = EnableSimulatedCamera,
            PreferredUnit = PreferredUnit,
            DefaultMeasurementMode = DefaultMode,
            LogDirectory = _settingsService.Current.LogDirectory,
            DatabasePath = _settingsService.Current.DatabasePath,
            UseAiSegmentation = UseAiSegmentation,
            SegmentationModelPath = string.IsNullOrWhiteSpace(SegmentationModelPath) ? "models/u2netp.onnx" : SegmentationModelPath.Trim()
        };

        await _settingsService.SaveAsync(updated);
        _cameraManager.IncludeSimulatedDevice = updated.EnableSimulatedCamera;
        RefreshSegmentationModelStatus();
        SaveStatus = $"Settings saved at {DateTime.Now:HH:mm:ss}.";
    }

    [RelayCommand]
    private void ResetDefaults()
    {
        var def = new AppSettings();
        DefaultWidth = def.DefaultColorWidth;
        DefaultHeight = def.DefaultColorHeight;
        DefaultFps = def.DefaultFps;
        AlignDepthToColor = def.AlignDepthToColor;
        EnablePostProcessing = def.EnablePostProcessingFilters;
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
        SaveStatus = "Defaults loaded (click Save Settings to persist).";
    }
}
