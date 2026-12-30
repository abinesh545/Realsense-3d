using System.Collections.ObjectModel;
using System.IO;
using System.Numerics;
using System.Text;
using System.Windows;
using System.Windows.Media.Imaging;
using System.Windows.Threading;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Data;
using DimensioningStudio.Core.Logging;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Measurement;
using DimensioningStudio.Measurement.DepthAnything;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Measurement.Logging;
using DimensioningStudio.Measurement.Silhouette;
using Microsoft.Win32;

namespace DimensioningStudio.App.ViewModels;

/// <summary>Operator-selectable envelope fitting method shown in the Measurement Studio.</summary>
public sealed record FitModeOption(MeasurementFitMode Mode, string Label)
{
    // The themed ComboBox template renders SelectionBoxItem without DisplayMemberPath.
    public override string ToString() => Label;
}

public sealed partial class MeasurementStudioViewModel : ObservableObject, IPageLifecycle
{
    private readonly ICameraManager _cameraManager;
    private readonly IPointCloudGenerator _pointCloudGenerator;
    private readonly IActiveCalibrationService _activeCalibration;
    private readonly IActiveMeasurementService _activeMeasurement;
    private readonly IMeasurementRepository _measurementRepository;
    private readonly ISettingsService _settingsService;
    private readonly IMeasurementRegionService? _regionService;
    private readonly IBackgroundService? _backgroundService;

    /// <summary>Image subtraction controls (shared with the 3D Viewer).</summary>
    public BackgroundSubtractionViewModel? Background { get; }
    private readonly ObjectSegmentationService _segmentationService;
    private readonly CaptureMeasurementService _measurementService;
    private readonly Action<string> _navigate;
    private readonly SavedCalibrationLoader? _calibrationLoader;
    private readonly IMeasurementLogService? _log;
    private readonly DepthAnythingMeasurementService? _depthAnything;
    private MethodResultCard? _focused;

    private readonly SemaphoreSlim _measureLock = new(1, 1);
    private readonly LiveFrameGate _liveGate = new(minIntervalMs: 66);
    private WriteableBitmap? _colorBitmap;
    private WriteableBitmap? _depthBitmap;
    private byte[]? _depthScratch;
    private List<CapturedFrameSet> _lastCapturedFrames = [];
    private MeasurementResult? _currentResult;
    private ImageRegion? _roiRegion;
    private OperatorBoundaryCorrection _correction = OperatorBoundaryCorrection.None;

    // Dual-camera method state
    private readonly LiveFrameGate _secondaryGate = new(minIntervalMs: 80);
    private WriteableBitmap? _secondaryBitmap;
    private string? _secondarySerial;
    private List<DualCameraCapture> _lastDualCaptures = [];
    private FusedMeasurementOutcome? _lastFused;
    private bool _pageActive;

    /// <summary>Latest result shown on the page (E2E / tests).</summary>
    internal MeasurementResult? CurrentResult => _currentResult;

    /// <summary>Latest dual-camera outcome (E2E diagnostics).</summary>
    internal FusedMeasurementOutcome? LastFused => _lastFused;

    /// <summary>Latest dual-camera captures (E2E diagnostics).</summary>
    internal IReadOnlyList<DualCameraCapture> LastDualCaptures => _lastDualCaptures;

    /// <summary>Current operator ROI in image pixel coordinates (null when none is drawn).</summary>
    public ImageRegion? RoiRegion => _roiRegion;

    public ObservableCollection<string> ObjectCategories { get; } =
    [
        "Box / Package",
        "Suitcase / Luggage",
        "Trolley Bag",
        "Backpack",
        "Handbag",
        "Duffel Bag",
        "Trolley / Cart",
        "Irregular Object"
    ];

    public ObservableCollection<MeasurementMode> MeasurementModes { get; } =
    [
        MeasurementMode.ExternalDimensions,
        MeasurementMode.MainBodyDimensions
    ];

    public ObservableCollection<DimensionUnit> Units { get; } =
    [
        DimensionUnit.Millimeters,
        DimensionUnit.Centimeters,
        DimensionUnit.Inches
    ];

    public ObservableCollection<BoundaryCorrectionMode> CorrectionModes { get; } =
    [
        BoundaryCorrectionMode.None,
        BoundaryCorrectionMode.IncludeOnly,
        BoundaryCorrectionMode.ExcludeInside
    ];

    public ObservableCollection<FitModeOption> FitModes { get; } =
    [
        new(MeasurementFitMode.Auto, "Auto (box / soft surface fit)"),
        new(MeasurementFitMode.Box, "Box / suitcase (surface fit)"),
        new(MeasurementFitMode.Soft, "Soft bag (handles suppressed)"),
        new(MeasurementFitMode.PcaOrientedBox, "Legacy PCA oriented box")
    ];

    public ObservableCollection<string> QualityWarnings { get; } = [];

    // ------------------------------------------------------------------ measurement method (dropdown)

    public ObservableCollection<StudioMethodOption> Methods { get; } =
    [
        new(StudioMethod.RealSense, "RealSense",
            "RealSense stereo depth. Single camera or both cameras fused — use the SINGLE / DUAL CAMERA switch above."),
        new(StudioMethod.DepthAnythingV3, "Depth Anything V3",
            "Depth Anything V3 AI depth from each camera's colour image, scaled to millimetres and fused across the world-calibrated cameras."),
        new(StudioMethod.Fusion, "Fusion (RealSense + Depth Anything V3)",
            "Combined: RealSense metric depth, Depth Anything V3 edges and hole filling per pixel, then the best of RealSense / DA V3 / fusion per dimension."),
        new(StudioMethod.Silhouette, "Silhouette (visual hull)",
            "The object's outline in every camera, cut out against the empty scene and intersected in 3D, trimmed by RealSense free space. Measures black and shiny bags RealSense cannot see. Needs the empty scene and both world-calibrated cameras; the bag must be fully visible in both.")
    ];

    public ObservableCollection<AnchorOption> AnchorModes { get; } =
    [
        new(DepthAnchorMode.Auto, "Auto (floor geometry, else RealSense)"),
        new(DepthAnchorMode.FloorGeometry, "Floor geometry only (no RealSense depth)"),
        new(DepthAnchorMode.RealSense, "RealSense depth anchors")
    ];

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(IsRealSenseMethod), nameof(IsDepthAnythingMethod), nameof(IsAiMethod), nameof(IsSilhouetteMethod), nameof(MethodDescription), nameof(MeasureButtonText), nameof(MethodModelText), nameof(MethodLabel))]
    private StudioMethodOption _selectedMethod = null!;

    [ObservableProperty] private AnchorOption _selectedAnchor = null!;

    public bool IsRealSenseMethod => SelectedMethod.Method == StudioMethod.RealSense;
    public bool IsDepthAnythingMethod => SelectedMethod.Method == StudioMethod.DepthAnythingV3;
    public bool IsAiMethod => SelectedMethod.Method is StudioMethod.DepthAnythingV3 or StudioMethod.Fusion;
    public bool IsSilhouetteMethod => SelectedMethod.Method == StudioMethod.Silhouette;
    public string MethodDescription => SelectedMethod.Description;
    public string MeasureButtonText => SelectedMethod.Method switch
    {
        StudioMethod.DepthAnythingV3 => "MEASURE · DA V3",
        StudioMethod.Fusion => "MEASURE · FUSION",
        StudioMethod.Silhouette => "MEASURE · SILHOUETTE",
        _ => "MEASURE · REALSENSE"
    };

    /// <summary>Depth Anything V3 model status, shown when an AI method is selected.</summary>
    public string MethodModelText => IsAiMethod
        ? (_depthAnything is null ? "Depth Anything V3 is not available in this build." : _depthAnything.StatusText)
        : string.Empty;

    /// <summary>One card per method; each keeps its latest result until that method measures again.</summary>
    public MethodResultCard RealSenseCard { get; }
    public MethodResultCard DepthAnythingCard { get; }
    public MethodResultCard FusionCard { get; }
    public MethodResultCard SilhouetteCard { get; }
    public ObservableCollection<MethodResultCard> ResultCards { get; }

    /// <summary>Title of the main dimensions card: which method's result the detail panels show.</summary>
    [ObservableProperty] private string _focusedTitle = "MEASURED DIMENSIONS";

    [ObservableProperty] private MeasurementState _state = MeasurementState.Idle;
    [ObservableProperty] private bool _isBusy;
    [ObservableProperty] private bool _hasResult;
    [ObservableProperty] private bool _isResultValid;
    [ObservableProperty] private bool _isSimulated;
    [ObservableProperty] private string _selectedCategory = "Box / Package";
    [ObservableProperty] private MeasurementMode _selectedMode = MeasurementMode.ExternalDimensions;
    [ObservableProperty] private DimensionUnit _selectedUnit = DimensionUnit.Millimeters;
    [ObservableProperty] private FitModeOption _selectedFitMode = null!;
    [ObservableProperty] private int _captureFrameCount = 5;

    [ObservableProperty] private WriteableBitmap? _liveColorImage;
    [ObservableProperty] private WriteableBitmap? _liveDepthImage;
    [ObservableProperty] private WriteableBitmap? _resultOverlayImage;
    [ObservableProperty] private bool _hasResultOverlay;
    [ObservableProperty] private bool _isCalibrated;

    [ObservableProperty] private string _statusMessage = "Connect a camera and load or run Master Calibration before measuring.";
    /// <summary>The status strip explains why measuring failed and is highlighted.</summary>
    [ObservableProperty] private bool _isStatusError;
    [ObservableProperty] private string _cameraLabel = "No active camera";
    [ObservableProperty] private string _calibrationLabel = "Not calibrated";
    [ObservableProperty] private string _liveDepthQualityText = "—";
    [ObservableProperty] private DepthQualityStatus _liveDepthQualityStatus = DepthQualityStatus.Unknown;

    // Prominent formatted outputs
    [ObservableProperty] private string _primaryLengthText = "—";
    [ObservableProperty] private string _primaryWidthText = "—";
    [ObservableProperty] private string _primaryHeightText = "—";
    [ObservableProperty] private string _unitSuffix = "mm";
    [ObservableProperty] private string _primaryModeLabel = "EXTERNAL DIMENSIONS (OVERALL)";
    [ObservableProperty] private string _secondaryDimensionsText = "—";
    [ObservableProperty] private string _volumeLitresText = "—";

    // Irregular object (Phase 6) outputs
    [ObservableProperty] private bool _hasMainBody;
    [ObservableProperty] private string _mainBodyDimensionsText = "—";
    [ObservableProperty] private string _mainBodyDetailText = "—";
    [ObservableProperty] private string _externalDimensionsText = "—";
    [ObservableProperty] private string _segmentationResultText = "—";
    [ObservableProperty] private string _segmentationStatusText = "Segmentation status unavailable";
    [ObservableProperty] private bool _isAiSegmentationAvailable;
    [ObservableProperty] private bool _isOperatorCorrected;

    // Operator boundary correction (ROI)
    [ObservableProperty] private BoundaryCorrectionMode _selectedCorrectionMode = BoundaryCorrectionMode.None;
    [ObservableProperty] private bool _hasRoi;
    [ObservableProperty] private string _roiText = "No region drawn — drag on the LIVE RGB view to draw a correction rectangle.";
    [ObservableProperty] private string _correctionSummaryText = "No boundary correction active.";

    // Quality telemetry
    [ObservableProperty] private string _validDepthPctText = "—";
    [ObservableProperty] private string _objectPointsText = "—";
    [ObservableProperty] private string _repeatabilityText = "—";
    [ObservableProperty] private string _uncertaintyText = "—";
    [ObservableProperty] private string _boundaryStatusText = "—";
    [ObservableProperty] private string _rangeStatusText = "—";

    // Measurement method: single camera (primary) or dual-camera fused point cloud
    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(CanToggleDualMode), nameof(ShowLiveDepth), nameof(ShowSecondaryLive), nameof(SecondPreviewTitle), nameof(MethodLabel))]
    private bool _isDualCameraMode;

    [ObservableProperty]
    [NotifyPropertyChangedFor(nameof(CanToggleDualMode))]
    private bool _isDualCameraAvailable;

    [ObservableProperty] private string _dualCameraStatusText = "Dual camera needs two connected cameras, both calibrated against the same ArUco board.";
    [ObservableProperty] private WriteableBitmap? _liveSecondaryImage;
    [ObservableProperty] [NotifyPropertyChangedFor(nameof(SecondPreviewTitle))] private string _secondaryCameraLabel = "—";
    [ObservableProperty] private bool _hasFusedResult;
    [ObservableProperty] private string _fusedModelText = "—";
    [ObservableProperty] private string _fusedFeaturesText = string.Empty;
    [ObservableProperty] private bool _hasFusedFeatures;
    [ObservableProperty] private string _regionText = string.Empty;
    [ObservableProperty] private string _fusedBoxVolumeText = "—";
    [ObservableProperty] private string _fusedEnvelopeVolumeText = "—";
    [ObservableProperty] private string _fusedOccupiedVolumeText = "—";
    [ObservableProperty] private string _fusedFillText = "—";
    [ObservableProperty] private string _fusedCoverageText = "—";
    [ObservableProperty] private string _fusedCamerasText = "—";

    /// <summary>The switch stays usable while dual mode is on so it can always be turned off.</summary>
    public bool CanToggleDualMode => IsDualCameraAvailable || IsDualCameraMode;

    public bool ShowLiveDepth => !IsDualCameraMode && !HasResultOverlay;
    public bool ShowSecondaryLive => IsDualCameraMode && !HasResultOverlay;

    public string SecondPreviewTitle => HasResultOverlay
        ? (_focused is { Method: not StudioMethod.RealSense } fc ? $"MEASURED OBJECT — {fc.Title.ToUpperInvariant()}"
            : IsDualCameraMode ? "MEASURED OBJECT — ALL CAMERAS (FUSED)" : "MEASURED OBJECT (CAPTURE SNAPSHOT)")
        : (IsDualCameraMode ? $"LIVE RGB — {SecondaryCameraLabel}" : "LIVE DEPTH VIEW");

    public string MethodLabel => SelectedMethod.Method switch
    {
        StudioMethod.DepthAnythingV3 => "DEPTH ANYTHING V3 — ALL WORLD-CALIBRATED CAMERAS",
        StudioMethod.Fusion => "FUSION (REALSENSE + DEPTH ANYTHING V3) — ALL WORLD-CALIBRATED CAMERAS",
        StudioMethod.Silhouette => "SILHOUETTE (VISUAL HULL) — ALL WORLD-CALIBRATED CAMERAS",
        _ => IsDualCameraMode ? "REALSENSE — DUAL CAMERA (FUSED)" : "REALSENSE — SINGLE CAMERA"
    };

    partial void OnHasResultOverlayChanged(bool value)
    {
        OnPropertyChanged(nameof(ShowLiveDepth));
        OnPropertyChanged(nameof(ShowSecondaryLive));
        OnPropertyChanged(nameof(SecondPreviewTitle));
    }

    public MeasurementStudioViewModel(
        ICameraManager cameraManager,
        IPointCloudGenerator pointCloudGenerator,
        IActiveCalibrationService activeCalibration,
        IActiveMeasurementService activeMeasurement,
        IMeasurementRepository measurementRepository,
        ISettingsService settingsService,
        ObjectSegmentationService segmentationService,
        CaptureMeasurementService measurementService,
        Action<string> navigate,
        IMeasurementRegionService? regionService = null,
        IBackgroundService? backgroundService = null,
        BackgroundSubtractionViewModel? background = null,
        SavedCalibrationLoader? calibrationLoader = null,
        IMeasurementLogService? measurementLog = null,
        DepthAnythingMeasurementService? depthAnything = null)
    {
        _depthAnything = depthAnything;
        _selectedMethod = Methods[0];
        _selectedAnchor = AnchorModes[0];
        RealSenseCard = new MethodResultCard(StudioMethod.RealSense, "RealSense", "Stereo depth (single or dual camera)");
        DepthAnythingCard = new MethodResultCard(StudioMethod.DepthAnythingV3, "Depth Anything V3", "AI depth from the colour image, metric-scaled");
        FusionCard = new MethodResultCard(StudioMethod.Fusion, "Fusion", "RealSense + Depth Anything V3, best of each per dimension");
        SilhouetteCard = new MethodResultCard(StudioMethod.Silhouette, "Silhouette", "Outlines of every camera intersected in 3D (visual hull)");
        ResultCards = [RealSenseCard, DepthAnythingCard, FusionCard, SilhouetteCard];
        foreach (var card in ResultCards)
        {
            var c = card;
            c.ShowCommand = new RelayCommand(() => Focus(c), () => c.HasResult && !IsBusy);
        }
        _calibrationLoader = calibrationLoader;
        _log = measurementLog;
        _backgroundService = backgroundService;
        Background = background;
        _regionService = regionService;
        _cameraManager = cameraManager;
        _pointCloudGenerator = pointCloudGenerator;
        _activeCalibration = activeCalibration;
        _activeMeasurement = activeMeasurement;
        _measurementRepository = measurementRepository;
        _settingsService = settingsService;
        _segmentationService = segmentationService;
        _measurementService = measurementService;
        _navigate = navigate;

        _selectedUnit = settingsService.Current.PreferredUnit;
        _selectedMode = settingsService.Current.DefaultMeasurementMode;
        _selectedFitMode = DefaultFitFor(_selectedCategory);
        _isCalibrated = activeCalibration.ActiveProfile?.FloorPlane is not null;
        if (_isCalibrated) _statusMessage = "Calibrated. Place an object on the floor in view and click MEASURE.";

        _cameraManager.ActiveCameraChanged += (_, dev) => RunOnUi(() =>
        {
            CameraLabel = dev?.Info.DisplayName ?? "No active camera";
            IsSimulated = dev?.Info.IsSimulated ?? false;
            if (dev is null)
            {
                LiveColorImage = null;
                LiveDepthImage = null;
                LiveDepthQualityText = "—";
                LiveDepthQualityStatus = DepthQualityStatus.Unknown;
                if (!IsBusy && !HasResult) State = MeasurementState.Idle;
            }
            else if (!IsBusy && !HasResult)
            {
                State = MeasurementState.CameraReady;
            }
            NotifyCommandStates();
        });

        _activeCalibration.ActiveProfileChanged += (_, profile) => RunOnUi(() =>
        {
            CalibrationLabel = profile is null
                ? "Not calibrated"
                : $"{profile.Name} ({profile.Status})";
            IsCalibrated = profile?.FloorPlane is not null;
            if (IsCalibrated && !IsBusy)
            {
                // A new calibration invalidates results computed in the previous world frame.
                if (HasResult) ClearMeasurement();
                StatusMessage = "New calibration active. Place an object on the floor in view and click MEASURE.";
            }
            NotifyCommandStates();
        });

        _settingsService.SettingsChanged += (_, _) => RunOnUi(RefreshSegmentationStatus);

        _cameraManager.ActiveFrameReceived += OnActiveFrameReceived;
        _cameraManager.FrameReceived += OnAnyFrameReceived;
        _cameraManager.DevicesChanged += (_, _) => RunOnUi(RefreshDualAvailability);
        _cameraManager.ActiveCameraChanged += (_, _) => RunOnUi(RefreshDualAvailability);
        _activeCalibration.ProfilesChanged += (_, _) => RunOnUi(RefreshDualAvailability);

        CalibrationLabel = _activeCalibration.ActiveProfile is { } p
            ? $"{p.Name} ({p.Status})"
            : "Not calibrated";
        RefreshSegmentationStatus();

        _isDualCameraMode = settingsService.Current.DualCameraMeasurement;
        RefreshDualAvailability();

        if (_regionService is not null)
        {
            RegionText = _regionService.Region.Describe();
            _regionService.RegionChanged += (_, r) => RunOnUi(() => RegionText = r.Describe());
        }
        ReapplyCorrections();
        if (_backgroundService is not null)
            _backgroundService.Changed += (_, _) => { _placement.Clear(); RunOnUi(RefreshPlacementText); };
    }

    // ------------------------------------------------------------------ dual-camera method

    /// <summary>Connected cameras that carry a world (ArUco) calibration, primary (active) camera first.</summary>
    private List<(string Serial, string Label, CalibrationProfile Profile)> DualCameraSet()
    {
        var settings = _settingsService.Current;
        var activeSerial = _cameraManager.ActiveCamera?.Info.SerialNumber;
        return _cameraManager.ConnectedDevices.Keys
            .Select(s => (Serial: s, Label: settings.CameraLabelOf(s), Profile: _activeCalibration.GetProfile(s)))
            .Where(c => DualCameraMeasurementService.HasWorldCalibration(c.Profile))
            .OrderBy(c => string.Equals(c.Serial, activeSerial, StringComparison.OrdinalIgnoreCase) ? 0 : 1)
            .ThenBy(c => Math.Max(0, settings.CameraIndexOf(c.Serial)))
            .Select(c => (c.Serial, c.Label, c.Profile!))
            .ToList();
    }

    private void RefreshDualAvailability()
    {
        var settings = _settingsService.Current;
        var ready = DualCameraSet();
        IsDualCameraAvailable = ready.Count >= 2;
        _secondarySerial = ready.Count >= 2 ? ready[1].Serial : null;
        SecondaryCameraLabel = ready.Count >= 2 ? ready[1].Label : "—";
        if (_secondarySerial is null) LiveSecondaryImage = null;

        if (ready.Count >= 2)
        {
            var a = ArucoPoseMath.ArrayToMatrix(ready[0].Profile.WorldPose!.CameraToWorldTransform4x4);
            var b = ArucoPoseMath.ArrayToMatrix(ready[1].Profile.WorldPose!.CameraToWorldTransform4x4);
            var rel = ArucoPoseMath.RelativePose(a, b);
            DualCameraStatusText = $"Dual camera ready: {string.Join(" + ", ready.Select(r => r.Label))} • baseline {rel.BaselineMeters * 100:F1} cm • {rel.RotationDeg:F0}° apart.";
        }
        else
        {
            var connected = _cameraManager.ConnectedDevices.Keys.ToList();
            var missing = connected
                .Where(s => !DualCameraMeasurementService.HasWorldCalibration(_activeCalibration.GetProfile(s)))
                .Select(s => settings.CameraLabelOf(s))
                .ToList();
            DualCameraStatusText = connected.Count < 2
                ? $"Dual camera needs two cameras switched on ({connected.Count} connected). Turn both on in Camera Management."
                : $"Dual camera needs every camera calibrated on the ArUco board — not calibrated: {string.Join(", ", missing)}. Run Master Calibration.";
        }

        if (IsDualCameraMode)
        {
            CameraLabel = ready.Count > 0 ? string.Join(" + ", ready.Select(r => r.Label)) + " (fused)" : "No calibrated cameras";
        }
        else
        {
            CameraLabel = _cameraManager.ActiveCamera?.Info.DisplayName ?? "No active camera";
        }
        NotifyCommandStates();
    }

    partial void OnIsDualCameraModeChanged(bool value)
    {
        if (_settingsService.Current.DualCameraMeasurement != value)
        {
            _settingsService.Current.DualCameraMeasurement = value;
            _ = Task.Run(async () =>
            {
                try { await _settingsService.SaveAsync(_settingsService.Current); } catch { /* best effort */ }
            });
        }

        _secondaryGate.SetActive(_pageActive && value);
        if (HasResult && !IsBusy) ClearMeasurement();
        RefreshDualAvailability();
        if (!IsBusy)
        {
            StatusMessage = value
                ? (IsDualCameraAvailable
                    ? "DUAL CAMERA method: both cameras capture together and their point clouds are fused in the ArUco world frame. Place the object where both cameras see it and click MEASURE."
                    : DualCameraStatusText)
                : "SINGLE CAMERA method: the primary camera measures on its own (unchanged pipeline).";
        }
    }

    private void OnAnyFrameReceived(object? sender, CapturedFrameSet frame)
    {
        var serial = _secondarySerial;
        if (!IsDualCameraMode || serial is null || !string.Equals(frame.SerialNumber, serial, StringComparison.OrdinalIgnoreCase))
            return;
        if (!_secondaryGate.TryEnter())
            return;
        var shown = WithPlacementGuide(frame, BackgroundPreview.Subtract(_backgroundService, frame, dimColor: true));

        Application.Current?.Dispatcher.BeginInvoke(DispatcherPriority.Background, () =>
        {
            try
            {
                FrameToBitmapConverter.UpdateColorBitmap(ref _secondaryBitmap, shown);
                LiveSecondaryImage = _secondaryBitmap;
            }
            finally
            {
                _secondaryGate.Complete();
            }
        });
    }

    private async Task MeasureDualAsync(int nFrames)
    {
        var set = DualCameraSet();
        if (set.Count < 2)
        {
            RefreshDualAvailability();
            Fail($"Cannot measure. {DualCameraStatusText}");
            return;
        }

        State = MeasurementState.Capturing;
        StatusMessage = $"Capturing {nFrames} frame(s) from {string.Join(" and ", set.Select(s => s.Label))} at the same time... keep the object still.";

        var tasks = set.Select(c => FrameCapture.CaptureFromCameraAsync(_cameraManager, c.Serial, nFrames, skipFrames: 4, TimeSpan.FromSeconds(10))).ToList();
        var bursts = await Task.WhenAll(tasks);

        var captures = new List<DualCameraCapture>();
        var silent = new List<string>();
        for (int i = 0; i < set.Count; i++)
        {
            if (bursts[i].Count == 0) silent.Add(set[i].Label);
            else captures.Add(new DualCameraCapture(set[i].Serial, set[i].Label, bursts[i], set[i].Profile));
        }

        if (silent.Count > 0)
        {
            Fail($"Timed out waiting for frames from {string.Join(", ", silent)}. Check its USB connection (Camera Management), then measure again.");
            return;
        }

        _lastDualCaptures = captures;
        _lastCapturedFrames = captures[0].Frames.ToList();
        await ProcessDualAsync(captures, reprocessed: false);
    }

    private async Task ProcessDualAsync(List<DualCameraCapture> captures, bool reprocessed)
    {
        State = MeasurementState.Processing;
        string category = SelectedCategory;
        MeasurementMode mode = SelectedMode;
        var correction = _correction;
        var settings = _settingsService.Current;
        var region = _regionService?.Region;
        Func<string, BackgroundModel?>? backgroundFor = _backgroundService is { Enabled: true } bs ? bs.ActiveFor : null;
        StatusMessage = reprocessed
            ? $"Re-fusing {captures.Count} cameras with {correction.Describe()}..."
            : $"Fusing {captures.Count} point clouds: cross-view filtering, object isolation, footprint and volume...";

        var (outcome, overlay, drift) = await Task.Run(() =>
        {
            // Floor drift is measured and corrected inside the fused engine (see FusedViewAligner); its warnings
            // arrive with the result, so the single-camera drift check is not repeated here.
            var driftWarnings = new List<string>();
            var o = DualCameraMeasurementService.Measure(captures, category, mode, correction, settings, out var views, region, backgroundFor);
            var img = DualCameraMeasurementService.RenderOverlay(views, o, correction);
            return (o, img, driftWarnings);
        });

        _lastFused = outcome;
        _currentResult = outcome.Result;
        _activeMeasurement.SetActiveResult(outcome.Result, outcome.Display);
        ResultOverlayImage = ToBitmap(overlay);
        HasResultOverlay = true;
        ApplyResultToUi(outcome.Result);

        // Measurement log: RealSense (dual-camera fused) result, object cloud and both cameras' ArUco calibration.
        var logCtx = new MeasurementLogContext(
            "Measurement Studio (dual camera)", category, mode,
            captures.Select(c => (c.SerialNumber, c.Label, (CalibrationProfile?)c.Calibration)).ToList(),
            captures[0].Frames.Count, backgroundFor is not null, region is { Enabled: true } ? region : null);
        var rsCorrection = CorrectionFor(StudioMethod.RealSense);
        _log?.Log(() => MeasurementLogCorrection.Apply(MeasurementLogBuilder.FromRealSenseDual(logCtx, outcome), LoggedMethod.RealSense, rsCorrection));

        foreach (var d in drift)
        {
            QualityWarnings.Insert(0, d);
        }
        if (drift.Count > 0) StatusMessage = drift[0];

        StoreRealSense(outcome.Result, outcome.Display, outcome, captures[0].Frames,
            string.Join(" + ", captures.Select(c => c.Label)) + " (dual camera fused)",
            outcome.Summary is { } fs ? [$"{fs.CameraCount} cameras  •  {fs.BothCamerasPercentage:F0}% seen by both  •  model {fs.ModelName}"] : []);
    }

    private void ApplyFusedToUi(FusedVolumeSummary? f)
    {
        if (f is null)
        {
            HasFusedResult = false;
            FusedBoxVolumeText = FusedEnvelopeVolumeText = FusedOccupiedVolumeText = FusedFillText = FusedCoverageText = FusedCamerasText = FusedModelText = "—";
            FusedFeaturesText = string.Empty;
            HasFusedFeatures = false;
            return;
        }

        HasFusedResult = true;
        FusedBoxVolumeText = $"{f.BoxVolumeLitres:F1} L";
        FusedEnvelopeVolumeText = $"{f.EnvelopeVolumeLitres:F1} L";
        FusedOccupiedVolumeText = $"{f.OccupiedVolumeLitres:F1} L";
        FusedFillText = $"Fill ratio {f.FillRatio * 100:F0}% of the box • footprint {f.FootprintAreaM2 * 10_000:F0} cm² • {f.VoxelSizeMm:F0} mm voxels";
        string residual = double.IsNaN(f.CrossViewResidualMm) ? "n/a" : $"{f.CrossViewResidualMm:F1} mm";
        FusedCoverageText = $"{f.BothCamerasPercentage:F0}% of the footprint seen by both cameras • camera agreement {residual} • baseline {f.CameraBaselineMm / 10:F1} cm"
                            + (f.AlignmentNote is { } an ? $"\nDrift correction: {an}" : "")
                            + (f.DetachedVoxels > 0 ? $"\n{f.DetachedVoxels:N0} detached points ignored" : "");
        string fit = double.IsNaN(f.ModelFitScore) ? string.Empty : $" • shape fit {f.ModelFitScore * 100:F0}%";
        FusedModelText = $"{(f.ModelName ?? "Generic").ToUpperInvariant()} MODEL{fit}"
                         + (f.RegionApplied ? " • crop box applied" : string.Empty)
                         + (f.BackgroundApplied ? $" • image subtraction applied ({f.BackgroundPointsRemoved:N0} background points)" : string.Empty)
                         + (f.NoisePointsRemoved > 0 ? $" • {f.NoisePointsRemoved:N0} noisy samples filtered" : string.Empty)
                         + (f.ModelNote is { } mn ? $"\n{mn}" : string.Empty);
        FusedFeaturesText = string.Join("\n", (f.Features ?? []).Select(x => "• " + x));
        HasFusedFeatures = f.Features is { Count: > 0 };
        FusedCamerasText = string.Join("\n", f.Cameras.Select(c =>
            $"{c.Label}: {c.ObjectPoints:N0} object pts • {c.ValidDepthPercentage:F0}% valid depth • {c.RejectedByOtherViews:N0} pts rejected by the other view"));
    }

    private void RefreshSegmentationStatus()
    {
        SegmentationStatusText = _segmentationService.StatusText;
        IsAiSegmentationAvailable = _segmentationService.IsAiAvailable;
    }

    partial void OnSelectedUnitChanged(DimensionUnit value)
    {
        RefreshFormattedOutputs();
        foreach (var c in ResultCards) c.Refresh(value);
    }

    partial void OnSelectedMethodChanged(StudioMethodOption value)
    {
        if (value.Method is StudioMethod.DepthAnythingV3 or StudioMethod.Fusion) _depthAnything?.Configure(_settingsService.Current.DepthAnythingModelPath);
        OnPropertyChanged(nameof(MethodModelText));
        StatusMessage = value.Method switch
        {
            StudioMethod.DepthAnythingV3 => "Depth Anything V3 selected. Click MEASURE — the RealSense and Fusion results stay as they are.",
            StudioMethod.Fusion => "Fusion selected. Click MEASURE — the RealSense and Depth Anything V3 results stay as they are.",
            StudioMethod.Silhouette => _backgroundService is { Models.Count: > 0 }
                ? "Silhouette selected. Place the bag fully inside both cameras' views and click MEASURE — the other results stay as they are."
                : "Silhouette selected. First clear the area and click Capture Empty Scene: the silhouette method cuts the bag out against it.",
            _ => "RealSense selected. Click MEASURE — the Depth Anything V3 and Fusion results stay as they are."
        };
        NotifyCommandStates();
    }

    partial void OnSelectedModeChanged(MeasurementMode value)
    {
        RefreshFormattedOutputs();
        if (HasResult)
        {
            StatusMessage = value == MeasurementMode.MainBodyDimensions
                ? "Displaying MAIN BODY dimensions (for irregular objects this excludes wheels, handles and straps; rectangular boxes have no separate main body)."
                : "Displaying EXTERNAL (overall) dimensions.";
        }
        else if (value == MeasurementMode.MainBodyDimensions)
        {
            StatusMessage = "Main Body mode selected. For suitcases/bags the main body excludes wheels, handles and straps; click Measure to capture.";
        }
    }

    public void OnNavigatedTo()
    {
        _pageActive = true;
        _liveGate.SetActive(true);
        _secondaryGate.SetActive(IsDualCameraMode);
        RefreshDualAvailability();
    }

    public void OnNavigatedFrom()
    {
        _pageActive = false;
        _liveGate.SetActive(false);
        _secondaryGate.SetActive(false);
    }

    /// <summary>Rigid boxes use the box surface fit; bags/irregular objects use the automatic box/soft choice.</summary>
    private FitModeOption DefaultFitFor(string category) =>
        MeasurementPipeline.IsIrregularCategory(category)
            ? FitModes.First(f => f.Mode == MeasurementFitMode.Auto)
            : FitModes.First(f => f.Mode == MeasurementFitMode.Box);

    partial void OnSelectedCategoryChanged(string value)
    {
        SelectedFitMode = DefaultFitFor(value);
        bool irregular = MeasurementPipeline.IsIrregularCategory(value);
        if (HasResult && !IsBusy)
        {
            StatusMessage = $"Category changed to '{value}' ({(irregular ? "irregular segmentation + main-body pipeline" : "rectangular OBB pipeline")}). Click Re-measure or Apply Correction to recompute.";
        }
        else if (!HasResult && !IsBusy)
        {
            StatusMessage = irregular
                ? $"'{value}' uses the irregular-object pipeline: AI/geometric segmentation, external dimensions and main-body dimensions."
                : "'Box / Package' uses the rectangular OBB pipeline (floor separation + oriented bounding box).";
        }
    }

    partial void OnSelectedCorrectionModeChanged(BoundaryCorrectionMode value)
    {
        UpdateCorrectionState();
        if (value != BoundaryCorrectionMode.None && !HasRoi && !IsBusy)
        {
            StatusMessage = "Draw a rectangle on the LIVE RGB view first, then choose Include/Exclude and click Apply Correction.";
        }
    }

    // ------------------------------------------------------------------ operator boundary correction API

    /// <summary>
    /// Test helper: the colour-image rectangle that encloses the current result's fitted box, grown by
    /// <paramref name="marginPx"/>. Null when there is no box or no captured frame.
    /// </summary>
    internal (ImageRegion Region, int Width, int Height)? CurrentResultImageRegion(int marginPx)
    {
        if (_currentResult?.BoundingBox is not { CornersCameraMeters.Length: 8 } box || _lastCapturedFrames.Count == 0)
            return null;
        var intr = _lastCapturedFrames[^1].ColorIntrinsics;
        if (intr.Fx <= 1e-4f || intr.Width <= 0) return null;

        float minU = float.MaxValue, minV = float.MaxValue, maxU = float.MinValue, maxV = float.MinValue;
        foreach (var p in box.CornersCameraMeters)
        {
            if (p.Z <= 0.01f) return null;
            float u = (p.X / p.Z * intr.Fx) + intr.Ppx, v = (p.Y / p.Z * intr.Fy) + intr.Ppy;
            minU = MathF.Min(minU, u); maxU = MathF.Max(maxU, u);
            minV = MathF.Min(minV, v); maxV = MathF.Max(maxV, v);
        }
        int x0 = (int)minU - marginPx, y0 = (int)minV - marginPx;
        var region = new ImageRegion(x0, y0, (int)maxU + marginPx - x0, (int)maxV + marginPx - y0).Clamp(intr.Width, intr.Height);
        return (region, intr.Width, intr.Height);
    }

    /// <summary>Called by the view when the operator finishes dragging a rectangle on the RGB preview.</summary>
    public void SetOperatorRegion(ImageRegion? region, int imageWidth, int imageHeight)
    {
        _roiRegion = region?.Clamp(imageWidth, imageHeight);
        HasRoi = _roiRegion is { IsEmpty: false };
        RoiText = HasRoi
            ? $"ROI: x={_roiRegion!.X}, y={_roiRegion.Y}, {_roiRegion.Width}×{_roiRegion.Height} px (image {imageWidth}×{imageHeight})"
            : "No region drawn — drag on the LIVE RGB view to draw a correction rectangle.";

        if (HasRoi && SelectedCorrectionMode == BoundaryCorrectionMode.None)
        {
            SelectedCorrectionMode = BoundaryCorrectionMode.IncludeOnly;
        }

        UpdateCorrectionState();
    }

    [RelayCommand]
    private void ClearRoi()
    {
        _roiRegion = null;
        HasRoi = false;
        SelectedCorrectionMode = BoundaryCorrectionMode.None;
        RoiText = "No region drawn — drag on the LIVE RGB view to draw a correction rectangle.";
        UpdateCorrectionState();
        StatusMessage = "Operator ROI cleared.";
    }

    private void UpdateCorrectionState()
    {
        _correction = SelectedCorrectionMode == BoundaryCorrectionMode.None || _roiRegion is not { IsEmpty: false }
            ? OperatorBoundaryCorrection.None
            : new OperatorBoundaryCorrection(SelectedCorrectionMode, _roiRegion);

        CorrectionSummaryText = _correction.IsActive
            ? $"Active: {_correction.Describe()} — click Apply Correction (re-processes the last capture, or captures if none)."
            : "No boundary correction active.";

        NotifyCommandStates();
    }

    // ------------------------------------------------------------------ Measure workflow

    partial void OnStatusMessageChanged(string value) => IsStatusError = false;

    private void Fail(string message)
    {
        State = MeasurementState.MeasurementInvalid;
        StatusMessage = message;
        IsStatusError = true;
        Serilog.Log.Warning("Measurement not completed: {Reason}", message);
    }

    [RelayCommand(CanExecute = nameof(CanMeasure))]
    private async Task MeasureAsync()
    {
        if (!await _measureLock.WaitAsync(0))
            return;

        try
        {
            IsBusy = true;
            NotifyCommandStates();

            if (_calibrationLoader is not null) await _calibrationLoader.LoadMissingAsync();

            if (SelectedMethod.Method == StudioMethod.Silhouette)
            {
                await MeasureWithSilhouetteAsync();
                return;
            }
            if (SelectedMethod.Method != StudioMethod.RealSense)
            {
                await MeasureWithDepthAnythingAsync(SelectedMethod.Method == StudioMethod.Fusion);
                return;
            }

            if (IsDualCameraMode)
            {
                await MeasureDualAsync(Math.Clamp(Math.Max(CaptureFrameCount, 8), 1, 15)); // the temporal filter wants a longer burst
                return;
            }

            var active = _cameraManager.ActiveCamera;
            if (active is null)
            {
                Fail("No camera connected. Open Camera Management and connect a D405 camera.");
                return;
            }

            var calibration = _activeCalibration.ActiveProfile;
            if (calibration is null || calibration.FloorPlane is null)
            {
                Fail("Cannot measure: this camera has no calibration. Run Master Calibration or load a saved profile first.");
                return;
            }

            State = MeasurementState.Capturing;
            int nFrames = Math.Clamp(CaptureFrameCount, 1, 15);
            StatusMessage = $"Capturing {nFrames} frame(s)... keep the object still.";

            var frames = await FrameCapture.CaptureAsync(_cameraManager, nFrames, skipFrames: 4, TimeSpan.FromSeconds(10));
            if (frames.Count == 0)
            {
                Fail("Timed out waiting for camera frames. Check USB connection and lighting.");
                return;
            }

            _lastCapturedFrames = frames;
            await ProcessFramesAsync(frames, reprocessed: false);
        }
        catch (Exception ex)
        {
            Serilog.Log.Error(ex, "Measurement failed.");
            Fail($"Measurement failed safely: {ex.Message}");
        }
        finally
        {
            IsBusy = false;
            _measureLock.Release();
            NotifyCommandStates();
        }
    }

    private bool CanMeasure() => !IsBusy;

    [RelayCommand(CanExecute = nameof(CanApplyCorrection))]
    private async Task ApplyCorrectionAsync()
    {
        // No capture yet (for the current method): take a fresh one, which applies the current ROI.
        if (_lastCapturedFrames.Count == 0 || (IsDualCameraMode && _lastDualCaptures.Count == 0))
        {
            await MeasureAsync();
            return;
        }

        if (!await _measureLock.WaitAsync(0))
            return;

        try
        {
            IsBusy = true;
            NotifyCommandStates();

            if (IsDualCameraMode)
            {
                await ProcessDualAsync(_lastDualCaptures.ToList(), reprocessed: true);
                return;
            }

            var calibration = _activeCalibration.ActiveProfile;
            if (_lastCapturedFrames.Count == 0 || calibration is null || calibration.FloorPlane is null)
            {
                StatusMessage = "No captured frames to re-process. Capture a measurement first.";
                return;
            }

            var frames = _lastCapturedFrames.ToList();
            StatusMessage = $"Re-processing {frames.Count} captured frame(s) with operator boundary correction...";
            await ProcessFramesAsync(frames, reprocessed: true);
        }
        catch (Exception ex)
        {
            State = MeasurementState.MeasurementInvalid;
            StatusMessage = $"Boundary correction failed safely: {ex.Message}";
        }
        finally
        {
            IsBusy = false;
            _measureLock.Release();
            NotifyCommandStates();
        }
    }

    private bool CanApplyCorrection() =>
        !IsBusy && _correction.IsActive && IsRealSenseMethod && (IsDualCameraMode ? IsDualCameraAvailable : _activeCalibration.ActiveProfile is not null);

    private async Task ProcessFramesAsync(List<CapturedFrameSet> frames, bool reprocessed)
    {
        var calibration = _activeCalibration.ActiveProfile;
        if (calibration is null || calibration.FloorPlane is null)
        {
            State = MeasurementState.MeasurementInvalid;
            StatusMessage = "No active floor calibration. Run Master Calibration (Step 1) first.";
            return;
        }

        State = MeasurementState.Processing;
        string category = SelectedCategory;
        MeasurementMode mode = SelectedMode;
        var correction = _correction;
        bool irregular = MeasurementPipeline.IsIrregularCategory(category);
        StatusMessage = reprocessed
            ? $"Processing {frames.Count} frame(s) with {correction.Describe()}..."
            : irregular
                ? $"Processing {frames.Count} frame(s): segmentation, repeatability stability, external OBB and main-body analysis..."
                : $"Processing {frames.Count} frame(s): repeatability stability and oriented bounding box...";

        var settings = _settingsService.Current;
        var fitMode = SelectedFitMode?.Mode ?? MeasurementFitMode.Auto;
        var lastFrame = frames[^1];
        int capturedFrames = frames.Count;

        // 3D crop box (3D Viewer): with a world (ArUco) calibration, only what lies inside it is measured.
        var region = _regionService?.Region;
        bool useRegion = region is { Enabled: true } && calibration.WorldPose is not null;
        string? regionNote = region is not { Enabled: true } ? null
            : useRegion ? $"Crop box applied: only points inside {region.Describe()} were measured."
            : "Crop box ignored: the active calibration has no world (ArUco board) pose. Run Master Calibration with the board.";

        bool useBackground = _backgroundService?.Enabled == true;
        var background = _backgroundService?.ActiveFor(lastFrame.SerialNumber);
        string? backgroundNote = null;

        var (result, driftWarning, overlay) = await Task.Run(() =>
        {
            string? drift = _measurementService.CheckCalibrationDrift(lastFrame, calibration, settings);
            if (background is not null)
            {
                frames = BackgroundSubtractor.Apply(frames, background, FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4), out var problem).ToList();
                backgroundNote = problem is null ? "Image subtraction applied: the empty scene was ignored." : $"Image subtraction skipped: {problem}.";
            }
            else if (useBackground)
            {
                backgroundNote = "Image subtraction skipped: no empty scene captured for this camera.";
            }
            if (useRegion)
                frames = RegionDepthMask.Apply(frames, FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4), region!, out _);
            var r = _measurementService.Measure(new CaptureMeasurementRequest(
                frames, calibration, category, mode, fitMode, correction, settings));
            var img = MeasurementOverlayRenderer.Render(lastFrame, r, correction);
            return (r, drift, img);
        });

        _currentResult = result;
        _activeMeasurement.SetActiveResult(result);
        ResultOverlayImage = ToBitmap(overlay);
        HasResultOverlay = true;
        ApplyResultToUi(result);

        // Measurement log: single-camera RealSense result; the cloud is the camera's points inside the measured box.
        var logCtx = new MeasurementLogContext(
            "Measurement Studio (single camera)", category, mode,
            [(lastFrame.SerialNumber, _settingsService.Current.CameraLabelOf(lastFrame.SerialNumber), calibration)],
            capturedFrames, background is not null, useRegion ? region : null, FitMode: fitMode.ToString());
        var camToFloor = FloorCalibrator.ArrayToMatrix(calibration.CameraToFloorTransform4x4);
        var rsCorrection = CorrectionFor(StudioMethod.RealSense);
        _log?.Log(() => MeasurementLogCorrection.Apply(MeasurementLogBuilder.FromRealSenseSingle(logCtx, result, lastFrame, camToFloor), LoggedMethod.RealSense, rsCorrection));
        if (backgroundNote is not null)
            QualityWarnings.Insert(0, backgroundNote);
        if (regionNote is not null)
            QualityWarnings.Insert(0, regionNote);

        if (driftWarning is not null)
        {
            QualityWarnings.Insert(0, driftWarning);
            StatusMessage = driftWarning;
        }

        StoreRealSense(result, null, null, [lastFrame],
            $"{_settingsService.Current.CameraLabelOf(lastFrame.SerialNumber)} (single camera)",
            [result.SegmentationBackend is { } seg ? $"Segmentation: {seg}" : "Rectangular box pipeline", $"Fit: {fitMode}"]);
    }

    // ------------------------------------------------------------------ per-method results

    /// <summary>Keeps the RealSense result in its card (the page already shows it).</summary>
    private void StoreRealSense(MeasurementResult result, LabeledPointCloud? display, FusedMeasurementOutcome? outcome,
        IReadOnlyList<CapturedFrameSet> frames, string cameras, IEnumerable<string> details)
    {
        var correction = CorrectionFor(StudioMethod.RealSense);
        RealSenseCard.Set(result, display, outcome, ResultOverlayImage, frames, QualityWarnings.ToList(), details, null, cameras, StatusMessage, SelectedUnit, correction);
        if (correction is not null) Focus(RealSenseCard); // show the corrected numbers in the main panels too
        else MarkFocused(RealSenseCard);
    }

    /// <summary>Shows a method's stored result in the main panels, the overlay and the 3D viewer.</summary>
    private void Focus(MethodResultCard card)
    {
        if (card.Result is not { } r) return;
        _currentResult = r;
        _lastFused = card.Outcome ?? _lastFused;
        _activeMeasurement.SetActiveResult(r, card.Display);
        ResultOverlayImage = card.Overlay;
        HasResultOverlay = card.Overlay is not null;
        ApplyResultToUi(r);
        foreach (var n in card.Notes.Where(n => !QualityWarnings.Contains(n)).Reverse()) QualityWarnings.Insert(0, n);
        if (!string.IsNullOrEmpty(card.Summary)) StatusMessage = card.Summary;
        MarkFocused(card);
        NotifyCommandStates();
    }

    private void MarkFocused(MethodResultCard card)
    {
        _focused = card;
        foreach (var c in ResultCards) c.IsFocused = ReferenceEquals(c, card);
        FocusedTitle = $"MEASURED DIMENSIONS — {card.Title.ToUpperInvariant()}";
        OnPropertyChanged(nameof(SecondPreviewTitle));
    }

    /// <summary>Captures a burst from every world-calibrated camera; null (after reporting why) when it cannot.</summary>
    private async Task<List<DualCameraCapture>?> CaptureWorldCamerasAsync(string name, int minCameras)
    {
        var set = DualCameraSet();
        if (set.Count < minCameras)
        {
            Fail(set.Count == 0
                ? $"Cannot measure with {name}: no connected camera has an ArUco world calibration. Run Master Calibration with the board visible to the cameras."
                : $"Cannot measure with {name}: it needs {minCameras} cameras with an ArUco world calibration from the same Master Calibration run; {set.Count} found. Switch both cameras on and calibrate them together.");
            return null;
        }

        int n = Math.Clamp(Math.Max(CaptureFrameCount, 8), 1, 15);
        State = MeasurementState.Capturing;
        StatusMessage = $"{name}: capturing {n} frame(s) from {string.Join(" and ", set.Select(c => c.Label))}… keep the object still.";
        var bursts = await Task.WhenAll(set.Select(c => FrameCapture.CaptureFromCameraAsync(_cameraManager, c.Serial, n, skipFrames: 4, TimeSpan.FromSeconds(10))));
        var captures = new List<DualCameraCapture>();
        var silent = new List<string>();
        for (int i = 0; i < set.Count; i++)
        {
            if (bursts[i].Count == 0) silent.Add(set[i].Label);
            else captures.Add(new DualCameraCapture(set[i].Serial, set[i].Label, bursts[i], set[i].Profile));
        }
        if (silent.Count > 0)
        {
            Fail($"Timed out waiting for frames from {string.Join(", ", silent)}. Check its USB connection (Camera Management), then measure again.");
            return null;
        }
        return captures;
    }

    /// <summary>Silhouette: capture every world-calibrated camera, cut the object out against the empty scene, carve the hull, measure.</summary>
    private async Task MeasureWithSilhouetteAsync(List<DualCameraCapture>? captured = null)
    {
        const string name = "Silhouette";
        var models = _backgroundService?.Models ?? new Dictionary<string, BackgroundModel>();
        if (models.Count == 0)
        {
            Fail("Silhouette needs the empty scene: remove the bag, click Capture Empty Scene (Image Subtraction card), put the bag back and measure again.");
            return;
        }
        if (captured is not null && captured.Count < SilhouetteMeasurementService.MinCameras)
        {
            Fail($"Silhouette needs {SilhouetteMeasurementService.MinCameras} world-calibrated cameras; {captured.Count} captured.");
            return;
        }
        var captures = captured ?? await CaptureWorldCamerasAsync(name, SilhouetteMeasurementService.MinCameras);
        if (captures is null) return;
        var missing = captures.Where(c => !models.Keys.Any(k => string.Equals(k, c.SerialNumber, StringComparison.OrdinalIgnoreCase))).Select(c => c.Label).ToList();
        if (missing.Count > 0)
        {
            Fail($"Silhouette: no empty scene for {string.Join(", ", missing)}. Remove the bag and click Capture Empty Scene with every camera on.");
            return;
        }

        State = MeasurementState.Processing;
        string category = SelectedCategory;
        var mode = SelectedMode;
        var settings = _settingsService.Current;
        var region = _regionService?.Region is { Enabled: true } rg ? rg : null;
        BackgroundModel? EmptyScene(string serial) =>
            models.FirstOrDefault(kv => string.Equals(kv.Key, serial, StringComparison.OrdinalIgnoreCase)).Value;
        StatusMessage = $"Silhouette: cutting the object out in {captures.Count} cameras, carving the 3D hull and measuring…";

        var o = await Task.Run(() => SilhouetteMeasurementService.Measure(captures, category, mode, settings, EmptyScene, region));
        var r = o.Measurement.Result;
        var details = new List<string>
        {
            $"Hull: {o.HullVoxels:N0} voxels of {o.VoxelSizeMm:F1} mm ({o.HullVolumeLitres:F1} L upper bound of the volume)"
        };
        foreach (var c in o.Cameras)
            details.Add($"{c.Label}: outline {c.SilhouettePercentage:F1}% of the image • {c.RealSensePixelsKept:N0} px RealSense depth • {c.HolesFilledByHull:N0} px filled from the hull" +
                        (c.UsedColor ? string.Empty : " • depth only (capture the empty scene again for colour)"));
        details.AddRange(o.Warnings);
        string summary = $"Silhouette result: {r.LengthMm:F0} × {r.WidthMm:F0} × {r.HeightMm:F0} mm" +
                         (o.Measurement.Summary is { } f ? $", box {f.BoxVolumeLitres:F1} L, occupied {f.OccupiedVolumeLitres:F1} L." : ".") +
                         " The other methods' results are unchanged.";
        var card = SilhouetteCard;
        card.Set(r, o.Measurement.Display, o.Measurement, ToBitmap(o.Overlay), captures[0].Frames, [.. o.Warnings], details,
            ToBitmap(o.SilhouetteImage), string.Join(" + ", captures.Select(c => c.Label)), summary, SelectedUnit, CorrectionFor(StudioMethod.Silhouette));
        Focus(card);

        var logCtx = new MeasurementLogContext(
            "Measurement Studio — Silhouette", category, mode,
            captures.Select(c => (c.SerialNumber, c.Label, (CalibrationProfile?)c.Calibration)).ToList(),
            captures[0].Frames.Count, ImageSubtractionEnabled: true, region);
        var silCorrection = CorrectionFor(StudioMethod.Silhouette);
        _log?.Log(() => MeasurementLogCorrection.Apply(MeasurementLogBuilder.FromSilhouette(logCtx, o), LoggedMethod.Silhouette, silCorrection));
    }

    /// <summary>Depth Anything V3 or Fusion: capture every world-calibrated camera, measure, keep the result in its card.</summary>
    private async Task MeasureWithDepthAnythingAsync(bool fusion, List<DualCameraCapture>? captured = null)
    {
        var card = fusion ? FusionCard : DepthAnythingCard;
        string name = fusion ? "Fusion" : "Depth Anything V3";
        if (_depthAnything is null)
        {
            Fail("Depth Anything V3 is not available in this build.");
            return;
        }
        _depthAnything.Configure(_settingsService.Current.DepthAnythingModelPath);
        OnPropertyChanged(nameof(MethodModelText));
        if (!_depthAnything.IsAvailable)
        {
            Fail($"Cannot measure with {name}: {_depthAnything.StatusText}");
            return;
        }

        var captures = captured ?? await CaptureWorldCamerasAsync(name, minCameras: 1);
        if (captures is null) return;
        int n = captures[0].Frames.Count;

        State = MeasurementState.Processing;
        string category = SelectedCategory;
        var mode = SelectedMode;
        var anchor = SelectedAnchor.Mode;
        var settings = _settingsService.Current;
        var region = _regionService?.Region is { Enabled: true } rg ? rg : null;
        Func<string, BackgroundModel?>? backgroundFor = _backgroundService is { Enabled: true } bs ? bs.ActiveFor : null;
        StatusMessage = fusion
            ? $"Fusion: running Depth Anything V3 on {captures.Count} camera(s), fusing it with RealSense per pixel and choosing the best of each dimension…"
            : $"Depth Anything V3: running on {captures.Count} camera(s), scaling to millimetres and fusing the cameras…";
        string cameras = string.Join(" + ", captures.Select(c => c.Label));
        var logCtx = new MeasurementLogContext(
            fusion ? "Measurement Studio — Fusion" : "Measurement Studio — Depth Anything V3", category, mode,
            captures.Select(c => (c.SerialNumber, c.Label, (CalibrationProfile?)c.Calibration)).ToList(),
            n, backgroundFor is not null, region,
            DepthAnchorMode: fusion ? "RealSense depth (pixel fusion)" : SelectedAnchor.Label,
            DepthAnythingModel: _depthAnything.ResolvedModelPath is { } mp ? Path.GetFileName(mp) : null);

        if (fusion)
        {
            var o = await Task.Run(() => _depthAnything.MeasureCollaborative(captures, category, mode, settings, region, backgroundFor: backgroundFor));
            var r = o.Fused.Result with
            {
                LengthMm = o.Final[0].ValueMm,
                WidthMm = o.Final[1].ValueMm,
                HeightMm = o.Final[2].ValueMm,
                IsValid = o.FinalIsValid
            };
            var details = new List<string>();
            foreach (var d in o.Final) details.Add($"{d.Name}: {d.ValueMm:F0} mm from {d.Source} — {d.Reason}");
            if (o.RealSenseOnly is { } rso) details.Add($"RealSense only: {rso.Result.LengthMm:F0} × {rso.Result.WidthMm:F0} × {rso.Result.HeightMm:F0} mm ({(rso.Result.IsValid ? "valid" : "check")})");
            if (o.DepthAnythingOnly is { } dao) details.Add($"Depth Anything V3 only: {dao.Result.LengthMm:F0} × {dao.Result.WidthMm:F0} × {dao.Result.HeightMm:F0} mm ({(dao.Result.IsValid ? "valid" : "check")})");
            details.Add($"Pixel fusion: {o.Fused.Result.LengthMm:F0} × {o.Fused.Result.WidthMm:F0} × {o.Fused.Result.HeightMm:F0} mm");
            foreach (var c in o.Cameras)
                details.Add(c.Fusion is { } st
                    ? $"{c.Label}: {st.AgreementPercentage:F0}% RealSense confirmed • {st.EdgePixelsReplaced:N0} edge px re-cut • {st.HolesFilled:N0} holes filled • DA V3 {c.InferenceMs / 1000:F1} s"
                    : $"{c.Label}: RealSense only — {c.Alignment.Failure}");
            details.AddRange(o.Findings);
            if (o.Fused.Summary is { BackgroundApplied: true } bf) details.Add($"Image subtraction: {bf.BackgroundPointsRemoved:N0} empty-scene points ignored.");
            string summary = $"Fusion result: {r.LengthMm:F0} × {r.WidthMm:F0} × {r.HeightMm:F0} mm, box {o.FinalBoxVolumeLitres:F1} L" +
                             (o.Fused.Summary is { } f ? $", occupied {f.OccupiedVolumeLitres:F1} L." : ".") +
                             " The RealSense and Depth Anything V3 results are unchanged.";
            card.Set(r, o.Fused.Display, o.Fused, ToBitmap(o.Overlay), captures[0].Frames, [], details, ToBitmap(o.SourceMap), cameras, summary, SelectedUnit, CorrectionFor(StudioMethod.Fusion));
            Focus(card);
            var fuCorrection = CorrectionFor(StudioMethod.Fusion);
            _log?.Log(() => MeasurementLogCorrection.Apply(MeasurementLogBuilder.FromCombined(logCtx, o), LoggedMethod.CombinedFinal, fuCorrection));
        }
        else
        {
            var o = await Task.Run(() => _depthAnything.MeasureDepthAnything(captures, category, mode, settings, anchor, region, backgroundFor));
            var r = o.Measurement.Result;
            var details = new List<string> { $"Metric scale: {SelectedAnchor.Label}" };
            foreach (var c in o.Cameras)
            {
                var a = c.Alignment;
                details.Add(a.Ok
                    ? $"{c.Label}: {c.InferenceMs / 1000:F1} s at {c.InputWidth}×{c.InputHeight} • {a.Description} • fit error {a.MedianAbsErrorMm:F1} mm ({a.MedianRelErrorPct:F1}%)"
                    : $"{c.Label}: not used — {a.Failure}");
            }
            if (o.Measurement.Summary is { BackgroundApplied: true } bf) details.Add($"Image subtraction: {bf.BackgroundPointsRemoved:N0} empty-scene points ignored.");
            string summary = $"Depth Anything V3 result: {r.LengthMm:F0} × {r.WidthMm:F0} × {r.HeightMm:F0} mm" +
                             (o.Measurement.Summary is { } f ? $", box {f.BoxVolumeLitres:F1} L, occupied {f.OccupiedVolumeLitres:F1} L." : ".") +
                             " The RealSense and Fusion results are unchanged.";
            card.Set(r, o.Measurement.Display, o.Measurement, ToBitmap(o.Overlay), captures[0].Frames, [], details, ToBitmap(o.DepthImage), cameras, summary, SelectedUnit, CorrectionFor(StudioMethod.DepthAnythingV3));
            Focus(card);
            var daCorrection = CorrectionFor(StudioMethod.DepthAnythingV3);
            _log?.Log(() => MeasurementLogCorrection.Apply(MeasurementLogBuilder.FromDepthAnything(logCtx, o, realSense: null), LoggedMethod.DepthAnythingV3, daCorrection));
        }
    }

    private static WriteableBitmap ToBitmap(DimensioningStudio.Vision.Aruco.BgraImage image)
    {
        var bmp = new WriteableBitmap(image.Width, image.Height, 96, 96, System.Windows.Media.PixelFormats.Bgra32, null);
        bmp.WritePixels(new Int32Rect(0, 0, image.Width, image.Height), image.Pixels, image.Width * 4, 0);
        bmp.Freeze();
        return bmp;
    }

    // ------------------------------------------------------------------ Save / Clear / Export

    [RelayCommand(CanExecute = nameof(CanSave))]
    private async Task SaveMeasurementAsync()
    {
        if (_currentResult is not { IsValid: true } result)
            return;

        string baseDir = Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "DimensioningStudio");
        string snapDir = Path.Combine(baseDir, "snapshots");
        string cloudDir = Path.Combine(baseDir, "pointclouds");
        Directory.CreateDirectory(snapDir);
        Directory.CreateDirectory(cloudDir);

        string id = result.MeasurementId.ToString("N");
        var frames = (_focused is { Frames.Count: > 0 } fc ? fc.Frames : _lastCapturedFrames).ToList();
        var shownFused = _focused is { Outcome: not null } fo ? fo.Outcome : _lastFused;
        string? rgbPath = null, depthPath = null, cloudPath = null;

        try
        {
            if (frames.Count > 0)
            {
                rgbPath = Path.Combine(snapDir, $"{id}.jpg");
                SaveRgbSnapshotJpeg(frames[^1], rgbPath);
            }
        }
        catch
        {
            rgbPath = null;
        }

        try
        {
            if (frames.Count > 0)
            {
                depthPath = Path.Combine(snapDir, $"{id}-depth.png");
                SaveDepthSnapshotPng(frames[^1], depthPath, _settingsService.Current.IdealMinRangeMeters, _settingsService.Current.ExtendedMaxRangeMeters);
            }
        }
        catch
        {
            depthPath = null;
        }

        try
        {
            if (result.IsDualCamera && shownFused is { ObjectPointsWorld.Length: > 0 } fused)
            {
                cloudPath = Path.Combine(cloudDir, $"{id}-fused-world.ply");
                string path = cloudPath;
                await Task.Run(() => WritePly(path, fused.ObjectPointsWorld, fused.ObjectColorsRgb,
                    "3D Dimensioning Studio dual-camera fused object (ArUco world frame, Z up, meters, RGB)"));
            }
            else if (frames.Count > 0)
            {
                cloudPath = Path.Combine(cloudDir, $"{id}.ply");
                string path = cloudPath;
                await Task.Run(() => SaveMergedCloudPly(frames, path));
            }
        }
        catch
        {
            cloudPath = null;
        }

        var toSave = result with { RgbSnapshotPath = rgbPath, DepthSnapshotPath = depthPath, PointCloudPath = cloudPath };
        await _measurementRepository.SaveAsync(toSave);
        _currentResult = toSave;
        State = MeasurementState.Saved;
        StatusMessage = $"Measurement {id[..8].ToUpperInvariant()} saved to the SQLite history with RGB snapshot, depth snapshot and PLY point cloud. Place the next object and click Measure whenever ready.";
        NotifyCommandStates();
    }

    private bool CanSave() => !IsBusy && _currentResult is { IsValid: true } && State != MeasurementState.Saved;

    [RelayCommand(CanExecute = nameof(CanClear))]
    private void ClearMeasurement()
    {
        foreach (var c in ResultCards) c.Clear();
        _focused = null;
        FocusedTitle = "MEASURED DIMENSIONS";
        _currentResult = null;
        _lastCapturedFrames = [];
        _lastDualCaptures = [];
        _lastFused = null;
        ApplyFusedToUi(null);
        _activeMeasurement.SetActiveResult(null);
        ResultOverlayImage = null;
        HasResultOverlay = false;
        HasResult = false;
        IsResultValid = false;
        HasMainBody = false;
        IsOperatorCorrected = false;
        PrimaryLengthText = "—";
        PrimaryWidthText = "—";
        PrimaryHeightText = "—";
        PrimaryModeLabel = SelectedMode == MeasurementMode.MainBodyDimensions
            ? "MAIN BODY DIMENSIONS"
            : "EXTERNAL DIMENSIONS (OVERALL)";
        SecondaryDimensionsText = "—";
        VolumeLitresText = "—";
        MainBodyDimensionsText = "—";
        MainBodyDetailText = "—";
        ExternalDimensionsText = "—";
        SegmentationResultText = "—";
        ValidDepthPctText = "—";
        ObjectPointsText = "—";
        RepeatabilityText = "—";
        UncertaintyText = "—";
        BoundaryStatusText = "—";
        RangeStatusText = "—";
        QualityWarnings.Clear();
        State = _cameraManager.ActiveCamera is not null ? MeasurementState.CameraReady : MeasurementState.Idle;
        StatusMessage = "Cleared. Place an object on the floor and click Measure.";
        NotifyCommandStates();
    }

    private bool CanClear() => !IsBusy && _currentResult is not null;

    [RelayCommand]
    private void Open3DView() => _navigate("Viewer3D");

    [RelayCommand]
    private void OpenHistory() => _navigate("History");

    [RelayCommand(CanExecute = nameof(CanExport))]
    private void ExportResult()
    {
        if (_currentResult is null) return;
        var dlg = new SaveFileDialog
        {
            Title = "Export Measurement Result",
            Filter = "PDF Measurement Report (*.pdf)|*.pdf|HTML Measurement Report (*.html)|*.html|CSV File (*.csv)|*.csv|JSON File (*.json)|*.json",
            FileName = $"measurement-{_currentResult.TimestampUtc:yyyyMMdd-HHmmss}"
        };

        if (dlg.ShowDialog() != true) return;

        try
        {
            string ext = Path.GetExtension(dlg.FileName).ToLowerInvariant();
            if (ext == ".csv")
            {
                Reporting.MeasurementReportService.ExportCsv(dlg.FileName, [_currentResult]);
            }
            else if (ext == ".json")
            {
                Reporting.MeasurementReportService.ExportJson(dlg.FileName, [_currentResult]);
            }
            else
            {
                var options = new Reporting.ReportOptions(_activeCalibration.ActiveProfile, TryReadJpegSnapshot(_currentResult));
                if (ext == ".html")
                    Reporting.MeasurementReportService.ExportHtml(dlg.FileName, _currentResult, options);
                else
                    Reporting.MeasurementReportService.ExportPdf(dlg.FileName, _currentResult, options);
            }

            StatusMessage = $"Exported {Path.GetFileName(dlg.FileName)}.";
        }
        catch (Exception ex)
        {
            StatusMessage = $"Export failed: {ex.Message}";
        }
    }

    private bool CanExport() => !IsBusy && _currentResult is not null;

    private static byte[]? TryReadJpegSnapshot(MeasurementResult result)
    {
        try
        {
            if (!string.IsNullOrWhiteSpace(result.RgbSnapshotPath) && File.Exists(result.RgbSnapshotPath))
            {
                byte[] bytes = File.ReadAllBytes(result.RgbSnapshotPath);
                if (bytes.Length > 3 && bytes[0] == 0xFF && bytes[1] == 0xD8) return bytes;
            }
        }
        catch
        {
            // Snapshot optional.
        }
        return null;
    }

    // ------------------------------------------------------------------ UI formatting

    private void ApplyResultToUi(MeasurementResult r)
    {
        HasResult = true;
        IsResultValid = r.IsValid;
        State = r.IsValid ? MeasurementState.MeasurementAvailable : MeasurementState.MeasurementInvalid;
        HasMainBody = r.MainBody is not null;
        IsOperatorCorrected = r.OperatorCorrected;

        RefreshFormattedOutputs();

        if (r.Quality is { } q)
        {
            ValidDepthPctText = $"{q.ValidDepthPercentage:F1}%";
            ObjectPointsText = $"{q.ObjectPointCount:N0}";
            RepeatabilityText = $"±{q.RepeatabilitySpreadMm:F1} mm";
            UncertaintyText = q.EstimatedUncertaintyMm > 0 ? $"±{q.EstimatedUncertaintyMm:F1} mm (est.)" : "—";
            BoundaryStatusText = q.IsBoundaryComplete ? "Complete" : "Truncated";
            RangeStatusText = q.IsWithinWorkingRange
                ? $"OK ({q.MedianObjectDistanceMeters * 100:F1} cm)"
                : $"Out ({q.MedianObjectDistanceMeters * 100:F1} cm)";

            QualityWarnings.Clear();
            foreach (var w in q.Warnings) QualityWarnings.Add(w);
        }

        ApplyFusedToUi(r.Fused);

        if (r.Fused is { } fused)
        {
            RepeatabilityText = "fused median";
            SegmentationResultText = $"DUAL-CAMERA FUSED POINT CLOUD • {fused.CameraCount} cameras • {fused.BothCamerasPercentage:F0}% of the footprint seen by both"
                                     + (r.MainBody is not null ? " • main body isolated" : "")
                                     + (r.OperatorCorrected ? " • operator ROI applied (primary camera)" : "");
        }
        else if (r.UsesIrregularPipeline)
        {
            string mode = r.IsAiSegmented ? "AI SEGMENTATION" : (r.SegmentationBackend?.Contains("fallback", StringComparison.OrdinalIgnoreCase) == true ? "AI FALLBACK → GEOMETRIC" : "GEOMETRIC SEGMENTATION");
            SegmentationResultText = $"{mode} • {r.SegmentationBackend}" + (r.OperatorCorrected ? " • operator ROI applied" : "");
        }
        else
        {
            SegmentationResultText = "Rectangular OBB pipeline (no segmentation)" + (r.OperatorCorrected ? " • operator ROI applied" : "");
        }

        if (r.IsValid)
        {
            string mbInfo = r.MainBody is { } mb
                ? $" Main body {mb.LengthMm:F0} × {mb.WidthMm:F0} × {mb.HeightMm:F0} mm."
                : string.Empty;
            string volInfo = r.Fused is { } fv
                ? $" Volume: box {fv.BoxVolumeLitres:F1} L, envelope {fv.EnvelopeVolumeLitres:F1} L, occupied {fv.OccupiedVolumeLitres:F1} L."
                : string.Empty;
            string method = r.IsDualCamera ? "Dual-camera measurement" : "Measurement";
            StatusMessage = $"{method} complete: {r.LengthMm:F0} × {r.WidthMm:F0} × {r.HeightMm:F0} mm external.{mbInfo}{volInfo} Review and Save or Re-measure.";
        }
        else
        {
            StatusMessage = "Measurement flagged invalid/incomplete — inspect the quality warnings before trusting results.";
            IsStatusError = true;
        }
    }

    private void RefreshFormattedOutputs()
    {
        if (_currentResult is null) return;
        var r = _currentResult;

        bool showMainBody = SelectedMode == MeasurementMode.MainBodyDimensions && r.MainBody is not null;
        double lMm = showMainBody ? r.MainBody!.LengthMm : r.LengthMm;
        double wMm = showMainBody ? r.MainBody!.WidthMm : r.WidthMm;
        double hMm = showMainBody ? r.MainBody!.HeightMm : r.HeightMm;

        PrimaryModeLabel = showMainBody
            ? "MAIN BODY DIMENSIONS (EXCLUDES HANDLES / WHEELS / STRAPS)"
            : "EXTERNAL DIMENSIONS (OVERALL)";

        switch (SelectedUnit)
        {
            case DimensionUnit.Centimeters:
                UnitSuffix = "cm";
                PrimaryLengthText = $"{lMm / 10.0:F1}";
                PrimaryWidthText = $"{wMm / 10.0:F1}";
                PrimaryHeightText = $"{hMm / 10.0:F1}";
                break;
            case DimensionUnit.Inches:
                UnitSuffix = "in";
                PrimaryLengthText = $"{lMm / 25.4:F2}";
                PrimaryWidthText = $"{wMm / 25.4:F2}";
                PrimaryHeightText = $"{hMm / 25.4:F2}";
                break;
            default:
                UnitSuffix = "mm";
                PrimaryLengthText = $"{lMm:F0}";
                PrimaryWidthText = $"{wMm:F0}";
                PrimaryHeightText = $"{hMm:F0}";
                break;
        }

        ExternalDimensionsText = $"{r.LengthMm:F0} × {r.WidthMm:F0} × {r.HeightMm:F0} mm  |  {r.LengthCm:F1} × {r.WidthCm:F1} × {r.HeightCm:F1} cm";

        if (r.MainBody is { } mb)
        {
            MainBodyDimensionsText = $"{mb.LengthMm:F0} × {mb.WidthMm:F0} × {mb.HeightMm:F0} mm  |  {mb.LengthMm / 10.0:F1} × {mb.WidthMm / 10.0:F1} × {mb.HeightMm / 10.0:F1} cm";
            MainBodyDetailText = $"Isolated at {mb.BaseHeightMm:F0}–{mb.BaseHeightMm + mb.HeightMm:F0} mm above floor • {mb.PointCount:N0} pts • main-body volume {mb.VolumeLitres:F2} L";
        }
        else
        {
            MainBodyDimensionsText = "—";
            MainBodyDetailText = SelectedCategory == "Box / Package" || !r.UsesIrregularPipeline
                ? "Rectangular objects use a single oriented bounding box (main body = external)."
                : "No stable dense bulk could be isolated for this shape; external dimensions are reported.";
        }

        if (showMainBody)
        {
            SecondaryDimensionsText = $"External (overall): {r.LengthMm:F0} × {r.WidthMm:F0} × {r.HeightMm:F0} mm";
            VolumeLitresText = $"{r.MainBody!.VolumeLitres:F2} L";
        }
        else
        {
            SecondaryDimensionsText = r.MainBody is { } m2
                ? $"Main body: {m2.LengthMm:F0} × {m2.WidthMm:F0} × {m2.HeightMm:F0} mm"
                : $"{r.LengthCm:F1} × {r.WidthCm:F1} × {r.HeightCm:F1} cm";
            VolumeLitresText = $"{r.BoundingBoxVolumeLitres:F2} L";
        }
    }

    private void OnActiveFrameReceived(object? sender, CapturedFrameSet frame)
    {
        if (!_liveGate.TryEnter())
            return;
        var shown = WithPlacementGuide(frame, BackgroundPreview.Subtract(_backgroundService, frame, dimColor: true));

        double minM = _settingsService.Current.IdealMinRangeMeters;
        double maxM = _settingsService.Current.ExtendedMaxRangeMeters;

        Application.Current?.Dispatcher.BeginInvoke(DispatcherPriority.Background, () =>
        {
            try
            {
                FrameToBitmapConverter.UpdateColorBitmap(ref _colorBitmap, shown);
                FrameToBitmapConverter.UpdateDepthBitmap(ref _depthBitmap, ref _depthScratch, shown, minM, maxM);
                LiveColorImage = _colorBitmap;
                LiveDepthImage = _depthBitmap;
                IsSimulated = frame.SourceKind == CameraSourceKind.Simulated;
                LiveDepthQualityStatus = frame.Quality.Status;
                LiveDepthQualityText = $"{frame.Quality.ValidPercentage:F1}% valid • Center {frame.Quality.CenterDistanceMeters * 100:F1} cm";
            }
            finally
            {
                _liveGate.Complete();
            }
        });
    }

    // ------------------------------------------------------------------ snapshot / point cloud writers

    private static void SaveRgbSnapshotJpeg(CapturedFrameSet frame, string path)
    {
        var bmp = BitmapSource.Create(
            frame.ColorWidth,
            frame.ColorHeight,
            96, 96,
            System.Windows.Media.PixelFormats.Bgr24,
            null,
            frame.ColorData,
            frame.ColorStride);
        var encoder = new JpegBitmapEncoder { QualityLevel = 88 };
        encoder.Frames.Add(BitmapFrame.Create(bmp));
        using var fs = File.Create(path);
        encoder.Save(fs);
    }

    private static void SaveDepthSnapshotPng(CapturedFrameSet frame, string path, double minMeters, double maxMeters)
    {
        int w = frame.DepthWidth, h = frame.DepthHeight;
        int stride = w * 3;
        var pixels = new byte[stride * h];
        double range = Math.Max(0.05, maxMeters - minMeters);

        for (int i = 0; i < w * h; i++)
        {
            ushort raw = i < frame.DepthData.Length ? frame.DepthData[i] : (ushort)0;
            byte v;
            if (raw == 0)
            {
                v = 0;
            }
            else
            {
                double z = raw * frame.DepthScaleMeters;
                double t = Math.Clamp((z - minMeters) / range, 0.0, 1.0);
                v = (byte)Math.Clamp(255.0 * (1.0 - t), 20.0, 255.0);
            }
            pixels[(i * 3) + 0] = v;
            pixels[(i * 3) + 1] = v;
            pixels[(i * 3) + 2] = v;
        }

        var bmp = BitmapSource.Create(w, h, 96, 96, System.Windows.Media.PixelFormats.Bgr24, null, pixels, stride);
        var encoder = new PngBitmapEncoder();
        encoder.Frames.Add(BitmapFrame.Create(bmp));
        using var fs = File.Create(path);
        encoder.Save(fs);
    }

    /// <summary>Writes all captured frames as a single binary little-endian PLY point cloud (meters, camera frame, RGB).</summary>
    private void SaveMergedCloudPly(List<CapturedFrameSet> frames, string path)
    {
        var pcOpts = CaptureMeasurementService.MeasurementCloudOptions(_settingsService.Current);

        var clouds = frames.Select(f => _pointCloudGenerator.Generate(f, pcOpts)).ToList();
        int total = clouds.Sum(c => c.PointCount);

        using var fs = File.Create(path);
        using var writer = new BinaryWriter(fs, Encoding.ASCII, leaveOpen: false);
        string header =
            "ply\n" +
            "format binary_little_endian 1.0\n" +
            "comment 3D Dimensioning Studio merged capture (camera frame, meters, RGB)\n" +
            $"element vertex {total}\n" +
            "property float x\nproperty float y\nproperty float z\n" +
            "property uchar red\nproperty uchar green\nproperty uchar blue\n" +
            "end_header\n";
        writer.Write(Encoding.ASCII.GetBytes(header));

        foreach (var cloud in clouds)
        {
            bool hasColors = cloud.ColorsRgb.Length >= cloud.Points.Length * 3;
            for (int i = 0; i < cloud.Points.Length; i++)
            {
                var p = cloud.Points[i];
                writer.Write(p.X);
                writer.Write(p.Y);
                writer.Write(p.Z);
                if (hasColors)
                {
                    writer.Write(cloud.ColorsRgb[(i * 3) + 0]);
                    writer.Write(cloud.ColorsRgb[(i * 3) + 1]);
                    writer.Write(cloud.ColorsRgb[(i * 3) + 2]);
                }
                else
                {
                    writer.Write((byte)180);
                    writer.Write((byte)195);
                    writer.Write((byte)210);
                }
            }
        }
    }

    private static void WritePly(string path, Vector3[] points, byte[] colorsRgb, string comment)
    {
        bool hasColors = colorsRgb.Length >= points.Length * 3;
        using var fs = File.Create(path);
        using var writer = new BinaryWriter(fs, Encoding.ASCII, leaveOpen: false);
        string header =
            "ply\n" +
            "format binary_little_endian 1.0\n" +
            $"comment {comment}\n" +
            $"element vertex {points.Length}\n" +
            "property float x\nproperty float y\nproperty float z\n" +
            "property uchar red\nproperty uchar green\nproperty uchar blue\n" +
            "end_header\n";
        writer.Write(Encoding.ASCII.GetBytes(header));
        for (int i = 0; i < points.Length; i++)
        {
            writer.Write(points[i].X);
            writer.Write(points[i].Y);
            writer.Write(points[i].Z);
            writer.Write(hasColors ? colorsRgb[(i * 3) + 0] : (byte)180);
            writer.Write(hasColors ? colorsRgb[(i * 3) + 1] : (byte)195);
            writer.Write(hasColors ? colorsRgb[(i * 3) + 2] : (byte)210);
        }
    }

    private void NotifyCommandStates()
    {
        foreach (var c in ResultCards) (c.ShowCommand as RelayCommand)?.NotifyCanExecuteChanged();
        MeasureCommand.NotifyCanExecuteChanged();
        ApplyCorrectionCommand.NotifyCanExecuteChanged();
        SaveMeasurementCommand.NotifyCanExecuteChanged();
        ClearMeasurementCommand.NotifyCanExecuteChanged();
        ExportResultCommand.NotifyCanExecuteChanged();
        MeasureAllCommand.NotifyCanExecuteChanged();
        CheckCalibrationCommand.NotifyCanExecuteChanged();
    }

    private static void RunOnUi(Action action)
    {
        var disp = Application.Current?.Dispatcher;
        if (disp is null || disp.CheckAccess()) action();
        else disp.BeginInvoke(action);
    }
}
