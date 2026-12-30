using System.Collections.ObjectModel;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Threading;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using DimensioningStudio.Measurement.DepthAnything;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Measurement.Logging;
using DimensioningStudio.Vision.Aruco;

namespace DimensioningStudio.App.ViewModels;

/// <summary>One row of the method comparison table.</summary>
public sealed record ComparisonRow(string Method, string Length, string Width, string Height, string Volume, string Status, bool IsFinal);

/// <summary>Anchor choice shown in the Depth Anything section.</summary>
public sealed record AnchorOption(DepthAnchorMode Mode, string Label)
{
    public override string ToString() => Label;
}

/// <summary>Section 2 — Depth Anything V3 only (both cameras).</summary>
public sealed class DepthAnythingSectionViewModel(
    ICameraManager cameras, IActiveCalibrationService calibration, IActiveMeasurementService activeMeasurement,
    ISettingsService settings, DepthAnythingMeasurementService service, Action<string> navigate, IMeasurementRegionService? region = null,
    IBackgroundService? backgroundService = null, BackgroundSubtractionViewModel? background = null, IMeasurementLogService? measurementLog = null)
    : DepthAnythingSectionViewModelBase(cameras, calibration, activeMeasurement, settings, service, navigate, collaborative: false, region, backgroundService, background, measurementLog);

/// <summary>Section 3 — Depth Anything V3 + RealSense collaborative measurement.</summary>
public sealed class CollaborativeSectionViewModel(
    ICameraManager cameras, IActiveCalibrationService calibration, IActiveMeasurementService activeMeasurement,
    ISettingsService settings, DepthAnythingMeasurementService service, Action<string> navigate, IMeasurementRegionService? region = null,
    IBackgroundService? backgroundService = null, BackgroundSubtractionViewModel? background = null, IMeasurementLogService? measurementLog = null)
    : DepthAnythingSectionViewModelBase(cameras, calibration, activeMeasurement, settings, service, navigate, collaborative: true, region, backgroundService, background, measurementLog);

public abstract partial class DepthAnythingSectionViewModelBase : ObservableObject, IPageLifecycle
{
    private readonly ICameraManager _cameras;
    private readonly IActiveCalibrationService _calibration;
    private readonly IActiveMeasurementService _activeMeasurement;
    private readonly ISettingsService _settings;
    private readonly DepthAnythingMeasurementService _service;
    private readonly Action<string> _navigate;
    private readonly IMeasurementRegionService? _regionService;
    private readonly IBackgroundService? _backgroundService;
    private readonly IMeasurementLogService? _log;
    private readonly SemaphoreSlim _lock = new(1, 1);
    private readonly LiveFrameGate _gateA = new(90), _gateB = new(90);
    private WriteableBitmap? _bmpA, _bmpB;
    private string? _serialA, _serialB;
    private List<DualCameraCapture> _lastCaptures = [];
    private MeasurementResult? _lastResult;
    private LabeledPointCloud? _lastDisplay;
    private (double L, double W, double H, double Box, double Env, double Occ, MainBodyDimensions? MainBody)? _shown;

    protected DepthAnythingSectionViewModelBase(
        ICameraManager cameras,
        IActiveCalibrationService calibration,
        IActiveMeasurementService activeMeasurement,
        ISettingsService settings,
        DepthAnythingMeasurementService service,
        Action<string> navigate,
        bool collaborative,
        IMeasurementRegionService? regionService = null,
        IBackgroundService? backgroundService = null,
        BackgroundSubtractionViewModel? background = null,
        IMeasurementLogService? measurementLog = null)
    {
        _log = measurementLog;
        _regionService = regionService;
        _backgroundService = backgroundService;
        Background = background;
        _cameras = cameras;
        _calibration = calibration;
        _activeMeasurement = activeMeasurement;
        _settings = settings;
        _service = service;
        _navigate = navigate;
        IsCollaborative = collaborative;
        _selectedAnchor = AnchorModes[0];
        _selectedUnit = settings.Current.PreferredUnit;

        _cameras.FrameReceived += OnFrame;
        _cameras.DevicesChanged += (_, _) => RunOnUi(RefreshCameras);
        _cameras.ActiveCameraChanged += (_, _) => RunOnUi(RefreshCameras);
        _calibration.ProfilesChanged += (_, _) => RunOnUi(RefreshCameras);
        _settings.SettingsChanged += (_, s) => RunOnUi(() => { _service.Configure(s.DepthAnythingModelPath); RefreshModel(); });
        RefreshModel();
        RefreshCameras();
        _statusMessage = IntroText;
    }

    public bool IsCollaborative { get; }

    /// <summary>Image subtraction controls (the same empty scene as Measurement Studio and the 3D Viewer).</summary>
    public BackgroundSubtractionViewModel? Background { get; }
    public bool IsDepthAnythingOnly => !IsCollaborative;
    public string SectionTag => IsCollaborative ? "SECTION 3" : "SECTION 2";
    public string Title => IsCollaborative ? "Depth Anything V3 + RealSense" : "Depth Anything V3";

    public string Subtitle => IsCollaborative
        ? "Collaborative: RealSense supplies the metric depth, Depth Anything V3 supplies the edges and fills the holes — per pixel, then per dimension. Image subtraction removes the empty scene."
        : "Monocular Depth Anything V3 depth from each camera's colour image, scaled to metres and fused across both cameras in the ArUco world frame. Image subtraction removes the empty scene.";

    public string DepthImageTitle => IsCollaborative
        ? "FUSION SOURCE MAP  •  blue RealSense  •  orange edge re-cut by DA V3  •  green hole filled by DA V3  •  magenta DA V3 edges"
        : "DEPTH ANYTHING V3 DEPTH (METRIC)  •  red near → blue far  •  dark grey = empty scene (image subtraction)";

    private string IntroText => IsCollaborative
        ? "For cleanest results: clear the area and click Capture Empty Scene first. Then place the object where both cameras see it and click MEASURE. RealSense-only, Depth Anything V3-only and the fused result are computed from the same capture."
        : "For cleanest results: clear the area and click Capture Empty Scene first. Then place the object where both cameras see it and click MEASURE. Choose how Depth Anything V3 gets its metric scale below.";

    public ObservableCollection<string> ObjectCategories { get; } =
        ["Box / Package", "Suitcase / Luggage", "Trolley Bag", "Backpack", "Handbag", "Duffel Bag", "Trolley / Cart", "Irregular Object"];

    public ObservableCollection<MeasurementMode> MeasurementModes { get; } = [MeasurementMode.ExternalDimensions, MeasurementMode.MainBodyDimensions];
    public ObservableCollection<DimensionUnit> Units { get; } = [DimensionUnit.Millimeters, DimensionUnit.Centimeters, DimensionUnit.Inches];

    public ObservableCollection<AnchorOption> AnchorModes { get; } =
    [
        new(DepthAnchorMode.Auto, "Auto (floor geometry, else RealSense)"),
        new(DepthAnchorMode.FloorGeometry, "Floor geometry only (no RealSense depth)"),
        new(DepthAnchorMode.RealSense, "RealSense depth anchors")
    ];

    public ObservableCollection<ComparisonRow> Comparison { get; } = [];
    public ObservableCollection<string> CameraReports { get; } = [];
    public ObservableCollection<string> Findings { get; } = [];
    public ObservableCollection<string> Warnings { get; } = [];

    [ObservableProperty] private string _selectedCategory = "Box / Package";
    [ObservableProperty] private MeasurementMode _selectedMode = MeasurementMode.ExternalDimensions;
    [ObservableProperty] private DimensionUnit _selectedUnit;
    [ObservableProperty] private AnchorOption _selectedAnchor;
    [ObservableProperty] private int _captureFrameCount = 8;

    [ObservableProperty] [NotifyCanExecuteChangedFor(nameof(MeasureCommand), nameof(ReprocessCommand))] private bool _isBusy;
    [ObservableProperty] [NotifyCanExecuteChangedFor(nameof(MeasureCommand))] private bool _isReady;
    [ObservableProperty] [NotifyCanExecuteChangedFor(nameof(MeasureCommand))] private bool _isModelAvailable;
    [ObservableProperty] [NotifyCanExecuteChangedFor(nameof(ReprocessCommand), nameof(Open3DCommand))] private bool _hasResult;
    [ObservableProperty] private bool _isResultValid;
    [ObservableProperty] private string _state = "IDLE";
    [ObservableProperty] private string _statusMessage;
    [ObservableProperty] private string _modelStatusText = string.Empty;
    [ObservableProperty] private string _cameraSetText = string.Empty;

    [ObservableProperty] private WriteableBitmap? _liveImageA;
    [ObservableProperty] private WriteableBitmap? _liveImageB;
    [ObservableProperty] private string _labelA = "—";
    [ObservableProperty] private string _labelB = "—";
    [ObservableProperty] private WriteableBitmap? _resultOverlayImage;
    [ObservableProperty] private WriteableBitmap? _depthImage;

    [ObservableProperty] private string _lengthText = "—";
    [ObservableProperty] private string _widthText = "—";
    [ObservableProperty] private string _heightText = "—";
    [ObservableProperty] private string _lengthSource = string.Empty;
    [ObservableProperty] private string _widthSource = string.Empty;
    [ObservableProperty] private string _heightSource = string.Empty;
    [ObservableProperty] private string _unitSuffix = "mm";
    [ObservableProperty] private string _boxVolumeText = "—";
    [ObservableProperty] private string _envelopeVolumeText = "—";
    [ObservableProperty] private string _occupiedVolumeText = "—";
    [ObservableProperty] private string _mainBodyText = "—";
    [ObservableProperty] private bool _hasMainBody;
    [ObservableProperty] private string _resultHeadline = "No measurement yet.";

    // ------------------------------------------------------------------ lifecycle / live view

    public void OnNavigatedTo()
    {
        _gateA.SetActive(true);
        _gateB.SetActive(true);
        _service.Configure(_settings.Current.DepthAnythingModelPath);
        RefreshModel();
        RefreshCameras();
    }

    public void OnNavigatedFrom()
    {
        _gateA.SetActive(false);
        _gateB.SetActive(false);
    }

    private void OnFrame(object? sender, CapturedFrameSet frame)
    {
        bool a = string.Equals(frame.SerialNumber, _serialA, StringComparison.OrdinalIgnoreCase);
        bool b = !a && string.Equals(frame.SerialNumber, _serialB, StringComparison.OrdinalIgnoreCase);
        if (!a && !b) return;
        var gate = a ? _gateA : _gateB;
        if (!gate.TryEnter()) return;
        Application.Current?.Dispatcher.BeginInvoke(DispatcherPriority.Background, () =>
        {
            try
            {
                // Image subtraction preview: the empty scene is dimmed so only what is new stands out.
                var shown = BackgroundPreview.Subtract(_backgroundService, frame, dimColor: true);
                if (a) { FrameToBitmapConverter.UpdateColorBitmap(ref _bmpA, shown); LiveImageA = _bmpA; }
                else { FrameToBitmapConverter.UpdateColorBitmap(ref _bmpB, shown); LiveImageB = _bmpB; }
            }
            finally { gate.Complete(); }
        });
    }

    private void RefreshModel()
    {
        ModelStatusText = _service.IsAvailable ? _service.StatusText : "MEASURE is disabled: " + _service.StatusText;
        IsModelAvailable = _service.IsAvailable;
    }

    /// <summary>Connected cameras with a world (ArUco) calibration, primary (active) camera first.</summary>
    private List<(string Serial, string Label, CalibrationProfile Profile)> CameraSet()
    {
        var s = _settings.Current;
        var active = _cameras.ActiveCamera?.Info.SerialNumber;
        return _cameras.ConnectedDevices.Keys
            .Select(k => (Serial: k, Label: s.CameraLabelOf(k), Profile: _calibration.GetProfile(k)))
            .Where(c => DualCameraMeasurementService.HasWorldCalibration(c.Profile))
            .OrderBy(c => string.Equals(c.Serial, active, StringComparison.OrdinalIgnoreCase) ? 0 : 1)
            .ThenBy(c => Math.Max(0, s.CameraIndexOf(c.Serial)))
            .Select(c => (c.Serial, c.Label, c.Profile!))
            .ToList();
    }

    private void RefreshCameras()
    {
        var set = CameraSet();
        var connected = _cameras.ConnectedDevices.Keys.ToList();
        _serialA = set.Count > 0 ? set[0].Serial : connected.FirstOrDefault();
        _serialB = set.Count > 1 ? set[1].Serial : connected.FirstOrDefault(k => !string.Equals(k, _serialA, StringComparison.OrdinalIgnoreCase));
        LabelA = _serialA is null ? "—" : _settings.Current.CameraLabelOf(_serialA);
        LabelB = _serialB is null ? "—" : _settings.Current.CameraLabelOf(_serialB);
        if (_serialA is null) LiveImageA = null;
        if (_serialB is null) LiveImageB = null;

        IsReady = set.Count >= 1;
        CameraSetText = set.Count switch
        {
            0 when connected.Count == 0 => "No camera connected. Turn the cameras on in Camera Management.",
            0 => "MEASURE is disabled: no connected camera has an ArUco world calibration (none saved for these cameras). Run Master Calibration with the board visible to every camera and save it — it is reloaded automatically next time.",
            1 when connected.Count == 1 => $"Only {set[0].Label} is connected — results use one camera. Plug in / switch on the second camera in Camera Management to use both.",
            1 => $"Only {set[0].Label} is world-calibrated — results use one camera. Calibrate the second camera on the same board to use both.",
            _ => $"Using {string.Join(" + ", set.Select(c => c.Label))} (world-calibrated on the same ArUco board)."
        };
    }

    // ------------------------------------------------------------------ commands

    private bool CanMeasure() => !IsBusy && IsReady && IsModelAvailable;

    [RelayCommand(CanExecute = nameof(CanMeasure))]
    private async Task MeasureAsync()
    {
        if (!await _lock.WaitAsync(0)) return;
        try
        {
            IsBusy = true;
            var set = CameraSet();
            if (set.Count == 0) { StatusMessage = CameraSetText; return; }
            int n = Math.Clamp(CaptureFrameCount, 1, 15);
            State = "CAPTURING";
            StatusMessage = $"Capturing {n} frame(s) from {string.Join(" and ", set.Select(s => s.Label))}… keep the object still.";
            var bursts = await Task.WhenAll(set.Select(c => FrameCapture.CaptureFromCameraAsync(_cameras, c.Serial, n, skipFrames: 4, TimeSpan.FromSeconds(10))));
            var captures = new List<DualCameraCapture>();
            var silent = new List<string>();
            for (int i = 0; i < set.Count; i++)
            {
                if (bursts[i].Count == 0) silent.Add(set[i].Label);
                else captures.Add(new DualCameraCapture(set[i].Serial, set[i].Label, bursts[i], set[i].Profile));
            }
            if (silent.Count > 0)
            {
                State = "FAILED";
                StatusMessage = $"Timed out waiting for frames from {string.Join(", ", silent)}. Check the USB connection in Camera Management.";
                return;
            }
            _lastCaptures = captures;
            await ProcessAsync(captures);
        }
        catch (Exception ex)
        {
            State = "FAILED";
            StatusMessage = $"Measurement failed: {ex.Message}";
        }
        finally
        {
            IsBusy = false;
            _lock.Release();
        }
    }

    private bool CanReprocess() => !IsBusy && _lastCaptures.Count > 0;

    /// <summary>Re-runs the method on the last capture (after changing category, mode or anchor).</summary>
    [RelayCommand(CanExecute = nameof(CanReprocess))]
    private async Task ReprocessAsync()
    {
        if (!await _lock.WaitAsync(0)) return;
        try
        {
            IsBusy = true;
            await ProcessAsync(_lastCaptures);
        }
        catch (Exception ex)
        {
            State = "FAILED";
            StatusMessage = $"Processing failed: {ex.Message}";
        }
        finally
        {
            IsBusy = false;
            _lock.Release();
        }
    }

    [RelayCommand(CanExecute = nameof(HasResult))]
    private void Open3D()
    {
        if (_lastResult is null) return;
        _activeMeasurement.SetActiveResult(_lastResult, _lastDisplay);
        _navigate("Viewer3D");
    }

    // ------------------------------------------------------------------ processing

    private async Task ProcessAsync(List<DualCameraCapture> captures)
    {
        State = "PROCESSING";
        string category = SelectedCategory;
        var mode = SelectedMode;
        var anchor = SelectedAnchor.Mode;
        var settings = _settings.Current;
        // Same operator crop box as Measurement Studio's dual-camera method (edited in the 3D Viewer).
        var region = _regionService?.Region is { Enabled: true } rg ? rg : null;
        // Image subtraction: the same empty scene Measurement Studio uses (captured on any page that shows the card).
        Func<string, BackgroundModel?>? backgroundFor = _backgroundService is { Enabled: true } bs ? bs.ActiveFor : null;
        StatusMessage = IsCollaborative
            ? $"Running Depth Anything V3 on {captures.Count} camera(s), fusing it with RealSense per pixel, then measuring RealSense-only, Depth Anything V3-only and fused…"
            : $"Running Depth Anything V3 on {captures.Count} camera(s), scaling to metres and fusing the cameras…";

        // Measurement log context: object type, mode, every camera's ArUco calibration, capture settings.
        var logCtx = new MeasurementLogContext(
            IsCollaborative ? "DA V3 + RealSense Fusion" : "Depth Anything V3", category, mode,
            captures.Select(c => (c.SerialNumber, c.Label, (CalibrationProfile?)c.Calibration)).ToList(),
            captures[0].Frames.Count, backgroundFor is not null, region,
            DepthAnchorMode: IsCollaborative ? "RealSense depth (pixel fusion)" : SelectedAnchor.Label,
            DepthAnythingModel: _service.ResolvedModelPath is { } mp ? System.IO.Path.GetFileName(mp) : null);

        if (IsCollaborative)
        {
            var o = await Task.Run(() => _service.MeasureCollaborative(captures, category, mode, settings, region, backgroundFor: backgroundFor));
            ShowCollaborative(o);
            _log?.Log(() => MeasurementLogBuilder.FromCombined(logCtx, o));
        }
        else
        {
            var (o, reference) = await Task.Run(() =>
            {
                var da = _service.MeasureDepthAnything(captures, category, mode, settings, anchor, region, backgroundFor);
                FusedMeasurementOutcome? rs = null;
                try { rs = DualCameraMeasurementService.Measure(captures, category, mode, null, settings, out _, region, backgroundFor); } catch { /* reference only */ }
                return (da, rs);
            });
            ShowDepthAnything(o, reference);
            _log?.Log(() => MeasurementLogBuilder.FromDepthAnything(logCtx, o, reference));
        }
    }

    private void ShowDepthAnything(DepthAnythingMeasurementOutcome o, FusedMeasurementOutcome? reference)
    {
        var r = o.Measurement.Result;
        var f = o.Measurement.Summary;
        _lastResult = r;
        _lastDisplay = o.Measurement.Display;
        _activeMeasurement.SetActiveResult(r, o.Measurement.Display);
        ResultOverlayImage = ToBitmap(o.Overlay);
        DepthImage = ToBitmap(o.DepthImage);

        _shown = (r.LengthMm, r.WidthMm, r.HeightMm, f?.BoxVolumeLitres ?? r.BoundingBoxVolumeLitres, f?.EnvelopeVolumeLitres ?? double.NaN, f?.OccupiedVolumeLitres ?? double.NaN, r.MainBody);
        LengthSource = WidthSource = HeightSource = "Depth Anything V3";
        IsResultValid = r.IsValid;

        CameraReports.Clear();
        foreach (var c in o.Cameras)
        {
            var a = c.Alignment;
            CameraReports.Add(a.Ok
                ? $"{c.Label}: {c.InferenceMs / 1000:F1} s at {c.InputWidth}×{c.InputHeight} • {a.Description} • fit error {a.MedianAbsErrorMm:F1} mm ({a.MedianRelErrorPct:F1}%), {a.InlierPercentage:F0}% inliers"
                : $"{c.Label}: not used — {a.Failure}");
        }

        _rows.Clear();
        _rows.Add(Row("Depth Anything V3", r, f, isFinal: true));
        _rows.Add(reference is not null ? Row("RealSense (reference)", reference.Result, reference.Summary, isFinal: false) : Missing("RealSense (reference)"));

        Findings.Clear();
        if (reference is { Result.IsValid: true } rf && r.IsValid)
            Findings.Add($"Depth Anything − RealSense: L {r.LengthMm - rf.Result.LengthMm:+0;-0;0} mm, W {r.WidthMm - rf.Result.WidthMm:+0;-0;0} mm, H {r.HeightMm - rf.Result.HeightMm:+0;-0;0} mm.");
        ApplyWarnings(r);
        HasResult = true;
        RefreshFormatted();
        State = r.IsValid ? "MEASURED" : "CHECK RESULT";
        StatusMessage = $"Depth Anything V3 measurement: {r.LengthMm:F0} × {r.WidthMm:F0} × {r.HeightMm:F0} mm" +
                        (f is not null ? $", box {f.BoxVolumeLitres:F1} L, occupied {f.OccupiedVolumeLitres:F1} L." : ".") +
                        SubtractionNote(f);
    }

    private void ShowCollaborative(CollaborativeMeasurementOutcome o)
    {
        var fr = o.Fused.Result;
        var f = o.Fused.Summary;
        _lastResult = fr;
        _lastDisplay = o.Fused.Display;
        _activeMeasurement.SetActiveResult(fr, o.Fused.Display);
        ResultOverlayImage = ToBitmap(o.Overlay);
        DepthImage = ToBitmap(o.SourceMap);

        var L = o.Final[0]; var W = o.Final[1]; var H = o.Final[2];
        _shown = (L.ValueMm, W.ValueMm, H.ValueMm, o.FinalBoxVolumeLitres, f?.EnvelopeVolumeLitres ?? double.NaN, f?.OccupiedVolumeLitres ?? double.NaN, fr.MainBody);
        LengthSource = $"{L.Source} — {L.Reason}";
        WidthSource = $"{W.Source} — {W.Reason}";
        HeightSource = $"{H.Source} — {H.Reason}";
        IsResultValid = o.FinalIsValid;

        CameraReports.Clear();
        foreach (var c in o.Cameras)
        {
            CameraReports.Add(c.Fusion is { } s
                ? $"{c.Label}: Depth Anything {c.InferenceMs / 1000:F1} s • {s.AgreementPercentage:F0}% RealSense pixels confirmed • {s.EdgePixelsReplaced:N0} edge pixels re-cut • {s.HolesFilled:N0} holes filled • {s.DepthAnythingEdgePixels:N0} DA edge pixels"
                : $"{c.Label}: RealSense only — {c.Alignment.Failure}");
        }

        _rows.Clear();
        _rows.Add(o.RealSenseOnly is { } rs ? Row("RealSense only", rs.Result, rs.Summary, false) : Missing("RealSense only"));
        _rows.Add(o.DepthAnythingOnly is { } da ? Row("Depth Anything V3 only", da.Result, da.Summary, false) : Missing("Depth Anything V3 only"));
        _rows.Add(Row("Pixel fusion", fr, f, false));
        _rows.Add(new RawRow("FINAL (best of each)", L.ValueMm, W.ValueMm, H.ValueMm, o.FinalBoxVolumeLitres, o.FinalIsValid ? "valid" : "check", true));

        Findings.Clear();
        foreach (var s in o.Findings) Findings.Add(s);
        ApplyWarnings(fr);
        HasResult = true;
        RefreshFormatted();
        State = o.FinalIsValid ? "MEASURED" : "CHECK RESULT";
        StatusMessage = $"Collaborative result: {L.ValueMm:F0} × {W.ValueMm:F0} × {H.ValueMm:F0} mm, box {o.FinalBoxVolumeLitres:F1} L" +
                        (f is not null ? $", occupied {f.OccupiedVolumeLitres:F1} L." : ".") +
                        SubtractionNote(f);
    }

    private static string SubtractionNote(FusedVolumeSummary? f) =>
        f is { BackgroundApplied: true } ? $" Image subtraction applied ({f.BackgroundPointsRemoved:N0} empty-scene points ignored)." : string.Empty;

    private void ApplyWarnings(MeasurementResult r)
    {
        Warnings.Clear();
        foreach (var w in r.Quality?.Warnings ?? []) Warnings.Add(w);
        if (!r.IsValid && Warnings.Count == 0) Warnings.Add(r.ValidationNotes ?? "Measurement is not valid.");
    }

    private static RawRow Row(string method, MeasurementResult r, FusedVolumeSummary? f, bool isFinal) =>
        new(method, r.LengthMm, r.WidthMm, r.HeightMm, f?.BoxVolumeLitres ?? r.BoundingBoxVolumeLitres, r.IsValid ? "valid" : "check", isFinal);

    private static RawRow Missing(string method) => new(method, null, null, null, 0, "failed", false);

    partial void OnSelectedUnitChanged(DimensionUnit value) => RefreshFormatted();

    private void RefreshFormatted()
    {
        UnitSuffix = SelectedUnit switch { DimensionUnit.Centimeters => "cm", DimensionUnit.Inches => "in", _ => "mm" };
        if (_shown is not { } s)
        {
            LengthText = WidthText = HeightText = BoxVolumeText = EnvelopeVolumeText = OccupiedVolumeText = MainBodyText = "—";
            HasMainBody = false;
            return;
        }
        LengthText = Fmt(s.L);
        WidthText = Fmt(s.W);
        HeightText = Fmt(s.H);
        BoxVolumeText = $"{s.Box:F2} L";
        EnvelopeVolumeText = double.IsNaN(s.Env) ? "—" : $"{s.Env:F2} L";
        OccupiedVolumeText = double.IsNaN(s.Occ) ? "—" : $"{s.Occ:F2} L";
        HasMainBody = s.MainBody is not null;
        MainBodyText = s.MainBody is { } mb ? $"{Fmt(mb.LengthMm)} × {Fmt(mb.WidthMm)} × {Fmt(mb.HeightMm)} {UnitSuffix}" : "—";
        ResultHeadline = $"{LengthText} × {WidthText} × {HeightText} {UnitSuffix}";

        Comparison.Clear();
        foreach (var row in _rows)
        {
            Comparison.Add(row.L is null
                ? new ComparisonRow(row.Method, "—", "—", "—", "—", row.Status, row.IsFinal)
                : new ComparisonRow(row.Method, Fmt(row.L.Value), Fmt(row.W!.Value), Fmt(row.H!.Value), $"{row.VolumeL:F2} L", row.Status, row.IsFinal));
        }
    }

    /// <summary>Comparison rows in millimetres; <see cref="Comparison"/> is rebuilt from them in the selected unit.</summary>
    private sealed record RawRow(string Method, double? L, double? W, double? H, double VolumeL, string Status, bool IsFinal);
    private readonly List<RawRow> _rows = [];

    private string Fmt(double mm) => SelectedUnit switch
    {
        DimensionUnit.Centimeters => (mm / 10).ToString("F1"),
        DimensionUnit.Inches => (mm / 25.4).ToString("F2"),
        _ => mm.ToString("F0")
    };

    private static WriteableBitmap ToBitmap(BgraImage image)
    {
        var bmp = new WriteableBitmap(image.Width, image.Height, 96, 96, PixelFormats.Bgra32, null);
        bmp.WritePixels(new Int32Rect(0, 0, image.Width, image.Height), image.Pixels, image.Width * 4, 0);
        bmp.Freeze();
        return bmp;
    }

    private static void RunOnUi(Action a)
    {
        var d = Application.Current?.Dispatcher;
        if (d is null || d.CheckAccess()) a();
        else d.BeginInvoke(a);
    }
}
