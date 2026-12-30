using System.Collections.ObjectModel;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Windows;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Logging;
using DimensioningStudio.Reporting;
using Microsoft.Win32;

namespace DimensioningStudio.App.ViewModels;

/// <summary>One line of the log list.</summary>
public sealed class LogEntryRow
{
    private readonly Func<double, string> _fmt;

    public LogEntryRow(MeasurementLogEntry entry, Func<double, string> fmt, string unit)
    {
        Entry = entry;
        _fmt = fmt;
        Unit = unit;
    }

    public MeasurementLogEntry Entry { get; }
    public string Unit { get; }
    public string IdShort => Entry.Id.ToString("N")[..8].ToUpperInvariant();
    public string TimeText => Entry.TimestampUtc.ToLocalTime().ToString("yyyy-MM-dd HH:mm:ss", CultureInfo.InvariantCulture);
    public string Page => Entry.SourcePage;
    public string Category => Entry.ObjectCategory;
    public string Mode => Entry.MeasurementMode;
    public string PrimaryText => Entry.Primary is { Succeeded: true } p ? $"{_fmt(p.LengthMm)} × {_fmt(p.WidthMm)} × {_fmt(p.HeightMm)} {Unit}" : "—";
    public string PrimaryMethod => Entry.Primary?.MethodName ?? string.Empty;
    public bool IsValid => Entry.Primary is { Succeeded: true, IsValid: true };
    public string StatusText => Entry.Primary is not { Succeeded: true } ? "FAILED" : Entry.Primary.IsValid ? "VALID" : "CHECK";
    public string MethodsText => string.Join("  •  ", Entry.Methods.Where(m => m.Method != LoggedMethod.CombinedFinal).Select(m =>
        m.Succeeded ? $"{Short(m.Method)} {_fmt(m.LengthMm)}×{_fmt(m.WidthMm)}×{_fmt(m.HeightMm)}" : $"{Short(m.Method)} —"));
    public bool HasKnown => Entry.Known is not null;
    public string BadgesText => string.Join("  ", new[]
    {
        Entry.ImageSubtractionEnabled ? "SUBTRACTION" : null,
        Entry.Known is not null ? "KNOWN SIZE" : null,
        Entry.Methods.Any(m => m.PointCloudFile is not null) ? "POINT CLOUDS" : null,
        Entry.Tags.Count > 0 ? "#" + string.Join(" #", Entry.Tags) : null
    }.Where(x => x is not null));

    private static string Short(LoggedMethod m) => m switch
    {
        LoggedMethod.RealSense => "RS",
        LoggedMethod.DepthAnythingV3 => "DA V3",
        LoggedMethod.Combined => "Combined",
        LoggedMethod.Silhouette => "Silhouette",
        _ => "Final"
    };
}

/// <summary>A method of the selected entry, formatted in the chosen unit.</summary>
public sealed record LogMethodRow(
    string Method, string Result, string L, string W, string H, string BoxVolume, string Envelope, string Occupied,
    string MainBody, string Error, string Points, string Subtraction, bool IsPrimary);

/// <summary>A label / value line of the selected entry's calibration, camera distances or Depth Anything details.</summary>
public sealed record LogKeyValue(string Key, string Value);

/// <summary>Statistics line of one object type and method.</summary>
public sealed record LogStatisticsLine(string Title, string Detail);

/// <summary>A titled group of label / value lines (one per camera, one per camera pair, …).</summary>
public sealed record LogKeyValueGroup(string Title, IReadOnlyList<LogKeyValue> Items);

/// <summary>
/// Measurement Log page: every logged measurement of every page with filters, details (all methods, external and
/// main-body dimensions, ArUco calibration in mm / cm / px, camera distances, Depth Anything V3 diagnostics,
/// point clouds), operator annotations (note, tags, known dimensions → accuracy), statistics and Excel / CSV export.
/// </summary>
public sealed partial class MeasurementLogViewModel : ObservableObject, IPageLifecycle
{
    private const string All = "All";
    private readonly IMeasurementLogService _log;
    private List<MeasurementLogEntry> _filtered = [];

    public MeasurementLogViewModel(IMeasurementLogService log)
    {
        _log = log;
        _log.EntryLogged += (_, _) => RunOnUi(Refresh);
        _log.StateChanged += (_, _) => RunOnUi(SyncSwitches);
        SyncSwitches();
    }

    public ObservableCollection<LogEntryRow> Entries { get; } = [];
    public ObservableCollection<LogMethodRow> SelectedMethods { get; } = [];
    public ObservableCollection<LogKeyValueGroup> SelectedCalibration { get; } = [];
    public ObservableCollection<LogKeyValueGroup> SelectedCameraPairs { get; } = [];
    public ObservableCollection<LogKeyValueGroup> SelectedDepthAnything { get; } = [];
    public ObservableCollection<string> SelectedMessages { get; } = [];
    public ObservableCollection<LogStatisticsLine> Statistics { get; } = [];

    public ObservableCollection<string> CategoryFilters { get; } =
        [All, "Box / Package", "Suitcase / Luggage", "Trolley Bag", "Backpack", "Handbag", "Duffel Bag", "Trolley / Cart", "Irregular Object"];
    public ObservableCollection<string> PageFilters { get; } =
        [All, "Measurement Studio (single camera)", "Measurement Studio (dual camera)", "Measurement Studio — Depth Anything V3", "Measurement Studio — Fusion", "Measurement Studio — Silhouette",
         "Depth Anything V3", "DA V3 + RealSense Fusion"];
    public ObservableCollection<string> ModeFilters { get; } = [All, "External", "Main body (internal)"];
    public ObservableCollection<string> ResultFilters { get; } = [All, "Valid", "Check / failed", "With known size"];
    public ObservableCollection<string> PeriodFilters { get; } = [All, "Today", "Last 7 days", "Last 30 days"];
    public ObservableCollection<string> UnitOptions { get; } = ["mm", "cm"];
    public ObservableCollection<string> ExportScopes { get; } = ["Filtered entries", "Selected entry"];

    [ObservableProperty] private string _searchText = string.Empty;
    [ObservableProperty] private string _selectedCategoryFilter = All;
    [ObservableProperty] private string _selectedPageFilter = All;
    [ObservableProperty] private string _selectedModeFilter = All;
    [ObservableProperty] private string _selectedResultFilter = All;
    [ObservableProperty] private string _selectedPeriodFilter = All;
    [ObservableProperty] private string _selectedUnit = "mm";
    [ObservableProperty] private string _selectedExportScope = "Filtered entries";
    [ObservableProperty] private bool _includePointCloudsInExport;

    [ObservableProperty] private bool _isLoggingEnabled;
    [ObservableProperty] private bool _isSavingPointClouds;

    [ObservableProperty] [NotifyCanExecuteChangedFor(nameof(SaveAnnotationsCommand), nameof(DeleteSelectedCommand), nameof(OpenEntryFolderCommand), nameof(ExportPointCloudsCommand))]
    private LogEntryRow? _selectedEntry;

    [ObservableProperty] private bool _hasSelection;
    [ObservableProperty] private string _selectedTitle = "Select a measurement to see every method, the ArUco calibration and the point clouds.";
    [ObservableProperty] private string _selectedSubtitle = string.Empty;
    [ObservableProperty] private string _noteText = string.Empty;
    [ObservableProperty] private string _tagsText = string.Empty;
    [ObservableProperty] private string _knownLengthText = string.Empty;
    [ObservableProperty] private string _knownWidthText = string.Empty;
    [ObservableProperty] private string _knownHeightText = string.Empty;

    [ObservableProperty] private string _statusMessage = string.Empty;
    [ObservableProperty] private string _summaryText = string.Empty;
    [ObservableProperty] private string _folderText = string.Empty;
    [ObservableProperty] private bool _isBusy;

    // ------------------------------------------------------------------ lifecycle

    public void OnNavigatedTo() => Refresh();
    public void OnNavigatedFrom() { }

    partial void OnSearchTextChanged(string value) => Refresh();
    partial void OnSelectedCategoryFilterChanged(string value) => Refresh();
    partial void OnSelectedPageFilterChanged(string value) => Refresh();
    partial void OnSelectedModeFilterChanged(string value) => Refresh();
    partial void OnSelectedResultFilterChanged(string value) => Refresh();
    partial void OnSelectedPeriodFilterChanged(string value) => Refresh();
    partial void OnSelectedUnitChanged(string value) => Refresh();
    partial void OnIsLoggingEnabledChanged(bool value) => _log.SetEnabled(value);
    partial void OnIsSavingPointCloudsChanged(bool value) => _log.SetSavePointClouds(value);
    partial void OnSelectedEntryChanged(LogEntryRow? value) => ShowDetails(value?.Entry);

    private void SyncSwitches()
    {
        IsLoggingEnabled = _log.Enabled;
        IsSavingPointClouds = _log.SavePointClouds;
        FolderText = _log.Store.RootFolder;
        if (_log.LastError is { } err) StatusMessage = err;
    }

    // ------------------------------------------------------------------ list

    private string Fmt(double mm) => double.IsNaN(mm) ? "—"
        : SelectedUnit == "cm" ? (mm / 10.0).ToString("F1", CultureInfo.InvariantCulture)
        : mm.ToString("F0", CultureInfo.InvariantCulture);

    [RelayCommand]
    private void Refresh()
    {
        var keep = SelectedEntry?.Entry.Id;
        IEnumerable<MeasurementLogEntry> q = _log.Store.Entries;
        if (SelectedCategoryFilter != All) q = q.Where(e => e.ObjectCategory == SelectedCategoryFilter);
        if (SelectedPageFilter != All) q = q.Where(e => e.SourcePage == SelectedPageFilter);
        if (SelectedModeFilter != All) q = q.Where(e => e.MeasurementMode == SelectedModeFilter);
        q = SelectedResultFilter switch
        {
            "Valid" => q.Where(e => e.Primary is { Succeeded: true, IsValid: true }),
            "Check / failed" => q.Where(e => e.Primary is not { Succeeded: true, IsValid: true }),
            "With known size" => q.Where(e => e.Known is not null),
            _ => q
        };
        var now = DateTimeOffset.Now;
        q = SelectedPeriodFilter switch
        {
            "Today" => q.Where(e => e.TimestampUtc.ToLocalTime().Date == now.Date),
            "Last 7 days" => q.Where(e => e.TimestampUtc >= now.AddDays(-7)),
            "Last 30 days" => q.Where(e => e.TimestampUtc >= now.AddDays(-30)),
            _ => q
        };
        if (!string.IsNullOrWhiteSpace(SearchText))
        {
            string t = SearchText.Trim();
            q = q.Where(e => e.Id.ToString("N").Contains(t, StringComparison.OrdinalIgnoreCase)
                             || e.ObjectCategory.Contains(t, StringComparison.OrdinalIgnoreCase)
                             || e.SourcePage.Contains(t, StringComparison.OrdinalIgnoreCase)
                             || (e.OperatorNote?.Contains(t, StringComparison.OrdinalIgnoreCase) ?? false)
                             || e.Tags.Any(g => g.Contains(t, StringComparison.OrdinalIgnoreCase))
                             || e.Cameras.Any(c => c.SerialNumber.Contains(t, StringComparison.OrdinalIgnoreCase) || c.Label.Contains(t, StringComparison.OrdinalIgnoreCase)));
        }
        _filtered = q.ToList();

        Entries.Clear();
        foreach (var e in _filtered) Entries.Add(new LogEntryRow(e, Fmt, SelectedUnit));
        SelectedEntry = keep is { } id ? Entries.FirstOrDefault(r => r.Entry.Id == id) : null;
        if (SelectedEntry is null) ShowDetails(null);

        Statistics.Clear();
        foreach (var st in MeasurementLogExporter.Statistics(_filtered))
        {
            string u = SelectedUnit;
            string detail = $"Mean {Fmt(st.MeanLengthMm)} × {Fmt(st.MeanWidthMm)} × {Fmt(st.MeanHeightMm)} {u}" +
                            (st.Count > 1 ? $"  ·  spread ± {Fmt(st.StdLengthMm)} / {Fmt(st.StdWidthMm)} / {Fmt(st.StdHeightMm)} {u}" : string.Empty) +
                            $"  ·  box {st.MeanBoxVolumeLitres:F2} L" +
                            (st.WithKnownCount > 0
                                ? $"  ·  error vs known size {Fmt(st.MaeLengthMm)} / {Fmt(st.MaeWidthMm)} / {Fmt(st.MaeHeightMm)} {u} ({st.MeanAbsPercentError:F1}%, {st.WithKnownCount} with known size)"
                                : string.Empty);
            Statistics.Add(new LogStatisticsLine($"{st.ObjectCategory}  ·  {st.Method}  ·  {st.Count} measurement(s), {st.ValidCount} valid", detail));
        }

        int total = _log.Store.Entries.Count;
        SummaryText = $"{_filtered.Count} of {total} logged measurement(s)  •  " +
                      $"{_filtered.Sum(e => e.Methods.Count(m => m.Method != LoggedMethod.CombinedFinal && m.Succeeded))} method results  •  " +
                      $"{_filtered.Count(e => e.Known is not null)} with known size";
        if (string.IsNullOrEmpty(StatusMessage) || !IsBusy)
            StatusMessage = _log.LastError ?? (_log.Enabled
                ? "Logging is ON: every Measurement Studio measurement (RealSense, Depth Anything V3, Fusion, Silhouette) is recorded here."
                : "Logging is OFF: new measurements are not recorded. Switch it on above.");
    }

    [RelayCommand]
    private void ClearFilters()
    {
        SearchText = string.Empty;
        SelectedCategoryFilter = SelectedPageFilter = SelectedModeFilter = SelectedResultFilter = SelectedPeriodFilter = All;
    }

    [RelayCommand]
    private void ReloadFromDisk()
    {
        _log.Store.Reload();
        Refresh();
        StatusMessage = $"Reloaded {_log.Store.Entries.Count} entries from {_log.Store.RootFolder}.";
    }

    // ------------------------------------------------------------------ details

    private void ShowDetails(MeasurementLogEntry? e)
    {
        SelectedMethods.Clear();
        SelectedCalibration.Clear();
        SelectedCameraPairs.Clear();
        SelectedDepthAnything.Clear();
        SelectedMessages.Clear();
        HasSelection = e is not null;
        if (e is null)
        {
            SelectedTitle = "Select a measurement to see every method, the ArUco calibration and the point clouds.";
            SelectedSubtitle = NoteText = TagsText = KnownLengthText = KnownWidthText = KnownHeightText = string.Empty;
            return;
        }

        string u = SelectedUnit;
        SelectedTitle = $"{e.ObjectCategory}  •  {e.MeasurementMode}  •  {e.TimestampUtc.ToLocalTime():yyyy-MM-dd HH:mm:ss}";
        SelectedSubtitle = $"{e.SourcePage}  •  {e.CaptureFrames} frame(s)  •  image subtraction {(e.ImageSubtractionEnabled ? "on" : "off")}" +
                           (e.CropBoxApplied ? $"  •  crop box {e.CropBoxDescription}" : string.Empty) +
                           (e.DepthAnchorMode is { } a ? $"  •  DA V3 anchor: {a}" : string.Empty) +
                           $"  •  ID {e.Id.ToString("N")[..8].ToUpperInvariant()}";

        foreach (var m in e.Methods)
        {
            string err = e.Known is { } k && m.Succeeded
                ? $"{Signed(m.LengthMm - k.LengthMm)} / {Signed(m.WidthMm - k.WidthMm)} / {Signed(m.HeightMm - k.HeightMm)} {u}"
                : "—";
            SelectedMethods.Add(new LogMethodRow(
                m.MethodName,
                !m.Succeeded ? "failed" : m.IsValid ? "valid" : "check",
                m.Succeeded ? Fmt(m.LengthMm) : "—", m.Succeeded ? Fmt(m.WidthMm) : "—", m.Succeeded ? Fmt(m.HeightMm) : "—",
                m.Succeeded ? $"{m.BoxVolumeLitres:F2} L" : "—",
                double.IsNaN(m.EnvelopeVolumeLitres) ? "—" : $"{m.EnvelopeVolumeLitres:F2} L",
                double.IsNaN(m.OccupiedVolumeLitres) ? "—" : $"{m.OccupiedVolumeLitres:F2} L",
                m.HasMainBody ? $"{Fmt(m.MainBodyLengthMm)} × {Fmt(m.MainBodyWidthMm)} × {Fmt(m.MainBodyHeightMm)}" : "—",
                err,
                m.PointCloudPoints > 0 ? m.PointCloudPoints.ToString("N0", CultureInfo.InvariantCulture) : "—",
                m.BackgroundApplied ? $"{m.BackgroundPointsRemoved:N0} pts removed" : e.ImageSubtractionEnabled ? "skipped" : "off",
                m.IsPrimary));
            if (m.LengthSource is not null)
                SelectedMessages.Add($"{m.MethodName}: L from {m.LengthSource}; W from {m.WidthSource}; H from {m.HeightSource}");
            foreach (var w in m.Warnings) SelectedMessages.Add($"{m.MethodName}: {w}");
            if (!m.Succeeded && m.FailureReason is { } fr) SelectedMessages.Add($"{m.MethodName}: {fr}");
        }
        foreach (var f in e.Findings) SelectedMessages.Add($"Finding: {f}");

        foreach (var c in e.Cameras)
        {
            var items = new List<LogKeyValue>
            {
                new("Serial / profile", $"{c.SerialNumber}  •  {c.ProfileName ?? "—"}  •  {(c.HasWorldPose ? "ArUco world pose" : "floor plane only")}"),
                new("Calibrated", c.CalibratedUtc?.ToLocalTime().ToString("yyyy-MM-dd HH:mm", CultureInfo.InvariantCulture) ?? "—"),
            };
            if (c.HasWorldPose)
            {
                items.Add(new("ArUco sheet", $"{c.BoardPreset}  •  {c.Dictionary}  •  {c.MarkersX}×{c.MarkersY}  •  IDs {c.FirstMarkerId}–{c.LastMarkerId}"));
                items.Add(new("Marker size", $"{c.MarkerSizeMm:F1} mm  =  {c.MarkerSizeMm / 10:F2} cm  =  {c.MarkerSizePx:F1} px"));
                items.Add(new("Marker gap", $"{c.MarkerGapMm:F1} mm  =  {c.MarkerGapMm / 10:F2} cm  =  {c.MarkerGapMm * c.PixelsPerMmAtBoard:F1} px"));
                items.Add(new("Sheet size", $"{c.BoardWidthMm:F1} × {c.BoardHeightMm:F1} mm  =  {c.BoardWidthMm / 10:F2} × {c.BoardHeightMm / 10:F2} cm  =  {c.BoardWidthPx:F0} × {c.BoardHeightPx:F0} px"));
                items.Add(new("Camera to sheet", $"{c.BoardDistanceMm:F1} mm  =  {c.BoardDistanceMm / 10:F2} cm"));
                items.Add(new("Camera height", $"{c.CameraHeightAboveFloorMm:F1} mm  =  {c.CameraHeightAboveFloorMm / 10:F2} cm above the floor"));
                items.Add(new("Camera position", $"X {c.CameraPositionXMm:F0}  Y {c.CameraPositionYMm:F0}  Z {c.CameraPositionZMm:F0} mm  •  tilt {c.TiltFromNadirDeg:F1}°  yaw {c.CameraYawDeg:F1}°"));
                items.Add(new("Image scale at sheet", $"{c.MmPerPixelAtBoard:F3} mm/px  =  {c.PixelsPerMmAtBoard:F3} px/mm"));
                items.Add(new("Reprojection error", $"{c.ReprojectionErrorPx:F3} px  =  {c.ReprojectionErrorMm:F3} mm  •  {c.MarkersDetected}/{c.MarkersTotal} markers  •  {c.FramesUsed}/{c.FramesCaptured} frames"));
            }
            else if (!double.IsNaN(c.CameraHeightAboveFloorMm))
            {
                items.Add(new("Camera height", $"{c.CameraHeightAboveFloorMm:F1} mm  =  {c.CameraHeightAboveFloorMm / 10:F2} cm (floor plane)"));
            }
            if (c.ImageWidthPx > 0)
                items.Add(new("Intrinsics", $"{c.ImageWidthPx}×{c.ImageHeightPx} px  •  fx {c.FocalLengthXPx:F1}  fy {c.FocalLengthYPx:F1}  •  cx {c.PrincipalPointXPx:F1}  cy {c.PrincipalPointYPx:F1} px"));
            if (!double.IsNaN(c.FloorPlaneRmsMm))
                items.Add(new("Floor plane", $"RMS {c.FloorPlaneRmsMm:F2} mm  •  {c.FloorInlierPercentage:F0}% inliers"));
            SelectedCalibration.Add(new LogKeyValueGroup(c.Label, items));
            foreach (var w in c.Warnings) SelectedMessages.Add($"{c.Label} calibration: {w}");
        }

        foreach (var p in e.CameraPairs)
        {
            SelectedCameraPairs.Add(new LogKeyValueGroup($"{p.CameraA} ↔ {p.CameraB}",
            [
                new("Distance between cameras", $"{p.BaselineMm:F1} mm  =  {p.BaselineMm / 10:F2} cm"),
                new("In pixels at the sheet", $"{p.BaselinePxAtBoardA:F0} px ({p.CameraA})  •  {p.BaselinePxAtBoardB:F0} px ({p.CameraB})"),
                new("Horizontal / height difference", $"{p.HorizontalDistanceMm:F1} mm  /  {p.HeightDifferenceMm:+0.0;-0.0} mm"),
                new("Angle between optical axes", $"{p.OpticalAxisAngleDeg:F1}°"),
            ]));
        }

        foreach (var sc in e.Silhouette)
        {
            SelectedDepthAnything.Add(new LogKeyValueGroup($"{sc.Label} (Silhouette)",
            [
                new("Outline", $"{sc.SilhouettePercentage:F1}% of the image{(sc.TouchesImageBorder ? " — touches the image edge" : string.Empty)}"),
                new("Depth", $"{sc.RealSensePixels:N0} px RealSense  •  {sc.HullFilledPixels:N0} px filled from the hull  •  colour {(sc.UsedColor ? "used" : "not available")}"),
                new("Hull", $"{sc.HullVoxels:N0} voxels of {sc.VoxelSizeMm:F1} mm  •  {sc.HullVolumeLitres:F2} L"),
            ]));
        }
        foreach (var d in e.DepthAnything)
        {
            var items = new List<LogKeyValue>
            {
                new("Inference", $"{d.InferenceMs:F0} ms at {d.InputWidthPx}×{d.InputHeightPx} px"),
                new("Metric scale", d.ScaleOk ? $"{d.ScaleDescription}  •  fit error {d.FitErrorMm:F1} mm ({d.FitErrorPercent:F1}%)  •  {d.InlierPercentage:F0}% inliers" : $"failed — {d.ScaleFailure}"),
            };
            if (!double.IsNaN(d.AgreementPercentage))
                items.Add(new("Pixel fusion", $"{d.AgreementPercentage:F0}% RealSense confirmed  •  {d.EdgePixelsReplaced:N0} edge px re-cut  •  {d.HolesFilled:N0} holes filled"));
            SelectedDepthAnything.Add(new LogKeyValueGroup($"{d.Label} ({d.Context})", items));
        }

        NoteText = e.OperatorNote ?? string.Empty;
        TagsText = string.Join(", ", e.Tags);
        KnownLengthText = e.Known is { } kn ? kn.LengthMm.ToString("0.#", CultureInfo.InvariantCulture) : string.Empty;
        KnownWidthText = e.Known is { } kw ? kw.WidthMm.ToString("0.#", CultureInfo.InvariantCulture) : string.Empty;
        KnownHeightText = e.Known is { } kh ? kh.HeightMm.ToString("0.#", CultureInfo.InvariantCulture) : string.Empty;
    }

    private string Signed(double mm) => SelectedUnit == "cm"
        ? (mm / 10).ToString("+0.0;-0.0;0.0", CultureInfo.InvariantCulture)
        : mm.ToString("+0;-0;0", CultureInfo.InvariantCulture);

    // ------------------------------------------------------------------ annotations

    private bool HasSelected() => SelectedEntry is not null;

    /// <summary>Saves the note, tags and the known (true) dimensions in millimetres of the selected entry.</summary>
    [RelayCommand(CanExecute = nameof(HasSelected))]
    private void SaveAnnotations()
    {
        if (SelectedEntry?.Entry is not { } e) return;
        static double? Parse(string s) =>
            double.TryParse(s.Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out var v) && v > 0 ? v : null;
        var l = Parse(KnownLengthText);
        var w = Parse(KnownWidthText);
        var h = Parse(KnownHeightText);
        bool anyKnown = !string.IsNullOrWhiteSpace(KnownLengthText + KnownWidthText + KnownHeightText);
        if (anyKnown && (l is null || w is null || h is null))
        {
            StatusMessage = "Known size: enter length, width and height in millimetres (all three), or leave all three empty.";
            return;
        }
        e.OperatorNote = string.IsNullOrWhiteSpace(NoteText) ? null : NoteText.Trim();
        e.Tags = TagsText.Split([',', ';', '#'], StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries).Distinct().ToList();
        e.Known = anyKnown ? new KnownDimensions(l!.Value, w!.Value, h!.Value, "Operator") : null;
        try
        {
            _log.Store.Update(e);
            StatusMessage = anyKnown
                ? "Saved. The error of every method against the known size is now in the table, the statistics and the exports."
                : "Saved.";
            Refresh();
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException or InvalidOperationException)
        {
            StatusMessage = $"Could not save: {ex.Message}";
        }
    }

    [RelayCommand(CanExecute = nameof(HasSelected))]
    private void DeleteSelected()
    {
        if (SelectedEntry?.Entry is not { } e) return;
        var answer = MessageBox.Show(
            $"Delete the log entry of {e.TimestampUtc.ToLocalTime():yyyy-MM-dd HH:mm:ss} ({e.ObjectCategory}) and its point clouds?\nThis cannot be undone.",
            "Delete log entry", MessageBoxButton.YesNo, MessageBoxImage.Warning);
        if (answer != MessageBoxResult.Yes) return;
        try
        {
            _log.Store.Delete([e.Id]);
            SelectedEntry = null;
            Refresh();
            StatusMessage = "Log entry deleted.";
        }
        catch (Exception ex) when (ex is IOException or UnauthorizedAccessException)
        {
            StatusMessage = $"Could not delete: {ex.Message}";
        }
    }

    // ------------------------------------------------------------------ folders

    [RelayCommand(CanExecute = nameof(HasSelected))]
    private void OpenEntryFolder()
    {
        if (SelectedEntry?.Entry is { } e && _log.Store.FolderOf(e.Id) is { } f) OpenInExplorer(f);
    }

    [RelayCommand]
    private void OpenLogFolder()
    {
        Directory.CreateDirectory(_log.Store.RootFolder);
        OpenInExplorer(_log.Store.RootFolder);
    }

    private void OpenInExplorer(string folder)
    {
        try { Process.Start(new ProcessStartInfo("explorer.exe", $"\"{folder}\"") { UseShellExecute = true }); }
        catch (Exception ex) { StatusMessage = $"Could not open {folder}: {ex.Message}"; }
    }

    // ------------------------------------------------------------------ export

    private List<MeasurementLogEntry> ExportSet() =>
        SelectedExportScope == "Selected entry" && SelectedEntry is { } s ? [s.Entry] : _filtered.ToList();

    private string? CloudPath(MeasurementLogEntry e, MethodLogRecord m) => _log.Store.PointCloudPath(e, m);

    [RelayCommand]
    private async Task ExportExcelAsync()
    {
        var set = ExportSet();
        if (set.Count == 0) { StatusMessage = "Nothing to export: no log entries match the filters."; return; }
        var dlg = new SaveFileDialog
        {
            Title = "Export measurement log to Excel",
            Filter = "Excel workbook (*.xlsx)|*.xlsx",
            FileName = $"measurement_log_{DateTime.Now:yyyyMMdd_HHmmss}.xlsx"
        };
        if (dlg.ShowDialog() != true) return;
        bool clouds = IncludePointCloudsInExport;
        await RunExport(() =>
        {
            MeasurementLogExporter.ExportExcel(dlg.FileName, set, CloudPath, clouds);
            return $"Exported {set.Count} measurement(s) to {dlg.FileName}" + (clouds ? " (point clouds included as sheets)." : ".");
        });
    }

    [RelayCommand]
    private async Task ExportCsvAsync()
    {
        var set = ExportSet();
        if (set.Count == 0) { StatusMessage = "Nothing to export: no log entries match the filters."; return; }
        var dlg = new SaveFileDialog
        {
            Title = "Export measurement log to CSV",
            Filter = "CSV (*.csv)|*.csv",
            FileName = $"measurement_log_{DateTime.Now:yyyyMMdd_HHmmss}.csv"
        };
        if (dlg.ShowDialog() != true) return;
        bool clouds = IncludePointCloudsInExport;
        await RunExport(() =>
        {
            string? cloudFolder = clouds ? Path.Combine(Path.GetDirectoryName(dlg.FileName)!, Path.GetFileNameWithoutExtension(dlg.FileName) + "_point_clouds") : null;
            var files = MeasurementLogExporter.ExportCsv(dlg.FileName, set, CloudPath, cloudFolder);
            return $"Exported {set.Count} measurement(s) to {files.Count} CSV file(s) next to {dlg.FileName}" +
                   " (measurements, summary, calibration, camera distances, Depth Anything V3, warnings, statistics" + (clouds ? ", point clouds)." : ").");
        });
    }

    /// <summary>Copies the selected entry's point clouds (PLY) and writes them as CSV into a chosen folder.</summary>
    [RelayCommand(CanExecute = nameof(HasSelected))]
    private async Task ExportPointCloudsAsync()
    {
        if (SelectedEntry?.Entry is not { } e) return;
        var dlg = new SaveFileDialog
        {
            Title = "Export point clouds (a folder with PLY + CSV files is created here)",
            Filter = "Folder name|*",
            FileName = $"point_clouds_{e.TimestampUtc.ToLocalTime():yyyyMMdd_HHmmss}_{e.Id.ToString("N")[..8]}"
        };
        if (dlg.ShowDialog() != true) return;
        string folder = Path.Combine(Path.GetDirectoryName(dlg.FileName)!, Path.GetFileNameWithoutExtension(dlg.FileName));
        await RunExport(() =>
        {
            Directory.CreateDirectory(folder);
            int n = 0;
            foreach (var m in e.Methods.Where(m => m.Method != LoggedMethod.CombinedFinal))
            {
                if (CloudPath(e, m) is not { } ply) continue;
                File.Copy(ply, Path.Combine(folder, Path.GetFileName(ply)), overwrite: true);
                n++;
            }
            var csv = MeasurementLogExporter.ExportPointCloudsCsv(folder, [e], CloudPath);
            return n == 0
                ? "This entry has no stored point clouds (point-cloud saving was off when it was measured)."
                : $"Exported {n} point cloud(s) as PLY + CSV to {folder}.";
        });
    }

    private async Task RunExport(Func<string> work)
    {
        IsBusy = true;
        StatusMessage = "Exporting…";
        try
        {
            StatusMessage = await Task.Run(work);
        }
        catch (Exception ex)
        {
            Serilog.Log.Warning(ex, "Measurement log export failed.");
            StatusMessage = $"Export failed: {ex.Message}";
        }
        finally
        {
            IsBusy = false;
        }
    }

    private static void RunOnUi(Action a)
    {
        var d = Application.Current?.Dispatcher;
        if (d is null || d.CheckAccess()) a();
        else d.BeginInvoke(a);
    }
}
