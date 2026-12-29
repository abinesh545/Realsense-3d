using System.Collections.ObjectModel;
using System.Diagnostics;
using System.IO;
using System.Windows;
using System.Windows.Media.Imaging;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Data;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Reporting;
using Microsoft.Win32;

namespace DimensioningStudio.App.ViewModels;

/// <summary>
/// Lightweight display wrapper around a persisted <see cref="MeasurementResult"/>.
/// </summary>
public sealed class MeasurementRecordViewModel
{
    public MeasurementResult Result { get; }

    public MeasurementRecordViewModel(MeasurementResult result) => Result = result;

    public string IdShort => Result.MeasurementId.ToString("N")[..8].ToUpperInvariant();
    public string TimestampLocal => Result.TimestampUtc.ToLocalTime().ToString("yyyy-MM-dd HH:mm:ss");
    public string TimestampUtcText => Result.TimestampUtc.ToUniversalTime().ToString("yyyy-MM-dd HH:mm:ss") + " UTC";
    public string Category => Result.ObjectCategory;
    public string ModeText => Result.Mode == MeasurementMode.MainBodyDimensions ? "Main Body" : "External";
    public string DimensionsText => Result.IsValid ? $"{Result.LengthMm:F0} × {Result.WidthMm:F0} × {Result.HeightMm:F0} mm" : "— (flagged)";
    public string DimensionsDetail => $"{Result.LengthMm:F1} × {Result.WidthMm:F1} × {Result.HeightMm:F1} mm   |   {Result.LengthCm:F2} × {Result.WidthCm:F2} × {Result.HeightCm:F2} cm   |   {Result.LengthInches:F2} × {Result.WidthInches:F2} × {Result.HeightInches:F2} in";
    public string MainBodyDetail => Result.MainBody is { } mb
        ? $"{mb.LengthMm:F1} × {mb.WidthMm:F1} × {mb.HeightMm:F1} mm   |   volume {mb.VolumeLitres:F2} L   |   base {mb.BaseHeightMm:F0} mm"
        : "—";
    public bool HasMainBody => Result.MainBody is not null;
    public string VolumeText => Result.IsValid ? $"{Result.BoundingBoxVolumeLitres:F2} L" : "—";
    public string StatusText => Result.IsValid ? "VALID" : "FLAGGED";
    public bool IsValid => Result.IsValid;
    public string PipelineText => Result.UsesIrregularPipeline
        ? (Result.IsAiSegmented ? "Irregular • AI segmentation" : "Irregular • geometric/fallback")
        : "Rectangular OBB";
    public string CameraSerial => Result.CameraSerialNumber;
    public string MeasurementId => Result.MeasurementId.ToString();
    public string Notes => Result.ValidationNotes ?? "—";
    public string SegmentationBackend => Result.SegmentationBackend ?? "Rectangular OBB pipeline (no segmentation)";
    public string SnapshotPath => Result.RgbSnapshotPath ?? string.Empty;
    public string DepthSnapshotPath => Result.DepthSnapshotPath ?? string.Empty;
    public string PointCloudPath => Result.PointCloudPath ?? string.Empty;
    public bool HasSnapshotFile => !string.IsNullOrWhiteSpace(Result.RgbSnapshotPath) && File.Exists(Result.RgbSnapshotPath);
    public IReadOnlyList<string> Warnings => Result.Quality?.Warnings ?? [];
}

public sealed partial class MeasurementHistoryViewModel : ObservableObject
{
    private readonly IMeasurementRepository _measurementRepository;
    private readonly ICalibrationRepository _calibrationRepository;
    private readonly IActiveMeasurementService _activeMeasurement;
    private readonly Action<string> _navigate;

    private List<MeasurementRecordViewModel> _allRecords = [];

    public ObservableCollection<MeasurementRecordViewModel> Records { get; } = [];
    public ObservableCollection<string> Warnings { get; } = [];

    public ObservableCollection<string> CategoryFilters { get; } =
    [
        "All categories",
        "Box / Package",
        "Suitcase / Luggage",
        "Trolley Bag",
        "Backpack",
        "Handbag",
        "Duffel Bag",
        "Irregular Object"
    ];

    public ObservableCollection<string> ModeFilters { get; } =
    [
        "All modes",
        "ExternalDimensions",
        "MainBodyDimensions"
    ];

    public ObservableCollection<string> SortOptions { get; } =
    [
        "Newest first",
        "Oldest first",
        "Largest length",
        "Largest volume",
        "Category (A-Z)"
    ];

    [ObservableProperty] private bool _isBusy;
    [ObservableProperty] private string _statusMessage = "Open this page to load saved measurements from the SQLite database.";
    [ObservableProperty] private string _summaryText = "No measurements loaded.";
    [ObservableProperty] private string _databasePathText = string.Empty;

    [ObservableProperty] private string _searchText = string.Empty;
    [ObservableProperty] private string _selectedCategoryFilter = "All categories";
    [ObservableProperty] private string _selectedModeFilter = "All modes";
    [ObservableProperty] private string _selectedSort = "Newest first";

    [ObservableProperty] private MeasurementRecordViewModel? _selectedRecord;
    [ObservableProperty] private bool _hasSelection;
    [ObservableProperty] private string _selectedTitle = "No measurement selected";
    [ObservableProperty] private string _selectedSubtitle = "Select a record from the list to inspect its details, snapshot and quality report.";
    [ObservableProperty] private string _selectedStatusText = string.Empty;
    [ObservableProperty] private bool _selectedIsValid;
    [ObservableProperty] private string _selectedDimensionsText = "—";
    [ObservableProperty] private string _selectedMainBodyText = "—";
    [ObservableProperty] private bool _selectedHasMainBody;
    [ObservableProperty] private string _selectedVolumeText = "—";
    [ObservableProperty] private string _selectedPipelineText = "—";
    [ObservableProperty] private string _selectedQualityText = "—";
    [ObservableProperty] private string _selectedNotesText = "—";
    [ObservableProperty] private string _selectedPathsText = "—";
    [ObservableProperty] private BitmapImage? _selectedSnapshotImage;
    [ObservableProperty] private bool _hasSelectedSnapshot;

    public MeasurementHistoryViewModel(
        IMeasurementRepository measurementRepository,
        ICalibrationRepository calibrationRepository,
        IActiveMeasurementService activeMeasurement,
        Action<string> navigate)
    {
        _measurementRepository = measurementRepository;
        _calibrationRepository = calibrationRepository;
        _activeMeasurement = activeMeasurement;
        _navigate = navigate;

        if (measurementRepository is Data.SqliteMeasurementRepository sqlite)
        {
            DatabasePathText = $"SQLite: {sqlite.Database.DatabasePath}";
        }
    }

    public void OnNavigatedTo() => RefreshCommand.Execute(null);

    partial void OnSearchTextChanged(string value) => ApplyFilters();
    partial void OnSelectedCategoryFilterChanged(string value) => ApplyFilters();
    partial void OnSelectedModeFilterChanged(string value) => ApplyFilters();
    partial void OnSelectedSortChanged(string value) => ApplyFilters();

    partial void OnSelectedRecordChanged(MeasurementRecordViewModel? value)
    {
        UpdateSelectionDetails(value);
    }

    [RelayCommand]
    private async Task RefreshAsync()
    {
        if (IsBusy) return;
        IsBusy = true;
        try
        {
            var loaded = await _measurementRepository.GetRecentAsync(500);
            _allRecords = loaded.Select(r => new MeasurementRecordViewModel(r)).ToList();
            ApplyFilters();
            StatusMessage = _allRecords.Count == 0
                ? "No saved measurements yet. Capture and save a measurement in Measurement Studio."
                : $"Loaded {_allRecords.Count} measurement(s) from the SQLite database.";
        }
        catch (Exception ex)
        {
            StatusMessage = $"Failed to load measurement history: {ex.Message}";
        }
        finally
        {
            IsBusy = false;
        }
    }

    private void ApplyFilters()
    {
        IEnumerable<MeasurementRecordViewModel> query = _allRecords;

        if (!string.IsNullOrWhiteSpace(SearchText))
        {
            string term = SearchText.Trim();
            query = query.Where(r =>
                r.Category.Contains(term, StringComparison.OrdinalIgnoreCase) ||
                r.MeasurementId.Contains(term, StringComparison.OrdinalIgnoreCase) ||
                r.IdShort.Contains(term, StringComparison.OrdinalIgnoreCase) ||
                r.CameraSerial.Contains(term, StringComparison.OrdinalIgnoreCase) ||
                r.PipelineText.Contains(term, StringComparison.OrdinalIgnoreCase) ||
                r.Notes.Contains(term, StringComparison.OrdinalIgnoreCase));
        }

        if (SelectedCategoryFilter != "All categories")
        {
            query = query.Where(r => string.Equals(r.Category, SelectedCategoryFilter, StringComparison.OrdinalIgnoreCase));
        }

        if (SelectedModeFilter != "All modes")
        {
            query = query.Where(r => string.Equals(r.Result.Mode.ToString(), SelectedModeFilter, StringComparison.OrdinalIgnoreCase));
        }

        query = SelectedSort switch
        {
            "Oldest first" => query.OrderBy(r => r.Result.TimestampUtc),
            "Largest length" => query.OrderByDescending(r => r.Result.LengthMm).ThenByDescending(r => r.Result.TimestampUtc),
            "Largest volume" => query.OrderByDescending(r => r.Result.BoundingBoxVolumeLitres).ThenByDescending(r => r.Result.TimestampUtc),
            "Category (A-Z)" => query.OrderBy(r => r.Category, StringComparer.OrdinalIgnoreCase).ThenByDescending(r => r.Result.TimestampUtc),
            _ => query.OrderByDescending(r => r.Result.TimestampUtc)
        };

        var filtered = query.ToList();
        string? previousId = SelectedRecord?.MeasurementId;

        Records.Clear();
        foreach (var r in filtered) Records.Add(r);

        int valid = filtered.Count(r => r.IsValid);
        int irregular = filtered.Count(r => r.Result.UsesIrregularPipeline);
        SummaryText = $"{filtered.Count} of {_allRecords.Count} measurement(s) shown  •  {valid} valid  •  {irregular} irregular-object  •  {filtered.Count(r => r.Result.OperatorCorrected)} operator-corrected";

        SelectedRecord = Records.FirstOrDefault(r => r.MeasurementId == previousId) ?? Records.FirstOrDefault();
    }

    private void UpdateSelectionDetails(MeasurementRecordViewModel? r)
    {
        Warnings.Clear();
        if (r is null)
        {
            HasSelection = false;
            SelectedTitle = "No measurement selected";
            SelectedSubtitle = "Select a record from the list to inspect its details, snapshot and quality report.";
            SelectedStatusText = string.Empty;
            SelectedDimensionsText = "—";
            SelectedMainBodyText = "—";
            SelectedHasMainBody = false;
            SelectedVolumeText = "—";
            SelectedPipelineText = "—";
            SelectedQualityText = "—";
            SelectedNotesText = "—";
            SelectedPathsText = "—";
            SelectedSnapshotImage = null;
            HasSelectedSnapshot = false;
            return;
        }

        var m = r.Result;
        HasSelection = true;
        SelectedIsValid = m.IsValid;
        SelectedStatusText = r.StatusText;
        SelectedTitle = $"{r.Category}  •  {r.IdShort}";
        SelectedSubtitle = $"{r.TimestampUtcText}  •  Camera {m.CameraSerialNumber}  •  Mode: {r.ModeText}";
        SelectedDimensionsText = r.DimensionsDetail;
        SelectedMainBodyText = r.MainBodyDetail;
        SelectedHasMainBody = r.HasMainBody;
        SelectedVolumeText = $"{m.BoundingBoxVolumeLitres:F2} L";
        SelectedPipelineText = $"{r.SegmentationBackend}" + (m.OperatorCorrected ? "  •  operator ROI correction applied" : string.Empty);

        if (m.Quality is { } q)
        {
            SelectedQualityText =
                $"Valid depth: {q.ValidDepthPercentage:F1}%   •   Object points: {q.ObjectPointCount:N0}\n" +
                $"Repeatability spread: ±{q.RepeatabilitySpreadMm:F2} mm   •   Estimated uncertainty: ±{q.EstimatedUncertaintyMm:F1} mm\n" +
                $"Boundary complete: {(q.IsBoundaryComplete ? "Yes" : "No")}   •   Within working range: {(q.IsWithinWorkingRange ? "Yes" : "No")} ({q.MedianObjectDistanceMeters * 100:F1} cm)\n" +
                $"Calibration status: {q.CalibrationStatus}   •   Calibration profile: {m.CalibrationProfileId?.ToString()[..8] ?? "—"}";
            foreach (string w in q.Warnings) Warnings.Add(w);
        }
        else
        {
            SelectedQualityText = "No quality report stored for this record.";
        }

        SelectedNotesText = r.Notes;
        SelectedPathsText =
            $"RGB snapshot: {DisplayPath(r.SnapshotPath)}\n" +
            $"Depth snapshot: {DisplayPath(r.DepthSnapshotPath)}\n" +
            $"Point cloud (PLY): {DisplayPath(r.PointCloudPath)}";

        SelectedSnapshotImage = LoadBitmap(r.SnapshotPath);
        HasSelectedSnapshot = SelectedSnapshotImage is not null;
    }

    private static string DisplayPath(string path) => string.IsNullOrWhiteSpace(path) ? "—" : path;

    private static BitmapImage? LoadBitmap(string? path)
    {
        if (string.IsNullOrWhiteSpace(path) || !File.Exists(path)) return null;
        try
        {
            var bmp = new BitmapImage();
            bmp.BeginInit();
            bmp.CacheOption = BitmapCacheOption.OnLoad;
            bmp.UriSource = new Uri(path, UriKind.Absolute);
            bmp.EndInit();
            bmp.Freeze();
            return bmp;
        }
        catch
        {
            return null;
        }
    }

    private static byte[]? TryReadSnapshotJpeg(MeasurementResult r)
    {
        if (string.IsNullOrWhiteSpace(r.RgbSnapshotPath) || !File.Exists(r.RgbSnapshotPath)) return null;
        string ext = Path.GetExtension(r.RgbSnapshotPath).ToLowerInvariant();
        try
        {
            if (ext is ".jpg" or ".jpeg")
            {
                byte[] bytes = File.ReadAllBytes(r.RgbSnapshotPath);
                if (bytes.Length > 3 && bytes[0] == 0xFF && bytes[1] == 0xD8) return bytes;
            }
            else if (ext == ".png")
            {
                // PDF embedding requires JPEG; convert legacy PNG snapshots on the fly.
                var bmp = LoadBitmap(r.RgbSnapshotPath);
                if (bmp is null) return null;
                var encoder = new JpegBitmapEncoder { QualityLevel = 85 };
                encoder.Frames.Add(BitmapFrame.Create(bmp));
                using var ms = new MemoryStream();
                encoder.Save(ms);
                return ms.ToArray();
            }
        }
        catch
        {
            // Snapshot optional.
        }
        return null;
    }

    private async Task<ReportOptions> BuildReportOptionsAsync(MeasurementResult result)
    {
        CalibrationProfile? calibration = null;
        if (result.CalibrationProfileId is { } calId)
        {
            try
            {
                var all = await _calibrationRepository.GetAllAsync();
                calibration = all.FirstOrDefault(c => c.Id == calId);
            }
            catch
            {
                calibration = null;
            }
        }
        return new ReportOptions(calibration, TryReadSnapshotJpeg(result));
    }

    // ------------------------------------------------------------------ export commands

    [RelayCommand]
    private void ExportCsv()
    {
        var records = Records.Select(r => r.Result).ToList();
        if (records.Count == 0)
        {
            StatusMessage = "Nothing to export — the filtered list is empty.";
            return;
        }

        var dlg = new SaveFileDialog
        {
            Title = "Export Measurement History (CSV)",
            Filter = "CSV File (*.csv)|*.csv",
            FileName = $"measurement-history-{DateTime.Now:yyyyMMdd-HHmmss}.csv"
        };
        if (dlg.ShowDialog() != true) return;

        try
        {
            MeasurementReportService.ExportCsv(dlg.FileName, records);
            StatusMessage = $"Exported {records.Count} measurement(s) to {Path.GetFileName(dlg.FileName)}.";
        }
        catch (Exception ex)
        {
            StatusMessage = $"CSV export failed: {ex.Message}";
        }
    }

    [RelayCommand]
    private void ExportJson()
    {
        var records = Records.Select(r => r.Result).ToList();
        if (records.Count == 0)
        {
            StatusMessage = "Nothing to export — the filtered list is empty.";
            return;
        }

        var dlg = new SaveFileDialog
        {
            Title = "Export Measurement History (JSON)",
            Filter = "JSON File (*.json)|*.json",
            FileName = $"measurement-history-{DateTime.Now:yyyyMMdd-HHmmss}.json"
        };
        if (dlg.ShowDialog() != true) return;

        try
        {
            MeasurementReportService.ExportJson(dlg.FileName, records);
            StatusMessage = $"Exported {records.Count} measurement(s) to {Path.GetFileName(dlg.FileName)}.";
        }
        catch (Exception ex)
        {
            StatusMessage = $"JSON export failed: {ex.Message}";
        }
    }

    [RelayCommand]
    private async Task ExportSelectedReportAsync()
    {
        if (SelectedRecord is null) return;
        var result = SelectedRecord.Result;
        var dlg = new SaveFileDialog
        {
            Title = "Export Measurement Report",
            Filter = "PDF Report (*.pdf)|*.pdf|HTML Report (*.html)|*.html",
            FileName = $"measurement-report-{SelectedRecord.IdShort}-{result.TimestampUtc:yyyyMMdd-HHmmss}"
        };
        if (dlg.ShowDialog() != true) return;

        try
        {
            var options = await BuildReportOptionsAsync(result);
            if (Path.GetExtension(dlg.FileName).Equals(".html", StringComparison.OrdinalIgnoreCase))
                MeasurementReportService.ExportHtml(dlg.FileName, result, options);
            else
                MeasurementReportService.ExportPdf(dlg.FileName, result, options);
            StatusMessage = $"Exported report to {Path.GetFileName(dlg.FileName)}.";
        }
        catch (Exception ex)
        {
            StatusMessage = $"Report export failed: {ex.Message}";
        }
    }

    // ------------------------------------------------------------------ record actions

    [RelayCommand]
    private async Task DeleteSelectedAsync()
    {
        if (SelectedRecord is null) return;
        var record = SelectedRecord;

        var confirm = MessageBox.Show(
            $"Delete measurement {record.IdShort} ({record.Category}, {record.TimestampLocal}) from the SQLite history?\n\nSnapshot and point-cloud files on disk are kept.",
            "Delete Measurement",
            MessageBoxButton.YesNo,
            MessageBoxImage.Warning);
        if (confirm != MessageBoxResult.Yes) return;

        try
        {
            await _measurementRepository.DeleteAsync(record.Result.MeasurementId);
            StatusMessage = $"Deleted measurement {record.IdShort}.";
            await RefreshAsync();
        }
        catch (Exception ex)
        {
            StatusMessage = $"Delete failed: {ex.Message}";
        }
    }

    [RelayCommand]
    private void OpenIn3D()
    {
        if (SelectedRecord is null) return;
        _activeMeasurement.SetActiveResult(SelectedRecord.Result);
        StatusMessage = $"Loaded measurement {SelectedRecord.IdShort} into the 3D Viewer.";
        _navigate("Viewer3D");
    }

    [RelayCommand]
    private void OpenSnapshot()
    {
        if (SelectedRecord is null) return;
        string path = SelectedRecord.SnapshotPath;
        if (string.IsNullOrWhiteSpace(path) || !File.Exists(path))
        {
            StatusMessage = "No snapshot file is available for this record.";
            return;
        }
        try
        {
            Process.Start(new ProcessStartInfo(path) { UseShellExecute = true });
        }
        catch (Exception ex)
        {
            StatusMessage = $"Could not open snapshot: {ex.Message}";
        }
    }

    [RelayCommand]
    private void ClearFilters()
    {
        SearchText = string.Empty;
        SelectedCategoryFilter = "All categories";
        SelectedModeFilter = "All modes";
        SelectedSort = "Newest first";
    }
}
