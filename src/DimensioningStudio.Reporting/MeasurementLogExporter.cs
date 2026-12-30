using System.Globalization;
using System.Text;
using ClosedXML.Excel;
using DimensioningStudio.Core.Logging;

namespace DimensioningStudio.Reporting;

/// <summary>A column of a log table: header (with unit) and the value of a row.</summary>
public sealed record LogColumn<T>(string Header, Func<T, object?> Value, string? Format = null);

/// <summary>Per object type and method: averages, spread and (when known dimensions were entered) accuracy.</summary>
public sealed record LogStatisticsRow(
    string ObjectCategory, string Method, int Count, int ValidCount,
    double MeanLengthMm, double MeanWidthMm, double MeanHeightMm,
    double StdLengthMm, double StdWidthMm, double StdHeightMm,
    double MinLengthMm, double MaxLengthMm, double MinWidthMm, double MaxWidthMm, double MinHeightMm, double MaxHeightMm,
    double MeanBoxVolumeLitres, double MeanOccupiedVolumeLitres,
    int WithKnownCount, double MaeLengthMm, double MaeWidthMm, double MaeHeightMm, double MeanAbsPercentError, double MaxAbsErrorMm);

/// <summary>
/// Exports the measurement log to Excel (.xlsx, one sheet per table) or CSV (one file per table). Both formats share
/// the same column definitions. Lengths are given in millimetres and centimetres, image values in pixels.
/// </summary>
public static class MeasurementLogExporter
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    // ------------------------------------------------------------------ flattened rows

    public sealed record MethodRow(MeasurementLogEntry Entry, MethodLogRecord M);
    public sealed record CameraRow(MeasurementLogEntry Entry, CameraCalibrationLog C);
    public sealed record PairRow(MeasurementLogEntry Entry, CameraPairLog P);
    public sealed record DaRow(MeasurementLogEntry Entry, DepthAnythingCameraLog D);
    public sealed record TextRow(MeasurementLogEntry Entry, string Method, string Kind, string Text);

    private static double Err(double measured, double? known) => known is { } k && k > 0 && !double.IsNaN(measured) ? measured - k : double.NaN;
    private static double Pct(double measured, double? known) => known is { } k && k > 0 && !double.IsNaN(measured) ? (measured - k) / k * 100.0 : double.NaN;
    private static double Cm(double mm) => mm / 10.0;

    private static IEnumerable<LogColumn<T>> EntryColumns<T>(Func<T, MeasurementLogEntry> e) =>
    [
        new("Entry ID", r => e(r).Id.ToString("N")[..8].ToUpperInvariant()),
        new("Date / time (local)", r => e(r).TimestampUtc.ToLocalTime().DateTime, "yyyy-mm-dd hh:mm:ss"),
        new("Page", r => e(r).SourcePage),
        new("Object type", r => e(r).ObjectCategory),
        new("Measurement mode", r => e(r).MeasurementMode),
    ];

    public static readonly IReadOnlyList<LogColumn<MeasurementLogEntry>> SummaryColumns = BuildSummaryColumns();

    private static List<LogColumn<MeasurementLogEntry>> BuildSummaryColumns()
    {
        var cols = EntryColumns<MeasurementLogEntry>(x => x).ToList();
        foreach (var (method, label) in new[] { (LoggedMethod.RealSense, "RealSense"), (LoggedMethod.DepthAnythingV3, "DA V3"), (LoggedMethod.Combined, "Combined"), (LoggedMethod.CombinedFinal, "Combined final"), (LoggedMethod.Silhouette, "Silhouette") })
        {
            cols.Add(new($"{label} L (mm)", r => r.Method(method) is { Succeeded: true } m ? m.LengthMm : null, "0.0"));
            cols.Add(new($"{label} W (mm)", r => r.Method(method) is { Succeeded: true } m ? m.WidthMm : null, "0.0"));
            cols.Add(new($"{label} H (mm)", r => r.Method(method) is { Succeeded: true } m ? m.HeightMm : null, "0.0"));
            cols.Add(new($"{label} box vol (L)", r => r.Method(method) is { Succeeded: true } m ? m.BoxVolumeLitres : null, "0.00"));
            cols.Add(new($"{label} valid", r => r.Method(method) is { Succeeded: true } m ? (m.IsValid ? "yes" : "check") : (r.Method(method) is null ? null : "failed")));
        }
        cols.Add(new("Known L (mm)", r => r.Known?.LengthMm, "0.0"));
        cols.Add(new("Known W (mm)", r => r.Known?.WidthMm, "0.0"));
        cols.Add(new("Known H (mm)", r => r.Known?.HeightMm, "0.0"));
        cols.Add(new("Image subtraction", r => r.ImageSubtractionEnabled ? "on" : "off"));
        cols.Add(new("Cameras", r => string.Join(" + ", r.Cameras.Select(c => c.Label))));
        cols.Add(new("Tags", r => string.Join(", ", r.Tags)));
        cols.Add(new("Operator note", r => r.OperatorNote));
        return cols;
    }

    public static readonly IReadOnlyList<LogColumn<MethodRow>> MethodColumns = BuildMethodColumns();

    private static List<LogColumn<MethodRow>> BuildMethodColumns()
    {
        var cols = EntryColumns<MethodRow>(x => x.Entry).ToList();
        cols.AddRange(
        [
            new("Method", r => r.M.MethodName),
            new("Page answer", r => r.M.IsPrimary ? "yes" : ""),
            new("Result", r => !r.M.Succeeded ? "failed" : r.M.IsValid ? "valid" : "check"),
            // external
            new("External L (mm)", r => r.M.Succeeded ? r.M.LengthMm : null, "0.0"),
            new("External W (mm)", r => r.M.Succeeded ? r.M.WidthMm : null, "0.0"),
            new("External H (mm)", r => r.M.Succeeded ? r.M.HeightMm : null, "0.0"),
            new("External L (cm)", r => r.M.Succeeded ? Cm(r.M.LengthMm) : null, "0.00"),
            new("External W (cm)", r => r.M.Succeeded ? Cm(r.M.WidthMm) : null, "0.00"),
            new("External H (cm)", r => r.M.Succeeded ? Cm(r.M.HeightMm) : null, "0.00"),
            new("Box volume (L)", r => r.M.Succeeded ? r.M.BoxVolumeLitres : null, "0.00"),
            new("Envelope volume (L)", r => r.M.EnvelopeVolumeLitres, "0.00"),
            new("Occupied volume (L)", r => r.M.OccupiedVolumeLitres, "0.00"),
            new("Footprint (m²)", r => r.M.FootprintAreaM2, "0.0000"),
            // main body (internal)
            new("Main body (internal) L (mm)", r => r.M.HasMainBody ? r.M.MainBodyLengthMm : null, "0.0"),
            new("Main body (internal) W (mm)", r => r.M.HasMainBody ? r.M.MainBodyWidthMm : null, "0.0"),
            new("Main body (internal) H (mm)", r => r.M.HasMainBody ? r.M.MainBodyHeightMm : null, "0.0"),
            new("Main body (internal) L (cm)", r => r.M.HasMainBody ? Cm(r.M.MainBodyLengthMm) : null, "0.00"),
            new("Main body (internal) W (cm)", r => r.M.HasMainBody ? Cm(r.M.MainBodyWidthMm) : null, "0.00"),
            new("Main body (internal) H (cm)", r => r.M.HasMainBody ? Cm(r.M.MainBodyHeightMm) : null, "0.00"),
            new("Main body base height (mm)", r => r.M.HasMainBody ? r.M.MainBodyBaseHeightMm : null, "0.0"),
            new("Main body volume (L)", r => r.M.HasMainBody ? r.M.MainBodyVolumeLitres : null, "0.00"),
            // per-dimension source (combined final)
            new("Length taken from", r => r.M.LengthSource),
            new("Width taken from", r => r.M.WidthSource),
            new("Height taken from", r => r.M.HeightSource),
            // accuracy vs known dimensions
            new("Known L (mm)", r => r.Entry.Known?.LengthMm, "0.0"),
            new("Known W (mm)", r => r.Entry.Known?.WidthMm, "0.0"),
            new("Known H (mm)", r => r.Entry.Known?.HeightMm, "0.0"),
            new("Error L (mm)", r => r.M.Succeeded ? Err(r.M.LengthMm, r.Entry.Known?.LengthMm) : double.NaN, "+0.0;-0.0;0.0"),
            new("Error W (mm)", r => r.M.Succeeded ? Err(r.M.WidthMm, r.Entry.Known?.WidthMm) : double.NaN, "+0.0;-0.0;0.0"),
            new("Error H (mm)", r => r.M.Succeeded ? Err(r.M.HeightMm, r.Entry.Known?.HeightMm) : double.NaN, "+0.0;-0.0;0.0"),
            new("Error L (%)", r => r.M.Succeeded ? Pct(r.M.LengthMm, r.Entry.Known?.LengthMm) : double.NaN, "+0.00;-0.00;0.00"),
            new("Error W (%)", r => r.M.Succeeded ? Pct(r.M.WidthMm, r.Entry.Known?.WidthMm) : double.NaN, "+0.00;-0.00;0.00"),
            new("Error H (%)", r => r.M.Succeeded ? Pct(r.M.HeightMm, r.Entry.Known?.HeightMm) : double.NaN, "+0.00;-0.00;0.00"),
            // quality
            new("Object points", r => r.M.ObjectPointCount),
            new("Valid depth (%)", r => r.M.ValidDepthPercentage, "0.0"),
            new("Uncertainty (± mm)", r => r.M.EstimatedUncertaintyMm, "0.0"),
            new("Object distance (mm)", r => r.M.MedianObjectDistanceMm, "0"),
            new("Cross-view residual (mm)", r => r.M.CrossViewResidualMm, "0.0"),
            new("Seen by both cameras (%)", r => r.M.BothCamerasPercentage, "0"),
            new("Object model", r => r.M.ObjectModel),
            new("Model fit score", r => r.M.ModelFitScore, "0.00"),
            new("Image subtraction applied", r => r.M.BackgroundApplied ? "yes" : (r.Entry.ImageSubtractionEnabled ? "skipped" : "off")),
            new("Empty-scene points removed", r => r.M.BackgroundPointsRemoved),
            new("Noise points removed", r => r.M.NoisePointsRemoved),
            new("Object features", r => string.Join(" | ", r.M.ObjectFeatures)),
            new("Warnings", r => r.M.Succeeded ? string.Join(" | ", r.M.Warnings) : r.M.FailureReason),
            new("Point cloud file", r => r.M.PointCloudFile),
            new("Point cloud points", r => r.M.PointCloudPoints),
            // capture settings
            new("Capture frames", r => r.Entry.CaptureFrames),
            new("Fit mode", r => r.Entry.FitMode),
            new("DA V3 metric anchor", r => r.Entry.DepthAnchorMode),
            new("Crop box", r => r.Entry.CropBoxDescription),
            new("Depth Anything model", r => r.Entry.DepthAnythingModel),
            new("Notes", r => r.M.Notes),
        ]);
        return cols;
    }

    public static readonly IReadOnlyList<LogColumn<CameraRow>> CalibrationColumns = BuildCalibrationColumns();

    private static List<LogColumn<CameraRow>> BuildCalibrationColumns()
    {
        var cols = EntryColumns<CameraRow>(x => x.Entry).ToList();
        cols.AddRange(
        [
            new("Camera", r => r.C.Label),
            new("Serial", r => r.C.SerialNumber),
            new("Calibration profile", r => r.C.ProfileName),
            new("Calibrated (local)", r => r.C.CalibratedUtc?.ToLocalTime().DateTime, "yyyy-mm-dd hh:mm"),
            new("Status", r => r.C.CalibrationStatus),
            new("ArUco world pose", r => r.C.HasWorldPose ? "yes" : "no"),
            // sheet
            new("Sheet / board", r => r.C.BoardPreset),
            new("Dictionary", r => r.C.Dictionary),
            new("Markers X", r => r.C.MarkersX),
            new("Markers Y", r => r.C.MarkersY),
            new("Marker IDs", r => r.C.HasWorldPose ? $"{r.C.FirstMarkerId}–{r.C.LastMarkerId}" : null),
            new("Marker size (mm)", r => r.C.MarkerSizeMm, "0.0"),
            new("Marker size (cm)", r => Cm(r.C.MarkerSizeMm), "0.00"),
            new("Marker size (px)", r => r.C.MarkerSizePx, "0.0"),
            new("Marker gap (mm)", r => r.C.MarkerGapMm, "0.0"),
            new("Marker gap (cm)", r => Cm(r.C.MarkerGapMm), "0.00"),
            new("Marker gap (px)", r => r.C.MarkerGapMm * r.C.PixelsPerMmAtBoard, "0.0"),
            new("Sheet width (mm)", r => r.C.BoardWidthMm, "0.0"),
            new("Sheet height (mm)", r => r.C.BoardHeightMm, "0.0"),
            new("Sheet width (cm)", r => Cm(r.C.BoardWidthMm), "0.00"),
            new("Sheet height (cm)", r => Cm(r.C.BoardHeightMm), "0.00"),
            new("Sheet width (px)", r => r.C.BoardWidthPx, "0.0"),
            new("Sheet height (px)", r => r.C.BoardHeightPx, "0.0"),
            new("Sheet placement X (mm)", r => r.C.BoardPlacementXMm, "0.0"),
            new("Sheet placement Y (mm)", r => r.C.BoardPlacementYMm, "0.0"),
            new("Sheet placement yaw (°)", r => r.C.BoardPlacementYawDeg, "0.0"),
            // camera distance
            new("Camera height above floor (mm)", r => r.C.CameraHeightAboveFloorMm, "0.0"),
            new("Camera height above floor (cm)", r => Cm(r.C.CameraHeightAboveFloorMm), "0.00"),
            new("Camera to sheet distance (mm)", r => r.C.BoardDistanceMm, "0.0"),
            new("Camera to sheet distance (cm)", r => Cm(r.C.BoardDistanceMm), "0.00"),
            new("Camera X (mm)", r => r.C.CameraPositionXMm, "0.0"),
            new("Camera Y (mm)", r => r.C.CameraPositionYMm, "0.0"),
            new("Camera Z (mm)", r => r.C.CameraPositionZMm, "0.0"),
            new("Camera yaw (°)", r => r.C.CameraYawDeg, "0.0"),
            new("Tilt from straight down (°)", r => r.C.TiltFromNadirDeg, "0.0"),
            new("Tilt toward X (°)", r => r.C.TiltTowardXDeg, "0.0"),
            new("Tilt toward Y (°)", r => r.C.TiltTowardYDeg, "0.0"),
            // image / intrinsics
            new("Image width (px)", r => r.C.ImageWidthPx),
            new("Image height (px)", r => r.C.ImageHeightPx),
            new("Focal length fx (px)", r => r.C.FocalLengthXPx, "0.00"),
            new("Focal length fy (px)", r => r.C.FocalLengthYPx, "0.00"),
            new("Principal point cx (px)", r => r.C.PrincipalPointXPx, "0.00"),
            new("Principal point cy (px)", r => r.C.PrincipalPointYPx, "0.00"),
            new("mm per pixel at sheet", r => r.C.MmPerPixelAtBoard, "0.0000"),
            new("Pixels per mm at sheet", r => r.C.PixelsPerMmAtBoard, "0.0000"),
            // quality
            new("Reprojection error (px)", r => r.C.ReprojectionErrorPx, "0.000"),
            new("Reprojection error (mm)", r => r.C.ReprojectionErrorMm, "0.000"),
            new("Markers detected", r => r.C.MarkersDetected),
            new("Markers on sheet", r => r.C.MarkersTotal),
            new("Detected IDs", r => r.C.DetectedMarkerIds),
            new("Frames captured", r => r.C.FramesCaptured),
            new("Frames used", r => r.C.FramesUsed),
            new("Pose spread (mm)", r => r.C.TranslationSpreadMm, "0.00"),
            new("Pose spread (°)", r => r.C.RotationSpreadDeg, "0.000"),
            new("Floor plane RMS (mm)", r => r.C.FloorPlaneRmsMm, "0.00"),
            new("Floor inliers (%)", r => r.C.FloorInlierPercentage, "0.0"),
            new("Calibration warnings", r => string.Join(" | ", r.C.Warnings)),
        ]);
        return cols;
    }

    public static readonly IReadOnlyList<LogColumn<PairRow>> PairColumns =
    [
        .. EntryColumns<PairRow>(x => x.Entry),
        new("Camera A", r => r.P.CameraA),
        new("Camera B", r => r.P.CameraB),
        new("Distance between cameras (mm)", r => r.P.BaselineMm, "0.0"),
        new("Distance between cameras (cm)", r => Cm(r.P.BaselineMm), "0.00"),
        new("Distance between cameras (px, camera A at sheet)", r => r.P.BaselinePxAtBoardA, "0.0"),
        new("Distance between cameras (px, camera B at sheet)", r => r.P.BaselinePxAtBoardB, "0.0"),
        new("Horizontal distance (mm)", r => r.P.HorizontalDistanceMm, "0.0"),
        new("Horizontal distance (cm)", r => Cm(r.P.HorizontalDistanceMm), "0.00"),
        new("Height difference (mm)", r => r.P.HeightDifferenceMm, "0.0"),
        new("Angle between optical axes (°)", r => r.P.OpticalAxisAngleDeg, "0.0"),
    ];

    public static readonly IReadOnlyList<LogColumn<DaRow>> DepthAnythingColumns =
    [
        .. EntryColumns<DaRow>(x => x.Entry),
        new("Run on", r => r.D.Context),
        new("Camera", r => r.D.Label),
        new("Serial", r => r.D.SerialNumber),
        new("Inference (ms)", r => r.D.InferenceMs, "0"),
        new("Input width (px)", r => r.D.InputWidthPx),
        new("Input height (px)", r => r.D.InputHeightPx),
        new("Metric scale", r => r.D.ScaleOk ? "ok" : "failed"),
        new("Scale fit", r => r.D.ScaleOk ? r.D.ScaleDescription : r.D.ScaleFailure),
        new("Scale a", r => r.D.ScaleA, "0.000000"),
        new("Scale b", r => r.D.ScaleB, "0.000000"),
        new("Fit error (mm)", r => r.D.FitErrorMm, "0.0"),
        new("Fit error (%)", r => r.D.FitErrorPercent, "0.00"),
        new("Inliers (%)", r => r.D.InlierPercentage, "0.0"),
        new("RealSense confirmed by DA (%)", r => r.D.AgreementPercentage, "0.0"),
        new("Edge pixels re-cut", r => r.D.EdgePixelsReplaced),
        new("Holes filled", r => r.D.HolesFilled),
        new("DA edge pixels", r => r.D.DepthAnythingEdgePixels),
    ];

    public sealed record SilRow(MeasurementLogEntry Entry, SilhouetteCameraLog S);

    public static readonly IReadOnlyList<LogColumn<SilRow>> SilhouetteColumns =
    [
        .. EntryColumns<SilRow>(x => x.Entry),
        new("Camera", r => r.S.Label),
        new("Serial", r => r.S.SerialNumber),
        new("Outline (% of image)", r => r.S.SilhouettePercentage, "0.0"),
        new("RealSense depth pixels", r => r.S.RealSensePixels),
        new("Pixels filled from hull", r => r.S.HullFilledPixels),
        new("Colour used", r => r.S.UsedColor ? "yes" : "no (depth only)"),
        new("Object touches image edge", r => r.S.TouchesImageBorder ? "yes" : "no"),
        new("Voxel size (mm)", r => r.S.VoxelSizeMm, "0.0"),
        new("Hull voxels", r => r.S.HullVoxels),
        new("Hull volume (L)", r => r.S.HullVolumeLitres, "0.00"),
    ];

    public static List<SilRow> SilRows(IEnumerable<MeasurementLogEntry> entries) =>
        entries.SelectMany(e => e.Silhouette.Select(s => new SilRow(e, s))).ToList();

    public static readonly IReadOnlyList<LogColumn<TextRow>> TextColumns =
    [
        .. EntryColumns<TextRow>(x => x.Entry),
        new("Method", r => r.Method),
        new("Kind", r => r.Kind),
        new("Text", r => r.Text),
    ];

    public static readonly IReadOnlyList<LogColumn<LogStatisticsRow>> StatisticsColumns =
    [
        new("Object type", r => r.ObjectCategory),
        new("Method", r => r.Method),
        new("Measurements", r => r.Count),
        new("Valid", r => r.ValidCount),
        new("Mean L (mm)", r => r.MeanLengthMm, "0.0"),
        new("Mean W (mm)", r => r.MeanWidthMm, "0.0"),
        new("Mean H (mm)", r => r.MeanHeightMm, "0.0"),
        new("Std L (mm)", r => r.StdLengthMm, "0.0"),
        new("Std W (mm)", r => r.StdWidthMm, "0.0"),
        new("Std H (mm)", r => r.StdHeightMm, "0.0"),
        new("Min L (mm)", r => r.MinLengthMm, "0.0"),
        new("Max L (mm)", r => r.MaxLengthMm, "0.0"),
        new("Min W (mm)", r => r.MinWidthMm, "0.0"),
        new("Max W (mm)", r => r.MaxWidthMm, "0.0"),
        new("Min H (mm)", r => r.MinHeightMm, "0.0"),
        new("Max H (mm)", r => r.MaxHeightMm, "0.0"),
        new("Mean box volume (L)", r => r.MeanBoxVolumeLitres, "0.00"),
        new("Mean occupied volume (L)", r => r.MeanOccupiedVolumeLitres, "0.00"),
        new("With known dimensions", r => r.WithKnownCount),
        new("Mean abs error L (mm)", r => r.MaeLengthMm, "0.0"),
        new("Mean abs error W (mm)", r => r.MaeWidthMm, "0.0"),
        new("Mean abs error H (mm)", r => r.MaeHeightMm, "0.0"),
        new("Mean abs error (%)", r => r.MeanAbsPercentError, "0.00"),
        new("Worst error (mm)", r => r.MaxAbsErrorMm, "0.0"),
    ];

    // ------------------------------------------------------------------ table builders

    public static List<MethodRow> MethodRows(IEnumerable<MeasurementLogEntry> entries) =>
        entries.SelectMany(e => e.Methods.Select(m => new MethodRow(e, m))).ToList();

    public static List<CameraRow> CameraRows(IEnumerable<MeasurementLogEntry> entries) =>
        entries.SelectMany(e => e.Cameras.Select(c => new CameraRow(e, c))).ToList();

    public static List<PairRow> PairRows(IEnumerable<MeasurementLogEntry> entries) =>
        entries.SelectMany(e => e.CameraPairs.Select(p => new PairRow(e, p))).ToList();

    public static List<DaRow> DaRows(IEnumerable<MeasurementLogEntry> entries) =>
        entries.SelectMany(e => e.DepthAnything.Select(d => new DaRow(e, d))).ToList();

    public static List<TextRow> TextRows(IEnumerable<MeasurementLogEntry> entries) =>
        entries.SelectMany(e =>
            e.Methods.SelectMany(m => m.Warnings.Select(w => new TextRow(e, m.MethodName, "Warning", w)))
                .Concat(e.Findings.Select(f => new TextRow(e, "Combined", "Finding", f)))
                .Concat(e.Cameras.SelectMany(c => c.Warnings.Select(w => new TextRow(e, c.Label, "Calibration warning", w))))
                .Concat(string.IsNullOrWhiteSpace(e.OperatorNote) ? [] : [new TextRow(e, "", "Operator note", e.OperatorNote!)]))
        .ToList();

    public static List<LogStatisticsRow> Statistics(IEnumerable<MeasurementLogEntry> entries)
    {
        var rows = new List<LogStatisticsRow>();
        var groups = entries
            .SelectMany(e => e.Methods.Where(m => m.Succeeded).Select(m => (e, m)))
            .GroupBy(x => (x.e.ObjectCategory, x.m.MethodName))
            .OrderBy(g => g.Key.ObjectCategory).ThenBy(g => g.Key.MethodName);
        foreach (var g in groups)
        {
            var ms = g.Select(x => x.m).ToList();
            var known = g.Where(x => x.e.Known is not null).ToList();
            var absErr = known.SelectMany(x => new[]
            {
                Math.Abs(x.m.LengthMm - x.e.Known!.LengthMm), Math.Abs(x.m.WidthMm - x.e.Known.WidthMm), Math.Abs(x.m.HeightMm - x.e.Known.HeightMm)
            }).ToList();
            var pctErr = known.SelectMany(x => new[]
            {
                Math.Abs(Pct(x.m.LengthMm, x.e.Known!.LengthMm)), Math.Abs(Pct(x.m.WidthMm, x.e.Known.WidthMm)), Math.Abs(Pct(x.m.HeightMm, x.e.Known.HeightMm))
            }).Where(v => !double.IsNaN(v)).ToList();
            rows.Add(new LogStatisticsRow(
                g.Key.ObjectCategory, g.Key.MethodName, ms.Count, ms.Count(m => m.IsValid),
                ms.Average(m => m.LengthMm), ms.Average(m => m.WidthMm), ms.Average(m => m.HeightMm),
                Std(ms.Select(m => m.LengthMm)), Std(ms.Select(m => m.WidthMm)), Std(ms.Select(m => m.HeightMm)),
                ms.Min(m => m.LengthMm), ms.Max(m => m.LengthMm), ms.Min(m => m.WidthMm), ms.Max(m => m.WidthMm), ms.Min(m => m.HeightMm), ms.Max(m => m.HeightMm),
                ms.Average(m => m.BoxVolumeLitres), Mean(ms.Select(m => m.OccupiedVolumeLitres)),
                known.Count,
                known.Count > 0 ? known.Average(x => Math.Abs(x.m.LengthMm - x.e.Known!.LengthMm)) : double.NaN,
                known.Count > 0 ? known.Average(x => Math.Abs(x.m.WidthMm - x.e.Known!.WidthMm)) : double.NaN,
                known.Count > 0 ? known.Average(x => Math.Abs(x.m.HeightMm - x.e.Known!.HeightMm)) : double.NaN,
                pctErr.Count > 0 ? pctErr.Average() : double.NaN,
                absErr.Count > 0 ? absErr.Max() : double.NaN));
        }
        return rows;
    }

    private static double Std(IEnumerable<double> values)
    {
        var v = values.Where(x => !double.IsNaN(x)).ToList();
        if (v.Count < 2) return v.Count == 1 ? 0 : double.NaN;
        double m = v.Average();
        return Math.Sqrt(v.Sum(x => (x - m) * (x - m)) / (v.Count - 1));
    }

    private static double Mean(IEnumerable<double> values)
    {
        var v = values.Where(x => !double.IsNaN(x)).ToList();
        return v.Count > 0 ? v.Average() : double.NaN;
    }

    // ------------------------------------------------------------------ CSV

    /// <summary>
    /// Writes the log as CSV: <paramref name="path"/> holds one row per measurement and method (the main table);
    /// sibling files hold the summary, calibration, camera pairs, Depth Anything diagnostics, warnings and statistics.
    /// With <paramref name="pointCloudsFolder"/> set, every stored point cloud is also written as CSV there.
    /// Returns every file written.
    /// </summary>
    public static List<string> ExportCsv(string path, IReadOnlyList<MeasurementLogEntry> entries, Func<MeasurementLogEntry, MethodLogRecord, string?>? cloudPath = null, string? pointCloudsFolder = null)
    {
        string dir = Path.GetDirectoryName(Path.GetFullPath(path))!;
        string stem = Path.GetFileNameWithoutExtension(path);
        Directory.CreateDirectory(dir);
        var files = new List<string>();
        void Write<T>(string file, IReadOnlyList<LogColumn<T>> cols, IEnumerable<T> rows)
        {
            File.WriteAllText(file, BuildCsv(cols, rows), new UTF8Encoding(encoderShouldEmitUTF8Identifier: true));
            files.Add(file);
        }
        Write(path, MethodColumns, MethodRows(entries));
        Write(Path.Combine(dir, $"{stem}_summary.csv"), SummaryColumns, entries);
        Write(Path.Combine(dir, $"{stem}_calibration.csv"), CalibrationColumns, CameraRows(entries));
        Write(Path.Combine(dir, $"{stem}_camera_distances.csv"), PairColumns, PairRows(entries));
        Write(Path.Combine(dir, $"{stem}_depth_anything_v3.csv"), DepthAnythingColumns, DaRows(entries));
        Write(Path.Combine(dir, $"{stem}_silhouette.csv"), SilhouetteColumns, SilRows(entries));
        Write(Path.Combine(dir, $"{stem}_warnings.csv"), TextColumns, TextRows(entries));
        Write(Path.Combine(dir, $"{stem}_statistics.csv"), StatisticsColumns, Statistics(entries));

        if (pointCloudsFolder is not null && cloudPath is not null)
            files.AddRange(ExportPointCloudsCsv(pointCloudsFolder, entries, cloudPath));
        return files;
    }

    /// <summary>Every stored point cloud as <c>&lt;time&gt;_&lt;id&gt;_&lt;method&gt;.csv</c> (x_mm, y_mm, z_mm, r, g, b).</summary>
    public static List<string> ExportPointCloudsCsv(string folder, IEnumerable<MeasurementLogEntry> entries, Func<MeasurementLogEntry, MethodLogRecord, string?> cloudPath)
    {
        Directory.CreateDirectory(folder);
        var files = new List<string>();
        foreach (var e in entries)
        {
            foreach (var m in e.Methods.Where(m => m.Method != LoggedMethod.CombinedFinal))
            {
                if (cloudPath(e, m) is not { } ply) continue;
                var cloud = PointCloudFile.ReadPly(ply);
                string file = Path.Combine(folder, $"{e.TimestampUtc.ToLocalTime():yyyyMMdd_HHmmss}_{e.Id.ToString("N")[..8]}_{m.Method.ToString().ToLowerInvariant()}.csv");
                using (var w = new StreamWriter(file, false, new UTF8Encoding(false))) PointCloudFile.WriteCsv(w, cloud);
                files.Add(file);
            }
        }
        return files;
    }

    public static string BuildCsv<T>(IReadOnlyList<LogColumn<T>> cols, IEnumerable<T> rows)
    {
        var sb = new StringBuilder();
        sb.AppendLine(string.Join(",", cols.Select(c => Escape(c.Header))));
        foreach (var row in rows)
            sb.AppendLine(string.Join(",", cols.Select(c => Escape(CsvValue(c.Value(row))))));
        return sb.ToString();
    }

    private static string CsvValue(object? v) => v switch
    {
        null => string.Empty,
        double d when double.IsNaN(d) || double.IsInfinity(d) => string.Empty,
        double d => d.ToString("0.####", Inv),
        float f => f.ToString("0.####", Inv),
        DateTime dt => dt.ToString("yyyy-MM-dd HH:mm:ss", Inv),
        IFormattable f => f.ToString(null, Inv),
        _ => v.ToString() ?? string.Empty
    };

    private static string Escape(string s) =>
        s.IndexOfAny([',', '"', '\n', '\r']) >= 0 ? "\"" + s.Replace("\"", "\"\"") + "\"" : s;

    // ------------------------------------------------------------------ Excel

    /// <summary>
    /// Writes the log as one Excel workbook: Summary, Measurements (every method, external + main body), Statistics,
    /// ArUco Calibration, Camera Distances, Depth Anything V3, Warnings & Findings and a Point Clouds index. With
    /// <paramref name="includePointClouds"/>, each stored cloud also gets its own sheet (up to Excel's row limit).
    /// </summary>
    public static void ExportExcel(string path, IReadOnlyList<MeasurementLogEntry> entries, Func<MeasurementLogEntry, MethodLogRecord, string?>? cloudPath = null, bool includePointClouds = false)
    {
        using var wb = new XLWorkbook();
        AddSheet(wb, "Summary", SummaryColumns, entries);
        AddSheet(wb, "Measurements", MethodColumns, MethodRows(entries));
        AddSheet(wb, "Statistics", StatisticsColumns, Statistics(entries));
        AddSheet(wb, "ArUco Calibration", CalibrationColumns, CameraRows(entries));
        AddSheet(wb, "Camera Distances", PairColumns, PairRows(entries));
        AddSheet(wb, "Depth Anything V3", DepthAnythingColumns, DaRows(entries));
        AddSheet(wb, "Silhouette", SilhouetteColumns, SilRows(entries));
        AddSheet(wb, "Warnings & Findings", TextColumns, TextRows(entries));

        var index = new List<(MeasurementLogEntry E, MethodLogRecord M, string? Path)>();
        foreach (var e in entries)
            foreach (var m in e.Methods.Where(m => m.Method != LoggedMethod.CombinedFinal && m.PointCloudFile is not null))
                index.Add((e, m, cloudPath?.Invoke(e, m)));
        var indexCols = new List<LogColumn<(MeasurementLogEntry E, MethodLogRecord M, string? Path)>>
        {
            new("Entry ID", r => r.E.Id.ToString("N")[..8].ToUpperInvariant()),
            new("Date / time (local)", r => r.E.TimestampUtc.ToLocalTime().DateTime, "yyyy-mm-dd hh:mm:ss"),
            new("Object type", r => r.E.ObjectCategory),
            new("Method", r => r.M.MethodName),
            new("Points", r => r.M.PointCloudPoints),
            new("Units / frame", r => "mm, ArUco world frame (floor Z = 0)"),
            new("PLY file", r => r.Path ?? r.M.PointCloudFile),
            new("Sheet", r => null),
        };
        var idxSheet = AddSheet(wb, "Point Clouds", indexCols, index);

        if (includePointClouds && cloudPath is not null)
        {
            int n = 0;
            for (int i = 0; i < index.Count; i++)
            {
                if (index[i].Path is not { } ply) continue;
                var cloud = PointCloudFile.ReadPly(ply);
                if (cloud.Count == 0 || cloud.Count > PointCloudFile.ExcelMaxRows) continue;
                string name = $"PC{++n} {Short(index[i].M.Method)} {index[i].E.Id.ToString("N")[..6]}";
                var ws = wb.Worksheets.Add(name);
                var header = cloud.HasColors ? new[] { "x (mm)", "y (mm)", "z (mm)", "r", "g", "b" } : ["x (mm)", "y (mm)", "z (mm)"];
                for (int c = 0; c < header.Length; c++) ws.Cell(1, c + 1).Value = header[c];
                var data = new object[cloud.Count][];
                for (int k = 0; k < cloud.Count; k++)
                {
                    var p = cloud.PointsMm[k];
                    data[k] = cloud.HasColors
                        ? [Math.Round(p.X, 2), Math.Round(p.Y, 2), Math.Round(p.Z, 2), cloud.ColorsRgb![k * 3], cloud.ColorsRgb[(k * 3) + 1], cloud.ColorsRgb[(k * 3) + 2]]
                        : [Math.Round(p.X, 2), Math.Round(p.Y, 2), Math.Round(p.Z, 2)];
                }
                ws.Cell(2, 1).InsertData(data);
                ws.Row(1).Style.Font.Bold = true;
                ws.SheetView.FreezeRows(1);
                idxSheet.Cell(i + 2, indexCols.Count).Value = name;
            }
        }

        wb.SaveAs(path);
    }

    private static string Short(LoggedMethod m) => m switch
    {
        LoggedMethod.RealSense => "RS",
        LoggedMethod.DepthAnythingV3 => "DA3",
        LoggedMethod.Combined => "COMB",
        LoggedMethod.Silhouette => "SIL",
        _ => "FINAL"
    };

    private static IXLWorksheet AddSheet<T>(XLWorkbook wb, string name, IReadOnlyList<LogColumn<T>> cols, IEnumerable<T> rows)
    {
        var ws = wb.Worksheets.Add(name);
        for (int c = 0; c < cols.Count; c++) ws.Cell(1, c + 1).Value = cols[c].Header;
        int r = 2;
        foreach (var row in rows)
        {
            for (int c = 0; c < cols.Count; c++)
            {
                var cell = ws.Cell(r, c + 1);
                switch (cols[c].Value(row))
                {
                    case null: break;
                    case double d when double.IsNaN(d) || double.IsInfinity(d): break;
                    case double d: cell.Value = d; break;
                    case float f: cell.Value = f; break;
                    case int i: cell.Value = i; break;
                    case long l: cell.Value = l; break;
                    case DateTime dt: cell.Value = dt; break;
                    case bool b: cell.Value = b ? "yes" : "no"; break;
                    case var o: cell.Value = o.ToString(); break;
                }
                if (cols[c].Format is { } fmt) cell.Style.NumberFormat.Format = fmt;
            }
            r++;
        }
        var head = ws.Range(1, 1, 1, Math.Max(1, cols.Count));
        head.Style.Font.Bold = true;
        head.Style.Fill.BackgroundColor = XLColor.FromHtml("#1F2A37");
        head.Style.Font.FontColor = XLColor.White;
        head.Style.Alignment.WrapText = true;
        ws.SheetView.FreezeRows(1);
        if (r > 2) ws.Range(1, 1, r - 1, cols.Count).SetAutoFilter();
        for (int c = 1; c <= cols.Count; c++) ws.Column(c).Width = Math.Clamp(cols[c - 1].Header.Length + 2, 10, 34);
        return ws;
    }
}
