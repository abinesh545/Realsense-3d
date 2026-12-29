using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Reporting;

/// <summary>
/// RFC 4180 CSV export of measurement records (one row per measurement, all units + metadata).
/// </summary>
public static class MeasurementCsvExporter
{
    public static readonly string[] Headers =
    [
        "MeasurementId", "TimestampUtc", "Category", "Mode",
        "LengthMm", "WidthMm", "HeightMm", "BoundingBoxVolumeLitres",
        "MainBodyLengthMm", "MainBodyWidthMm", "MainBodyHeightMm", "MainBodyVolumeLitres",
        "CameraSerial", "CalibrationProfileId", "ValidDepthPct", "IsValid",
        "ObjectPointCount", "RepeatabilitySpreadMm", "EstimatedUncertaintyMm",
        "SegmentationBackend", "IsAiSegmented", "OperatorCorrected",
        "RgbSnapshotPath", "DepthSnapshotPath", "PointCloudPath", "Notes"
    ];

    public static string BuildCsv(IEnumerable<MeasurementResult> records)
    {
        var sb = new StringBuilder();
        sb.AppendLine(string.Join(",", Headers.Select(Escape)));
        foreach (var r in records)
        {
            var q = r.Quality;
            var mb = r.MainBody;
            string[] fields =
            [
                r.MeasurementId.ToString(),
                r.TimestampUtc.ToUniversalTime().ToString("O", CultureInfo.InvariantCulture),
                r.ObjectCategory,
                r.Mode.ToString(),
                r.LengthMm.ToString("F1", CultureInfo.InvariantCulture),
                r.WidthMm.ToString("F1", CultureInfo.InvariantCulture),
                r.HeightMm.ToString("F1", CultureInfo.InvariantCulture),
                r.BoundingBoxVolumeLitres.ToString("F3", CultureInfo.InvariantCulture),
                mb is null ? "" : mb.LengthMm.ToString("F1", CultureInfo.InvariantCulture),
                mb is null ? "" : mb.WidthMm.ToString("F1", CultureInfo.InvariantCulture),
                mb is null ? "" : mb.HeightMm.ToString("F1", CultureInfo.InvariantCulture),
                mb is null ? "" : mb.VolumeLitres.ToString("F3", CultureInfo.InvariantCulture),
                r.CameraSerialNumber,
                r.CalibrationProfileId?.ToString() ?? "",
                r.ValidDepthPercentage.ToString("F1", CultureInfo.InvariantCulture),
                r.IsValid ? "true" : "false",
                r.ObjectPointCount.ToString(CultureInfo.InvariantCulture),
                q is null ? "" : q.RepeatabilitySpreadMm.ToString("F2", CultureInfo.InvariantCulture),
                q is null ? "" : q.EstimatedUncertaintyMm.ToString("F1", CultureInfo.InvariantCulture),
                r.SegmentationBackend ?? "",
                r.IsAiSegmented ? "true" : "false",
                r.OperatorCorrected ? "true" : "false",
                r.RgbSnapshotPath ?? "",
                r.DepthSnapshotPath ?? "",
                r.PointCloudPath ?? "",
                r.ValidationNotes ?? ""
            ];
            sb.AppendLine(string.Join(",", fields.Select(Escape)));
        }
        return sb.ToString();
    }

    private static string Escape(string? value)
    {
        string v = value ?? string.Empty;
        if (v.IndexOfAny([',', '"', '\r', '\n']) < 0) return v;
        return "\"" + v.Replace("\"", "\"\"") + "\"";
    }
}

/// <summary>
/// JSON export of measurement records (complete objects including bounding-box corners and quality reports).
/// </summary>
public static class MeasurementJsonExporter
{
    private static readonly JsonSerializerOptions Options = new()
    {
        WriteIndented = true,
        IncludeFields = true,
        Converters = { new JsonStringEnumConverter() }
    };

    public static string BuildJson(IEnumerable<MeasurementResult> records)
        => JsonSerializer.Serialize(records.ToList(), Options);
}
