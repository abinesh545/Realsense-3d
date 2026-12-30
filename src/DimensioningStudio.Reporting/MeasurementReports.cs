using System.Globalization;
using System.Net;
using System.Text;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Reporting;

/// <summary>
/// Optional context for measurement reports: calibration profile metadata and JPEG snapshot bytes.
/// </summary>
public sealed record ReportOptions(
    CalibrationProfile? Calibration = null,
    byte[]? SnapshotJpegBytes = null);

/// <summary>
/// Facade for all Phase 7 exports: CSV, JSON, self-contained HTML report and PDF report.
/// </summary>
public static class MeasurementReportService
{
    private static readonly UTF8Encoding Utf8Bom = new(encoderShouldEmitUTF8Identifier: true);
    private static readonly UTF8Encoding Utf8NoBom = new(encoderShouldEmitUTF8Identifier: false);

    public static void ExportCsv(string path, IEnumerable<MeasurementResult> records)
    {
        EnsureDirectory(path);
        File.WriteAllText(path, MeasurementCsvExporter.BuildCsv(records), Utf8Bom);
    }

    public static void ExportJson(string path, IEnumerable<MeasurementResult> records)
    {
        EnsureDirectory(path);
        File.WriteAllText(path, MeasurementJsonExporter.BuildJson(records), Utf8NoBom);
    }

    public static void ExportHtml(string path, MeasurementResult result, ReportOptions? options = null)
    {
        EnsureDirectory(path);
        File.WriteAllText(path, BuildHtml(result, options), Utf8NoBom);
    }

    public static void ExportPdf(string path, MeasurementResult result, ReportOptions? options = null)
    {
        EnsureDirectory(path);
        File.WriteAllBytes(path, BuildPdf(result, options));
    }

    // ------------------------------------------------------------------ HTML report

    public static string BuildHtml(MeasurementResult r, ReportOptions? options = null)
    {
        options ??= new ReportOptions();
        var inv = CultureInfo.InvariantCulture;
        string idShort = r.MeasurementId.ToString("N")[..8].ToUpperInvariant();
        string statusColor = r.IsValid ? "#15803d" : "#b45309";
        string statusBg = r.IsValid ? "#dcfce7" : "#fef3c7";
        string statusText = r.IsValid ? "VALID — PASSED AUTOMATED QUALITY CHECKS" : "FLAGGED — REVIEW WARNINGS BEFORE USE";

        var sb = new StringBuilder(8192);
        sb.Append("""
            <!DOCTYPE html>
            <html lang="en">
            <head>
            <meta charset="utf-8" />
            <meta name="viewport" content="width=device-width, initial-scale=1" />
            <title>
            """);
        sb.Append(WebUtility.HtmlEncode($"Measurement Report {idShort}"));
        sb.Append("""
            </title>
            <style>
              :root { color-scheme: light; }
              * { box-sizing: border-box; }
              body { font-family: "Segoe UI", Arial, sans-serif; color: #0f172a; margin: 0; background: #f1f5f9; }
              .page { max-width: 860px; margin: 24px auto; background: #fff; padding: 36px 42px; border: 1px solid #cbd5e1; }
              .brand { font-size: 11px; letter-spacing: 1.5px; color: #1d4ed8; font-weight: 700; }
              h1 { font-size: 26px; margin: 4px 0 2px; }
              .sub { color: #475569; font-size: 13px; margin-bottom: 16px; }
              .badge { display: inline-block; padding: 6px 12px; border-radius: 4px; font-weight: 700; font-size: 12px; margin-bottom: 18px; }
              h2 { font-size: 13px; text-transform: uppercase; letter-spacing: 0.8px; color: #1d4ed8; border-bottom: 1px solid #cbd5e1; padding-bottom: 5px; margin: 24px 0 10px; }
              table { border-collapse: collapse; width: 100%; font-size: 13px; margin-bottom: 10px; }
              th, td { text-align: left; padding: 7px 9px; border-bottom: 1px solid #e2e8f0; }
              th { background: #f8fafc; color: #475569; font-size: 11px; text-transform: uppercase; letter-spacing: 0.5px; }
              td.num, th.num { text-align: right; font-family: Consolas, "Cascadia Mono", monospace; }
              .kv td:first-child { width: 34%; color: #475569; font-weight: 600; }
              .warn { background: #fffbeb; border: 1px solid #f59e0b; border-radius: 4px; padding: 10px 12px; font-size: 12.5px; margin-bottom: 8px; }
              .note { background: #f8fafc; border: 1px solid #cbd5e1; border-radius: 4px; padding: 10px 12px; font-size: 12px; color: #334155; white-space: pre-wrap; }
              .snapshot { max-width: 100%; border: 1px solid #cbd5e1; border-radius: 4px; display: block; }
              .muted { color: #64748b; font-size: 11.5px; }
              footer { margin-top: 28px; padding-top: 10px; border-top: 1px solid #cbd5e1; color: #64748b; font-size: 11px; }
              @media print { body { background: #fff; } .page { border: 0; margin: 0; max-width: none; padding: 10mm; } }
            </style>
            </head>
            <body>
            <div class="page">
            """);

        sb.Append("<div class=\"brand\">3D DIMENSIONING STUDIO &bull; INTEL REALSENSE D405</div>");
        sb.Append("<h1>Measurement Report</h1>");
        sb.Append($"<div class=\"sub\">Report <strong>{idShort}</strong> &bull; {r.TimestampUtc.ToUniversalTime().ToString("yyyy-MM-dd HH:mm:ss", inv)} UTC &bull; {WebUtility.HtmlEncode(r.ObjectCategory)}</div>");
        sb.Append($"<div class=\"badge\" style=\"color:{statusColor};background:{statusBg};\">{WebUtility.HtmlEncode(statusText)}</div>");

        // Overview
        sb.Append("<h2>Measurement Overview</h2><table class=\"kv\">");
        AppendKv(sb, "Measurement ID", r.MeasurementId.ToString());
        AppendKv(sb, "Timestamp (UTC)", r.TimestampUtc.ToUniversalTime().ToString("yyyy-MM-dd HH:mm:ss", inv));
        AppendKv(sb, "Object category", r.ObjectCategory);
        AppendKv(sb, "Measurement mode", r.Mode == MeasurementMode.MainBodyDimensions ? "Main Body Dimensions" : "External Dimensions");
        AppendKv(sb, "Camera serial", r.CameraSerialNumber);
        AppendKv(sb, "Calibration profile", r.CalibrationProfileId?.ToString() ?? "—");
        if (options.Calibration is { } cal)
            AppendKv(sb, "Calibration status", cal.Status.ToString());
        AppendKv(sb, "Segmentation backend", r.SegmentationBackend ?? "Rectangular OBB pipeline (no segmentation)");
        AppendKv(sb, "AI segmentation used", r.IsAiSegmented ? "Yes (AI saliency gated by depth)" : "No");
        AppendKv(sb, "Operator boundary correction", r.OperatorCorrected ? "Yes" : "No");
        sb.Append("</table>");

        // Dimensions
        sb.Append("<h2>Measured Dimensions — External (Overall)</h2>");
        AppendDimensionTable(sb, r.LengthMm, r.WidthMm, r.HeightMm, r.BoundingBoxVolumeLitres, r.Quality?.EstimatedUncertaintyMm);

        if (r.MainBody is { } mb)
        {
            sb.Append("<h2>Main-Body Dimensions (Automated Estimate)</h2>");
            AppendDimensionTable(sb, mb.LengthMm, mb.WidthMm, mb.HeightMm, mb.VolumeLitres, null);
            sb.Append($"<div class=\"muted\">Main body isolated at {mb.BaseHeightMm.ToString("F0", inv)}–{(mb.BaseHeightMm + mb.HeightMm).ToString("F0", inv)} mm above the calibrated floor from {mb.PointCount.ToString("N0", inv)} points. Excludes thin protrusions (wheels, handles, straps).</div>");
        }
        else
        {
            sb.Append("<div class=\"muted\">No separate main-body isolation was produced for this measurement (rectangular pipeline or no stable dense bulk detected).</div>");
        }

        // Quality
        sb.Append("<h2>Quality &amp; Validation</h2><table class=\"kv\">");
        AppendKv(sb, "Valid depth coverage", $"{r.ValidDepthPercentage.ToString("F1", inv)} %");
        AppendKv(sb, "Object point count", r.ObjectPointCount.ToString("N0", inv));
        if (r.Quality is { } q)
        {
            AppendKv(sb, "Frame-to-frame repeatability spread", $"{q.RepeatabilitySpreadMm.ToString("F2", inv)} mm");
            AppendKv(sb, "Estimated uncertainty", $"± {q.EstimatedUncertaintyMm.ToString("F1", inv)} mm (conservative estimate)");
            AppendKv(sb, "Boundary completeness", q.IsBoundaryComplete ? "Complete" : "Truncated / touches frame edge");
            AppendKv(sb, "Working range", $"{(q.IsWithinWorkingRange ? "Within range" : "Outside range")} — median object distance {q.MedianObjectDistanceMeters.ToString("F3", inv)} m");
            AppendKv(sb, "Calibration status at capture", q.CalibrationStatus.ToString());
        }
        sb.Append("</table>");

        if (r.Quality is { Warnings.Count: > 0 } qw)
        {
            sb.Append("<h2>Warnings &amp; Limitations</h2>");
            foreach (string w in qw.Warnings)
                sb.Append($"<div class=\"warn\">{WebUtility.HtmlEncode(w)}</div>");
        }

        // Snapshot
        sb.Append("<h2>Captured RGB Snapshot</h2>");
        string? dataUri = BuildSnapshotDataUri(r, options);
        if (dataUri is not null)
            sb.Append($"<img class=\"snapshot\" alt=\"Captured RGB snapshot\" src=\"{dataUri}\" />");
        else
            sb.Append("<div class=\"muted\">No embedded RGB snapshot is available for this record.</div>");

        // Notes
        sb.Append("<h2>Validation Notes</h2>");
        sb.Append($"<div class=\"note\">{WebUtility.HtmlEncode(r.ValidationNotes ?? "—")}</div>");

        sb.Append("<footer>Automated geometric measurement generated by 3D Dimensioning Studio. Dimensions are derived from calibrated depth data and must be verified against traceable physical references before commercial or legal use. Bounding-box volume is L × W × H and is not a measured liquid/package displacement volume.</footer>");
        sb.Append("</div></body></html>");
        return sb.ToString();
    }

    private static void AppendKv(StringBuilder sb, string key, string value)
        => sb.Append($"<tr><td>{WebUtility.HtmlEncode(key)}</td><td>{WebUtility.HtmlEncode(value)}</td></tr>");

    private static void AppendDimensionTable(StringBuilder sb, double lengthMm, double widthMm, double heightMm, double volumeLitres, double? uncertaintyMm)
    {
        var inv = CultureInfo.InvariantCulture;
        sb.Append("<table><thead><tr><th>Dimension</th><th class=\"num\">Millimetres</th><th class=\"num\">Centimetres</th><th class=\"num\">Inches</th></tr></thead><tbody>");
        AppendDimRow(sb, "Length (L)", lengthMm);
        AppendDimRow(sb, "Width (W)", widthMm);
        AppendDimRow(sb, "Height (H)", heightMm);
        sb.Append("</tbody></table>");
        sb.Append($"<div class=\"muted\">Bounding-box volume: <strong>{volumeLitres.ToString("F2", inv)} L</strong>");
        if (uncertaintyMm is { } u) sb.Append($" &bull; Conservative uncertainty estimate: ± {u.ToString("F1", inv)} mm");
        sb.Append("</div>");
    }

    private static void AppendDimRow(StringBuilder sb, string label, double mm)
    {
        var inv = CultureInfo.InvariantCulture;
        sb.Append($"<tr><td>{label}</td><td class=\"num\">{mm.ToString("F1", inv)}</td><td class=\"num\">{(mm / 10.0).ToString("F2", inv)}</td><td class=\"num\">{(mm / 25.4).ToString("F2", inv)}</td></tr>");
    }

    // ------------------------------------------------------------------ PDF report

    public static byte[] BuildPdf(MeasurementResult r, ReportOptions? options = null)
    {
        options ??= new ReportOptions();
        var inv = CultureInfo.InvariantCulture;
        string idShort = r.MeasurementId.ToString("N")[..8].ToUpperInvariant();
        var pdf = new PdfDocumentWriter();
        pdf.SetFooter($"3D Dimensioning Studio — Measurement Report {idShort} — verify against traceable references before commercial use");

        // Header band
        pdf.DrawRect(PdfDocumentWriter.MarginLeft, PdfDocumentWriter.MarginTop - 8, pdf.ContentWidth, 4, PdfColor.Accent);
        pdf.AddSpacer(4);
        pdf.WriteParagraph("3D DIMENSIONING STUDIO  •  INTEL REALSENSE D405", 8.5, bold: true, PdfColor.Accent, spaceAfter: 2);
        pdf.WriteParagraph("Measurement Report", 22, bold: true, PdfColor.Ink, spaceAfter: 2);
        pdf.WriteParagraph($"Report {idShort}  •  {r.TimestampUtc.ToUniversalTime().ToString("yyyy-MM-dd HH:mm:ss", inv)} UTC  •  {r.ObjectCategory}", 9.5, color: PdfColor.Muted, spaceAfter: 8);

        string status = r.IsValid
            ? "VALID — passed automated geometric quality checks"
            : "FLAGGED — review warnings before relying on these dimensions";
        pdf.WriteCallout(status, r.IsValid ? new PdfColor(0.90, 0.97, 0.92) : PdfColor.WarnPanel, r.IsValid ? PdfColor.Good : PdfColor.Warn);

        // Overview
        pdf.WriteSectionTitle("Measurement overview");
        pdf.WriteKeyValue("Measurement ID", r.MeasurementId.ToString());
        pdf.WriteKeyValue("Timestamp (UTC)", r.TimestampUtc.ToUniversalTime().ToString("yyyy-MM-dd HH:mm:ss", inv));
        pdf.WriteKeyValue("Object category", r.ObjectCategory);
        pdf.WriteKeyValue("Measurement mode", r.Mode == MeasurementMode.MainBodyDimensions ? "Main Body Dimensions" : "External Dimensions");
        pdf.WriteKeyValue("Camera serial", r.CameraSerialNumber);
        pdf.WriteKeyValue("Calibration profile", r.CalibrationProfileId?.ToString() ?? "—");
        if (options.Calibration is { } cal)
            pdf.WriteKeyValue("Calibration status", cal.Status.ToString());
        pdf.WriteKeyValue("Segmentation backend", r.SegmentationBackend ?? "Rectangular OBB pipeline (no segmentation)");
        pdf.WriteKeyValue("AI segmentation used", r.IsAiSegmented ? "Yes (AI saliency gated by calibrated depth)" : "No");
        pdf.WriteKeyValue("Operator boundary correction", r.OperatorCorrected ? "Yes" : "No");

        // Dimensions
        pdf.WriteSectionTitle("Measured dimensions — external (overall)");
        var dimHeaders = new[] { "Dimension", "Millimetres (mm)", "Centimetres (cm)", "Inches (in)" };
        var dimFractions = new[] { 0.34, 0.22, 0.22, 0.22 };
        var extRows = new List<string[]>
        {
            new[] { "Length (L)", r.LengthMm.ToString("F1", inv), (r.LengthMm / 10.0).ToString("F2", inv), (r.LengthMm / 25.4).ToString("F2", inv) },
            new[] { "Width (W)", r.WidthMm.ToString("F1", inv), (r.WidthMm / 10.0).ToString("F2", inv), (r.WidthMm / 25.4).ToString("F2", inv) },
            new[] { "Height (H)", r.HeightMm.ToString("F1", inv), (r.HeightMm / 10.0).ToString("F2", inv), (r.HeightMm / 25.4).ToString("F2", inv) }
        };
        pdf.WriteTable(dimHeaders, extRows, dimFractions);
        string volumeLine = $"Bounding-box volume: {r.BoundingBoxVolumeLitres.ToString("F2", inv)} L (L × W × H; not a measured displacement volume).";
        if (r.Quality is { EstimatedUncertaintyMm: > 0 } uq)
            volumeLine += $" Conservative uncertainty estimate: ± {uq.EstimatedUncertaintyMm.ToString("F1", inv)} mm.";
        pdf.WriteParagraph(volumeLine, 8.8, color: PdfColor.Muted, spaceAfter: 6);

        if (r.MainBody is { } mb)
        {
            pdf.WriteSectionTitle("Main-body dimensions (automated estimate)");
            var mbRows = new List<string[]>
            {
                new[] { "Length (L)", mb.LengthMm.ToString("F1", inv), (mb.LengthMm / 10.0).ToString("F2", inv), (mb.LengthMm / 25.4).ToString("F2", inv) },
                new[] { "Width (W)", mb.WidthMm.ToString("F1", inv), (mb.WidthMm / 10.0).ToString("F2", inv), (mb.WidthMm / 25.4).ToString("F2", inv) },
                new[] { "Height (H)", mb.HeightMm.ToString("F1", inv), (mb.HeightMm / 10.0).ToString("F2", inv), (mb.HeightMm / 25.4).ToString("F2", inv) }
            };
            pdf.WriteTable(dimHeaders, mbRows, dimFractions);
            pdf.WriteParagraph(
                $"Main-body volume: {mb.VolumeLitres.ToString("F2", inv)} L. Isolated at {mb.BaseHeightMm.ToString("F0", inv)}–{(mb.BaseHeightMm + mb.HeightMm).ToString("F0", inv)} mm above the calibrated floor from {mb.PointCount.ToString("N0", inv)} points; excludes thin protrusions (wheels, handles, straps).",
                8.8, color: PdfColor.Muted, spaceAfter: 6);
        }

        // Quality
        pdf.WriteSectionTitle("Quality & validation");
        pdf.WriteKeyValue("Valid depth coverage", $"{r.ValidDepthPercentage.ToString("F1", inv)} %");
        pdf.WriteKeyValue("Object point count", r.ObjectPointCount.ToString("N0", inv));
        if (r.Quality is { } q)
        {
            pdf.WriteKeyValue("Repeatability spread", $"{q.RepeatabilitySpreadMm.ToString("F2", inv)} mm (frame-to-frame)");
            pdf.WriteKeyValue("Estimated uncertainty", $"± {q.EstimatedUncertaintyMm.ToString("F1", inv)} mm (conservative estimate)");
            pdf.WriteKeyValue("Boundary completeness", q.IsBoundaryComplete ? "Complete" : "Truncated / touches frame edge");
            pdf.WriteKeyValue("Working range", $"{(q.IsWithinWorkingRange ? "Within range" : "Outside range")} — median object distance {q.MedianObjectDistanceMeters.ToString("F3", inv)} m");
            pdf.WriteKeyValue("Calibration status", q.CalibrationStatus.ToString());
        }

        // Warnings
        if (r.Quality is { Warnings.Count: > 0 } qw)
        {
            pdf.WriteSectionTitle("Warnings & limitations");
            foreach (string w in qw.Warnings)
            {
                pdf.WriteCallout("• " + w, PdfColor.WarnPanel, PdfColor.Warn);
            }
        }

        // Snapshot
        pdf.WriteSectionTitle("Captured RGB snapshot");
        byte[]? jpeg = ResolveJpegSnapshot(r, options);
        if (jpeg is not null)
        {
            pdf.WriteImageJpeg(jpeg, maxHeight: 230);
        }
        else
        {
            pdf.WriteParagraph("No JPEG snapshot is embedded for this record (snapshot missing or stored as PNG — see the HTML report or snapshot file).", 9, color: PdfColor.Muted);
        }

        // Notes
        pdf.WriteSectionTitle("Validation notes");
        pdf.WriteParagraph(r.ValidationNotes ?? "—", 9.0, color: PdfColor.Ink);

        pdf.AddSpacer(6);
        pdf.WriteCallout(
            "Automated geometric measurement generated by 3D Dimensioning Studio. Dimensions are derived from calibrated depth data and must be verified against traceable physical references before commercial or legal use.",
            PdfColor.Panel, PdfColor.Muted);

        return pdf.Build();
    }

    // ------------------------------------------------------------------ snapshot helpers

    private static string? BuildSnapshotDataUri(MeasurementResult r, ReportOptions options)
    {
        if (options.SnapshotJpegBytes is { Length: > 0 } jpeg)
            return "data:image/jpeg;base64," + Convert.ToBase64String(jpeg);

        if (string.IsNullOrWhiteSpace(r.RgbSnapshotPath) || !File.Exists(r.RgbSnapshotPath))
            return null;

        try
        {
            byte[] bytes = File.ReadAllBytes(r.RgbSnapshotPath);
            string ext = Path.GetExtension(r.RgbSnapshotPath).ToLowerInvariant();
            string mime = ext switch
            {
                ".png" => "image/png",
                ".jpg" or ".jpeg" => "image/jpeg",
                _ => "application/octet-stream"
            };
            return $"data:{mime};base64,{Convert.ToBase64String(bytes)}";
        }
        catch
        {
            return null;
        }
    }

    private static byte[]? ResolveJpegSnapshot(MeasurementResult r, ReportOptions options)
    {
        if (options.SnapshotJpegBytes is { Length: > 0 } jpeg) return jpeg;
        if (string.IsNullOrWhiteSpace(r.RgbSnapshotPath) || !File.Exists(r.RgbSnapshotPath)) return null;

        string ext = Path.GetExtension(r.RgbSnapshotPath).ToLowerInvariant();
        if (ext is not (".jpg" or ".jpeg")) return null;

        try
        {
            byte[] bytes = File.ReadAllBytes(r.RgbSnapshotPath);
            if (bytes.Length > 3 && bytes[0] == 0xFF && bytes[1] == 0xD8) return bytes;
        }
        catch
        {
            // Ignore unreadable snapshot files.
        }
        return null;
    }

    private static void EnsureDirectory(string path)
    {
        string? dir = Path.GetDirectoryName(Path.GetFullPath(path));
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
    }
}
