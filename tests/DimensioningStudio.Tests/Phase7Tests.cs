using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Data;
using DimensioningStudio.Measurement;
using DimensioningStudio.Reporting;
using Xunit;

namespace DimensioningStudio.Tests;

public sealed class Phase7DatabaseAndReportingTests : IDisposable
{
    private readonly string _tempDir;

    public Phase7DatabaseAndReportingTests()
    {
        _tempDir = Path.Combine(Path.GetTempPath(), "dimstudio-tests", Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(_tempDir);
    }

    public void Dispose()
    {
        try
        {
            if (Directory.Exists(_tempDir)) Directory.Delete(_tempDir, recursive: true);
        }
        catch
        {
            // Best-effort cleanup of temp files.
        }
    }

    // ------------------------------------------------------------------ SQLite measurements

    [Fact]
    public async Task SqliteMeasurementRepository_SaveRetrieveUpdateDelete_RoundTripsFullRecord()
    {
        string dbPath = Path.Combine(_tempDir, "studio.db");
        var db = new SqliteDatabase(dbPath);
        var repo = new SqliteMeasurementRepository(db);

        var suitcase = BuildSuitcaseResult();
        var (boxCloud, boxCal) = TestScenes.BuildBoxScene(0.240f, 0.160f, 0.120f, yawDeg: 30f);
        var boxResult = new DimensionMeasurementEngine().MeasureObject(boxCloud, boxCal, TestScenes.Intrinsics(), DepthQualityMetrics.Empty);
        Assert.True(boxResult.IsValid, boxResult.ValidationNotes);

        var t0 = new DateTimeOffset(2026, 12, 20, 10, 0, 0, TimeSpan.Zero);
        var r1 = suitcase with
        {
            TimestampUtc = t0,
            RgbSnapshotPath = @"C:\snap\a.jpg",
            DepthSnapshotPath = @"C:\snap\a-depth.png",
            PointCloudPath = @"C:\cloud\a.ply"
        };
        var r2 = boxResult with { TimestampUtc = t0.AddHours(1) };
        var r3 = suitcase with { TimestampUtc = t0.AddHours(2), MeasurementId = Guid.NewGuid() };

        await repo.SaveAsync(r1);
        await repo.SaveAsync(r2);
        await repo.SaveAsync(r3);

        var recent = await repo.GetRecentAsync(10);
        Assert.Equal(3, recent.Count);
        Assert.Equal([r3.MeasurementId, r2.MeasurementId, r1.MeasurementId], recent.Select(r => r.MeasurementId).ToArray());

        var loaded = recent[2];
        Assert.Equal(r1.MeasurementId, loaded.MeasurementId);
        Assert.Equal(r1.TimestampUtc, loaded.TimestampUtc);
        Assert.Equal(r1.ObjectCategory, loaded.ObjectCategory);
        Assert.Equal(r1.Mode, loaded.Mode);
        Assert.Equal(r1.LengthMm, loaded.LengthMm, 3);
        Assert.Equal(r1.WidthMm, loaded.WidthMm, 3);
        Assert.Equal(r1.HeightMm, loaded.HeightMm, 3);
        Assert.Equal(r1.CameraSerialNumber, loaded.CameraSerialNumber);
        Assert.Equal(r1.CalibrationProfileId, loaded.CalibrationProfileId);
        Assert.Equal(r1.IsValid, loaded.IsValid);
        Assert.Equal(r1.ValidationNotes, loaded.ValidationNotes);
        Assert.Equal(r1.RgbSnapshotPath, loaded.RgbSnapshotPath);
        Assert.Equal(r1.DepthSnapshotPath, loaded.DepthSnapshotPath);
        Assert.Equal(r1.PointCloudPath, loaded.PointCloudPath);
        Assert.Equal(r1.SegmentationBackend, loaded.SegmentationBackend);
        Assert.Equal(r1.IsAiSegmented, loaded.IsAiSegmented);
        Assert.Equal(r1.OperatorCorrected, loaded.OperatorCorrected);

        Assert.NotNull(loaded.MainBody);
        Assert.Equal(r1.MainBody!.LengthMm, loaded.MainBody!.LengthMm, 3);
        Assert.Equal(r1.MainBody.WidthMm, loaded.MainBody.WidthMm, 3);
        Assert.Equal(r1.MainBody.HeightMm, loaded.MainBody.HeightMm, 3);
        Assert.Equal(r1.MainBody.BaseHeightMm, loaded.MainBody.BaseHeightMm, 3);
        Assert.Equal(r1.MainBody.PointCount, loaded.MainBody.PointCount);

        Assert.NotNull(loaded.BoundingBox);
        Assert.Equal(8, loaded.BoundingBox!.CornersCameraMeters.Length);
        for (int i = 0; i < 8; i++)
        {
            Assert.Equal(r1.BoundingBox!.CornersCameraMeters[i].X, loaded.BoundingBox.CornersCameraMeters[i].X, 4);
            Assert.Equal(r1.BoundingBox.CornersCameraMeters[i].Y, loaded.BoundingBox.CornersCameraMeters[i].Y, 4);
            Assert.Equal(r1.BoundingBox.CornersCameraMeters[i].Z, loaded.BoundingBox.CornersCameraMeters[i].Z, 4);
        }
        Assert.Equal(r1.Quality!.EstimatedUncertaintyMm, loaded.Quality!.EstimatedUncertaintyMm, 2);
        Assert.Equal(r1.Quality.Warnings, loaded.Quality.Warnings);

        // Upsert keeps a single row per measurement id.
        var updated = r1 with { ValidationNotes = "Operator reviewed and annotated." };
        await repo.SaveAsync(updated);
        recent = await repo.GetRecentAsync(10);
        Assert.Equal(3, recent.Count);
        var reloaded = recent.Single(r => r.MeasurementId == r1.MeasurementId);
        Assert.Equal("Operator reviewed and annotated.", reloaded.ValidationNotes);

        // Reopen the database with a fresh repository instance — data must persist on disk.
        var repo2 = new SqliteMeasurementRepository(dbPath);
        var persisted = await repo2.GetRecentAsync(10);
        Assert.Equal(3, persisted.Count);
        Assert.Equal(r2.MeasurementId, persisted[1].MeasurementId);
        Assert.Equal(0, persisted[1].MainBody is null ? 0 : 1);

        await repo2.DeleteAsync(r2.MeasurementId);
        var afterDelete = await repo2.GetRecentAsync(10);
        Assert.Equal(2, afterDelete.Count);
        Assert.DoesNotContain(afterDelete, r => r.MeasurementId == r2.MeasurementId);
    }

    // ------------------------------------------------------------------ SQLite calibrations

    [Fact]
    public async Task SqliteCalibrationRepository_SavesAndReturnsLatestPerCamera()
    {
        var db = new SqliteDatabase(Path.Combine(_tempDir, "cal.db"));
        var repo = new SqliteCalibrationRepository(db);

        var (boxCloud, cal1) = TestScenes.BuildBoxScene(0.2f, 0.15f, 0.1f);
        var t1 = new DateTimeOffset(2026, 12, 1, 8, 0, 0, TimeSpan.Zero);
        var first = cal1 with { Id = Guid.NewGuid(), Name = "First", CreatedUtc = t1 };
        var validation = new ReferenceValidationResult(
            DateTimeOffset.UtcNow, new ReferenceObjectDimensions(200, 150, 100), 201, 149, 101, 1, -1, 1, 0.5, -0.67, 1.0, 900, true, "Passed");
        var second = first with
        {
            Id = Guid.NewGuid(),
            Name = "Second",
            CreatedUtc = t1.AddDays(3),
            Status = CalibrationStatus.RequiresRevalidation,
            ValidationResult = validation,
            FramesAveraged = 12
        };

        await repo.SaveAsync(first);
        await repo.SaveAsync(second);

        var latest = await repo.GetLatestForCameraAsync("TEST-BOX");
        Assert.NotNull(latest);
        Assert.Equal(second.Id, latest!.Id);
        Assert.Equal("Second", latest.Name);
        Assert.Equal(CalibrationStatus.RequiresRevalidation, latest.Status);
        Assert.Equal(first.CameraToFloorTransform4x4.Length, latest.CameraToFloorTransform4x4.Length);
        for (int i = 0; i < 16; i++) Assert.Equal(first.CameraToFloorTransform4x4[i], latest.CameraToFloorTransform4x4[i], 5);
        Assert.NotNull(latest.FloorPlane);
        Assert.Equal(first.FloorPlane!.A, latest.FloorPlane!.A, 6);
        Assert.NotNull(latest.ValidationResult);
        Assert.Equal(900, latest.ValidationResult!.ObjectPointCount);
        Assert.Equal(12, latest.FramesAveraged);
        Assert.Null(await repo.GetLatestForCameraAsync("UNKNOWN-SERIAL"));

        var all = await repo.GetAllAsync();
        Assert.Equal(2, all.Count);
        Assert.Equal(second.Id, all[0].Id);
        Assert.Equal(first.Id, all[1].Id);
    }

    // ------------------------------------------------------------------ legacy JSON migration

    [Fact]
    public async Task LegacyJsonMigrator_ImportsPhase5MeasurementAndCalibrationJson_Idempotently()
    {
        string mDir = Path.Combine(_tempDir, "legacy", "measurements");
        string cDir = Path.Combine(_tempDir, "legacy", "calibrations");
        Directory.CreateDirectory(mDir);
        Directory.CreateDirectory(cDir);

        // Phase 5 JSON record: no Phase 6 fields at all (no MainBody, SegmentationBackend, IsAiSegmented, OperatorCorrected).
        const string legacyMeasurementJson = """
            {
              "MeasurementId": "11111111-1111-1111-1111-111111111111",
              "TimestampUtc": "2026-12-19T09:30:00+00:00",
              "ObjectCategory": "Box / Package",
              "Mode": "ExternalDimensions",
              "LengthMm": 240.0,
              "WidthMm": 160.0,
              "HeightMm": 120.0,
              "CameraSerialNumber": "LEGACY-001",
              "CalibrationProfileId": null,
              "ValidDepthPercentage": 97.5,
              "IsValid": true,
              "ValidationNotes": "Legacy Phase 5 record",
              "BoundingBox": null,
              "Quality": null,
              "ObjectPointCount": 1234,
              "RgbSnapshotPath": "C:\\legacy\\snap.png",
              "DepthSnapshotPath": null,
              "PointCloudPath": null,
              "BoundingBoxVolumeLitres": 4.608,
              "LengthCm": 24.0,
              "WidthCm": 16.0,
              "HeightCm": 12.0,
              "LengthInches": 9.4488,
              "WidthInches": 6.2992,
              "HeightInches": 4.7244
            }
            """;
        File.WriteAllText(Path.Combine(mDir, "11111111111111111111111111111111.json"), legacyMeasurementJson);

        var (_, legacyCal) = TestScenes.BuildBoxScene(0.2f, 0.15f, 0.1f);
        var legacyCalOptions = new JsonSerializerOptions
        {
            WriteIndented = true,
            Converters = { new JsonStringEnumConverter() }
        };
        File.WriteAllText(Path.Combine(cDir, $"{legacyCal.Id:N}.json"), JsonSerializer.Serialize(legacyCal, legacyCalOptions));

        var db = new SqliteDatabase(Path.Combine(_tempDir, "migrated.db"));
        var migration = LegacyJsonDataMigrator.Migrate(mDir, cDir, db);

        Assert.Equal(1, migration.MeasurementsMigrated);
        Assert.Equal(1, migration.CalibrationsMigrated);
        Assert.Equal(0, migration.FilesSkipped);
        Assert.Empty(migration.Warnings);

        var measurements = await new SqliteMeasurementRepository(db).GetRecentAsync(10);
        Assert.Single(measurements);
        var m = measurements[0];
        Assert.Equal(Guid.Parse("11111111-1111-1111-1111-111111111111"), m.MeasurementId);
        Assert.Equal("LEGACY-001", m.CameraSerialNumber);
        Assert.Equal(240.0, m.LengthMm);
        Assert.Equal("Legacy Phase 5 record", m.ValidationNotes);
        Assert.Equal(1234, m.ObjectPointCount);
        Assert.Equal(@"C:\legacy\snap.png", m.RgbSnapshotPath);
        Assert.Null(m.MainBody);
        Assert.Null(m.SegmentationBackend);
        Assert.False(m.IsAiSegmented);
        Assert.False(m.OperatorCorrected);

        var calibrations = await new SqliteCalibrationRepository(db).GetAllAsync();
        Assert.Single(calibrations);
        Assert.Equal(legacyCal.Id, calibrations[0].Id);
        Assert.Equal("TEST-BOX", calibrations[0].CameraSerialNumber);

        // Running the migration again must not duplicate or overwrite anything.
        var secondRun = LegacyJsonDataMigrator.Migrate(mDir, cDir, db);
        Assert.Equal(0, secondRun.MeasurementsMigrated);
        Assert.Equal(0, secondRun.CalibrationsMigrated);
        Assert.Single(await new SqliteMeasurementRepository(db).GetRecentAsync(10));
    }

    // ------------------------------------------------------------------ CSV / JSON exports

    [Fact]
    public void CsvExporter_WritesHeaderAndEscapedRows()
    {
        var r1 = BuildSuitcaseResult() with { ValidationNotes = "Contains, comma and \"quotes\" plus\nnewline" };
        var (boxCloud, boxCal) = TestScenes.BuildBoxScene(0.240f, 0.160f, 0.120f);
        var r2 = new DimensionMeasurementEngine().MeasureObject(boxCloud, boxCal, TestScenes.Intrinsics(), DepthQualityMetrics.Empty);

        string csv = MeasurementCsvExporter.BuildCsv([r1, r2]);
        var rows = ParseCsv(csv);

        Assert.Equal(3, rows.Count);
        Assert.Equal(MeasurementCsvExporter.Headers.Length, rows[0].Count);
        Assert.Equal(MeasurementCsvExporter.Headers, rows[0]);
        Assert.All(rows, row => Assert.Equal(MeasurementCsvExporter.Headers.Length, row.Count));

        var notesIndex = Array.IndexOf(MeasurementCsvExporter.Headers, "Notes");
        var lengthIndex = Array.IndexOf(MeasurementCsvExporter.Headers, "LengthMm");
        var mainBodyLengthIndex = Array.IndexOf(MeasurementCsvExporter.Headers, "MainBodyLengthMm");
        var categoryIndex = Array.IndexOf(MeasurementCsvExporter.Headers, "Category");

        Assert.Equal(r1.ValidationNotes, rows[1][notesIndex]);
        Assert.Equal("Suitcase / Luggage", rows[1][categoryIndex]);
        Assert.Equal(r1.LengthMm.ToString("F1", CultureInfo.InvariantCulture), rows[1][lengthIndex]);
        Assert.Equal(r1.MainBody!.LengthMm.ToString("F1", CultureInfo.InvariantCulture), rows[1][mainBodyLengthIndex]);
        Assert.Equal("", rows[2][mainBodyLengthIndex]);
        Assert.Equal("Box / Package", rows[2][categoryIndex]);
    }

    [Fact]
    public void JsonExporter_RoundTripsRecords()
    {
        var r1 = BuildSuitcaseResult();
        var (boxCloud, boxCal) = TestScenes.BuildBoxScene(0.240f, 0.160f, 0.120f);
        var r2 = new DimensionMeasurementEngine().MeasureObject(boxCloud, boxCal, TestScenes.Intrinsics(), DepthQualityMetrics.Empty);

        string json = MeasurementJsonExporter.BuildJson([r1, r2]);
        var options = new JsonSerializerOptions { IncludeFields = true, Converters = { new JsonStringEnumConverter() } };
        var back = JsonSerializer.Deserialize<List<MeasurementResult>>(json, options);

        Assert.NotNull(back);
        Assert.Equal(2, back!.Count);
        Assert.Equal(r1.MeasurementId, back[0].MeasurementId);
        Assert.Equal(r1.LengthMm, back[0].LengthMm, 3);
        Assert.Equal(r1.MainBody!.LengthMm, back[0].MainBody!.LengthMm, 3);
        Assert.Equal(r2.MeasurementId, back[1].MeasurementId);
        Assert.Null(back[1].MainBody);
    }

    // ------------------------------------------------------------------ HTML report

    [Fact]
    public void HtmlReport_ContainsDimensionsWarningsAndEmbeddedSnapshot()
    {
        string snapshotPath = Path.Combine(_tempDir, "snap.jpg");
        File.WriteAllBytes(snapshotPath, Convert.FromBase64String(TinyJpegBase64));
        var result = BuildSuitcaseResult(repeatabilitySpreadMm: 25.0) with { RgbSnapshotPath = snapshotPath };

        string html = MeasurementReportService.BuildHtml(result, new ReportOptions(Calibration: null));

        Assert.Contains("<!DOCTYPE html>", html);
        Assert.Contains("Suitcase / Luggage", html);
        Assert.Contains(result.LengthMm.ToString("F1", CultureInfo.InvariantCulture), html);
        Assert.Contains(result.MainBody!.LengthMm.ToString("F1", CultureInfo.InvariantCulture), html);
        Assert.Contains("Main-Body Dimensions", html);
        Assert.Contains("frame-to-frame variation", html);
        Assert.Contains("data:image/jpeg;base64,", html);
        Assert.Contains("must be verified against traceable physical references", html);

        string outPath = Path.Combine(_tempDir, "report.html");
        MeasurementReportService.ExportHtml(outPath, result);
        Assert.True(File.Exists(outPath));
        Assert.Contains("Measurement Report", File.ReadAllText(outPath));
    }

    // ------------------------------------------------------------------ PDF report

    [Fact]
    public void PdfReport_IsStructurallyValid_EmbedsJpeg_AndPaginates()
    {
        byte[] jpeg = Convert.FromBase64String(TinyJpegBase64);
        Assert.True(PdfDocumentWriter.ReadJpegDimensions(jpeg).Width > 0);

        var result = BuildSuitcaseResult(repeatabilitySpreadMm: 18.0);
        byte[] pdf = MeasurementReportService.BuildPdf(result, new ReportOptions(Calibration: null, SnapshotJpegBytes: jpeg));

        AssertPdfStructure(pdf);
        string latin1 = Encoding.Latin1.GetString(pdf);
        Assert.Contains("/Subtype /Image", latin1);
        Assert.Contains("/Filter /DCTDecode", latin1);
        int singlePages = CountPages(latin1);
        Assert.True(singlePages >= 1);
        Assert.Equal(singlePages, CountOccurrences(latin1, "/Type /Page /Parent"));
        Assert.Contains($"(Page 1 of {singlePages})", latin1);
        Assert.Contains("Measurement Report", latin1);
        Assert.Contains("Suitcase / Luggage", latin1);
        Assert.Contains("MAIN-BODY DIMENSIONS", latin1);

        // A very long notes string must overflow onto additional pages while keeping the xref valid.
        var longResult = result with
        {
            ValidationNotes = string.Join(" ", Enumerable.Repeat("Long validation note describing irregular-object limitations and operator correction details.", 140))
        };
        byte[] multipage = MeasurementReportService.BuildPdf(longResult, new ReportOptions(Calibration: null, SnapshotJpegBytes: jpeg));
        AssertPdfStructure(multipage);
        int pageCount = CountPages(Encoding.Latin1.GetString(multipage));
        Assert.True(pageCount > 1, $"Expected multiple pages, got {pageCount}");

        string outPath = Path.Combine(_tempDir, "report.pdf");
        MeasurementReportService.ExportPdf(outPath, result, new ReportOptions(null, jpeg));
        Assert.True(File.Exists(outPath));
        Assert.True(new FileInfo(outPath).Length > 1000);
    }

    [Fact]
    public void PdfReport_WithoutSnapshot_StillBuilds()
    {
        var result = BuildSuitcaseResult();
        byte[] pdf = MeasurementReportService.BuildPdf(result);
        AssertPdfStructure(pdf);
        Assert.Contains("No JPEG snapshot is embedded", Encoding.Latin1.GetString(pdf));
    }

    // ------------------------------------------------------------------ helpers

    private static MeasurementResult BuildSuitcaseResult(double repeatabilitySpreadMm = 0)
    {
        var (cloud, calibration, _) = TestScenes.BuildSuitcaseScene(yawDeg: 12f);
        var engine = new IrregularObjectMeasurementEngine();
        var result = engine.MeasureObject(
            cloud, calibration, TestScenes.SceneIntrinsics, null,
            "Suitcase / Luggage", MeasurementMode.ExternalDimensions,
            repeatabilitySpreadMm: repeatabilitySpreadMm);
        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.NotNull(result.MainBody);
        return result;
    }

    private static void AssertPdfStructure(byte[] pdf)
    {
        string text = Encoding.Latin1.GetString(pdf);
        Assert.StartsWith("%PDF-1.4", text);
        Assert.EndsWith("%%EOF\n", text);
        Assert.Contains("/Type /Catalog", text);
        Assert.Contains("/Type /Pages", text);

        int startxrefIndex = text.LastIndexOf("startxref", StringComparison.Ordinal);
        Assert.True(startxrefIndex > 0);
        string tail = text[(startxrefIndex + "startxref".Length)..].Trim();
        long xrefOffset = long.Parse(tail.Split('\n')[0].Trim(), CultureInfo.InvariantCulture);
        Assert.True(xrefOffset > 0 && xrefOffset < pdf.Length);
        Assert.Equal("xref", text.Substring((int)xrefOffset, 4));

        // Parse the xref table: "xref\n0 N\n" followed by N entries of exactly 20 bytes.
        int pos = (int)xrefOffset + 5;
        int lineEnd = text.IndexOf('\n', pos);
        string header = text[pos..lineEnd].Trim();
        var parts = header.Split(' ');
        Assert.Equal("0", parts[0]);
        int count = int.Parse(parts[1], CultureInfo.InvariantCulture);
        int entryStart = lineEnd + 1;

        for (int i = 1; i < count; i++)
        {
            string entry = text.Substring(entryStart + (i * 20), 20);
            Assert.EndsWith("n \n", entry);
            long objOffset = long.Parse(entry[..10], CultureInfo.InvariantCulture);
            string expectedPrefix = $"{i} 0 obj";
            Assert.True(objOffset > 0 && objOffset + expectedPrefix.Length < pdf.Length, $"Object {i} offset {objOffset} out of range.");
            Assert.Equal(expectedPrefix, text.Substring((int)objOffset, expectedPrefix.Length));
        }

        // /Size must equal object count and every referenced object number must be < count.
        int sizeIndex = text.LastIndexOf("/Size ", StringComparison.Ordinal);
        int sizeValue = int.Parse(text[(sizeIndex + 6)..].Split(' ', '\n', '/')[0], CultureInfo.InvariantCulture);
        Assert.Equal(count, sizeValue);
    }

    private static int CountOccurrences(string text, string value)
    {
        int count = 0, index = 0;
        while ((index = text.IndexOf(value, index, StringComparison.Ordinal)) >= 0)
        {
            count++;
            index += value.Length;
        }
        return count;
    }

    private static int CountPages(string pdfText)
    {
        const string marker = "/Type /Pages /Kids";
        int idx = pdfText.IndexOf(marker, StringComparison.Ordinal);
        Assert.True(idx >= 0);
        int countIdx = pdfText.IndexOf("/Count ", idx, StringComparison.Ordinal);
        string rest = pdfText[(countIdx + 7)..];
        return int.Parse(rest.Split(' ', '>')[0], CultureInfo.InvariantCulture);
    }

    private static List<List<string>> ParseCsv(string csv)
    {
        var rows = new List<List<string>>();
        var row = new List<string>();
        var field = new StringBuilder();
        bool inQuotes = false;

        for (int i = 0; i < csv.Length; i++)
        {
            char c = csv[i];
            if (inQuotes)
            {
                if (c == '"')
                {
                    if (i + 1 < csv.Length && csv[i + 1] == '"') { field.Append('"'); i++; }
                    else inQuotes = false;
                }
                else field.Append(c);
                continue;
            }

            switch (c)
            {
                case '"':
                    inQuotes = true;
                    break;
                case ',':
                    row.Add(field.ToString());
                    field.Clear();
                    break;
                case '\r':
                    break;
                case '\n':
                    row.Add(field.ToString());
                    field.Clear();
                    if (row.Count > 1 || row[0].Length > 0)
                    {
                        rows.Add(row);
                        row = [];
                    }
                    break;
                default:
                    field.Append(c);
                    break;
            }
        }

        if (field.Length > 0 || row.Count > 0)
        {
            row.Add(field.ToString());
            rows.Add(row);
        }
        return rows;
    }

    // 1×1 baseline JPEG used only to verify PDF image embedding and JPEG SOF parsing.
    private const string TinyJpegBase64 =
        "/9j/4AAQSkZJRgABAQEAYABgAAD/2wBDAAgGBgcGBQgHBwcJCQgKDBQNDAsLDBkSEw8UHRofHh0aHBwgJC4nICIsIxwcKDcpLDAxNDQ0Hyc5PTgyPC4zNDL/wAALCAABAAEBAREA/8QAFAABAAAAAAAAAAAAAAAAAAAACf/EABQQAQAAAAAAAAAAAAAAAAAAAAD/2gAIAQEAAD8AVN//2Q==";
}
