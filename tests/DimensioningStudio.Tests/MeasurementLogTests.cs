using System.Numerics;
using ClosedXML.Excel;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Logging;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement.DepthAnything;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Measurement.Logging;
using DimensioningStudio.Reporting;
using DimensioningStudio.Vision.Aruco;
using Xunit;
using Xunit.Abstractions;

namespace DimensioningStudio.Tests;

/// <summary>Measurement log: calibration in mm / px, camera distances, storage with point clouds, Excel / CSV export.</summary>
public sealed class MeasurementLogTests : IDisposable
{
    private readonly ITestOutputHelper _out;
    private readonly string _dir = Path.Combine(Path.GetTempPath(), "ds_log_tests_" + Guid.NewGuid().ToString("N")[..8]);

    public MeasurementLogTests(ITestOutputHelper output) => _out = output;

    public void Dispose()
    {
        try { if (Directory.Exists(_dir)) Directory.Delete(_dir, true); } catch { /* temp */ }
    }

    // ------------------------------------------------------------------ synthetic rig (same as the dual-camera tests)

    private static readonly Vector3 Cam1 = new(-0.275f, -0.018f, 0.685f);
    private static readonly Vector3 Cam2 = new(0.689f, 0.061f, 0.746f);
    private static readonly Vector3 Target = new(0.21f, -0.10f, 0f);

    private static Matrix4x4 LookAt(Vector3 eye, Vector3 target)
    {
        var z = Vector3.Normalize(target - eye);
        var x = Vector3.Normalize(Vector3.Cross(z, Vector3.UnitZ));
        var y = Vector3.Cross(z, x);
        return new Matrix4x4(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, eye.X, eye.Y, eye.Z, 1);
    }

    private static CameraIntrinsics Intr() => new(424, 240, 215f, 215f, 212f, 120f, "none", []);

    /// <summary>Axis-aligned box 400 × 300 × 250 mm on the floor at the target.</summary>
    private static FusedDepthView Render(string serial, Vector3 eye)
    {
        var intr = Intr();
        var m = LookAt(eye, Target);
        var lo = new Vector3(Target.X - 0.2f, Target.Y - 0.15f, 0f);
        var hi = new Vector3(Target.X + 0.2f, Target.Y + 0.15f, 0.25f);
        var depth = new float[intr.Width * intr.Height];
        for (int py = 0; py < intr.Height; py++)
        {
            for (int px = 0; px < intr.Width; px++)
            {
                var d = Vector3.TransformNormal(new Vector3((px - intr.Ppx) / intr.Fx, (py - intr.Ppy) / intr.Fy, 1f), m);
                float best = d.Z < 0 ? -eye.Z / d.Z : float.MaxValue;
                float t0 = 0, t1 = float.MaxValue;
                bool hit = true;
                for (int a = 0; a < 3 && hit; a++)
                {
                    float o = a == 0 ? eye.X : a == 1 ? eye.Y : eye.Z, dir = a == 0 ? d.X : a == 1 ? d.Y : d.Z;
                    float l = a == 0 ? lo.X : a == 1 ? lo.Y : lo.Z, h = a == 0 ? hi.X : a == 1 ? hi.Y : hi.Z;
                    if (MathF.Abs(dir) < 1e-9f) { if (o < l || o > h) hit = false; continue; }
                    float ta = (l - o) / dir, tb = (h - o) / dir;
                    if (ta > tb) (ta, tb) = (tb, ta);
                    t0 = MathF.Max(t0, ta); t1 = MathF.Min(t1, tb);
                    if (t0 > t1) hit = false;
                }
                if (hit && t0 > 0 && t0 < best) best = t0;
                if (best < 5f) depth[(py * intr.Width) + px] = best;
            }
        }
        return new FusedDepthView(serial, serial, intr, depth, m);
    }

    private static double[] ToArray(Matrix4x4 m) =>
    [
        m.M11, m.M12, m.M13, m.M14, m.M21, m.M22, m.M23, m.M24,
        m.M31, m.M32, m.M33, m.M34, m.M41, m.M42, m.M43, m.M44
    ];

    /// <summary>A world-calibrated profile on the 3×4 / 55 mm sheet, board 430 mm away, fx = fy = 430 px.</summary>
    private static CalibrationProfile Profile(string serial, Vector3 eye, double boardDistanceM = 0.43)
    {
        var m = LookAt(eye, Target);
        var board = ArucoBoardPresets.Grid3x4_55mm.Board;
        var pose = new WorldPoseCalibration(
            board, BoardWorldPlacement.Origin, ToArray(m), ToArray(Matrix4x4.Identity), eye,
            CameraYawDeg: 12, CameraTiltTowardXDeg: 20, CameraTiltTowardYDeg: 3, CameraTiltFromNadirDeg: 21, 0, 0, 0,
            CameraHeightAboveFloorMeters: eye.Z, ReprojectionErrorPx: 0.5, MedianBoardDistanceMeters: boardDistanceM,
            FramesCaptured: 30, FramesUsed: 28, MarkersDetectedInBestFrame: 12, MarkersTotal: 12, DetectedMarkerIds: [0, 1, 2],
            TranslationSpreadMm: 0.4, RotationSpreadDeg: 0.05, Warnings: [], CapturedUtc: DateTimeOffset.UtcNow);
        return new CalibrationProfile(Guid.NewGuid(), $"{serial} world", serial, DateTimeOffset.UtcNow, CalibrationStatus.WorldCalibrated,
            new FloorPlaneParameters(0, 0, 1, -eye.Z, 0.97, 0.0012), ToArray(m), null,
            Intrinsics: new CameraIntrinsics(848, 480, 430f, 430f, 424f, 240f, "none", []), WorldPose: pose);
    }

    private static MeasurementLogContext Context(string page) => new(
        page, "Suitcase / Luggage", MeasurementMode.ExternalDimensions,
        [("CAM1", "CAM 1", Profile("CAM1", Cam1)), ("CAM2", "CAM 2", Profile("CAM2", Cam2))],
        CaptureFrames: 8, ImageSubtractionEnabled: true, DepthAnchorMode: "Auto", DepthAnythingModel: "depth_anything_v3_small.onnx");

    private static FusedMeasurementOutcome Measure() =>
        FusedMeasurementEngine.Measure(new FusedMeasurementRequest([Render("CAM1", Cam1), Render("CAM2", Cam2)], "Suitcase / Luggage"));

    private static CollaborativeMeasurementOutcome Combined(FusedMeasurementOutcome o)
    {
        var img = new BgraImage(new byte[4], 1, 1);
        var align = new DepthAnythingAlignment([], 2.7, -0.1, DepthAnchorMode.RealSense, "RealSense-anchored scale", 5000, 97, 1.2, 0.3, true, null);
        var stats = new DepthFusionStats(1000, 950, 20, 30, 5, 400, 95, 1.1, 0.3);
        return new CollaborativeMeasurementOutcome(o, o, o,
            [new("Length", o.Result.LengthMm + 2, "Pixel fusion", "default"), new("Width", o.Result.WidthMm, "Pixel fusion", "default"), new("Height", o.Result.HeightMm - 1, "RealSense", "agrees with DA")],
            o.Result.BoundingBoxVolumeLitres, true,
            [new DepthAnythingCameraReport("CAM 1", "CAM1", 420, 672, 378, align, stats)], ["Fusion and RealSense agree."], img, img);
    }

    // ------------------------------------------------------------------ calibration

    [Fact]
    public void Calibration_IsLoggedInMillimetresAndPixels()
    {
        var c = MeasurementLogBuilder.Camera("CAM1", "CAM 1", Profile("CAM1", Cam1, boardDistanceM: 0.43));
        Assert.True(c.HasWorldPose);
        Assert.Equal(3, c.MarkersX);
        Assert.Equal(4, c.MarkersY);
        Assert.Equal(55.0, c.MarkerSizeMm, 6);
        Assert.Equal(176.0, c.BoardWidthMm, 6);
        Assert.Equal(236.5, c.BoardHeightMm, 6);
        Assert.Equal(430.0, c.BoardDistanceMm, 3);
        // f = 430 px at 430 mm → exactly 1 mm per pixel at the sheet.
        Assert.Equal(1.0, c.MmPerPixelAtBoard, 6);
        Assert.Equal(55.0, c.MarkerSizePx, 3);
        Assert.Equal(176.0, c.BoardWidthPx, 3);
        Assert.Equal(0.5, c.ReprojectionErrorMm, 6);
        Assert.Equal(Cam1.Z * 1000, c.CameraHeightAboveFloorMm, 1);
        Assert.Equal(1.2, c.FloorPlaneRmsMm, 6);
    }

    [Fact]
    public void CameraPairs_GiveDistanceBetweenCameras()
    {
        var ctx = Context("x");
        var logs = ctx.Cameras.Select(c => MeasurementLogBuilder.Camera(c.Serial, c.Label, c.Profile)).ToList();
        var p = Assert.Single(MeasurementLogBuilder.Pairs(ctx.Cameras, logs));
        double expected = Vector3.Distance(Cam1, Cam2) * 1000.0;
        _out.WriteLine($"baseline {p.BaselineMm:F1} mm, {p.BaselinePxAtBoardA:F0} px, axes {p.OpticalAxisAngleDeg:F1}°");
        Assert.Equal(expected, p.BaselineMm, 1);
        Assert.Equal(expected, p.BaselinePxAtBoardA, 1); // 1 mm/px at the sheet
        Assert.Equal((Cam2.Z - Cam1.Z) * 1000.0, p.HeightDifferenceMm, 1);
        Assert.InRange(p.OpticalAxisAngleDeg, 1, 179);
    }

    // ------------------------------------------------------------------ end to end

    [Fact]
    public void CombinedPage_IsLoggedStoredReloadedAndExported()
    {
        var o = Measure();
        _out.WriteLine($"engine: {o.Result.LengthMm:F0} × {o.Result.WidthMm:F0} × {o.Result.HeightMm:F0} mm, {o.ObjectPointsWorld.Length} points");
        Assert.True(o.ObjectPointsWorld.Length > 100);

        var draft = MeasurementLogBuilder.FromCombined(Context("DA V3 + RealSense Fusion"), Combined(o));
        var e = draft.Entry;
        Assert.Equal(4, e.Methods.Count);
        Assert.Equal(LoggedMethod.CombinedFinal, e.Primary!.Method);
        Assert.Equal(o.Result.LengthMm + 2, e.Primary.LengthMm, 6);
        Assert.Contains("Pixel fusion", e.Primary.LengthSource);
        Assert.Equal(3, draft.Clouds.Count); // RealSense, DA V3, Combined
        Assert.Equal(2, e.Cameras.Count);
        Assert.Single(e.CameraPairs);
        Assert.Single(e.DepthAnything);
        Assert.Equal("Suitcase / Luggage", e.ObjectCategory);

        // store + reload
        var store = new MeasurementLogStore(_dir);
        string folder = store.Add(e, draft.Clouds);
        Assert.True(File.Exists(Path.Combine(folder, MeasurementLogStore.EntryFileName)));
        var reloaded = new MeasurementLogStore(_dir).Entries.Single();
        Assert.Equal(e.Id, reloaded.Id);
        var rs = reloaded.Method(LoggedMethod.RealSense)!;
        Assert.Equal("realsense.ply", rs.PointCloudFile);
        var cloud = PointCloudFile.ReadPly(store.PointCloudPath(reloaded, rs)!);
        Assert.Equal(o.ObjectPointsWorld.Length, cloud.Count);
        Assert.Equal(o.ObjectPointsWorld[0].Z * 1000f, cloud.PointsMm[0].Z, 3);
        Assert.Equal(reloaded.Method(LoggedMethod.Combined)!.PointCloudFile, reloaded.Primary!.PointCloudFile);
        Assert.Equal(55.0, reloaded.Cameras[0].MarkerSizeMm, 6);

        // operator: known size
        reloaded.Known = new KnownDimensions(400, 300, 250);
        reloaded.Tags = ["lab"];
        store.Update(reloaded);
        Assert.NotNull(new MeasurementLogStore(_dir).Entries.Single().Known);

        var entries = new MeasurementLogStore(_dir).Entries;
        string? CloudPath(MeasurementLogEntry x, MethodLogRecord m) => store.PointCloudPath(x, m);

        // Excel
        string xlsx = Path.Combine(_dir, "export.xlsx");
        MeasurementLogExporter.ExportExcel(xlsx, entries, CloudPath, includePointClouds: true);
        using (var wb = new XLWorkbook(xlsx))
        {
            var names = wb.Worksheets.Select(w => w.Name).ToList();
            _out.WriteLine(string.Join(" | ", names));
            foreach (var s in new[] { "Summary", "Measurements", "Statistics", "ArUco Calibration", "Camera Distances", "Depth Anything V3", "Warnings & Findings", "Point Clouds" })
                Assert.Contains(s, names);
            Assert.Equal(3, names.Count(n => n.StartsWith("PC", StringComparison.Ordinal)));

            var ms = wb.Worksheet("Measurements");
            Assert.Equal(1 + 4, ms.LastRowUsed()!.RowNumber());
            int errCol = ms.Row(1).CellsUsed().First(c => c.GetString() == "Error L (mm)").Address.ColumnNumber;
            int methodCol = ms.Row(1).CellsUsed().First(c => c.GetString() == "Method").Address.ColumnNumber;
            var finalRow = ms.RowsUsed().First(r => r.Cell(methodCol).GetString() == MeasurementLogBuilder.CombinedFinalName);
            Assert.Equal(o.Result.LengthMm + 2 - 400, finalRow.Cell(errCol).GetDouble(), 3);
            Assert.Contains(ms.Row(1).CellsUsed(), c => c.GetString() == "Main body (internal) L (mm)");

            var cal = wb.Worksheet("ArUco Calibration");
            Assert.Equal(3, cal.LastRowUsed()!.RowNumber()); // header + 2 cameras
            Assert.Contains(cal.Row(1).CellsUsed(), c => c.GetString() == "Marker size (px)");
            Assert.Contains(cal.Row(1).CellsUsed(), c => c.GetString() == "Camera to sheet distance (cm)");
            var pairs = wb.Worksheet("Camera Distances");
            int bcol = pairs.Row(1).CellsUsed().First(c => c.GetString() == "Distance between cameras (mm)").Address.ColumnNumber;
            Assert.Equal(Vector3.Distance(Cam1, Cam2) * 1000.0, pairs.Cell(2, bcol).GetDouble(), 1);

            var pc = wb.Worksheets.First(w => w.Name.StartsWith("PC1", StringComparison.Ordinal));
            Assert.Equal(o.ObjectPointsWorld.Length + 1, pc.LastRowUsed()!.RowNumber());
        }

        // CSV
        string csv = Path.Combine(_dir, "csv", "log.csv");
        var files = MeasurementLogExporter.ExportCsv(csv, entries, CloudPath, Path.Combine(_dir, "csv", "clouds"));
        Assert.Equal(7 + 3, files.Count);
        var lines = File.ReadAllLines(csv);
        Assert.Equal(1 + 4, lines.Length);
        Assert.Contains("Main body (internal) L (mm)", lines[0]);
        Assert.Contains("Error L (mm)", lines[0]);
        var cloudCsv = File.ReadAllLines(files.First(f => f.EndsWith("_realsense.csv", StringComparison.Ordinal)));
        Assert.Equal(o.ObjectPointsWorld.Length + 1, cloudCsv.Length);
        Assert.StartsWith("x_mm,y_mm,z_mm", cloudCsv[0]);

        // statistics + delete
        var stats = MeasurementLogExporter.Statistics(entries);
        var final = stats.Single(s => s.Method == MeasurementLogBuilder.CombinedFinalName);
        Assert.Equal(1, final.WithKnownCount);
        Assert.Equal(Math.Abs(o.Result.LengthMm + 2 - 400), final.MaeLengthMm, 3);
        store.Delete([e.Id]);
        Assert.Empty(new MeasurementLogStore(_dir).Entries);
        Assert.False(Directory.Exists(folder));
    }

    [Fact]
    public void DepthAnythingPage_LogsDaV3AndRealSenseReference()
    {
        var o = Measure();
        var img = new BgraImage(new byte[4], 1, 1);
        var align = new DepthAnythingAlignment([], 1, 0, DepthAnchorMode.FloorGeometry, "floor", 100, 90, 2, 0.5, true, null);
        var da = new DepthAnythingMeasurementOutcome(o, [], [new DepthAnythingCameraReport("CAM 1", "CAM1", 300, 672, 378, align)], img, img);

        var d = MeasurementLogBuilder.FromDepthAnything(Context("Depth Anything V3"), da, realSense: null);
        Assert.Equal(LoggedMethod.DepthAnythingV3, d.Entry.Primary!.Method);
        var rs = d.Entry.Method(LoggedMethod.RealSense)!;
        Assert.False(rs.Succeeded);                 // reference failed → recorded as failed, not missing
        Assert.Single(d.Clouds);
        Assert.Equal("Auto", d.Entry.DepthAnchorMode);
        Assert.Equal("External", d.Entry.MeasurementMode);
        Assert.Equal(double.NaN, d.Entry.DepthAnything[0].AgreementPercentage);
    }

    [Fact]
    public void PointCloudFile_RoundTripsWithColours()
    {
        var cloud = new LoggedPointCloud([new(1.5f, -2, 300), new(10, 20, 30.25f)], [255, 0, 0, 1, 2, 3]);
        string p = Path.Combine(_dir, "c.ply");
        PointCloudFile.WritePly(p, cloud, "unit test");
        var back = PointCloudFile.ReadPly(p);
        Assert.Equal(cloud.PointsMm, back.PointsMm);
        Assert.Equal(cloud.ColorsRgb, back.ColorsRgb);
    }
}
