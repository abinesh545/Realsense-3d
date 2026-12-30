using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Logging;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Measurement.Logging;
using Xunit;
using Xunit.Abstractions;
using S = DimensioningStudio.Tests.SilhouetteMeasurementTests;

namespace DimensioningStudio.Tests;

/// <summary>Reference-box correction, calibration health check and the live placement guide.</summary>
public sealed class AccuracyToolsTests
{
    private readonly ITestOutputHelper _out;
    public AccuracyToolsTests(ITestOutputHelper output) => _out = output;

    private static readonly S.SceneBox Box = new(0.40f, 0.30f, 0.25f, (200, 170, 120), 1f);

    private static FusedMeasurementOutcome MeasureBox(S.SceneBox box)
    {
        var views = new List<FusedDepthView>
        {
            FusedDepthView.FromFrames("CAM1", "CAM 1", S.Burst("CAM1", S.Cam1, box), S.LookAt(S.Cam1, S.Target), null),
            FusedDepthView.FromFrames("CAM2", "CAM 2", S.Burst("CAM2", S.Cam2, box), S.LookAt(S.Cam2, S.Target), null)
        };
        return FusedMeasurementEngine.Measure(new FusedMeasurementRequest(views, "Box / Package"));
    }

    // ------------------------------------------------------------------ reference box

    [Fact]
    public void ReferenceCorrection_MapsTheReferenceMeasurementOntoTheKnownBox()
    {
        var r = MeasureBox(Box).Result;
        Assert.True(r.IsValid);
        // Pretend the box is 1.5% / 2% / 1% bigger than measured (a slightly off calibration).
        double kL = Math.Max(r.LengthMm, r.WidthMm) * 1.015, kW = Math.Min(r.LengthMm, r.WidthMm) * 1.02, kH = r.HeightMm * 0.99;
        var c = ReferenceCorrector.Learn("RealSense", kW, kL, kH, r, DateTimeOffset.UtcNow); // order of L/W does not matter
        var corrected = ReferenceCorrector.Apply(r, c);
        _out.WriteLine($"raw {r.LengthMm:F1} × {r.WidthMm:F1} × {r.HeightMm:F1} → {corrected.LengthMm:F1} × {corrected.WidthMm:F1} × {corrected.HeightMm:F1}  ({c.Describe()})");

        Assert.Equal(kL, Math.Max(corrected.LengthMm, corrected.WidthMm), 3);
        Assert.Equal(kW, Math.Min(corrected.LengthMm, corrected.WidthMm), 3);
        Assert.Equal(kH, corrected.HeightMm, 3);
        Assert.Equal(r.BoundingBoxVolumeLitres * 1.015 * 1.02 * 0.99, corrected.BoundingBoxVolumeLitres, 3);
        if (r.Fused is { } f)
            Assert.Equal(f.OccupiedVolumeLitres * 1.015 * 1.02 * 0.99, corrected.Fused!.OccupiedVolumeLitres, 3);
        Assert.Contains("Reference-box correction", corrected.ValidationNotes);
    }

    [Fact]
    public void ReferenceCorrection_RefusesLargeErrors()
    {
        var r = MeasureBox(Box).Result;
        var ex = Assert.Throws<InvalidOperationException>(() =>
            ReferenceCorrector.Learn("RealSense", r.LengthMm * 1.2, r.WidthMm, r.HeightMm, r, DateTimeOffset.UtcNow));
        Assert.Contains("too much", ex.Message);
        Assert.Throws<ArgumentException>(() => ReferenceCorrector.Learn("RealSense", 0, 300, 250, r, DateTimeOffset.UtcNow));
    }

    [Fact]
    public void ReferenceCorrection_SurvivesSettingsJson()
    {
        var c = new ReferenceCorrection("Silhouette", 1.01, 0.99, 1.002, 400, 300, 250, 396, 303, 249.5, DateTimeOffset.UtcNow);
        var s = new DimensioningStudio.Core.Configuration.AppSettings();
        s.ReferenceCorrections.Add(c);
        var json = System.Text.Json.JsonSerializer.Serialize(s);
        var back = System.Text.Json.JsonSerializer.Deserialize<DimensioningStudio.Core.Configuration.AppSettings>(json)!;
        Assert.Single(back.ReferenceCorrections);
        Assert.Equal(c.ScaleLength, back.ReferenceCorrections[0].ScaleLength);
        Assert.Equal("Silhouette", back.ReferenceCorrections[0].Method);
    }

    [Fact]
    public void LoggedRecord_IsCorrectedAndKeepsTheRawValuesInTheNotes()
    {
        var entry = new MeasurementLogEntry();
        entry.Methods.Add(new MethodLogRecord { Method = LoggedMethod.RealSense, LengthMm = 396, WidthMm = 303, HeightMm = 249.5, BoxVolumeLitres = 29.94 });
        entry.Methods.Add(new MethodLogRecord { Method = LoggedMethod.DepthAnythingV3, LengthMm = 410, WidthMm = 290, HeightMm = 260 });
        var c = new ReferenceCorrection("RealSense", 400.0 / 396, 300.0 / 303, 250 / 249.5, 400, 300, 250, 396, 303, 249.5, DateTimeOffset.UtcNow);
        MeasurementLogCorrection.Apply(new MeasurementLogDraft(entry, []), LoggedMethod.RealSense, c);

        var rs = entry.Method(LoggedMethod.RealSense)!;
        Assert.Equal(400, rs.LengthMm, 6);
        Assert.Equal(300, rs.WidthMm, 6);
        Assert.Equal(250, rs.HeightMm, 6);
        Assert.Equal(30.0, rs.BoxVolumeLitres, 2);
        Assert.Contains("Uncorrected 396.0 × 303.0 × 249.5", rs.Notes);
        Assert.Equal(410, entry.Method(LoggedMethod.DepthAnythingV3)!.LengthMm); // other methods untouched
    }

    // ------------------------------------------------------------------ calibration health

    private static double[] ToArray(Matrix4x4 m) =>
    [
        m.M11, m.M12, m.M13, m.M14, m.M21, m.M22, m.M23, m.M24,
        m.M31, m.M32, m.M33, m.M34, m.M41, m.M42, m.M43, m.M44
    ];

    private static CalibrationProfile Profile(string serial, Matrix4x4 camToWorld, DateTimeOffset created)
    {
        var pose = new WorldPoseCalibration(
            ArucoBoardPresets.Grid3x4_55mm.Board, BoardWorldPlacement.Origin, ToArray(camToWorld), ToArray(Matrix4x4.Identity), camToWorld.Translation,
            CameraYawDeg: 12, CameraTiltTowardXDeg: 20, CameraTiltTowardYDeg: 3, CameraTiltFromNadirDeg: 21, 0, 0, 0,
            CameraHeightAboveFloorMeters: camToWorld.Translation.Z, ReprojectionErrorPx: 0.5, MedianBoardDistanceMeters: 0.6,
            FramesCaptured: 30, FramesUsed: 28, MarkersDetectedInBestFrame: 12, MarkersTotal: 12, DetectedMarkerIds: [0, 1, 2],
            TranslationSpreadMm: 0.4, RotationSpreadDeg: 0.05, Warnings: [], CapturedUtc: created);
        return new CalibrationProfile(Guid.NewGuid(), $"{serial} world", serial, created, CalibrationStatus.WorldCalibrated,
            new FloorPlaneParameters(0, 0, 1, -camToWorld.Translation.Z, 0.97, 0.0012), ToArray(camToWorld), null,
            Intrinsics: new CameraIntrinsics(S.W, S.H, 215f, 215f, S.W / 2f, S.H / 2f, "none", []), WorldPose: pose);
    }

    private static List<DualCameraCapture> Captures(Matrix4x4 cam2Pose, TimeSpan cam2Age)
    {
        var t = DateTimeOffset.UtcNow;
        return
        [
            new DualCameraCapture("CAM1", "CAM 1", S.Burst("CAM1", S.Cam1, Box), Profile("CAM1", S.LookAt(S.Cam1, S.Target), t)),
            new DualCameraCapture("CAM2", "CAM 2", S.Burst("CAM2", S.Cam2, Box), Profile("CAM2", cam2Pose, t - cam2Age))
        ];
    }

    [Fact]
    public void CalibrationHealth_GoodCalibration_IsGood()
    {
        var report = CalibrationHealthChecker.Check(Captures(S.LookAt(S.Cam2, S.Target), TimeSpan.Zero), DateTimeOffset.UtcNow);
        foreach (var i in report.Items) _out.WriteLine($"{i.Level}: {i.Text}");
        Assert.DoesNotContain(report.Items, i => i.Level == HealthLevel.Bad);
        Assert.Contains(report.Items, i => i.Text.Contains("same run"));
    }

    [Fact]
    public void CalibrationHealth_MovedCamera_IsBad()
    {
        // CAM 2 was knocked: its true pose is 25 mm lower than its calibration says.
        var moved = S.LookAt(S.Cam2, S.Target) * Matrix4x4.CreateTranslation(0, 0, 0.025f);
        var report = CalibrationHealthChecker.Check(Captures(moved, TimeSpan.Zero), DateTimeOffset.UtcNow);
        foreach (var i in report.Items) _out.WriteLine($"{i.Level}: {i.Text}");
        Assert.Equal(HealthLevel.Bad, report.Level);
        Assert.Contains(report.Items, i => i.Level == HealthLevel.Bad && i.Text.StartsWith("CAM 2: floor", StringComparison.Ordinal));
    }

    [Fact]
    public void CalibrationHealth_DifferentRuns_IsBad()
    {
        var report = CalibrationHealthChecker.Check(Captures(S.LookAt(S.Cam2, S.Target), TimeSpan.FromHours(3)), DateTimeOffset.UtcNow);
        Assert.Equal(HealthLevel.Bad, report.Level);
        Assert.Contains(report.Items, i => i.Text.Contains("different runs"));
    }

    // ------------------------------------------------------------------ placement guide

    [Fact]
    public void PlacementGuide_FullyVisibleBox_IsGood_AndEdgeBox_IsCutOff()
    {
        var empty = BackgroundModel.Build(S.Burst("CAM1", S.Cam1, null));

        var good = PlacementGuide.Analyze(empty, S.Render("CAM1", S.Cam1, Box))!;
        _out.WriteLine(good.Describe("CAM 1"));
        Assert.True(good.IsGood);
        Assert.InRange(good.AreaPercentage, 2, 60);

        // A box so long it leaves the image.
        var huge = PlacementGuide.Analyze(empty, S.Render("CAM1", S.Cam1, Box with { L = 2.5f }))!;
        _out.WriteLine(huge.Describe("CAM 1"));
        Assert.True(huge.HasObject);
        Assert.True(huge.TouchesEdge);
        Assert.NotEmpty(huge.Edges);

        var none = PlacementGuide.Analyze(empty, S.Render("CAM1", S.Cam1, null))!;
        Assert.False(none.HasObject);

        var painted = PlacementGuide.Paint(S.Render("CAM1", S.Cam1, Box), good);
        Assert.Contains(Enumerable.Range(0, painted.ColorData.Length / 3), p =>
            painted.ColorData[p * 3] == 70 && painted.ColorData[(p * 3) + 1] == 220 && painted.ColorData[(p * 3) + 2] == 60);
    }
}
