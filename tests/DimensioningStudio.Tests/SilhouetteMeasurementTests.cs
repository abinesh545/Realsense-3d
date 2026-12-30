using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Measurement.Silhouette;
using DimensioningStudio.Measurement.Logging;
using DimensioningStudio.Core.Logging;
using DimensioningStudio.Reporting;
using ClosedXML.Excel;
using Xunit;
using Xunit.Abstractions;

namespace DimensioningStudio.Tests;

/// <summary>
/// Silhouette method on ray-traced two-camera scenes (the dual-camera rig geometry): a light box RealSense sees fully,
/// and a black box RealSense gets no depth from at all.
/// </summary>
public sealed class SilhouetteMeasurementTests
{
    private readonly ITestOutputHelper _out;
    public SilhouetteMeasurementTests(ITestOutputHelper output) => _out = output;

    internal static readonly Vector3 Cam1 = new(-0.275f, -0.018f, 0.685f);
    internal static readonly Vector3 Cam2 = new(0.689f, 0.061f, 0.746f);
    internal static readonly Vector3 Target = new(0.21f, -0.10f, 0f);
    internal const int W = 424, H = 240;

    internal static Matrix4x4 LookAt(Vector3 eye, Vector3 target)
    {
        var z = Vector3.Normalize(target - eye);
        var x = Vector3.Normalize(Vector3.Cross(z, Vector3.UnitZ));
        var y = Vector3.Cross(z, x);
        return new Matrix4x4(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, eye.X, eye.Y, eye.Z, 1);
    }

    private static CameraIntrinsics Intr() => new(W, H, 215f, 215f, W / 2f, H / 2f, "none", []);

    /// <summary>Axis-aligned box on the floor, centred on the target.</summary>
    /// <param name="DepthFraction">Share of the box's pixels where RealSense gets depth (1 = all, 0 = none: black / shiny).</param>
    internal sealed record SceneBox(float L, float Wd, float Ht, (byte R, byte G, byte B) Color, float DepthFraction);

    /// <summary>Ray-traces one camera: depth (mm) + BGR colour aligned to depth. Floor: grey 5 cm checker.</summary>
    internal static CapturedFrameSet Render(string serial, Vector3 eye, SceneBox? box)
    {
        var intr = Intr();
        var m = LookAt(eye, Target);
        var depth = new ushort[W * H];
        var color = new byte[W * H * 3];
        Vector3 lo = Vector3.Zero, hi = Vector3.Zero;
        if (box is not null)
        {
            lo = new Vector3(Target.X - (box.L / 2), Target.Y - (box.Wd / 2), 0f);
            hi = new Vector3(Target.X + (box.L / 2), Target.Y + (box.Wd / 2), box.Ht);
        }
        for (int py = 0; py < H; py++)
        {
            for (int px = 0; px < W; px++)
            {
                var d = Vector3.TransformNormal(new Vector3((px - intr.Ppx) / intr.Fx, (py - intr.Ppy) / intr.Fy, 1f), m);
                float tFloor = d.Z < 0 ? -eye.Z / d.Z : float.MaxValue;
                float tBox = float.MaxValue;
                if (box is not null && Hit(eye, d, lo, hi, out float t) && t < tFloor) tBox = t;
                int i = (py * W) + px;
                (byte R, byte G, byte B) c;
                float t0;
                bool depthOk = true;
                if (tBox < float.MaxValue)
                {
                    t0 = tBox;
                    c = box!.Color;
                    // Deterministic per-pixel pattern: which pixels of a dark bag still get stereo depth.
                    uint hsh = (uint)(px * 73856093) ^ (uint)(py * 19349663);
                    depthOk = (hsh % 1000) < box.DepthFraction * 1000;
                }
                else
                {
                    t0 = tFloor;
                    var p = eye + (d * tFloor);
                    bool even = ((int)MathF.Floor(p.X / 0.05f) + (int)MathF.Floor(p.Y / 0.05f)) % 2 == 0;
                    c = even ? ((byte)150, (byte)148, (byte)140) : ((byte)128, (byte)126, (byte)120);
                }
                if (depthOk && t0 < 5f) depth[i] = (ushort)Math.Round(t0 * 1000f); // t is camera z (direction has z = 1)
                color[(i * 3) + 0] = c.B; color[(i * 3) + 1] = c.G; color[(i * 3) + 2] = c.R;
            }
        }
        return new CapturedFrameSet
        {
            SerialNumber = serial, SourceKind = CameraSourceKind.Simulated, FrameNumber = 1, TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = color, ColorWidth = W, ColorHeight = H, ColorStride = W * 3, ColorFormat = CameraPixelFormat.Bgr24,
            DepthData = depth, DepthWidth = W, DepthHeight = H, DepthScaleMeters = 0.001f, IsDepthAlignedToColor = true,
            ColorIntrinsics = intr, DepthIntrinsics = intr, Quality = DepthQualityMetrics.Empty, MeasuredFps = 30
        };
    }

    private static bool Hit(Vector3 o, Vector3 d, Vector3 lo, Vector3 hi, out float t0)
    {
        t0 = 0;
        float t1 = float.MaxValue;
        for (int a = 0; a < 3; a++)
        {
            float oa = a == 0 ? o.X : a == 1 ? o.Y : o.Z, da = a == 0 ? d.X : a == 1 ? d.Y : d.Z;
            float la = a == 0 ? lo.X : a == 1 ? lo.Y : lo.Z, ha = a == 0 ? hi.X : a == 1 ? hi.Y : hi.Z;
            if (MathF.Abs(da) < 1e-9f) { if (oa < la || oa > ha) return false; continue; }
            float ta = (la - oa) / da, tb = (ha - oa) / da;
            if (ta > tb) (ta, tb) = (tb, ta);
            t0 = MathF.Max(t0, ta); t1 = MathF.Min(t1, tb);
            if (t0 > t1) return false;
        }
        return t0 > 0;
    }

    internal static List<CapturedFrameSet> Burst(string serial, Vector3 eye, SceneBox? box) =>
        Enumerable.Range(0, 5).Select(_ => Render(serial, eye, box)).ToList();

    private static (SilhouetteMeasurementOutcome Sil, FusedMeasurementOutcome RealSense) Run(SceneBox box, string category = "Box / Package")
    {
        var empty = new Dictionary<string, BackgroundModel>
        {
            ["CAM1"] = BackgroundModel.Build(Burst("CAM1", Cam1, null)),
            ["CAM2"] = BackgroundModel.Build(Burst("CAM2", Cam2, null))
        };
        var views = new List<FusedDepthView>
        {
            FusedDepthView.FromFrames("CAM1", "CAM 1", Burst("CAM1", Cam1, box), LookAt(Cam1, Target), null),
            FusedDepthView.FromFrames("CAM2", "CAM 2", Burst("CAM2", Cam2, box), LookAt(Cam2, Target), null)
        };
        var sil = SilhouetteMeasurementService.MeasureViews(views, Guid.NewGuid(), category, MeasurementMode.ExternalDimensions,
            new FusedMeasurementOptions(), s => empty[s]);
        var masked = views.Select(v =>
        {
            var m = BackgroundSubtractor.Match(empty[v.SerialNumber], v.DepthMeters, v.Width, v.Height);
            return v.WithBackground(m.Mask);
        }).ToList();
        var rs = FusedMeasurementEngine.Measure(new FusedMeasurementRequest(masked, category));
        return (sil, rs);
    }

    private void Report(string name, SceneBox truth, SilhouetteMeasurementOutcome sil, FusedMeasurementOutcome rs)
    {
        var s = sil.Measurement.Result;
        _out.WriteLine($"{name}: truth {truth.L * 1000:F0} × {truth.Wd * 1000:F0} × {truth.Ht * 1000:F0} mm");
        _out.WriteLine($"  silhouette {s.LengthMm:F1} × {s.WidthMm:F1} × {s.HeightMm:F1} mm  valid={s.IsValid}  voxel {sil.VoxelSizeMm:F1} mm, hull {sil.HullVoxels:N0} voxels / {sil.HullVolumeLitres:F1} L");
        _out.WriteLine($"  realsense  {rs.Result.LengthMm:F1} × {rs.Result.WidthMm:F1} × {rs.Result.HeightMm:F1} mm  valid={rs.Result.IsValid}  {rs.Result.ValidationNotes}");
        foreach (var c in sil.Cameras) _out.WriteLine($"  {c.Label}: silhouette {c.SilhouettePercentage:F1}% | RS kept {c.RealSensePixelsKept} | hull-filled {c.HolesFilledByHull} | colour {c.UsedColor} | border {c.TouchesImageBorder}");
        foreach (var w in sil.Warnings) _out.WriteLine($"  warning: {w}");
    }

    [Fact]
    public void LightBox_MatchesTruth()
    {
        var box = new SceneBox(0.40f, 0.30f, 0.25f, (210, 190, 160), DepthFraction: 1f);
        var (sil, rs) = Run(box);
        Report("light box", box, sil, rs);
        var r = sil.Measurement.Result;
        var dims = new[] { r.LengthMm, r.WidthMm }.OrderByDescending(v => v).ToArray();
        Assert.InRange(dims[0], 385, 415);
        Assert.InRange(dims[1], 285, 315);
        Assert.InRange(r.HeightMm, 238, 262);
    }

    [Fact]
    public void BlackBox_WithoutAnyRealSenseDepth_IsStillMeasured()
    {
        var box = new SceneBox(0.40f, 0.30f, 0.25f, (12, 12, 14), DepthFraction: 0f);
        var (sil, rs) = Run(box);
        Report("black box, no RealSense depth on it", box, sil, rs);
        var r = sil.Measurement.Result;
        Assert.True(sil.Cameras.All(c => c.HolesFilledByHull > 500), "the hull must fill the RealSense holes");
        var dims = new[] { r.LengthMm, r.WidthMm }.OrderByDescending(v => v).ToArray();
        Assert.InRange(dims[0], 380, 440);
        Assert.InRange(dims[1], 280, 340);
        Assert.InRange(r.HeightMm, 230, 275);
    }

    [Fact]
    public void DarkBox_WithPatchyRealSenseDepth_IsAccurate()
    {
        // A realistic dark bag: RealSense depth on ~30 % of its pixels (seams, zips, texture).
        var box = new SceneBox(0.40f, 0.30f, 0.25f, (25, 25, 30), DepthFraction: 0.3f);
        var (sil, rs) = Run(box);
        Report("dark box, 30 % RealSense depth", box, sil, rs);
        var r = sil.Measurement.Result;
        var dims = new[] { r.LengthMm, r.WidthMm }.OrderByDescending(v => v).ToArray();
        Assert.InRange(dims[0], 392, 408);
        Assert.InRange(dims[1], 290, 308);
        Assert.InRange(r.HeightMm, 244, 256);
    }

    [Fact]
    public void Silhouette_IgnoresTheEmptySceneAndShadowSizedChanges()
    {
        var empty = BackgroundModel.Build(Burst("CAM1", Cam1, null));
        var frame = Render("CAM1", Cam1, null);
        var view = FusedDepthView.FromFrames("CAM1", "CAM 1", [frame], LookAt(Cam1, Target), null);
        var sil = SilhouetteMeasurementService.ExtractSilhouette(empty, view.DepthMeters, frame, W, H, out bool usedColor);
        Assert.True(usedColor);
        Assert.Equal(0, sil.Count(s => s));
    }

    [Fact]
    public void SilhouetteResult_IsLoggedAndExported()
    {
        var (sil, _) = Run(new SceneBox(0.40f, 0.30f, 0.25f, (210, 190, 160), 1f));
        var ctx = new MeasurementLogContext("Measurement Studio — Silhouette", "Box / Package", MeasurementMode.ExternalDimensions,
            [("CAM1", "CAM 1", null), ("CAM2", "CAM 2", null)], 5, ImageSubtractionEnabled: true);
        var d = MeasurementLogBuilder.FromSilhouette(ctx, sil);
        Assert.Equal(LoggedMethod.Silhouette, d.Entry.Primary!.Method);
        Assert.Equal(2, d.Entry.Silhouette.Count);
        Assert.True(d.Clouds.ContainsKey(LoggedMethod.Silhouette));

        string dir = Path.Combine(Path.GetTempPath(), "sil_log_" + Guid.NewGuid().ToString("N")[..8]);
        try
        {
            var store = new MeasurementLogStore(dir);
            store.Add(d.Entry, d.Clouds);
            var entries = new MeasurementLogStore(dir).Entries;
            Assert.Equal("silhouette.ply", entries[0].Primary!.PointCloudFile);
            string xlsx = Path.Combine(dir, "x.xlsx");
            MeasurementLogExporter.ExportExcel(xlsx, entries, store.PointCloudPath);
            using var wb = new XLWorkbook(xlsx);
            Assert.Equal(1 + 2, wb.Worksheet("Silhouette").LastRowUsed()!.RowNumber());
            Assert.Contains(wb.Worksheet("Summary").Row(1).CellsUsed(), c => c.GetString() == "Silhouette L (mm)");
            var files = MeasurementLogExporter.ExportCsv(Path.Combine(dir, "c.csv"), entries);
            Assert.Contains(files, f => f.EndsWith("_silhouette.csv", StringComparison.Ordinal));
        }
        finally { Directory.Delete(dir, true); }
    }

    [Fact]
    public void MissingEmptyScene_GivesAClearMessage()
    {
        var views = new List<FusedDepthView>
        {
            FusedDepthView.FromFrames("CAM1", "CAM 1", Burst("CAM1", Cam1, null), LookAt(Cam1, Target), null),
            FusedDepthView.FromFrames("CAM2", "CAM 2", Burst("CAM2", Cam2, null), LookAt(Cam2, Target), null)
        };
        var ex = Assert.Throws<InvalidOperationException>(() => SilhouetteMeasurementService.MeasureViews(
            views, Guid.NewGuid(), "Box / Package", MeasurementMode.ExternalDimensions, new FusedMeasurementOptions(), _ => null));
        Assert.Contains("Capture Empty Scene", ex.Message);
    }
}
