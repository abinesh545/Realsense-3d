using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Measurement.DepthAnything;
using DimensioningStudio.Measurement.DualCamera;
using Xunit;
using Xunit.Abstractions;

namespace DimensioningStudio.Tests;

/// <summary>
/// Depth Anything sections on ray-cast synthetic scenes: a simulated Depth Anything output is the true inverse depth
/// under an unknown affine map (exactly what the relative model predicts), RealSense is the true depth with stereo
/// artefacts (fattened silhouette, holes).
/// </summary>
public sealed class DepthAnythingTests
{
    private readonly ITestOutputHelper _out;
    public DepthAnythingTests(ITestOutputHelper output) => _out = output;

    private static readonly Vector3 Cam1 = new(-0.275f, -0.018f, 0.685f);
    private static readonly Vector3 Cam2 = new(0.689f, 0.061f, 0.746f);
    private static readonly Vector3 Target = new(0.21f, -0.10f, 0f);

    // Box 300 × 200 × 150 mm at the shared target, yawed 20°.
    private const float BoxL = 0.30f, BoxW = 0.20f, BoxH = 0.15f, Yaw = 20f;

    private static CameraIntrinsics Intr() => new(424, 240, 215f, 215f, 212f, 120f, "none", []);

    private static Matrix4x4 LookAt(Vector3 eye, Vector3 target)
    {
        var z = Vector3.Normalize(target - eye);
        var x = Vector3.Normalize(Vector3.Cross(z, Vector3.UnitZ));
        var y = Vector3.Cross(z, x);
        return new Matrix4x4(x.X, x.Y, x.Z, 0, y.X, y.Y, y.Z, 0, z.X, z.Y, z.Z, 0, eye.X, eye.Y, eye.Z, 1);
    }

    /// <summary>True depth and object mask (pixel hits the box) of one camera.</summary>
    private static (float[] Depth, bool[] Object, Matrix4x4 CamToWorld) RenderTruth(Vector3 eye)
    {
        var intr = Intr();
        var c2w = LookAt(eye, Target);
        var depth = new float[intr.Width * intr.Height];
        var obj = new bool[depth.Length];
        for (int py = 0; py < intr.Height; py++)
            for (int px = 0; px < intr.Width; px++)
            {
                var dir = Vector3.TransformNormal(new Vector3((px - intr.Ppx) / intr.Fx, (py - intr.Ppy) / intr.Fy, 1f), c2w);
                float best = dir.Z < 0 ? -eye.Z / dir.Z : float.MaxValue;
                float tb = IntersectBox(eye, dir);
                if (tb > 0 && tb < best) { best = tb; obj[(py * intr.Width) + px] = true; }
                if (best < 5f) depth[(py * intr.Width) + px] = best;
            }
        return (depth, obj, c2w);
    }

    private static float IntersectBox(Vector3 o, Vector3 d)
    {
        float yaw = Yaw * MathF.PI / 180f, c = MathF.Cos(-yaw), s = MathF.Sin(-yaw);
        var ro = new Vector2(o.X - Target.X, o.Y - Target.Y);
        var lo = new Vector3((c * ro.X) - (s * ro.Y), (s * ro.X) + (c * ro.Y), o.Z);
        var ld = new Vector3((c * d.X) - (s * d.Y), (s * d.X) + (c * d.Y), d.Z);
        var mn = new Vector3(-BoxL / 2, -BoxW / 2, 0);
        var mx = new Vector3(BoxL / 2, BoxW / 2, BoxH);
        float tmin = float.MinValue, tmax = float.MaxValue;
        for (int a = 0; a < 3; a++)
        {
            float oo = a == 0 ? lo.X : a == 1 ? lo.Y : lo.Z, dd = a == 0 ? ld.X : a == 1 ? ld.Y : ld.Z;
            float n0 = a == 0 ? mn.X : a == 1 ? mn.Y : mn.Z, n1 = a == 0 ? mx.X : a == 1 ? mx.Y : mx.Z;
            if (MathF.Abs(dd) < 1e-9f) { if (oo < n0 || oo > n1) return -1; continue; }
            float t1 = (n0 - oo) / dd, t2 = (n1 - oo) / dd;
            if (t1 > t2) (t1, t2) = (t2, t1);
            tmin = MathF.Max(tmin, t1); tmax = MathF.Min(tmax, t2);
            if (tmin > tmax) return -1;
        }
        return tmin > 0 ? tmin : -1;
    }

    /// <summary>
    /// Simulated Depth Anything 3 output: relative depth d = 0.37·z + 0.05 (unknown scale, small shift; larger = farther).
    /// </summary>
    private static DepthAnythingPrediction FakeDepthAnything(float[] depth, float relativeWarp = 0f)
    {
        var intr = Intr();
        var v = new float[depth.Length];
        for (int i = 0; i < v.Length; i++)
        {
            int y = i / intr.Width;
            float z = depth[i] > 0 ? depth[i] : 5f;
            float warp = 1f + (relativeWarp * ((float)y / intr.Height - 0.5f)); // gentle non-affine error
            v[i] = (0.37f * z * warp) + 0.05f;
        }
        return new DepthAnythingPrediction(v, intr.Width, intr.Height, DepthAnythingOutputKind.RelativeDepth, 0, 504, 504);
    }

    /// <summary>Simulated legacy V2 output: disparity = 4.2 / z − 0.9 (unknown scale and shift).</summary>
    private static DepthAnythingPrediction FakeDepthAnythingV2(float[] depth, float relativeWarp = 0f)
    {
        var intr = Intr();
        var v = new float[depth.Length];
        for (int i = 0; i < v.Length; i++)
        {
            int y = i / intr.Width;
            float z = depth[i] > 0 ? depth[i] : 5f;
            float warp = 1f + (relativeWarp * ((float)y / intr.Height - 0.5f)); // gentle non-affine error
            v[i] = (4.2f / (z * warp)) - 0.9f;
        }
        return new DepthAnythingPrediction(v, intr.Width, intr.Height, DepthAnythingOutputKind.RelativeDisparity, 0, 518, 518);
    }

    /// <summary>RealSense-like depth: the silhouette is fattened by <paramref name="fatten"/> px and a hole is punched in the top.</summary>
    private static float[] FakeRealSense(float[] truth, bool[] obj, int fatten, bool hole)
    {
        int w = Intr().Width, h = Intr().Height;
        var d = (float[])truth.Clone();
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                int i = (y * w) + x;
                if (obj[i]) continue;
                // Mixed pixels: background next to the object takes the nearest object depth.
                float best = 0;
                for (int dy = -fatten; dy <= fatten && best == 0; dy++)
                    for (int dx = -fatten; dx <= fatten; dx++)
                    {
                        int xx = x + dx, yy = y + dy;
                        if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
                        int j = (yy * w) + xx;
                        if (obj[j]) { best = truth[j]; break; }
                    }
                if (best > 0) d[i] = best;
            }
        if (hole)
        {
            var idx = Enumerable.Range(0, d.Length).Where(i => obj[i]).ToArray();
            int c = idx[idx.Length / 2];
            int cx = c % w, cy = c / w;
            for (int y = cy - 10; y <= cy + 10; y++)
                for (int x = cx - 14; x <= cx + 14; x++)
                    if (x >= 0 && y >= 0 && x < w && y < h) d[(y * w) + x] = 0;
        }
        return d;
    }

    [Fact]
    public void FloorGeometryAnchor_RecoversMetricDepthWithoutRealSense()
    {
        var (truth, obj, c2w) = RenderTruth(Cam1);
        var p = FakeDepthAnything(truth);
        var a = DepthAnythingMetricAligner.Align(p, Intr(), c2w, realSenseDepth: null, DepthAnchorMode.FloorGeometry);
        _out.WriteLine(a.Description + $" | median err {a.MedianAbsErrorMm:F2} mm");
        Assert.True(a.Ok, a.Failure);
        Assert.Equal(DepthAnchorMode.FloorGeometry, a.ModeUsed);
        double worst = 0;
        for (int i = 0; i < truth.Length; i++)
            if (obj[i]) worst = Math.Max(worst, Math.Abs(a.MetricDepth[i] - truth[i]) / truth[i]);
        Assert.True(worst < 0.005, $"object depth error {worst * 100:F2}%");
    }

    [Fact]
    public void DepthAnythingOnly_TwoCameras_MeasuresBox()
    {
        var views = new List<FusedDepthView>();
        foreach (var (eye, name) in new[] { (Cam1, "CAM1"), (Cam2, "CAM2") })
        {
            var (truth, _, c2w) = RenderTruth(eye);
            var a = DepthAnythingMetricAligner.Align(FakeDepthAnything(truth, 0.03f), Intr(), c2w, null, DepthAnchorMode.FloorGeometry);
            Assert.True(a.Ok, a.Failure);
            views.Add(new FusedDepthView(name, name, Intr(), a.MetricDepth, c2w));
        }
        var r = FusedMeasurementEngine.Measure(new FusedMeasurementRequest(views)).Result;
        _out.WriteLine($"DA-only: {r.LengthMm:F1} × {r.WidthMm:F1} × {r.HeightMm:F1} mm, valid={r.IsValid}");
        Assert.InRange(r.LengthMm, 285, 315);
        Assert.InRange(r.WidthMm, 188, 212);
        Assert.InRange(r.HeightMm, 140, 160);
    }

    [Fact]
    public void Fusion_RemovesFattenedEdges_AndFillsHoles()
    {
        var rsViews = new List<FusedDepthView>();
        var fusedViews = new List<FusedDepthView>();
        foreach (var (eye, name) in new[] { (Cam1, "CAM1"), (Cam2, "CAM2") })
        {
            var (truth, obj, c2w) = RenderTruth(eye);
            var rs = FakeRealSense(truth, obj, fatten: 4, hole: true);
            var pred = FakeDepthAnything(truth, 0.04f);
            var align = DepthAnythingMetricAligner.AlignToDepth(pred, rs);
            Assert.True(align.Ok, align.Failure);
            var fusion = DepthFusion.Fuse(rs, align.MetricDepth, Intr().Width, Intr().Height);
            _out.WriteLine($"{name}: agree {fusion.Stats.AgreementPercentage:F0}%, edge re-cut {fusion.Stats.EdgePixelsReplaced}, holes filled {fusion.Stats.HolesFilled}");
            Assert.True(fusion.Stats.EdgePixelsReplaced > 50);
            Assert.True(fusion.Stats.HolesFilled > 300);
            rsViews.Add(new FusedDepthView(name, name, Intr(), rs, c2w));
            fusedViews.Add(new FusedDepthView(name, name, Intr(), fusion.Depth, c2w));
        }
        // Without the cross-view filter the stereo fattening survives in RealSense-only, which is what fusion must fix.
        var opts = new FusedMeasurementOptions(CrossViewFilter: false);
        var rsR = FusedMeasurementEngine.Measure(new FusedMeasurementRequest(rsViews, Options: opts)).Result;
        var fR = FusedMeasurementEngine.Measure(new FusedMeasurementRequest(fusedViews, Options: opts)).Result;
        _out.WriteLine($"RealSense-only: {rsR.LengthMm:F1} × {rsR.WidthMm:F1} × {rsR.HeightMm:F1}");
        _out.WriteLine($"Fused:          {fR.LengthMm:F1} × {fR.WidthMm:F1} × {fR.HeightMm:F1}");
        double rsErr = Math.Abs(rsR.LengthMm - 300) + Math.Abs(rsR.WidthMm - 200);
        double fErr = Math.Abs(fR.LengthMm - 300) + Math.Abs(fR.WidthMm - 200);
        Assert.True(fErr < rsErr, $"fusion footprint error {fErr:F1} mm should beat RealSense-only {rsErr:F1} mm");
        Assert.InRange(fR.HeightMm, 142, 158);
    }

    [Fact]
    public void LegacyV2Disparity_StillAlignsFromFloorGeometry()
    {
        var (truth, obj, c2w) = RenderTruth(Cam1);
        var a = DepthAnythingMetricAligner.Align(FakeDepthAnythingV2(truth), Intr(), c2w, realSenseDepth: null, DepthAnchorMode.FloorGeometry);
        Assert.True(a.Ok, a.Failure);
        double worst = 0;
        for (int i = 0; i < truth.Length; i++)
            if (obj[i]) worst = Math.Max(worst, Math.Abs(a.MetricDepth[i] - truth[i]) / truth[i]);
        Assert.True(worst < 0.01, $"worst relative error {worst:P2}");
    }

    [Fact]
    public void Da3RelativeDepth_AlignsToRealSense()
    {
        var (truth, obj, c2w) = RenderTruth(Cam1);
        var a = DepthAnythingMetricAligner.Align(FakeDepthAnything(truth), Intr(), c2w, truth, DepthAnchorMode.RealSense);
        _out.WriteLine(a.Description + $" | a {a.A:F4} b {a.B:F4} | median err {a.MedianAbsErrorMm:F2} mm");
        Assert.True(a.Ok, a.Failure);
        Assert.InRange(a.A, 2.6, 2.8);       // 1 / 0.37
        Assert.True(a.MedianAbsErrorMm < 1.0);
    }

    [Theory]
    [InlineData("models/depth_anything_v3_small.onnx", DepthAnythingOutputKind.RelativeDepth)]
    [InlineData("models/da3_small.onnx", DepthAnythingOutputKind.RelativeDepth)]
    [InlineData("models/da3metric_large.onnx", DepthAnythingOutputKind.MetricDepth)]
    [InlineData("models/depth_anything_v2_small.onnx", DepthAnythingOutputKind.RelativeDisparity)]
    public void Estimator_GuessesOutputKindFromFileName(string path, DepthAnythingOutputKind expected) =>
        Assert.Equal(expected, DepthAnythingEstimator.GuessKindFromName(path));

    [Fact]
    public void ImageSubtraction_MasksEmptySceneInDepthAnythingViews_IncludingRealSenseHoles()
    {
        var intr = Intr();
        int w = intr.Width, h = intr.Height, n = w * h;
        // Empty scene: a flat wall 1.2 m away.
        var empty = Enumerable.Repeat(1.2f, n).ToArray();
        var model = new DimensioningStudio.Measurement.BackgroundModel("CAM1", w, h, empty, empty, DateTimeOffset.UtcNow, 30);

        // Now an object 0.8 m away fills the centre. RealSense has a hole on the object AND on the wall.
        bool IsObject(int i) => Math.Abs((i % w) - (w / 2)) < 60 && Math.Abs((i / w) - (h / 2)) < 50;
        var rs = new float[n];
        var da = new float[n];
        for (int i = 0; i < n; i++) rs[i] = da[i] = IsObject(i) ? 0.8f : 1.2f;
        int holeOnObject = ((h / 2) * w) + (w / 2), holeOnWall = (10 * w) + 10;
        rs[holeOnObject] = 0; rs[holeOnWall] = 0;            // RealSense saw nothing there…
        da[holeOnObject] = 0.81f; da[holeOnWall] = 1.19f;     // …Depth Anything V3 filled both.
        da[(h / 2 * w) + (w / 2) + 5] = 1.5f;                 // DA error on a pixel RealSense measured: RealSense decides.

        var rsView = new FusedDepthView("CAM1", "Cam 1", intr, rs, Matrix4x4.Identity);
        var views = new List<FusedDepthView> { new("CAM1", "Cam 1", intr, da, Matrix4x4.Identity) };
        var warnings = DepthAnythingMeasurementService.AttachBackgrounds([rsView], views, s => s == "CAM1" ? model : null);

        Assert.Contains("no colour image", Assert.Single(warnings)); // depth-only empty scene → asks for a new capture
        var mask = views[0].BackgroundMask!;
        Assert.True(mask[holeOnWall]);                        // DA-filled wall pixel is subtracted
        Assert.False(mask[holeOnObject]);                     // DA-filled object pixel is kept
        Assert.False(mask[(h / 2 * w) + (w / 2) + 5]);        // RealSense (object) wins over a wrong DA pixel
        int objKept = 0, wallKept = 0;
        for (int i = 0; i < n; i++) { if (IsObject(i) && !mask[i]) objKept++; if (!IsObject(i) && !mask[i]) wallKept++; }
        Assert.True(objKept > 0.99 * 119 * 99, $"object kept {objKept}");
        Assert.Equal(0, wallKept);
    }

    [Fact]
    public void ImageSubtraction_WarnsForCameraWithoutEmptyScene()
    {
        var intr = Intr();
        var d = Enumerable.Repeat(1f, intr.Width * intr.Height).ToArray();
        var views = new List<FusedDepthView> { new("CAM2", "Cam 2", intr, d, Matrix4x4.Identity) };
        var warnings = DepthAnythingMeasurementService.AttachBackgrounds([], views, _ => null);
        Assert.Single(warnings);
        Assert.Null(views[0].BackgroundMask);
        Assert.Empty(DepthAnythingMeasurementService.AttachBackgrounds([], views, null)); // subtraction off: silent
    }

    [Theory]
    [InlineData("models/depth_anything_v2_small.onnx")]
    [InlineData(@"D:\Vision\RealSense\models\depth_anything_v2_small.onnx")]
    [InlineData("C:/apps/depth_anything_v2_base.onnx")]
    [InlineData("")]
    [InlineData(null)]
    public void SavedV2ModelPath_MigratesToV3(string? saved) =>
        Assert.Equal(DimensioningStudio.Core.Configuration.AppSettings.DefaultDepthAnythingModelPath,
                     DimensioningStudio.Core.Configuration.AppSettings.MigrateDepthAnythingModelPath(saved));

    [Fact]
    public void CustomModelPath_IsKept() =>
        Assert.Equal(@"D:\models\da3_base.onnx", DimensioningStudio.Core.Configuration.AppSettings.MigrateDepthAnythingModelPath(@"D:\models\da3_base.onnx"));

    [Fact]
    public void Estimator_RunsBundledModel_WhenPresent()
    {
        string? model = FindModel();
        if (model is null) { _out.WriteLine("models/depth_anything_v3_small.onnx not present: skipped."); return; }
        using var est = new DepthAnythingEstimator(model, targetShortSide: 266);
        int w = 160, h = 120;
        var color = new byte[w * h * 3];
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
            {
                int o = ((y * w) + x) * 3;
                bool box = x > 50 && x < 110 && y > 35 && y < 85;
                byte v = (byte)(box ? 220 : 60 + (y / 2));
                color[o] = v; color[o + 1] = (byte)(box ? 120 : v); color[o + 2] = v;
            }
        var intr = new CameraIntrinsics(w, h, 100, 100, 80, 60, "none", []);
        var frame = new CapturedFrameSet
        {
            SerialNumber = "T", SourceKind = CameraSourceKind.Simulated, FrameNumber = 1, TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = color, ColorWidth = w, ColorHeight = h, ColorStride = w * 3, ColorFormat = CameraPixelFormat.Rgb24,
            DepthData = new ushort[w * h], DepthWidth = w, DepthHeight = h, DepthScaleMeters = 0.0001f, IsDepthAlignedToColor = true,
            ColorIntrinsics = intr, DepthIntrinsics = intr, Quality = DepthQualityMetrics.Empty, MeasuredFps = 30
        };
        var p = est.Predict(frame);
        _out.WriteLine($"{est.StatusMessage} | input {p.InputWidth}×{p.InputHeight} | {p.InferenceMs:F0} ms");
        Assert.Equal(w * h, p.Values.Length);
        Assert.All(p.Values, v => Assert.True(float.IsFinite(v)));
        Assert.True(p.Values.Max() - p.Values.Min() > 1e-3f);
        Assert.Equal(DepthAnythingOutputKind.RelativeDepth, est.Kind);
        Assert.True(est.IsDepthAnything3);
        Assert.NotNull(p.Confidence);
        Assert.Equal(w * h, p.Confidence!.Length);
        // DA3 predicts (relative) depth, which is always positive — unlike V2's shifted disparity.
        Assert.All(p.Values, v => Assert.True(v > 0));
    }

    private static string? FindModel()
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            var f = Path.Combine(dir.FullName, "models", "depth_anything_v3_small.onnx");
            if (File.Exists(f)) return f;
            dir = dir.Parent;
        }
        return null;
    }
}
