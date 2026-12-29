using System.Numerics;
using System.Text;
using DimensioningStudio.Measurement.DualCamera;
using Xunit;
using Xunit.Abstractions;

namespace DimensioningStudio.Tests;

/// <summary>Offline replay of a hardware capture saved with DS_DUMP_VIEWS. Runs only when DS_REPLAY_DIR is set.</summary>
public class ReplayDumpTests(ITestOutputHelper output)
{
    [Fact]
    public void Replay_saved_capture()
    {
        string? dir = Environment.GetEnvironmentVariable("DS_REPLAY_DIR");
        if (string.IsNullOrWhiteSpace(dir) || !Directory.Exists(dir)) return;
        string category = Environment.GetEnvironmentVariable("DS_REPLAY_CATEGORY") ?? "Box / Package";

        var views = FusedViewDump.Load(dir);
        foreach (var v in views)
        {
            var all = new List<Vector3>();
            var intr0 = v.Intrinsics;
            int stride = Math.Max(2, (int)Math.Sqrt(v.Width * v.Height / 40_000.0));
            for (int y = 0; y < v.Height; y += stride)
                for (int x = 0; x < v.Width; x += stride)
                {
                    float d = v.DepthAt(x, y);
                    if (d <= 0) continue;
                    all.Add(Vector3.Transform(new Vector3((x - intr0.Ppx) / intr0.Fx * d, (y - intr0.Ppy) / intr0.Fy * d, d), v.CameraToWorld));
                }
            var hist = new int[30];
            foreach (var p in all) { int b = (int)Math.Floor((p.Z + 0.25) / 0.02); if (b >= 0 && b < 30) hist[b]++; }
            output.WriteLine($"{v.Label}: {all.Count} pts; Z hist 2cm from -25cm: {string.Join(' ', hist)}");
            var wideHist = new int[40];
            foreach (var p in all) { int b = (int)Math.Floor((p.Z + 1.0) / 0.05); if (b >= 0 && b < 40) wideHist[b]++; }
            output.WriteLine($"  Z hist 5cm from -100cm: {string.Join(' ', wideHist)}");
            var depths = new List<float>();
            for (int i = 0; i < v.DepthMeters.Length; i += 7) if (v.DepthMeters[i] > 0) depths.Add(v.DepthMeters[i]);
            depths.Sort();
            output.WriteLine($"  depth p10 {depths[depths.Count / 10]:F3} p50 {depths[depths.Count / 2]:F3} p90 {depths[depths.Count * 9 / 10]:F3}");
            foreach (var (band, tilt, min) in new[] { (0.05, 4.5, 1000), (0.2, 13.0, 4000), (0.3, 13.0, 2000) })
            {
                var f = FusedViewAligner.FitFloor(all, band, tilt, min);
                output.WriteLine(f is { } ff
                    ? $"  fit band {band} tilt<{tilt}: n=({ff.N.X:F3},{ff.N.Y:F3},{ff.N.Z:F3}) d={ff.D * 1000:F0}mm tilt {ff.Tilt:F1} pivot ({ff.Pivot.X:F2},{ff.Pivot.Y:F2},{ff.Pivot.Z:F3})"
                    : $"  fit band {band} tilt<{tilt}: none");
            }
        }
        var aligned = FusedViewAligner.Align(views, levelFloor: true, register: false);
        foreach (var n in aligned.Notes) output.WriteLine("note: " + n);
        foreach (var w in aligned.Warnings) output.WriteLine("warn: " + w);

        // Above-floor occupancy per camera on a shared 2 cm grid (digit = max height / 5 cm).
        float x0 = -0.6f, x1 = 1.0f, y0 = -0.9f, y1 = 0.5f, cell = 0.025f;
        int cols = (int)((x1 - x0) / cell), rows = (int)((y1 - y0) / cell);
        for (int vi = 0; vi < aligned.Views.Count; vi++)
        {
            var v = aligned.Views[vi];
            var top = new float[cols * rows];
            var cnt = new int[cols * rows];
            var intr = v.Intrinsics;
            for (int y = 0; y < v.Height; y += 2)
            {
                for (int x = 0; x < v.Width; x += 2)
                {
                    float d = v.DepthAt(x, y);
                    if (d <= 0 || d > 1.6f) continue;
                    var p = Vector3.Transform(new Vector3((x - intr.Ppx) / intr.Fx * d, (y - intr.Ppy) / intr.Fy * d, d), v.CameraToWorld);
                    if (p.Z < 0.03f || p.Z > 0.8f) continue;
                    int cx = (int)((p.X - x0) / cell), cy = (int)((p.Y - y0) / cell);
                    if (cx < 0 || cy < 0 || cx >= cols || cy >= rows) continue;
                    int c = (cy * cols) + cx;
                    cnt[c]++;
                    top[c] = MathF.Max(top[c], p.Z);
                }
            }
            output.WriteLine($"== {v.Label} cam at {v.CameraPositionWorld.X:F2},{v.CameraPositionWorld.Y:F2},{v.CameraPositionWorld.Z:F2}  (x {x0}..{x1}, rows y from {y1} down)");
            for (int r = rows - 1; r >= 0; r--)
            {
                var sb = new StringBuilder();
                for (int c = 0; c < cols; c++)
                {
                    int k = (r * cols) + c;
                    sb.Append(cnt[k] < 3 ? '.' : (char)('0' + Math.Min(9, (int)(top[k] / 0.05f))));
                }
                output.WriteLine(sb.ToString());
            }
        }

        DimensioningStudio.Measurement.DualCamera.Models.BoxModel.DebugSides = s => output.WriteLine("  side " + s);
        var opts = new FusedMeasurementOptions(CrossViewFilter: Environment.GetEnvironmentVariable("DS_REPLAY_NOCROSS") != "1", AutoRegister: Environment.GetEnvironmentVariable("DS_REPLAY_REGISTER") == "1", CrossViewMarginMeters: double.TryParse(Environment.GetEnvironmentVariable("DS_REPLAY_MARGIN"), System.Globalization.CultureInfo.InvariantCulture, out var mg) ? mg : new FusedMeasurementOptions().CrossViewMarginMeters);
        var outcome = FusedMeasurementEngine.Measure(new FusedMeasurementRequest(views, category, Options: opts));
        var r0 = outcome.Result;
        try
        {
            var img = DualCameraMeasurementService.RenderOverlay(outcome.AlignedViews ?? views, outcome);
            DimensioningStudio.Vision.Aruco.ArucoImageIo.SavePng(img, Path.Combine(dir, "replay_overlay.png"));
        }
        catch (Exception ex)
        {
            output.WriteLine("overlay failed: " + ex.Message);
        }
        output.WriteLine($"RESULT valid={r0.IsValid} L {r0.LengthMm:F1} W {r0.WidthMm:F1} H {r0.HeightMm:F1} | {outcome.Summary?.ModelNote}");
        output.WriteLine("  notes: " + r0.ValidationNotes);
        foreach (var ft in outcome.Summary?.Features ?? []) output.WriteLine("  feature: " + ft);


        // Per camera: the box top's height and footprint extents seen by that camera alone (aligned views).
        if (outcome.Model is { } fit)
        {
            var rect = fit.Footprint;
            foreach (var v in outcome.AlignedViews ?? views)
            {
                var top = new List<float>();
                var us = new List<float>();
                var vs = new List<float>();
                var intr = v.Intrinsics;
                for (int y = 0; y < v.Height; y += 2)
                    for (int x = 0; x < v.Width; x += 2)
                    {
                        float d = v.DepthAt(x, y);
                        if (d <= 0) continue;
                        var p = Vector3.Transform(new Vector3((x - intr.Ppx) / intr.Fx * d, (y - intr.Ppy) / intr.Fy * d, d), v.CameraToWorld);
                        if (!rect.Contains(p, 0.04) || p.Z < 0.5 * fit.HeightMeters) continue;
                        if (p.Z > fit.HeightMeters - 0.02 && p.Z < fit.HeightMeters + 0.02) top.Add(p.Z);
                        if (p.Z > fit.HeightMeters - 0.01) { us.Add((float)rect.ProjU(p)); vs.Add((float)rect.ProjV(p)); }
                    }
                top.Sort(); us.Sort(); vs.Sort();
                string Q(List<float> a, double q) => a.Count > 10 ? (a[(int)(q * (a.Count - 1))] * 1000).ToString("F0") : "-";
                output.WriteLine($"  {v.Label}: top z median {Q(top, 0.5)} (n{top.Count}); top U {Q(us, 0.01)}..{Q(us, 0.99)}  V {Q(vs, 0.01)}..{Q(vs, 0.99)}  | rect U {rect.LoU * 1000:F0}..{rect.HiU * 1000:F0} V {rect.LoV * 1000:F0}..{rect.HiV * 1000:F0}");
            }
        }
    }
}
