using System.Numerics;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.Measurement.DepthAnything;

/// <summary>Where the metric scale of the Depth Anything map comes from.</summary>
public enum DepthAnchorMode
{
    /// <summary>Floor geometry when the floor spans enough depth to fix scale and shift, otherwise RealSense.</summary>
    Auto,

    /// <summary>
    /// Calibration only: the ArUco/floor calibration says how far the floor is along every pixel ray. The object's
    /// depth then comes purely from Depth Anything — no RealSense depth sample is used.
    /// </summary>
    FloorGeometry,

    /// <summary>Every valid RealSense depth pixel (floor and object) anchors the scale and shift.</summary>
    RealSense
}

public sealed record DepthAnythingAlignment(
    float[] MetricDepth,
    double A,
    double B,
    DepthAnchorMode ModeUsed,
    string Description,
    int AnchorSamples,
    double InlierPercentage,
    double MedianAbsErrorMm,
    double MedianRelErrorPct,
    bool Ok,
    string? Failure)
{
    public static DepthAnythingAlignment Failed(int w, int h, string why) =>
        new(new float[w * h], 0, 0, DepthAnchorMode.Auto, why, 0, 0, double.NaN, double.NaN, false, why);
}

public sealed record DepthAlignOptions(
    int MaxSamples = 24_000,
    int Iterations = 500,
    double RansacRelThreshold = 0.04,
    double RefineRelThreshold = 0.025,
    double MinRangeMeters = 0.05,
    double MaxRangeMeters = 3.0,
    // The floor must span this relative depth range (p5..p95 of 1/z) or scale and shift cannot be separated.
    double MinFloorDepthSpread = 0.10,
    double MinFloorInlierFraction = 0.35,
    int MinAnchors = 400,
    // Auto mode: if RealSense sees the floor this much (median relative depth) away from the calibrated floor, the
    // camera has moved since calibration and floor geometry would scale Depth Anything wrongly.
    double MaxFloorDrift = 0.025);

/// <summary>
/// Turns Depth Anything's output into metres. Depth Anything 3 predicts depth up to scale and metric models predict
/// metres, so both fit z = a·d + b robustly (RANSAC, then least squares on inliers). Legacy V2 relative models predict
/// disparity d ≈ a⁻¹·(1/z) − b and fit 1/z = a·d + b instead.
/// <para>Anchors are either the calibrated floor (ray ∩ floor plane for every pixel — independent of RealSense; object
/// pixels are rejected as RANSAC outliers) or the RealSense depth.</para>
/// </summary>
public static class DepthAnythingMetricAligner
{
    public static DepthAnythingAlignment Align(
        DepthAnythingPrediction prediction,
        CameraIntrinsics intrinsics,
        Matrix4x4 cameraToWorld,
        float[]? realSenseDepth,
        DepthAnchorMode mode,
        DepthAlignOptions? options = null)
    {
        var o = options ?? new DepthAlignOptions();
        int w = prediction.Width, h = prediction.Height;
        string? floorWhy = null;

        if (mode is DepthAnchorMode.Auto or DepthAnchorMode.FloorGeometry)
        {
            var floor = FloorAnchors(prediction, intrinsics, cameraToWorld, o);
            if (floor.X.Count >= o.MinAnchors)
            {
                var fit = FitRobust(floor.X, floor.Y, prediction.Kind, o);
                if (fit is { } f)
                {
                    double spread = InverseDepthSpread(floor.Y, f.Inliers, prediction.Kind);
                    double inlierFrac = f.Inliers.Count / (double)floor.X.Count;
                    double drift = mode == DepthAnchorMode.Auto && realSenseDepth is not null
                        ? FloorDrift(floor, f.Inliers, realSenseDepth, prediction.Kind)
                        : 0;
                    if (drift > o.MaxFloorDrift)
                    {
                        floorWhy = $"the calibrated floor disagrees with RealSense by {drift * 100:F1}% (camera moved since Master Calibration)";
                    }
                    else if (spread >= o.MinFloorDepthSpread && inlierFrac >= o.MinFloorInlierFraction)
                    {
                        return Build(prediction, f, floor.X, floor.Y, DepthAnchorMode.FloorGeometry,
                            $"Floor geometry (calibration only, no RealSense depth): {f.Inliers.Count:N0} floor rays, depth spread {spread * 100:F0}%",
                            o);
                    }
                    else floorWhy = spread < o.MinFloorDepthSpread
                        ? $"the floor spans only {spread * 100:F0}% in depth (camera looks almost straight down), so scale and shift cannot be separated"
                        : $"only {inlierFrac * 100:F0}% of the floor rays agree (object or clutter covers the floor)";
                }
                else floorWhy = "no consistent floor fit";
            }
            else floorWhy = "too few pixel rays hit the calibrated floor";

            if (mode == DepthAnchorMode.FloorGeometry)
                return DepthAnythingAlignment.Failed(w, h, $"Floor-geometry scale failed: {floorWhy}. Use Auto or RealSense anchoring.");
        }

        if (realSenseDepth is null)
            return DepthAnythingAlignment.Failed(w, h, $"No metric anchor: {floorWhy ?? "no floor"} and no RealSense depth.");

        var rs = RealSenseAnchors(prediction, realSenseDepth, o);
        if (rs.X.Count < o.MinAnchors)
            return DepthAnythingAlignment.Failed(w, h, $"Too few valid RealSense pixels ({rs.X.Count}) to scale Depth Anything.");
        var rf = FitRobust(rs.X, rs.Y, prediction.Kind, o);
        if (rf is null)
            return DepthAnythingAlignment.Failed(w, h, "Depth Anything does not agree with RealSense depth (no consistent scale).");
        string desc = $"RealSense-anchored scale: {rf.Value.Inliers.Count:N0} of {rs.X.Count:N0} depth pixels"
                      + (floorWhy is not null && mode == DepthAnchorMode.Auto ? $" (floor-only not possible: {floorWhy})" : string.Empty);
        return Build(prediction, rf.Value, rs.X, rs.Y, DepthAnchorMode.RealSense, desc, o);
    }

    /// <summary>Global affine fit of a prediction against a reference depth, used by the fusion (always RealSense).</summary>
    public static DepthAnythingAlignment AlignToDepth(DepthAnythingPrediction prediction, float[] referenceDepth, DepthAlignOptions? options = null)
    {
        var o = options ?? new DepthAlignOptions();
        var rs = RealSenseAnchors(prediction, referenceDepth, o);
        if (rs.X.Count < o.MinAnchors)
            return DepthAnythingAlignment.Failed(prediction.Width, prediction.Height, $"Too few valid RealSense pixels ({rs.X.Count}).");
        var f = FitRobust(rs.X, rs.Y, prediction.Kind, o);
        if (f is null)
            return DepthAnythingAlignment.Failed(prediction.Width, prediction.Height, "Depth Anything does not agree with RealSense depth.");
        return Build(prediction, f.Value, rs.X, rs.Y, DepthAnchorMode.RealSense, "RealSense-anchored", o);
    }

    // ------------------------------------------------------------------ anchors

    private readonly record struct Anchors(List<float> X, List<float> Y, List<int>? Pixel = null);

    /// <summary>Median relative difference between the calibrated floor depth and RealSense depth on the floor inliers.</summary>
    private static double FloorDrift(Anchors floor, List<int> inliers, float[] rs, DepthAnythingOutputKind kind)
    {
        if (floor.Pixel is null) return 0;
        var rel = new List<double>(inliers.Count);
        foreach (int k in inliers)
        {
            float zr = rs[floor.Pixel[k]];
            if (zr <= 0) continue;
            double zf = kind == DepthAnythingOutputKind.RelativeDisparity ? 1.0 / floor.Y[k] : floor.Y[k];
            rel.Add(Math.Abs(zr - zf) / zf);
        }
        if (rel.Count < 100) return 0;
        rel.Sort();
        return rel[rel.Count / 2];
    }

    private static Anchors FloorAnchors(DepthAnythingPrediction p, CameraIntrinsics intr, Matrix4x4 camToWorld, DepthAlignOptions o)
    {
        int w = p.Width, h = p.Height;
        int stride = Math.Max(1, (int)Math.Sqrt((double)w * h / o.MaxSamples));
        var origin = Vector3.Transform(Vector3.Zero, camToWorld);
        var xs = new List<float>(o.MaxSamples);
        var ys = new List<float>(o.MaxSamples);
        var pix = new List<int>(o.MaxSamples);
        if (origin.Z <= 0.02f) return new Anchors(xs, ys, pix);
        float sx = (float)intr.Width / w, sy = (float)intr.Height / h;

        for (int y = stride / 2; y < h; y += stride)
        {
            for (int x = stride / 2; x < w; x += stride)
            {
                float u = x * sx, v = y * sy;
                var ray = new Vector3((u - intr.Ppx) / intr.Fx, (v - intr.Ppy) / intr.Fy, 1f);
                var dir = Vector3.TransformNormal(ray, camToWorld);
                if (dir.Z > -1e-3f) continue;
                float z = -origin.Z / dir.Z; // camera-frame z of the floor along this ray (ray has z = 1)
                if (z < o.MinRangeMeters || z > o.MaxRangeMeters) continue;
                float pv = p.Values[(y * w) + x];
                if (!float.IsFinite(pv)) continue;
                xs.Add(pv);
                ys.Add(p.Kind == DepthAnythingOutputKind.RelativeDisparity ? 1f / z : z);
                pix.Add((y * w) + x);
            }
        }
        return new Anchors(xs, ys, pix);
    }

    private static Anchors RealSenseAnchors(DepthAnythingPrediction p, float[] depth, DepthAlignOptions o)
    {
        int w = p.Width, h = p.Height;
        int n = Math.Min(depth.Length, w * h);
        int valid = 0;
        for (int i = 0; i < n; i++) if (depth[i] > 0) valid++;
        int step = Math.Max(1, valid / o.MaxSamples);
        var xs = new List<float>(Math.Min(valid, o.MaxSamples) + 1);
        var ys = new List<float>(xs.Capacity);
        int k = 0;
        for (int i = 0; i < n; i++)
        {
            float z = depth[i];
            if (z <= 0 || z < o.MinRangeMeters || z > o.MaxRangeMeters) continue;
            if ((k++ % step) != 0) continue;
            float pv = p.Values[i];
            if (!float.IsFinite(pv)) continue;
            xs.Add(pv);
            ys.Add(p.Kind == DepthAnythingOutputKind.RelativeDisparity ? 1f / z : z);
        }
        return new Anchors(xs, ys);
    }

    // ------------------------------------------------------------------ robust fit  y = a·x + b

    private readonly record struct LineFit(double A, double B, List<int> Inliers);

    private static LineFit? FitRobust(List<float> xs, List<float> ys, DepthAnythingOutputKind kind, DepthAlignOptions o)
    {
        int n = xs.Count;
        if (n < 10) return null;
        var rng = new Random(12345);
        double bestA = 0, bestB = 0;
        int bestCount = -1;
        float xMin = xs.Min(), xMax = xs.Max();
        float minDx = (xMax - xMin) * 0.02f;

        for (int it = 0; it < o.Iterations; it++)
        {
            int i = rng.Next(n), j = rng.Next(n);
            float dx = xs[j] - xs[i];
            if (MathF.Abs(dx) <= minDx) continue;
            double a = (ys[j] - ys[i]) / dx;
            if (a <= 0) continue; // larger network output always means closer / farther consistently
            double b = ys[i] - (a * xs[i]);
            int count = CountInliers(xs, ys, a, b, o.RansacRelThreshold);
            if (count > bestCount) { bestCount = count; bestA = a; bestB = b; }
        }
        if (bestCount < 10) return null;

        double ca = bestA, cb = bestB;
        foreach (double thr in new[] { o.RansacRelThreshold, o.RefineRelThreshold, o.RefineRelThreshold })
        {
            var inl = InlierIndices(xs, ys, ca, cb, thr);
            if (inl.Count < 10) break;
            if (!LeastSquares(xs, ys, inl, out double na, out double nb) || na <= 0) break;
            ca = na; cb = nb;
        }
        var final = InlierIndices(xs, ys, ca, cb, o.RefineRelThreshold);
        if (final.Count < 10) return null;
        return new LineFit(ca, cb, final);
    }

    private static int CountInliers(List<float> xs, List<float> ys, double a, double b, double thr)
    {
        int c = 0;
        for (int k = 0; k < xs.Count; k++)
        {
            double pred = (a * xs[k]) + b;
            if (Math.Abs(pred - ys[k]) <= thr * ys[k]) c++;
        }
        return c;
    }

    private static List<int> InlierIndices(List<float> xs, List<float> ys, double a, double b, double thr)
    {
        var l = new List<int>();
        for (int k = 0; k < xs.Count; k++)
        {
            double pred = (a * xs[k]) + b;
            if (Math.Abs(pred - ys[k]) <= thr * ys[k]) l.Add(k);
        }
        return l;
    }

    private static bool LeastSquares(List<float> xs, List<float> ys, List<int> idx, out double a, out double b)
    {
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        foreach (int k in idx) { sx += xs[k]; sy += ys[k]; sxx += xs[k] * (double)xs[k]; sxy += xs[k] * (double)ys[k]; }
        int n = idx.Count;
        double den = (n * sxx) - (sx * sx);
        if (Math.Abs(den) < 1e-12) { a = b = 0; return false; }
        a = ((n * sxy) - (sx * sy)) / den;
        b = (sy - (a * sx)) / n;
        return true;
    }

    private static double InverseDepthSpread(List<float> ys, List<int> inliers, DepthAnythingOutputKind kind)
    {
        var v = inliers.Select(k => kind == DepthAnythingOutputKind.RelativeDisparity ? ys[k] : 1f / ys[k]).OrderBy(x => x).ToArray();
        if (v.Length < 10) return 0;
        double lo = v[(int)(v.Length * 0.05)], hi = v[(int)(v.Length * 0.95)], med = v[v.Length / 2];
        return med > 0 ? (hi - lo) / med : 0;
    }

    // ------------------------------------------------------------------ output

    private static DepthAnythingAlignment Build(
        DepthAnythingPrediction p, LineFit fit, List<float> xs, List<float> ys, DepthAnchorMode mode, string desc, DepthAlignOptions o)
    {
        var depth = ToMetric(p, fit.A, fit.B, o);
        var abs = new List<double>(fit.Inliers.Count);
        var rel = new List<double>(fit.Inliers.Count);
        foreach (int k in fit.Inliers)
        {
            double zr = p.Kind == DepthAnythingOutputKind.RelativeDisparity ? 1.0 / ys[k] : ys[k];
            double v = (fit.A * xs[k]) + fit.B;
            double zp = p.Kind == DepthAnythingOutputKind.RelativeDisparity ? (v > 1e-6 ? 1.0 / v : double.NaN) : v;
            if (!double.IsFinite(zp)) continue;
            abs.Add(Math.Abs(zp - zr) * 1000.0);
            rel.Add(Math.Abs(zp - zr) / zr * 100.0);
        }
        abs.Sort(); rel.Sort();
        return new DepthAnythingAlignment(
            depth, fit.A, fit.B, mode, desc, xs.Count,
            fit.Inliers.Count * 100.0 / Math.Max(1, xs.Count),
            abs.Count > 0 ? abs[abs.Count / 2] : double.NaN,
            rel.Count > 0 ? rel[rel.Count / 2] : double.NaN,
            true, null);
    }

    internal static float[] ToMetric(DepthAnythingPrediction p, double a, double b, DepthAlignOptions o)
    {
        var depth = new float[p.Width * p.Height];
        float lo = (float)Math.Min(o.MinRangeMeters, 0.05), hi = (float)(o.MaxRangeMeters * 2);
        for (int i = 0; i < depth.Length; i++)
        {
            double v = (a * p.Values[i]) + b;
            double z = p.Kind == DepthAnythingOutputKind.RelativeDisparity ? (v > 1e-6 ? 1.0 / v : 0) : v;
            depth[i] = z >= lo && z <= hi ? (float)z : 0f;
        }
        return depth;
    }
}
