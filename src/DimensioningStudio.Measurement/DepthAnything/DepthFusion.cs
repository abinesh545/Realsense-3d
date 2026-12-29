namespace DimensioningStudio.Measurement.DepthAnything;

/// <summary>Where a fused depth pixel came from.</summary>
public enum FusedPixelSource : byte
{
    None = 0,

    /// <summary>RealSense depth, confirmed by Depth Anything (or away from any edge).</summary>
    RealSense = 1,

    /// <summary>RealSense pixel on a Depth Anything edge that contradicted it (stereo mixed / flying pixel): replaced.</summary>
    DepthAnythingEdge = 2,

    /// <summary>RealSense had no depth (hole, dark/shiny surface, stereo occlusion): filled from Depth Anything.</summary>
    DepthAnythingFill = 3
}

public sealed record DepthFusionOptions(
    double AgreeAbsMeters = 0.012,
    double AgreeRelative = 0.04,
    double EdgeAbsMeters = 0.010,
    double EdgeRelative = 0.03,
    int EdgeBandRadius = 3,
    int OffsetRadius = 15,
    int OffsetMinSamples = 25,
    bool FillHoles = true,
    double MaxOffsetMeters = 0.06);

public sealed record DepthFusionStats(
    int RealSenseValidPixels,
    int AgreePixels,
    int EdgePixelsReplaced,
    int HolesFilled,
    int DisagreeKeptRealSense,
    int DepthAnythingEdgePixels,
    double AgreementPercentage,
    double MedianDaVsRsMm,
    double MedianDaVsRsPercent);

public sealed record DepthFusionResult(float[] Depth, FusedPixelSource[] Source, bool[] Edges, DepthFusionStats Stats);

/// <summary>
/// Per-pixel collaboration of RealSense (metric, precise on textured surfaces, but with holes and "fattened",
/// mixed-depth silhouettes) and Depth Anything (dense, edges aligned with the image, but only approximately metric):
/// <list type="number">
/// <item>Depth Anything is first scaled to RealSense globally, then corrected locally: the residual RealSense − DA is
/// averaged in a window over pixels where both agree, so a filled value inherits the RealSense level around it.</item>
/// <item>Depth discontinuities are found in the Depth Anything map (it has no stereo edge artefacts) and grown into a
/// narrow band.</item>
/// <item>RealSense is kept wherever it agrees with Depth Anything (and wherever it disagrees away from an edge: there
/// the stereo measurement is trusted). On an edge where they disagree, the RealSense pixel is a mixed foreground /
/// background sample and is replaced by locally corrected Depth Anything. Holes are filled the same way.</item>
/// </list>
/// </summary>
public static class DepthFusion
{
    public static DepthFusionResult Fuse(float[] realSense, float[] depthAnything, int w, int h, DepthFusionOptions? options = null)
    {
        var o = options ?? new DepthFusionOptions();
        int n = w * h;
        var edges = DetectEdges(depthAnything, w, h, o);
        var band = Dilate(edges, w, h, o.EdgeBandRadius);

        // Residuals where both sensors agree → local offset field.
        var sum = new double[(w + 1) * (h + 1)];
        var cnt = new int[(w + 1) * (h + 1)];
        var absDiffs = new List<float>(n / 4);
        var relDiffs = new List<float>(n / 4);
        int rsValid = 0, agree = 0, sampleTick = 0;
        var agreeMask = new bool[n];
        for (int i = 0; i < n; i++)
        {
            float zr = realSense[i], zd = depthAnything[i];
            if (zr <= 0) continue;
            rsValid++;
            if (zd <= 0) continue;
            float diff = zr - zd;
            if ((sampleTick++ & 3) == 0)
            {
                absDiffs.Add(MathF.Abs(diff));
                relDiffs.Add(MathF.Abs(diff) / zr);
            }
            if (MathF.Abs(diff) <= Tolerance(zr, o))
            {
                agree++;
                agreeMask[i] = true;
            }
        }

        // Integral images of the agreeing residuals.
        for (int y = 0; y < h; y++)
        {
            double rowSum = 0;
            int rowCnt = 0;
            for (int x = 0; x < w; x++)
            {
                int i = (y * w) + x;
                if (agreeMask[i]) { rowSum += realSense[i] - depthAnything[i]; rowCnt++; }
                int ii = ((y + 1) * (w + 1)) + x + 1;
                sum[ii] = sum[ii - (w + 1)] + rowSum;
                cnt[ii] = cnt[ii - (w + 1)] + rowCnt;
            }
        }
        double globalOffset = MedianResidual(realSense, depthAnything, agreeMask);

        var depth = new float[n];
        var source = new FusedPixelSource[n];
        int replaced = 0, filled = 0, keptDisagree = 0;
        int r = o.OffsetRadius;
        for (int y = 0; y < h; y++)
        {
            int y0 = Math.Max(0, y - r), y1 = Math.Min(h - 1, y + r);
            for (int x = 0; x < w; x++)
            {
                int i = (y * w) + x;
                float zr = realSense[i], zd = depthAnything[i];

                if (zr > 0 && (agreeMask[i] || zd <= 0 || !band[i]))
                {
                    depth[i] = zr;
                    source[i] = FusedPixelSource.RealSense;
                    if (!agreeMask[i] && zd > 0) keptDisagree++;
                    continue;
                }
                if (zd <= 0) continue;
                if (zr <= 0 && !o.FillHoles) continue;

                int x0 = Math.Max(0, x - r), x1 = Math.Min(w - 1, x + r);
                int c = BoxCount(cnt, w, x0, y0, x1, y1);
                double off = c >= o.OffsetMinSamples ? BoxSum(sum, w, x0, y0, x1, y1) / c : globalOffset;
                off = Math.Clamp(off, -o.MaxOffsetMeters, o.MaxOffsetMeters);
                float z = (float)(zd + off);
                if (z <= 0) continue;
                depth[i] = z;
                if (zr > 0) { source[i] = FusedPixelSource.DepthAnythingEdge; replaced++; }
                else { source[i] = FusedPixelSource.DepthAnythingFill; filled++; }
            }
        }

        absDiffs.Sort();
        relDiffs.Sort();
        int edgeCount = 0;
        foreach (bool e in edges) if (e) edgeCount++;
        var stats = new DepthFusionStats(
            rsValid, agree, replaced, filled, keptDisagree, edgeCount,
            rsValid > 0 ? agree * 100.0 / rsValid : 0,
            absDiffs.Count > 0 ? absDiffs[absDiffs.Count / 2] * 1000.0 : double.NaN,
            relDiffs.Count > 0 ? relDiffs[relDiffs.Count / 2] * 100.0 : double.NaN);
        return new DepthFusionResult(depth, source, edges, stats);
    }

    private static float Tolerance(float z, DepthFusionOptions o) => (float)Math.Max(o.AgreeAbsMeters, o.AgreeRelative * z);

    /// <summary>
    /// Depth discontinuities of the Depth Anything map: central difference over two pixels (its edges are slightly
    /// soft after upsampling) larger than max(abs, rel·z).
    /// </summary>
    internal static bool[] DetectEdges(float[] d, int w, int h, DepthFusionOptions o)
    {
        var e = new bool[w * h];
        for (int y = 1; y < h - 1; y++)
        {
            for (int x = 1; x < w - 1; x++)
            {
                int i = (y * w) + x;
                float z = d[i];
                if (z <= 0) continue;
                float thr = (float)Math.Max(o.EdgeAbsMeters, o.EdgeRelative * z);
                float gx = Jump(d[i - 1], d[i + 1]);
                float gy = Jump(d[i - w], d[i + w]);
                if (gx > thr || gy > thr) e[i] = true;
            }
        }
        return e;

        static float Jump(float a, float b) => a > 0 && b > 0 ? MathF.Abs(a - b) : 0f;
    }

    internal static bool[] Dilate(bool[] m, int w, int h, int r)
    {
        if (r <= 0) return (bool[])m.Clone();
        var tmp = new bool[m.Length];
        var res = new bool[m.Length];
        for (int y = 0; y < h; y++)
        {
            int last = -10_000;
            for (int x = 0; x < w; x++) { if (m[(y * w) + x]) last = x; if (x - last <= r) tmp[(y * w) + x] = true; }
            last = 10_000;
            for (int x = w - 1; x >= 0; x--) { if (m[(y * w) + x]) last = x; if (last - x <= r) tmp[(y * w) + x] = true; }
        }
        for (int x = 0; x < w; x++)
        {
            int last = -10_000;
            for (int y = 0; y < h; y++) { if (tmp[(y * w) + x]) last = y; if (y - last <= r) res[(y * w) + x] = true; }
            last = 10_000;
            for (int y = h - 1; y >= 0; y--) { if (tmp[(y * w) + x]) last = y; if (last - y <= r) res[(y * w) + x] = true; }
        }
        return res;
    }

    private static double BoxSum(double[] s, int w, int x0, int y0, int x1, int y1)
    {
        int W = w + 1;
        return s[((y1 + 1) * W) + x1 + 1] - s[(y0 * W) + x1 + 1] - s[((y1 + 1) * W) + x0] + s[(y0 * W) + x0];
    }

    private static int BoxCount(int[] s, int w, int x0, int y0, int x1, int y1)
    {
        int W = w + 1;
        return s[((y1 + 1) * W) + x1 + 1] - s[(y0 * W) + x1 + 1] - s[((y1 + 1) * W) + x0] + s[(y0 * W) + x0];
    }

    private static double MedianResidual(float[] rs, float[] da, bool[] agree)
    {
        var l = new List<float>();
        for (int i = 0; i < agree.Length; i += 3) if (agree[i]) l.Add(rs[i] - da[i]);
        if (l.Count == 0) return 0;
        l.Sort();
        return l[l.Count / 2];
    }
}
