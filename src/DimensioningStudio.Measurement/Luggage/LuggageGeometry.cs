using System.Numerics;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Geometry, plane-fitting and grid-morphology helpers used by the LuggageBound3D port.
/// All coordinates are metres in the calibrated floor frame (Z=0, +Z up).
/// </summary>
internal static class LuggageGeometry
{
    // ------------------------------------------------------------------ statistics

    public static double Percentile(float[] values, double p)
    {
        if (values.Length == 0) return 0;
        var copy = (float[])values.Clone();
        Array.Sort(copy);
        return PercentileSorted(copy, p);
    }

    public static double PercentileSorted(float[] sorted, double p)
    {
        if (sorted.Length == 0) return 0;
        double q = Math.Clamp(p, 0.0, 1.0);
        double pos = q * (sorted.Length - 1);
        int lo = (int)Math.Floor(pos);
        int hi = Math.Min(lo + 1, sorted.Length - 1);
        double frac = pos - lo;
        return sorted[lo] + (frac * (sorted[hi] - sorted[lo]));
    }

    public static double Percentile(double[] values, double p)
    {
        if (values.Length == 0) return 0;
        var copy = (double[])values.Clone();
        Array.Sort(copy);
        return PercentileSorted(copy, p);
    }

    public static double PercentileSorted(double[] sorted, double p)
    {
        if (sorted.Length == 0) return 0;
        return QuantileSorted(sorted, p);
    }

    public static double QuantileSorted(double[] sorted, double q)
    {
        if (sorted.Length == 0) return 0;
        double c = Math.Clamp(q, 0.0, 1.0);
        double pos = c * (sorted.Length - 1);
        int lo = (int)Math.Floor(pos);
        int hi = Math.Min(lo + 1, sorted.Length - 1);
        double frac = pos - lo;
        return sorted[lo] + (frac * (sorted[hi] - sorted[lo]));
    }

    public static double Median(double[] values)
    {
        if (values.Length == 0) return 0;
        var copy = (double[])values.Clone();
        Array.Sort(copy);
        int mid = copy.Length / 2;
        return copy.Length % 2 == 1 ? copy[mid] : 0.5 * (copy[mid - 1] + copy[mid]);
    }

    public static double NormalizeYaw(double yaw) =>
        ((yaw + (Math.PI / 2.0)) % Math.PI + Math.PI) % Math.PI - (Math.PI / 2.0);

    public static double Degrees(double radians) => radians * 180.0 / Math.PI;

    public static double Radians(double degrees) => degrees * Math.PI / 180.0;

    // ------------------------------------------------------------------ 1-D signal helpers

    public static double[] GaussianSmooth(double[] values, double sigma)
    {
        if (values.Length == 0 || sigma <= 0) return (double[])values.Clone();
        int radius = Math.Max(1, (int)Math.Round(4.0 * sigma));
        var kernel = new double[(2 * radius) + 1];
        double sum = 0;
        for (int i = -radius; i <= radius; i++)
        {
            double w = Math.Exp(-(i * i) / (2.0 * sigma * sigma));
            kernel[i + radius] = w;
            sum += w;
        }
        for (int i = 0; i < kernel.Length; i++) kernel[i] /= sum;

        var output = new double[values.Length];
        for (int i = 0; i < values.Length; i++)
        {
            double acc = 0;
            for (int k = -radius; k <= radius; k++)
            {
                int j = Math.Clamp(i + k, 0, values.Length - 1);
                acc += values[j] * kernel[k + radius];
            }
            output[i] = acc;
        }
        return output;
    }

    /// <summary>Local maxima above a minimum height, kept at least <paramref name="minDistance"/> apart.</summary>
    public static int[] FindPeaks(double[] values, double minHeight, int minDistance)
    {
        if (values.Length < 3) return [];
        var candidates = new List<int>();
        for (int i = 1; i < values.Length - 1; i++)
        {
            if (values[i] >= minHeight && values[i] > values[i - 1] && values[i] >= values[i + 1])
            {
                candidates.Add(i);
            }
        }
        if (candidates.Count == 0) return [];

        // Greedy by height: stronger peaks win when two peaks are closer than minDistance.
        var ordered = candidates.OrderByDescending(i => values[i]).ToList();
        var accepted = new List<int>();
        int distance = Math.Max(1, minDistance);
        foreach (int peak in ordered)
        {
            if (accepted.All(a => Math.Abs(a - peak) >= distance)) accepted.Add(peak);
        }
        accepted.Sort();
        return [.. accepted];
    }

    // ------------------------------------------------------------------ binary / grey morphology

    private static (int Dx, int Dy)[] DiskOffsets(int radius)
    {
        int r = Math.Max(1, radius);
        var offsets = new List<(int, int)>((2 * r + 1) * (2 * r + 1));
        for (int dy = -r; dy <= r; dy++)
        {
            for (int dx = -r; dx <= r; dx++)
            {
                if ((dx * dx) + (dy * dy) <= r * r) offsets.Add((dx, dy));
            }
        }
        return [.. offsets];
    }

    public static bool[] BinaryErode(bool[] grid, int rows, int cols, int radius)
    {
        var offsets = DiskOffsets(radius);
        var result = new bool[grid.Length];
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                bool all = true;
                foreach (var (dx, dy) in offsets)
                {
                    int rr = r + dy, cc = c + dx;
                    if (rr < 0 || rr >= rows || cc < 0 || cc >= cols || !grid[(rr * cols) + cc])
                    {
                        all = false;
                        break;
                    }
                }
                result[(r * cols) + c] = all;
            }
        }
        return result;
    }

    public static bool[] BinaryDilate(bool[] grid, int rows, int cols, int radius)
    {
        var offsets = DiskOffsets(radius);
        var result = new bool[grid.Length];
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                bool any = false;
                foreach (var (dx, dy) in offsets)
                {
                    int rr = r + dy, cc = c + dx;
                    if (rr >= 0 && rr < rows && cc >= 0 && cc < cols && grid[(rr * cols) + cc])
                    {
                        any = true;
                        break;
                    }
                }
                result[(r * cols) + c] = any;
            }
        }
        return result;
    }

    public static bool[] BinaryOpening(bool[] grid, int rows, int cols, int radius) =>
        BinaryDilate(BinaryErode(grid, rows, cols, radius), rows, cols, radius);

    /// <summary>Closing with a full 3×3 square structuring element (SciPy <c>np.ones((3,3))</c>).</summary>
    public static bool[] BinaryClosingSquare3(bool[] grid, int rows, int cols) =>
        Square3(Square3(grid, rows, cols, dilate: true), rows, cols, dilate: false);

    private static bool[] Square3(bool[] grid, int rows, int cols, bool dilate)
    {
        var result = new bool[grid.Length];
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                bool value = dilate ? false : true;
                for (int dr = -1; dr <= 1 && (dilate ? !value : value); dr++)
                {
                    int rr = r + dr;
                    for (int dc = -1; dc <= 1; dc++)
                    {
                        int cc = c + dc;
                        bool on = rr >= 0 && rr < rows && cc >= 0 && cc < cols && grid[(rr * cols) + cc];
                        if (dilate)
                        {
                            if (on) { value = true; break; }
                        }
                        else if (!on)
                        {
                            value = false;
                            break;
                        }
                    }
                }
                result[(r * cols) + c] = value;
            }
        }
        return result;
    }

    public static double[] GreyErode(double[] grid, int rows, int cols, int radius)
    {
        var offsets = DiskOffsets(radius);
        var result = new double[grid.Length];
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                double best = double.PositiveInfinity;
                foreach (var (dx, dy) in offsets)
                {
                    int rr = r + dy, cc = c + dx;
                    double v = (rr < 0 || rr >= rows || cc < 0 || cc >= cols)
                        ? 0.0
                        : grid[(rr * cols) + cc];
                    if (v < best) best = v;
                }
                result[(r * cols) + c] = best;
            }
        }
        return result;
    }

    public static double[] GreyDilate(double[] grid, int rows, int cols, int radius)
    {
        var offsets = DiskOffsets(radius);
        var result = new double[grid.Length];
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                double best = 0.0;
                foreach (var (dx, dy) in offsets)
                {
                    int rr = r + dy, cc = c + dx;
                    if (rr < 0 || rr >= rows || cc < 0 || cc >= cols) continue;
                    double v = grid[(rr * cols) + cc];
                    if (v > best) best = v;
                }
                result[(r * cols) + c] = best;
            }
        }
        return result;
    }

    public static double[] GreyOpening(double[] grid, int rows, int cols, int radius) =>
        GreyDilate(GreyErode(grid, rows, cols, radius), rows, cols, radius);

    /// <summary>Fills enclosed background regions (holes) in a binary grid.</summary>
    public static bool[] FillHoles(bool[] grid, int rows, int cols)
    {
        var reached = new bool[grid.Length];
        var queue = new Queue<int>();

        void Push(int idx)
        {
            if (idx < 0 || idx >= grid.Length || reached[idx] || grid[idx]) return;
            reached[idx] = true;
            queue.Enqueue(idx);
        }

        for (int c = 0; c < cols; c++)
        {
            Push(c);
            Push(((rows - 1) * cols) + c);
        }
        for (int r = 0; r < rows; r++)
        {
            Push(r * cols);
            Push((r * cols) + cols - 1);
        }

        while (queue.Count > 0)
        {
            int idx = queue.Dequeue();
            int r = idx / cols;
            int c = idx % cols;
            Push(idx - cols);
            Push(idx + cols);
            if (c > 0) Push(idx - 1);
            if (c < cols - 1) Push(idx + 1);
        }

        var result = new bool[grid.Length];
        for (int i = 0; i < grid.Length; i++) result[i] = grid[i] || !reached[i];
        return result;
    }

    // ------------------------------------------------------------------ planes

    public static (Vector3 Normal, double D) FitPlaneLeastSquares(IReadOnlyList<Vector3> points)
    {
        if (points.Count < 3) return (Vector3.UnitZ, 0);
        double mx = 0, my = 0, mz = 0;
        for (int i = 0; i < points.Count; i++)
        {
            mx += points[i].X;
            my += points[i].Y;
            mz += points[i].Z;
        }
        mx /= points.Count;
        my /= points.Count;
        mz /= points.Count;

        double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
        for (int i = 0; i < points.Count; i++)
        {
            double dx = points[i].X - mx;
            double dy = points[i].Y - my;
            double dz = points[i].Z - mz;
            cxx += dx * dx; cxy += dx * dy; cxz += dx * dz;
            cyy += dy * dy; cyz += dy * dz; czz += dz * dz;
        }

        var covariance = new[,]
        {
            { cxx, cxy, cxz },
            { cxy, cyy, cyz },
            { cxz, cyz, czz }
        };
        var (values, vectors) = SymmetricEigen3(covariance);
        int smallest = 0;
        for (int i = 1; i < 3; i++) if (values[i] < values[smallest]) smallest = i;

        var normal = new Vector3(
            (float)vectors[0, smallest],
            (float)vectors[1, smallest],
            (float)vectors[2, smallest]);
        float len = normal.Length();
        if (len < 1e-9f) return (Vector3.UnitZ, (float)mz);
        normal /= len;
        double d = (normal.X * mx) + (normal.Y * my) + (normal.Z * mz);
        return (normal, d);
    }

    private static (double[] Values, double[,] Vectors) SymmetricEigen3(double[,] input)
    {
        var a = (double[,])input.Clone();
        var v = new double[3, 3] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };

        for (int sweep = 0; sweep < 60; sweep++)
        {
            double off = Math.Abs(a[0, 1]) + Math.Abs(a[0, 2]) + Math.Abs(a[1, 2]);
            if (off < 1e-18) break;

            for (int p = 0; p < 2; p++)
            {
                for (int q = p + 1; q < 3; q++)
                {
                    double apq = a[p, q];
                    if (Math.Abs(apq) < 1e-24) continue;

                    double app = a[p, p];
                    double aqq = a[q, q];
                    double tau = (aqq - app) / (2.0 * apq);
                    double t = tau == 0
                        ? 1.0
                        : Math.Sign(tau) / (Math.Abs(tau) + Math.Sqrt(1.0 + (tau * tau)));
                    double c = 1.0 / Math.Sqrt(1.0 + (t * t));
                    double s = t * c;

                    for (int i = 0; i < 3; i++)
                    {
                        if (i == p || i == q) continue;
                        double aip = a[i, p];
                        double aiq = a[i, q];
                        a[i, p] = c * aip - s * aiq;
                        a[p, i] = a[i, p];
                        a[i, q] = s * aip + c * aiq;
                        a[q, i] = a[i, q];
                    }

                    a[p, p] = (c * c * app) - (2.0 * s * c * apq) + (s * s * aqq);
                    a[q, q] = (s * s * app) + (2.0 * s * c * apq) + (c * c * aqq);
                    a[p, q] = 0;
                    a[q, p] = 0;

                    for (int i = 0; i < 3; i++)
                    {
                        double vip = v[i, p];
                        double viq = v[i, q];
                        v[i, p] = c * vip - s * viq;
                        v[i, q] = s * vip + c * viq;
                    }
                }
            }
        }

        return ([a[0, 0], a[1, 1], a[2, 2]], v);
    }

    public static (Vector3 Normal, double D) RansacPlane(
        IReadOnlyList<Vector3> points,
        double thresholdMeters,
        int iterations,
        double minNormalDot,
        int seed)
    {
        if (points.Count < 3) return (Vector3.Zero, 0);
        var rng = new Random(seed);
        int bestCount = -1;
        Vector3 bestNormal = Vector3.Zero;
        double bestD = 0;

        for (int iter = 0; iter < Math.Max(1, iterations); iter++)
        {
            int i = rng.Next(points.Count);
            int j = rng.Next(points.Count);
            int k = rng.Next(points.Count);
            if (i == j || i == k || j == k) continue;

            var p0 = points[i];
            var normal = Vector3.Cross(points[j] - p0, points[k] - p0);
            float len = normal.Length();
            if (len < 1e-9f) continue;
            normal /= len;
            if (normal.Z < 0) normal = -normal;
            if (normal.Z < minNormalDot) continue;

            double d = Vector3.Dot(normal, p0);
            int count = 0;
            for (int n = 0; n < points.Count; n++)
            {
                if (Math.Abs(Vector3.Dot(normal, points[n]) - d) < thresholdMeters) count++;
            }

            if (count > bestCount)
            {
                bestCount = count;
                bestNormal = normal;
                bestD = d;
            }
        }

        return bestNormal == Vector3.Zero ? (Vector3.Zero, 0) : (bestNormal, bestD);
    }

    // ------------------------------------------------------------------ 2-D rectangle / hull

    private static double Cross(Vector2 o, Vector2 a, Vector2 b) =>
        ((a.X - o.X) * (b.Y - o.Y)) - ((a.Y - o.Y) * (b.X - o.X));

    public static List<Vector2> ConvexHull(IReadOnlyList<Vector2> input)
    {
        var pts = input
            .Where(p => float.IsFinite(p.X) && float.IsFinite(p.Y))
            .OrderBy(p => p.X)
            .ThenBy(p => p.Y)
            .ToList();
        if (pts.Count < 3) return pts;

        var lower = new List<Vector2>();
        foreach (var p in pts)
        {
            while (lower.Count >= 2 && Cross(lower[^2], lower[^1], p) <= 0) lower.RemoveAt(lower.Count - 1);
            lower.Add(p);
        }

        var upper = new List<Vector2>();
        for (int i = pts.Count - 1; i >= 0; i--)
        {
            var p = pts[i];
            while (upper.Count >= 2 && Cross(upper[^2], upper[^1], p) <= 0) upper.RemoveAt(upper.Count - 1);
            upper.Add(p);
        }

        lower.RemoveAt(lower.Count - 1);
        upper.RemoveAt(upper.Count - 1);
        lower.AddRange(upper);
        return lower;
    }

    private static void Extents(
        IReadOnlyList<Vector2> data,
        double theta,
        double trim,
        out Vector2 u,
        out Vector2 v,
        out double loU,
        out double hiU,
        out double loV,
        out double hiV)
    {
        u = new Vector2((float)Math.Cos(theta), (float)Math.Sin(theta));
        v = new Vector2((float)-Math.Sin(theta), (float)Math.Cos(theta));

        if (trim > 0.0 && data.Count >= 100)
        {
            var su = new double[data.Count];
            var sv = new double[data.Count];
            for (int i = 0; i < data.Count; i++)
            {
                su[i] = (data[i].X * u.X) + (data[i].Y * u.Y);
                sv[i] = (data[i].X * v.X) + (data[i].Y * v.Y);
            }
            Array.Sort(su);
            Array.Sort(sv);
            loU = QuantileSorted(su, trim);
            hiU = QuantileSorted(su, 1.0 - trim);
            loV = QuantileSorted(sv, trim);
            hiV = QuantileSorted(sv, 1.0 - trim);
        }
        else
        {
            double minU = double.MaxValue, maxU = double.MinValue;
            double minV = double.MaxValue, maxV = double.MinValue;
            for (int i = 0; i < data.Count; i++)
            {
                double su = (data[i].X * u.X) + (data[i].Y * u.Y);
                double sv = (data[i].X * v.X) + (data[i].Y * v.Y);
                if (su < minU) minU = su;
                if (su > maxU) maxU = su;
                if (sv < minV) minV = sv;
                if (sv > maxV) maxV = sv;
            }
            loU = minU; hiU = maxU; loV = minV; hiV = maxV;
        }
    }

    public sealed record Rect2D(
        double L,
        double B,
        double YawRadians,
        double CenterX,
        double CenterY,
        Vector2 U,
        Vector2 V,
        double LoU,
        double HiU,
        double LoV,
        double HiV,
        Vector2[] Corners);

    public static Rect2D MinAreaRect(IReadOnlyList<Vector2> input, double trim = 0.0)
    {
        var pts = input
            .Where(p => float.IsFinite(p.X) && float.IsFinite(p.Y))
            .ToArray();
        if (pts.Length < 3) throw new ArgumentException("at least 3 points are needed for a rectangle");

        IReadOnlyList<Vector2> evalPts = pts;
        if (pts.Length > 30000)
        {
            var sampled = new Vector2[30000];
            for (int i = 0; i < sampled.Length; i++)
            {
                int idx = (int)((long)i * (pts.Length - 1) / (sampled.Length - 1));
                sampled[i] = pts[idx];
            }
            evalPts = sampled;
        }

        var hull = ConvexHull(pts);
        if (hull.Count < 3) throw new ArgumentException("degenerate footprint (no 2-D hull)");

        var angles = new List<double>();
        for (int i = 0; i < hull.Count; i++)
        {
            var edge = hull[(i + 1) % hull.Count] - hull[i];
            if (edge.LengthSquared() < 1e-18f) continue;
            double angle = Math.Atan2(edge.Y, edge.X);
            angle = ((angle + (Math.PI / 2.0)) % Math.PI + Math.PI) % Math.PI - (Math.PI / 2.0);
            angle = Math.Round(angle, 8);
            if (!angles.Contains(angle)) angles.Add(angle);
        }
        if (angles.Count == 0) angles.Add(0);

        double bestTheta = 0;
        double bestArea = double.PositiveInfinity;
        foreach (double theta in angles)
        {
            Extents(evalPts, theta, trim, out _, out _, out double loU, out double hiU, out double loV, out double hiV);
            double area = (hiU - loU) * (hiV - loV);
            if (area < bestArea - 1e-15)
            {
                bestArea = area;
                bestTheta = theta;
            }
        }

        for (int pass = 0; pass < 2; pass++)
        {
            Extents(pts, bestTheta, trim, out _, out _, out double loU, out double hiU, out double loV, out double hiV);
            if ((hiU - loU) + 1e-12 < (hiV - loV)) bestTheta += Math.PI / 2.0;
            else break;
        }

        bestTheta = NormalizeYaw(bestTheta);
        Extents(pts, bestTheta, trim, out var u, out var v, out double lU, out double hU, out double lV, out double hV);
        double length = hU - lU;
        double breadth = hV - lV;

        if (length + 1e-12 < breadth)
        {
            bestTheta += Math.PI / 2.0;
            bestTheta = NormalizeYaw(bestTheta);
            Extents(pts, bestTheta, trim, out u, out v, out lU, out hU, out lV, out hV);
            length = hU - lU;
            breadth = hV - lV;
        }

        double cx = (0.5 * (lU + hU) * u.X) + (0.5 * (lV + hV) * v.X);
        double cy = (0.5 * (lU + hU) * u.Y) + (0.5 * (lV + hV) * v.Y);

        var corners = new Vector2[4];
        var local = new (double X, double Y)[]
        {
            (-length / 2, -breadth / 2),
            (length / 2, -breadth / 2),
            (length / 2, breadth / 2),
            (-length / 2, breadth / 2)
        };
        for (int i = 0; i < 4; i++)
        {
            float x = (float)(cx + (local[i].X * u.X) + (local[i].Y * v.X));
            float y = (float)(cy + (local[i].X * u.Y) + (local[i].Y * v.Y));
            corners[i] = new Vector2(x, y);
        }

        return new Rect2D(length, breadth, bestTheta, cx, cy, u, v, lU, hU, lV, hV, corners);
    }
}
