using System.Numerics;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement.DualCamera.Models;

/// <summary>
/// Gravity-aligned rectangle on the floor (world XY): unit axes <see cref="U"/> (length) and <see cref="V"/> (width)
/// and the extents of the object along them. L ≥ W is not enforced here; <see cref="Normalized"/> does it.
/// </summary>
public sealed record FloorRect(Vector2 U, double LoU, double HiU, double LoV, double HiV)
{
    public Vector2 V => new(-U.Y, U.X);
    public double L => HiU - LoU;
    public double W => HiV - LoV;
    public double YawRadians => Math.Atan2(U.Y, U.X);

    public Vector2 Center
    {
        get
        {
            double cu = 0.5 * (LoU + HiU), cv = 0.5 * (LoV + HiV);
            return (U * (float)cu) + (V * (float)cv);
        }
    }

    /// <summary>Corners counter-clockwise from (LoU, LoV).</summary>
    public Vector2[] Corners =>
    [
        (U * (float)LoU) + (V * (float)LoV),
        (U * (float)HiU) + (V * (float)LoV),
        (U * (float)HiU) + (V * (float)HiV),
        (U * (float)LoU) + (V * (float)HiV)
    ];

    public double ProjU(Vector3 p) => (p.X * U.X) + (p.Y * U.Y);
    public double ProjV(Vector3 p) => (p.X * V.X) + (p.Y * V.Y);

    public bool Contains(Vector3 p, double margin = 0)
    {
        double u = ProjU(p), v = ProjV(p);
        return u >= LoU - margin && u <= HiU + margin && v >= LoV - margin && v <= HiV + margin;
    }

    /// <summary>Same rectangle with the longer side along <see cref="U"/>.</summary>
    public FloorRect Normalized()
    {
        if (L >= W) return this;
        // Rotate the frame by +90°: new U = old V, new V = −old U.
        var nu = V;
        return new FloorRect(nu, LoV, HiV, -HiU, -LoU);
    }

    public static FloorRect FromYaw(double yaw, double loU, double hiU, double loV, double hiV) =>
        new(new Vector2((float)Math.Cos(yaw), (float)Math.Sin(yaw)), loU, hiU, loV, hiV);

    internal static FloorRect From(LuggageGeometry.Rect2D r) => new(r.U, r.LoU, r.HiU, r.LoV, r.HiV);
}

/// <summary>Object points handed to a category model: the isolated, filtered object in the world frame.</summary>
public sealed class FusedObjectCloud
{
    public FusedObjectCloud(Vector3[] points, int[] cameraMasks, int[] support, IReadOnlyList<FusedDepthView> views, FusedMeasurementOptions options)
    {
        Points = points;
        CameraMasks = cameraMasks;
        Support = support;
        Views = views;
        Options = options;
    }

    public Vector3[] Points { get; }

    /// <summary>Bit i set = camera i saw this voxel.</summary>
    public int[] CameraMasks { get; }

    /// <summary>Number of depth samples merged into the voxel.</summary>
    public int[] Support { get; }

    public IReadOnlyList<FusedDepthView> Views { get; }
    public FusedMeasurementOptions Options { get; }
    public int Count => Points.Length;
    public double VoxelMeters => Options.PointVoxelMeters;
}

/// <summary>What a category model reports: the box, the parts it found and how well the object fits its rules.</summary>
public sealed record ObjectModelFit(
    string ModelName,
    FloorRect Footprint,
    double HeightMeters,
    PointRole[] Roles,
    MainBodyDimensions? MainBody,
    IReadOnlyList<ObjectFeature> Features,
    IReadOnlyList<string> Notes,
    IReadOnlyList<string> Warnings,
    double FitScore);

/// <summary>
/// A measurement model for one kind of object. Each model has its own rules for what L × W × H mean, which points
/// count and which parts (faces, wheels, handles, straps) it identifies. Models are independent of each other.
/// </summary>
public interface IObjectMeasurementModel
{
    string Name { get; }

    /// <summary>One line describing what the model measures (shown on the result).</summary>
    string Rule { get; }

    ObjectModelFit Fit(FusedObjectCloud cloud);
}

/// <summary>Maps a Measurement Studio category to its model.</summary>
public static class ObjectModelRegistry
{
    public static IObjectMeasurementModel For(string? category) => (category ?? string.Empty).Trim().ToLowerInvariant() switch
    {
        "box / package" => new BoxModel(),
        "suitcase / luggage" => new SuitcaseModel(),
        "trolley bag" => new TrolleyBagModel(),
        "backpack" or "handbag" or "duffel bag" => new SoftBagModel(),
        "trolley / cart" => new CartModel(),
        _ => new GenericObjectModel()
    };
}

/// <summary>Robust geometry shared by the models (statistics, orientation search, height maps).</summary>
internal static class ModelGeometry
{
    public static double Quantile(float[] sorted, double q)
    {
        if (sorted.Length == 0) return 0;
        double pos = Math.Clamp(q, 0, 1) * (sorted.Length - 1);
        int i = (int)Math.Floor(pos);
        int j = Math.Min(sorted.Length - 1, i + 1);
        return sorted[i] + ((sorted[j] - sorted[i]) * (pos - i));
    }

    public static double Quantile(IEnumerable<float> values, double q)
    {
        var a = values.ToArray();
        Array.Sort(a);
        return Quantile(a, q);
    }

    public static double Median(IEnumerable<float> values) => Quantile(values, 0.5);

    /// <summary>
    /// Yaw (radians, in [0, π/2)) of the rectangle with the smallest trimmed-extent area: robust against a few stray
    /// points, unlike the convex-hull minimum-area rectangle. Coarse 1° search, then 0.1° and 0.01° refinement.
    /// </summary>
    public static double RobustYaw(IReadOnlyList<Vector2> input, double trim, double? hint = null)
    {
        if (input.Count < 3) return 0;
        var pts = Subsample(input, 6000);
        double Area(double theta)
        {
            float c = (float)Math.Cos(theta), s = (float)Math.Sin(theta);
            var us = new float[pts.Length];
            var vs = new float[pts.Length];
            for (int i = 0; i < pts.Length; i++)
            {
                us[i] = (pts[i].X * c) + (pts[i].Y * s);
                vs[i] = (-pts[i].X * s) + (pts[i].Y * c);
            }
            Array.Sort(us);
            Array.Sort(vs);
            return (Quantile(us, 1 - trim) - Quantile(us, trim)) * (Quantile(vs, 1 - trim) - Quantile(vs, trim));
        }

        double best = hint ?? 0, bestA = double.MaxValue;
        for (int d = 0; d < 90; d++)
        {
            double t = d * Math.PI / 180.0;
            double a = Area(t);
            if (a < bestA) { bestA = a; best = t; }
        }
        foreach (double step in new[] { 0.1, 0.01 })
        {
            double center = best;
            for (int k = -10; k <= 10; k++)
            {
                double t = center + (k * step * Math.PI / 180.0);
                double a = Area(t);
                if (a < bestA) { bestA = a; best = t; }
            }
        }
        return best;
    }

    public static Vector2[] Subsample(IReadOnlyList<Vector2> input, int max)
    {
        if (input.Count <= max) return input.ToArray();
        var r = new Vector2[max];
        for (int i = 0; i < max; i++) r[i] = input[(int)((long)i * (input.Count - 1) / (max - 1))];
        return r;
    }

    /// <summary>Trimmed extents of the points along the rectangle axes for a given yaw.</summary>
    public static FloorRect Extents(IReadOnlyList<Vector3> pts, double yaw, double trim)
    {
        var rect = FloorRect.FromYaw(yaw, 0, 0, 0, 0);
        var us = new float[pts.Count];
        var vs = new float[pts.Count];
        for (int i = 0; i < pts.Count; i++)
        {
            us[i] = (float)rect.ProjU(pts[i]);
            vs[i] = (float)rect.ProjV(pts[i]);
        }
        Array.Sort(us);
        Array.Sort(vs);
        return rect with { LoU = Quantile(us, trim), HiU = Quantile(us, 1 - trim), LoV = Quantile(vs, trim), HiV = Quantile(vs, 1 - trim) };
    }

    /// <summary>Gravity-aligned height map of the points on a grid in the rectangle's (u, v) frame.</summary>
    public sealed class HeightMap
    {
        public HeightMap(IReadOnlyList<Vector3> pts, FloorRect frame, double cell, double pad)
        {
            Frame = frame;
            Cell = cell;
            U0 = frame.LoU - pad;
            V0 = frame.LoV - pad;
            Cols = Math.Max(1, (int)Math.Ceiling((frame.L + (2 * pad)) / cell));
            Rows = Math.Max(1, (int)Math.Ceiling((frame.W + (2 * pad)) / cell));
            Top = new float[Cols * Rows];
            Count = new int[Cols * Rows];
            CellOf = new int[pts.Count];
            for (int i = 0; i < pts.Count; i++)
            {
                int c = CellIndex(pts[i]);
                CellOf[i] = c;
                if (c < 0) continue;
                Count[c]++;
                if (pts[i].Z > Top[c]) Top[c] = pts[i].Z;
            }
        }

        public FloorRect Frame { get; }
        public double Cell { get; }
        public double U0 { get; }
        public double V0 { get; }
        public int Cols { get; }
        public int Rows { get; }
        public float[] Top { get; }
        public int[] Count { get; }
        public int[] CellOf { get; }

        public int CellIndex(Vector3 p)
        {
            int cx = (int)Math.Floor((Frame.ProjU(p) - U0) / Cell);
            int cy = (int)Math.Floor((Frame.ProjV(p) - V0) / Cell);
            if (cx < 0 || cy < 0 || cx >= Cols || cy >= Rows) return -1;
            return (cy * Cols) + cx;
        }

        public double CellU(int c) => U0 + (((c % Cols) + 0.5) * Cell);
        public double CellV(int c) => V0 + (((c / Cols) + 0.5) * Cell);

        public bool[] Occupied(int minCount = 1)
        {
            var m = new bool[Count.Length];
            for (int i = 0; i < m.Length; i++) m[i] = Count[i] >= minCount;
            return m;
        }

        /// <summary>Largest 8-connected component of the mask.</summary>
        public bool[] LargestComponent(bool[] mask)
        {
            var label = new int[mask.Length];
            var sizes = new List<int> { 0 };
            var q = new Queue<int>();
            for (int s = 0; s < mask.Length; s++)
            {
                if (!mask[s] || label[s] != 0) continue;
                int id = sizes.Count;
                sizes.Add(0);
                label[s] = id;
                q.Enqueue(s);
                while (q.Count > 0)
                {
                    int cur = q.Dequeue();
                    sizes[id]++;
                    int cx = cur % Cols, cy = cur / Cols;
                    for (int dy = -1; dy <= 1; dy++)
                        for (int dx = -1; dx <= 1; dx++)
                        {
                            int nx = cx + dx, ny = cy + dy;
                            if (nx < 0 || ny < 0 || nx >= Cols || ny >= Rows) continue;
                            int n = (ny * Cols) + nx;
                            if (!mask[n] || label[n] != 0) continue;
                            label[n] = id;
                            q.Enqueue(n);
                        }
                }
            }
            if (sizes.Count == 1) return mask;
            int best = 1;
            for (int i = 2; i < sizes.Count; i++) if (sizes[i] > sizes[best]) best = i;
            var r = new bool[mask.Length];
            for (int i = 0; i < r.Length; i++) r[i] = label[i] == best;
            return r;
        }

        public bool[] Opening(bool[] mask, int radius) => LuggageGeometry.BinaryOpening(mask, Rows, Cols, radius);
        public bool[] Closing(bool[] mask) => LuggageGeometry.BinaryClosingSquare3(mask, Rows, Cols);
        public bool[] FillHoles(bool[] mask) => LuggageGeometry.FillHoles(mask, Rows, Cols);
        public bool[] Dilate(bool[] mask, int radius) => LuggageGeometry.BinaryDilate(mask, Rows, Cols, radius);
    }

    /// <summary>
    /// Main body of a luggage-like object, from the top-down occupancy: thin parts (handles, straps, wheels seen from
    /// above) are removed by a morphological opening, the largest remaining blob is the body footprint.
    /// </summary>
    public sealed record BodyFootprint(FloorRect Rect, bool[] Mask, HeightMap Map, double TopMeters, int Cells);

    public static BodyFootprint? FindBody(IReadOnlyList<Vector3> pts, double cell, int openRadiusCells, double topQuantile)
    {
        if (pts.Count < 30) return null;
        var xy = pts.Select(p => new Vector2(p.X, p.Y)).ToList();
        double yaw0 = RobustYaw(xy, 0.003);
        var frame = Extents(pts, yaw0, 0.0);
        var map = new HeightMap(pts, frame, cell, 2 * cell);
        var occ = map.FillHoles(map.Closing(map.Occupied()));
        var opened = map.Opening(occ, openRadiusCells);
        if (!opened.Any(b => b)) opened = occ;
        var body = map.LargestComponent(opened);

        var bodyPts = new List<Vector3>();
        for (int i = 0; i < pts.Count; i++)
        {
            int c = map.CellOf[i];
            if (c >= 0 && body[c]) bodyPts.Add(pts[i]);
        }
        if (bodyPts.Count < 20) return null;

        // Body orientation from the body alone (handles and wheels no longer pull the box askew).
        double yaw = RobustYaw(bodyPts.Select(p => new Vector2(p.X, p.Y)).ToList(), 0.003, yaw0);
        var coarse = Extents(bodyPts, yaw, 0.0);

        // Shell edges: for every 1 cm row across a side, the outermost point of that row. Rows through a handle stub
        // reach further out, rows through a rounded corner stop short; the flat shell wall is in between, so a low
        // quantile (38%) of the row extremes is the wall even when a handle spans half of the side.
        double SideBound(bool alongU, bool high)
        {
            var extreme = new Dictionary<int, float>();
            foreach (var p in bodyPts)
            {
                float a = (float)(alongU ? coarse.ProjU(p) : coarse.ProjV(p));
                int row = (int)Math.Floor((alongU ? coarse.ProjV(p) : coarse.ProjU(p)) / cell);
                if (!extreme.TryGetValue(row, out float e)) extreme[row] = a;
                else extreme[row] = high ? Math.Max(e, a) : Math.Min(e, a);
            }
            var values = extreme.Values.ToArray();
            Array.Sort(values);
            return high ? Quantile(values, 0.38) : Quantile(values, 0.62);
        }
        var rect = coarse with
        {
            LoU = SideBound(true, false),
            HiU = SideBound(true, true),
            LoV = SideBound(false, false),
            HiV = SideBound(false, true)
        };

        // Body top from the grey-scale opened height map: raised parts narrower than the opening (carry handles, a
        // telescopic handle housing, straps over the top) are flattened away; a domed or sloped top is kept.
        var raw = new double[map.Top.Length];
        for (int c = 0; c < raw.Length; c++) raw[c] = map.Count[c] > 0 ? map.Top[c] : 0;
        var flat = LuggageGeometry.GreyOpening(raw, map.Rows, map.Cols, openRadiusCells);
        var tops = new List<float>();
        int cells = 0;
        for (int c = 0; c < body.Length; c++)
        {
            if (!body[c] || map.Count[c] == 0) continue;
            if (flat[c] > 0) tops.Add((float)flat[c]);
            cells++;
        }
        double top = tops.Count > 0 ? Quantile(tops, topQuantile) : 0;
        return new BodyFootprint(rect, body, map, top, cells);
    }

    /// <summary>
    /// Base of the body (bottom of the shell, i.e. the top of wheels / feet). The cameras see the shell's walls from
    /// outside, so every horizontal slice through the shell hits the same outline cells. Reference = the outline of
    /// the middle of the shell (35–65% of its top). Going up from the floor, the base is the first slice that covers at
    /// least <paramref name="coverage"/> × the typical mid-shell coverage of that outline; wheels and feet only touch
    /// its corners.
    /// </summary>
    public static double BodyBase(IReadOnlyList<Vector3> pts, FloorRect body, double bodyTop, double slice, double cell, double coverage)
    {
        if (body.L <= 0 || body.W <= 0 || bodyTop <= 0) return 0;
        int n = Math.Max(1, (int)Math.Ceiling(bodyTop / slice));
        var cellsPerSlice = new HashSet<long>[n];
        for (int i = 0; i < n; i++) cellsPerSlice[i] = [];
        var reference = new HashSet<long>();
        long Key(int a, int b) => ((long)a << 32) ^ (uint)b;
        foreach (var p in pts)
        {
            if (p.Z >= bodyTop || !body.Contains(p, cell)) continue;
            int s = Math.Clamp((int)(p.Z / slice), 0, n - 1);
            long key = Key((int)Math.Floor(body.ProjU(p) / cell), (int)Math.Floor(body.ProjV(p) / cell));
            cellsPerSlice[s].Add(key);
            if (p.Z >= 0.35 * bodyTop && p.Z <= 0.65 * bodyTop) reference.Add(key);
        }
        if (reference.Count < 10) return 0;

        double Coverage(int s)
        {
            if (cellsPerSlice[s].Count == 0) return 0;
            int hit = 0;
            foreach (long k in reference)
            {
                int a = (int)(k >> 32), b = (int)(uint)k;
                bool found = false;
                for (int da = -1; da <= 1 && !found; da++)
                    for (int db = -1; db <= 1 && !found; db++)
                        found = cellsPerSlice[s].Contains(Key(a + da, b + db));
                if (found) hit++;
            }
            return hit / (double)reference.Count;
        }

        var mid = new List<double>();
        for (int s = (int)(0.35 * n); s <= Math.Min(n - 1, (int)(0.65 * n)); s++) mid.Add(Coverage(s));
        mid.Sort();
        double typical = mid.Count > 0 ? mid[mid.Count / 2] : 0;
        if (typical <= 0) return 0;

        for (int s = 0; s < n; s++)
        {
            if (Coverage(s) >= coverage * typical) return s * slice;
        }
        return 0;
    }

    /// <summary>Number of separate blobs (8-connected on a grid) among the points, ignoring blobs smaller than minPoints.</summary>
    public static int CountBlobs(IReadOnlyList<Vector3> pts, double cell, int minPoints)
    {
        var cells = new Dictionary<(int, int), int>();
        foreach (var p in pts)
        {
            var k = ((int)Math.Floor(p.X / cell), (int)Math.Floor(p.Y / cell));
            cells[k] = cells.GetValueOrDefault(k) + 1;
        }
        var seen = new HashSet<(int, int)>();
        int blobs = 0;
        var q = new Queue<(int, int)>();
        foreach (var start in cells.Keys)
        {
            if (!seen.Add(start)) continue;
            int count = 0;
            q.Enqueue(start);
            while (q.Count > 0)
            {
                var (x, y) = q.Dequeue();
                count += cells[(x, y)];
                for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        var n = (x + dx, y + dy);
                        if (cells.ContainsKey(n) && seen.Add(n)) q.Enqueue(n);
                    }
            }
            if (count >= minPoints) blobs++;
        }
        return blobs;
    }

    public static string SideName(int side) => side switch { 0 => "L−", 1 => "L+", 2 => "W−", _ => "W+" };
}
