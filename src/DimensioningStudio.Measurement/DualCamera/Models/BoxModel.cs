using System.Numerics;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement.DualCamera.Models;

/// <summary>Rules of the box model.</summary>
public sealed record BoxModelOptions(
    double HeightBinMeters = 0.002,
    double TopBandMeters = 0.006,
    double TopRefineBandMeters = 0.004,
    double WallBandLow = 0.15,
    double WallTopClearanceMeters = 0.008,
    double WallSearchMeters = 0.015,
    double WallRefineMeters = 0.006,
    double MinWallShareOfHeight = 0.3,
    int MinWallPoints = 25,
    double EdgeExtremeQuantile = 0.997,
    double MaxBulgeMeters = 0.008,
    double OrientationTrim = 0.003,
    double WallTopEdgeGapMeters = 0.02,
    double WallMustReachTopMeters = 0.025,
    double WallSliceMeters = 0.03,
    int MinSlicePoints = 8,
    double MaxRimMeters = 0.015,
    // Off: on a white carton the colour outline agreed with depth to ±7 mm and did not improve accuracy; kept as an option.
    bool UseColorEdges = false);

/// <summary>
/// Box / package: six flat faces, square corners.
/// <list type="bullet">
/// <item>H = the top face: the dominant horizontal plane (Z histogram peak) refined to the median of its inliers,
/// not a top percentile, so the result does not depend on noise or tape.</item>
/// <item>Orientation = the yaw whose trimmed footprint is smallest (box sides are parallel to it).</item>
/// <item>Each of the four sides is located on its wall: the median position of the outermost vertical layer of
/// points. Where no camera sees that wall, the top face's outer edge is used instead (marked in the result).</item>
/// <item>Fit score = how box-like the points are (flat top coverage × share of points inside the box).</item>
/// </list>
/// </summary>
public sealed class BoxModel(BoxModelOptions? options = null) : IObjectMeasurementModel
{
    private readonly BoxModelOptions _o = options ?? new BoxModelOptions();

    /// <summary>Diagnostics hook (tests / replay): per-side details.</summary>
    public static Action<string>? DebugSides { get; set; }

    public string Name => "Box";
    public string Rule => "Box: L × W from the four side walls, H from the flat top face.";

    public ObjectModelFit Fit(FusedObjectCloud cloud)
    {
        var pts = cloud.Points;
        int n = pts.Length;
        var roles = new PointRole[n];
        var notes = new List<string>();
        var warnings = new List<string>();
        var features = new List<ObjectFeature>();

        // ------------------------------------------------------------ 1. top face plane
        var zs = pts.Select(p => p.Z).ToArray();
        Array.Sort(zs);
        double zHigh = ModelGeometry.Quantile(zs, 0.995);
        double top = TopPlane(zs, zHigh, out int topCount);
        var topIdx = new List<int>();
        for (int i = 0; i < n; i++) if (Math.Abs(pts[i].Z - top) <= _o.TopRefineBandMeters) topIdx.Add(i);
        double height = top;

        // ------------------------------------------------------------ 2. orientation
        var orientPts = new List<Vector2>(n);
        foreach (var p in pts) if (p.Z >= 0.3 * height) orientPts.Add(new Vector2(p.X, p.Y));
        if (orientPts.Count < 10) orientPts = pts.Select(p => new Vector2(p.X, p.Y)).ToList();
        double yaw = ModelGeometry.RobustYaw(orientPts, _o.OrientationTrim);
        var frame = FloorRect.FromYaw(yaw, 0, 0, 0, 0);

        // ------------------------------------------------------------ 3. the four sides
        double wallLo = _o.WallBandLow * height, wallHi = height - _o.WallTopClearanceMeters;
        var bounds = new double[4]; // LoU, HiU, LoV, HiV
        var wallSeen = new bool[4];
        double maxBulge = 0;
        var wallMembers = new List<int>[4];
        for (int side = 0; side < 4; side++)
        {
            bool alongU = side < 2;
            double sign = (side % 2 == 1) ? 1.0 : -1.0; // + side: high end; − side: low end (mirrored)
            double Proj(Vector3 p) => sign * (alongU ? frame.ProjU(p) : frame.ProjV(p));

            double Other(Vector3 p) => alongU ? frame.ProjV(p) : frame.ProjU(p);
            var upper = new List<float>(n);
            var other = new List<float>(n);
            foreach (var p in pts)
            {
                if (p.Z < wallLo) continue;
                upper.Add((float)Proj(p));
                other.Add((float)Other(p));
            }
            var upperArr = upper.ToArray();
            Array.Sort(upperArr);
            double extreme = ModelGeometry.Quantile(upperArr, _o.EdgeExtremeQuantile);
            var otherArr = other.ToArray();
            Array.Sort(otherArr);
            double oLo = ModelGeometry.Quantile(otherArr, 0.01), oHi = ModelGeometry.Quantile(otherArr, 0.99);
            double inset = 0.1 * (oHi - oLo);

            // Outermost vertical layer: wall-band points near the extreme, away from the corners (near a corner the
            // perpendicular wall's edge strip would otherwise pose as this wall).
            var window = new List<int>();
            for (int i = 0; i < n; i++)
            {
                var p = pts[i];
                if (p.Z < wallLo || p.Z > wallHi) continue;
                double t = Other(p);
                if (t < oLo + inset || t > oHi - inset) continue;
                double s = Proj(p);
                if (s >= extreme - _o.WallSearchMeters && s <= extreme + 0.005) window.Add(i);
            }

            double face = double.NaN;
            if (window.Count >= _o.MinWallPoints)
            {
                double m = ModelGeometry.Median(window.Select(i => (float)Proj(pts[i])));
                var refined = window.Where(i => Math.Abs(Proj(pts[i]) - m) <= _o.WallRefineMeters).ToList();
                var wz = refined.Select(i => pts[i].Z).ToArray();
                Array.Sort(wz);
                double zSpan = wz.Length > 0 ? ModelGeometry.Quantile(wz, 0.95) - ModelGeometry.Quantile(wz, 0.05) : 0;
                // A box wall meets the top face. A "wall" well outside the top's edge that never reaches the top is a
                // stereo ghost (plain white walls seen at a slant by the D405) or something standing next to the box.
                var topProj = topIdx.Select(i => (float)Proj(pts[i])).ToArray();
                Array.Sort(topProj);
                double topEdge = topProj.Length >= 30 ? ModelGeometry.Quantile(topProj, _o.EdgeExtremeQuantile) : double.NaN;
                double wallTop = wz.Length > 0 ? ModelGeometry.Quantile(wz, 0.95) : 0;
                double candidate = refined.Count > 0 ? ModelGeometry.Median(refined.Select(i => (float)Proj(pts[i]))) : m;
                bool detached = !double.IsNaN(topEdge)
                                && candidate - topEdge > _o.WallTopEdgeGapMeters
                                && wallTop < height - _o.WallMustReachTopMeters;
                if (detached)
                    notes.Add($"Box model: {ModelGeometry.SideName(side)} wall candidate {(candidate - topEdge) * 1000:F0} mm outside the top face and not reaching it — ignored (stereo ghost or adjacent object).");
                if (!detached && refined.Count >= _o.MinWallPoints && zSpan >= _o.MinWallShareOfHeight * (wallHi - wallLo))
                {
                    var sv = refined.Select(i => (float)Proj(pts[i])).ToArray();
                    Array.Sort(sv);
                    face = ModelGeometry.Quantile(sv, 0.5);
                    double bulge = ModelGeometry.Quantile(sv, 0.98) - face;
                    if (bulge > _o.MaxBulgeMeters)
                    {
                        // A bulging carton: its real outer size is the bulge, not the average wall.
                        face = ModelGeometry.Quantile(sv, 0.95);
                    }
                    // Outer dimension: a lid rim or a band of tape stands proud of the rest of the wall. Take the
                    // outermost 3 cm height slice (its median, so single noisy points do not count).
                    double sliceMax = double.MinValue;
                    foreach (var g in window.GroupBy(i => (int)Math.Floor(pts[i].Z / _o.WallSliceMeters)))
                    {
                        if (g.Count() < _o.MinSlicePoints) continue;
                        sliceMax = Math.Max(sliceMax, ModelGeometry.Median(g.Select(i => (float)Proj(pts[i]))));
                    }
                    if (sliceMax > face && sliceMax - face <= _o.MaxRimMeters)
                    {
                        maxBulge = Math.Max(maxBulge, sliceMax - face);
                        face = sliceMax;
                    }
                    maxBulge = Math.Max(maxBulge, bulge);
                    wallSeen[side] = true;
                    wallMembers[side] = refined;
                }
            }

            if (double.IsNaN(face))
            {
                // Wall not visible: outer edge of the top face (+ half a voxel: edge voxels sit inside the true edge).
                var edge = topIdx.Select(i => (float)Proj(pts[i])).ToArray();
                Array.Sort(edge);
                face = edge.Length >= 10
                    ? ModelGeometry.Quantile(edge, _o.EdgeExtremeQuantile) + (0.5 * cloud.VoxelMeters)
                    : extreme;
                wallMembers[side] = [];
            }

            bounds[side] = sign * face;
            if (DebugSides is not null)
            {
                string Q(IEnumerable<int> idx) { var a = idx.Select(i => (float)Proj(pts[i])).ToArray(); Array.Sort(a); return a.Length < 10 ? "-" : $"{ModelGeometry.Quantile(a, 0.99) * 1000:F0}/{ModelGeometry.Quantile(a, 0.997) * 1000:F0}(n{a.Length})"; }
                var dbgEdge = topIdx.Select(i => (float)Proj(pts[i])).ToArray();
                Array.Sort(dbgEdge);
                DebugSides?.Invoke($"{ModelGeometry.SideName(side)}: {(wallSeen[side] ? "wall" : "edge")} face {face * 1000:F0} extreme {extreme * 1000:F0} window {window.Count} topEdge q.997 {(dbgEdge.Length > 0 ? ModelGeometry.Quantile(dbgEdge, 0.997) * 1000 : double.NaN):F0} q.98 {(dbgEdge.Length > 0 ? ModelGeometry.Quantile(dbgEdge, 0.98) * 1000 : double.NaN):F0} wallPts {upperArr.Length} windowCams c1 {window.Count(i => (cloud.CameraMasks[i] & 1) != 0)} c2 {window.Count(i => (cloud.CameraMasks[i] & 2) != 0)} topC1 {Q(topIdx.Where(i => (cloud.CameraMasks[i] & 1) != 0))} topC2 {Q(topIdx.Where(i => (cloud.CameraMasks[i] & 2) != 0))} allC1 {Q(Enumerable.Range(0, n).Where(i => (cloud.CameraMasks[i] & 1) != 0 && pts[i].Z > wallLo))} allC2 {Q(Enumerable.Range(0, n).Where(i => (cloud.CameraMasks[i] & 2) != 0 && pts[i].Z > wallLo))} windowZ {(window.Count > 0 ? window.Min(i => pts[i].Z) * 1000 : 0):F0}-{(window.Count > 0 ? window.Max(i => pts[i].Z) * 1000 : 0):F0}");
            }
        }

        var rect = new FloorRect(frame.U, bounds[0], bounds[1], bounds[2], bounds[3]);
        if (rect.L <= 0 || rect.W <= 0)
        {
            // Degenerate (tiny or noisy object): fall back to trimmed extents.
            rect = ModelGeometry.Extents(pts, yaw, 0.002);
            warnings.Add("Box model: the side walls could not be located; using the trimmed footprint instead.");
        }

        // ------------------------------------------------------------ 3b. sharpen the sides on the colour images
        int colourSides = 0;
        if (_o.UseColorEdges && rect.L > 0 && rect.W > 0)
        {
            var refined = ColorEdgeRefiner.Refine(cloud.Views, rect, height);
            var b = new[] { rect.LoU, rect.HiU, rect.LoV, rect.HiV };
            var moved = new List<string>();
            for (int side = 0; side < 4; side++)
            {
                var (off, best, hits) = refined[side];
                DebugSides?.Invoke($"{ModelGeometry.SideName(side)} colour: {string.Join("; ", hits.Select(h => $"cam{h.Camera + 1}{(h.AtFoot ? "@foot" : "@top")} {h.OffsetMeters * 1000:+0.0;-0.0} mm c{h.Contrast:F0}"))}");
                if (off is not { } d) continue;
                double sign = (side % 2 == 1) ? 1.0 : -1.0;
                b[side] += sign * d;
                colourSides++;
                moved.Add($"{ModelGeometry.SideName(side)} {d * 1000:+0;-0} mm");
            }
            if (colourSides > 0)
            {
                var r2 = new FloorRect(rect.U, b[0], b[1], b[2], b[3]);
                if (r2.L > 0 && r2.W > 0)
                {
                    rect = r2;
                    notes.Add($"Box model: {colourSides}/4 sides sharpened on the colour image ({string.Join(", ", moved)}).");
                }
                else
                {
                    colourSides = 0;
                }
            }
        }

        // ------------------------------------------------------------ 4. roles and fit quality
        int inside = 0;
        foreach (int i in topIdx) roles[i] = PointRole.ObjectTopFace;
        for (int side = 0; side < 4; side++)
            foreach (int i in wallMembers[side]) roles[i] = PointRole.ObjectSideFace;
        for (int i = 0; i < n; i++)
        {
            bool inBox = rect.Contains(pts[i], 0.01) && pts[i].Z <= height + 0.015;
            if (inBox) inside++;
            else roles[i] = PointRole.ObjectTrimmed;
        }
        double insideShare = n > 0 ? inside / (double)n : 0;

        // Top coverage: share of the footprint whose 1 cm cell has a top-face point.
        var topCells = new HashSet<(int, int)>();
        foreach (int i in topIdx)
            topCells.Add(((int)Math.Floor(rect.ProjU(pts[i]) / 0.01), (int)Math.Floor(rect.ProjV(pts[i]) / 0.01)));
        double topCoverage = Math.Min(1.0, topCells.Count * 1e-4 / Math.Max(1e-6, rect.L * rect.W));
        double score = Math.Clamp(Math.Min(insideShare, topCoverage / 0.85), 0, 1);

        var tz = topIdx.Select(i => pts[i].Z).ToArray();
        Array.Sort(tz);
        double flatness = tz.Length > 4 ? ModelGeometry.Quantile(tz, 0.9) - ModelGeometry.Quantile(tz, 0.1) : 0;

        int walls = wallSeen.Count(w => w);
        string sides = string.Join(", ", Enumerable.Range(0, 4).Select(s => $"{ModelGeometry.SideName(s)} {(wallSeen[s] ? "wall" : "top edge")}"));
        notes.Add($"Box model: {walls}/4 sides measured on their wall ({sides}); top face at {height * 1000:F1} mm from {topIdx.Count} points.");
        features.Add(new ObjectFeature("Top face flatness (p10–p90)", flatness * 1000));
        features.Add(new ObjectFeature("Sides measured on a wall", walls, "of 4"));
        if (maxBulge > 0.003) features.Add(new ObjectFeature("Largest side bulge", maxBulge * 1000));
        features.Add(new ObjectFeature("Top face coverage", topCoverage * 100, "%"));

        if (topCoverage < 0.6)
            warnings.Add($"Box model: only {topCoverage * 100:F0}% of the footprint has a flat top. The object may not be a box (try Suitcase or Bag) or its top is not fully visible.");
        if (insideShare < 0.97)
            warnings.Add($"Box model: {(1 - insideShare) * 100:F0}% of the object's points lie outside the fitted box (handles, straps, something on top?). They are excluded from L × W × H.");
        if (walls < 2)
            warnings.Add("Box model: fewer than two side walls were visible to the cameras; L × W come from the top-face edges (slightly less sharp).");
        if (topCount < 50)
            warnings.Add("Box model: no clear flat top face was found; H is approximate.");

        return new ObjectModelFit(Name, rect.Normalized(), height, roles, null, features, notes, warnings, score);
    }

    /// <summary>The dominant horizontal plane in the upper half: Z histogram peak refined to its inliers' median.</summary>
    private double TopPlane(float[] sortedZ, double zHigh, out int count)
    {
        double bin = _o.HeightBinMeters;
        int bins = Math.Max(1, (int)Math.Ceiling((zHigh + 0.02) / bin));
        var hist = new int[bins];
        foreach (float z in sortedZ)
        {
            int b = (int)(z / bin);
            if (b >= 0 && b < bins) hist[b]++;
        }
        int lo = (int)(0.5 * zHigh / bin);
        int best = -1;
        double bestScore = 0;
        for (int b = Math.Max(1, lo); b < bins - 1; b++)
        {
            double s = hist[b - 1] + hist[b] + hist[b + 1];
            // Prefer the higher of two similar peaks (a lid seam or an inner flap sits below the real top).
            s *= 1.0 + (0.15 * b / bins);
            if (s > bestScore) { bestScore = s; best = b; }
        }
        if (best < 0)
        {
            count = 0;
            return zHigh;
        }
        double z0 = (best + 0.5) * bin;
        var band = sortedZ.Where(z => Math.Abs(z - z0) <= _o.TopBandMeters).ToArray();
        if (band.Length == 0)
        {
            count = 0;
            return zHigh;
        }
        double m = ModelGeometry.Quantile(band, 0.5);
        var refined = sortedZ.Where(z => Math.Abs(z - m) <= _o.TopRefineBandMeters).ToArray();
        count = refined.Length;
        return refined.Length > 0 ? ModelGeometry.Quantile(refined, 0.5) : m;
    }
}
