using System.Numerics;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Robust envelope fitting ported from LuggageBound3D's <c>fitting.py</c>.
/// <para>
/// <b>Box</b>: RANSAC top plane → top-face minimum-area rectangle → vertical-wall histogram
/// refinement. Dimensions come from fitted surfaces, not from the noisy outer hull.
/// </para>
/// <para>
/// <b>Soft</b>: XY occupancy opening removes thin straps, a greyscale opening of the
/// height map removes handles, then the footprint is fitted with a minimum-area rectangle and a
/// trimmed height percentile gives the body height.
/// </para>
/// <para>
/// <b>Auto</b>: keeps the box fit only when the flat top is large, flat, level and covers the
/// soft footprint; otherwise the soft fit is used.
/// </para>
/// </summary>
public static class LuggageObjectFitter
{
    public static LuggageObjectFit Fit(
        IReadOnlyList<Vector3> floorPoints,
        LuggageFitMode mode,
        LuggageFitConfig? config = null,
        int seed = 12345)
    {
        var cfg = config ?? new LuggageFitConfig();
        var points = floorPoints
            .Where(p => float.IsFinite(p.X) && float.IsFinite(p.Y) && float.IsFinite(p.Z))
            .ToArray();

        return mode switch
        {
            LuggageFitMode.Box => FitBox(points, cfg, seed, "box"),
            LuggageFitMode.Soft => FitSoft(points, cfg, "soft"),
            _ => FitAuto(points, cfg, seed)
        };
    }

    // ================================================================== box / hard luggage

    private static LuggageObjectFit FitBox(Vector3[] points, LuggageFitConfig cfg, int seed, string modeRequested)
    {
        int n = points.Length;
        int minPoints = Math.Max(60, cfg.MinObjectPoints / 2);
        if (n < minPoints)
        {
            return LuggageObjectFit.Failed("box", "too few object points for a surface fit", modeRequested, n);
        }

        var z = new float[n];
        for (int i = 0; i < n; i++) z[i] = points[i].Z;
        double z995 = LuggageGeometry.Percentile(z, 0.995);
        if (z995 <= cfg.MinHeightMeters)
        {
            return LuggageObjectFit.Failed("box", "object too flat / no height", modeRequested, n);
        }

        // ---- top plane from an upper-band RANSAC, refined on the whole cloud ----
        double bandH = Math.Clamp(0.25 * z995, 0.05, 0.12);
        var upper = points.Where(p => p.Z > z995 - bandH).ToArray();
        if (upper.Length < 50)
        {
            double z70 = LuggageGeometry.Percentile(z, 0.70);
            upper = points.Where(p => p.Z > z70).ToArray();
        }

        double minDot = Math.Cos(LuggageGeometry.Radians(cfg.TopTiltDegrees));
        var (ransacNormal, ransacD) = LuggageGeometry.RansacPlane(
            upper, cfg.TopPlaneThresholdMeters, cfg.RansacIterations, minDot, seed);
        if (ransacNormal == Vector3.Zero)
        {
            return LuggageObjectFit.Failed("box", "top-plane RANSAC failed (no near-horizontal plane)", modeRequested, n);
        }

        var refined = RefinePlane(points, ransacNormal, ransacD, cfg.TopPlaneThresholdMeters);
        var normal = refined.Normal;
        double d = refined.D;
        var topMask = refined.Mask;
        double topRms = refined.Rms;
        int nTop = refined.Count;

        if (normal.Z <= 0)
        {
            normal = -normal;
            d = -d;
        }
        if (normal.Z < minDot)
        {
            double tilt = LuggageGeometry.Degrees(Math.Acos(Math.Clamp(Math.Abs(normal.Z), -1, 1)));
            return LuggageObjectFit.Failed(
                "box", "no dominant near-horizontal top plane found", modeRequested, n,
                new Dictionary<string, object?> { ["top_tilt_deg"] = tilt });
        }

        double topFraction = nTop / (double)n;
        double tiltDeg = LuggageGeometry.Degrees(Math.Acos(Math.Clamp(normal.Z, -1, 1)));
        if (nTop < 50)
        {
            return LuggageObjectFit.Failed(
                "box", "top plane has too few inliers", modeRequested, n,
                new Dictionary<string, object?> { ["top_inliers"] = nTop });
        }
        if (topFraction < 0.03)
        {
            return LuggageObjectFit.Failed(
                "box", "object has no flat top face (try Soft bag mode)", modeRequested, n,
                new Dictionary<string, object?>
                {
                    ["top_inliers"] = nTop,
                    ["top_inlier_frac"] = topFraction
                });
        }

        var topPoints = new List<Vector2>(nTop);
        for (int i = 0; i < n; i++)
        {
            if (topMask[i]) topPoints.Add(new Vector2(points[i].X, points[i].Y));
        }

        LuggageGeometry.Rect2D rect;
        try
        {
            rect = LuggageGeometry.MinAreaRect(topPoints, cfg.FootprintTrim);
        }
        catch (Exception ex)
        {
            return LuggageObjectFit.Failed("box", $"top-face rectangle failed: {ex.Message}", modeRequested, n);
        }

        double hCenter = (d - (normal.X * rect.CenterX) - (normal.Y * rect.CenterY)) / normal.Z;
        if (hCenter <= cfg.MinHeightMeters)
        {
            return LuggageObjectFit.Failed(
                "box", "non-positive height above the floor", modeRequested, n,
                new Dictionary<string, object?> { ["height_m"] = hCenter });
        }

        // ---- refine extents with visible vertical wall peaks ----
        var extU = AxisSideExtents(rect.U, rect.LoU, rect.HiU, points, hCenter, cfg);
        var extV = AxisSideExtents(rect.V, rect.LoV, rect.HiV, points, hCenter, cfg);

        double loU = extU.Lo, hiU = extU.Hi;
        double loV = extV.Lo, hiV = extV.Hi;
        var u = rect.U;
        var v = rect.V;

        double length = hiU - loU;
        double breadth = hiV - loV;
        double yaw = rect.YawRadians;
        if (length + 1e-12 < breadth)
        {
            (length, breadth) = (breadth, length);
            yaw += Math.PI / 2.0;
        }
        yaw = LuggageGeometry.NormalizeYaw(yaw);

        if (length <= 0.01 || breadth <= 0.01)
        {
            return LuggageObjectFit.Failed("box", "degenerate footprint", modeRequested, n);
        }

        double cx = (0.5 * (loU + hiU) * u.X) + (0.5 * (loV + hiV) * v.X);
        double cy = (0.5 * (loU + hiU) * u.Y) + (0.5 * (loV + hiV) * v.Y);

        // Top plane height at the four top corners (max above the floor).
        double height = 0;
        double c = Math.Cos(yaw), s = Math.Sin(yaw);
        var uu = new Vector2((float)c, (float)s);
        var vv = new Vector2((float)-s, (float)c);
        foreach (var (lx, ly) in new (double X, double Y)[]
                 {
                     (-length / 2, -breadth / 2),
                     (length / 2, -breadth / 2),
                     (length / 2, breadth / 2),
                     (-length / 2, breadth / 2)
                 })
        {
            double qx = cx + (lx * uu.X) + (ly * vv.X);
            double qy = cy + (lx * uu.Y) + (ly * vv.Y);
            double zAt = (d - (normal.X * qx) - (normal.Y * qy)) / normal.Z;
            if (zAt > height) height = zAt;
        }

        if (height <= cfg.MinHeightMeters)
        {
            return LuggageObjectFit.Failed(
                "box", "non-positive height above the floor", modeRequested, n,
                new Dictionary<string, object?> { ["height_m"] = height });
        }

        var (cornersXy, cornersFloor) = BoxCorners(cx, cy, length, breadth, yaw, height);
        var warnings = new List<string>();
        if (tiltDeg > 6.0)
        {
            warnings.Add($"top plane is tilted {tiltDeg:F1} deg; height uses the highest top corner");
        }

        var diagnostics = new Dictionary<string, object?>
        {
            ["n_points"] = n,
            ["top_inliers"] = nTop,
            ["top_inlier_frac"] = topFraction,
            ["top_plane_rms_mm"] = topRms * 1000.0,
            ["top_plane_normal"] = $"{normal.X:F4},{normal.Y:F4},{normal.Z:F4}",
            ["top_tilt_deg"] = tiltDeg,
            ["top_height_center_m"] = hCenter,
            ["top_rect_L_m"] = rect.L,
            ["top_rect_B_m"] = rect.B,
            ["top_rect_yaw_deg"] = LuggageGeometry.Degrees(rect.YawRadians),
            ["length_lo_source"] = extU.LoSource,
            ["length_hi_source"] = extU.HiSource,
            ["breadth_lo_source"] = extV.LoSource,
            ["breadth_hi_source"] = extV.HiSource,
            ["side_peak_count_u"] = extU.Peaks.Count,
            ["side_peak_count_v"] = extV.Peaks.Count,
            ["method"] = "RANSAC top plane + top-face min-area rectangle + vertical-wall peaks"
        };

        return new LuggageObjectFit(
            Ok: true,
            Reason: string.Empty,
            Mode: "box",
            ModeRequested: modeRequested,
            L: length,
            B: breadth,
            H: height,
            Volume: length * breadth * height,
            YawRadians: yaw,
            CenterX: cx,
            CenterY: cy,
            CornersXy: cornersXy,
            CornersFloor: cornersFloor,
            PointCount: n,
            TopInlierFraction: topFraction,
            TopPlaneRmsMeters: topRms,
            TopTiltDegrees: tiltDeg,
            Diagnostics: diagnostics,
            Warnings: warnings);
    }

    private static (Vector3 Normal, double D, bool[] Mask, double Rms, int Count) RefinePlane(
        Vector3[] points,
        Vector3 normal,
        double d,
        double threshold)
    {
        int n = points.Length;
        var mask = new bool[n];
        int count = 0;
        for (int i = 0; i < n; i++)
        {
            if (Math.Abs(Vector3.Dot(normal, points[i]) - d) < threshold)
            {
                mask[i] = true;
                count++;
            }
        }

        if (count < 30) return (normal, d, mask, 0, count);

        double rms = 0;
        for (int iteration = 0; iteration < 3; iteration++)
        {
            var subset = new List<Vector3>(count);
            for (int i = 0; i < n; i++) if (mask[i]) subset.Add(points[i]);

            var (nextNormal, nextD) = LuggageGeometry.FitPlaneLeastSquares(subset);
            if (nextNormal.Z < 0)
            {
                nextNormal = -nextNormal;
                nextD = -nextD;
            }

            var nextMask = new bool[n];
            int nextCount = 0;
            double sumSq = 0;
            for (int i = 0; i < n; i++)
            {
                double diff = Vector3.Dot(nextNormal, points[i]) - nextD;
                if (Math.Abs(diff) < threshold)
                {
                    nextMask[i] = true;
                    nextCount++;
                    sumSq += diff * diff;
                }
            }

            if (nextCount < 30) break;

            bool same = nextCount == count;
            if (same)
            {
                for (int i = 0; i < n; i++)
                {
                    if (nextMask[i] != mask[i]) { same = false; break; }
                }
            }

            rms = Math.Sqrt(sumSq / nextCount);
            mask = nextMask;
            count = nextCount;
            normal = nextNormal;
            d = nextD;
            if (same) break;
        }

        return (normal, d, mask, rms, count);
    }

    private sealed record SideExtents(
        double Lo,
        double Hi,
        string LoSource,
        string HiSource,
        IReadOnlyList<(double Offset, int Count)> Peaks);

    private static SideExtents AxisSideExtents(
        Vector2 axis,
        double loT,
        double hiT,
        Vector3[] points,
        double height,
        LuggageFitConfig cfg)
    {
        double zLo = cfg.SideBandLow * height;
        double zHi = cfg.SideBandHigh * height;
        var band = new List<Vector3>();
        for (int i = 0; i < points.Length; i++)
        {
            if (points[i].Z >= zLo && points[i].Z <= zHi) band.Add(points[i]);
        }
        if (band.Count < 100) return new SideExtents(loT, hiT, "top", "top", []);

        var s = new double[band.Count];
        for (int i = 0; i < band.Count; i++)
        {
            s[i] = (band[i].X * axis.X) + (band[i].Y * axis.Y);
        }

        double maxOffset = cfg.SidePeakMaxOffsetMeters;
        double start = loT - maxOffset;
        double end = hiT + maxOffset;
        double bin = Math.Max(0.0005, cfg.SideHistogramBinMeters);
        int binCount = Math.Max(8, (int)Math.Ceiling((end - start) / bin));
        var histogram = new int[binCount];
        for (int i = 0; i < s.Length; i++)
        {
            int idx = (int)Math.Floor((s[i] - start) / (end - start) * binCount);
            if (idx < 0) idx = 0;
            if (idx >= binCount) idx = binCount - 1;
            histogram[idx]++;
        }

        var smooth = LuggageGeometry.GaussianSmooth(histogram.Select(x => (double)x).ToArray(), 1.0);
        double minCount = Math.Max(40.0, cfg.SidePeakMinCountFraction * band.Count);
        int minDistance = Math.Max(1, (int)Math.Round(0.015 / bin));
        var peaks = LuggageGeometry.FindPeaks(smooth, minCount, minDistance);

        var candidates = new List<(double Offset, int Count)>();
        foreach (int peak in peaks)
        {
            double center = start + ((peak + 0.5) * (end - start) / binCount);
            var near = s.Where(v => Math.Abs(v - center) <= 0.004).ToArray();
            if (near.Length < 15) continue;
            double offset = LuggageGeometry.Median(near);
            int count = near.Count(v => Math.Abs(v - offset) <= 0.0035);
            if (count >= minCount) candidates.Add((offset, count));
        }

        candidates.Sort((a, b) => a.Offset.CompareTo(b.Offset));
        var merged = new List<(double Offset, int Count)>();
        foreach (var candidate in candidates)
        {
            if (merged.Count > 0 && Math.Abs(candidate.Offset - merged[^1].Offset) < 0.003)
            {
                if (candidate.Count > merged[^1].Count) merged[^1] = candidate;
            }
            else
            {
                merged.Add(candidate);
            }
        }

        double nearTolerance = cfg.SideNearToleranceMeters;
        var highCandidates = merged
            .Where(c => c.Offset >= hiT - nearTolerance && c.Offset <= hiT + maxOffset)
            .ToList();
        var lowCandidates = merged
            .Where(c => c.Offset >= loT - maxOffset && c.Offset <= loT + nearTolerance)
            .ToList();

        double high = hiT, low = loT;
        string highSource = "top", lowSource = "top";
        if (highCandidates.Count > 0)
        {
            high = highCandidates.Max(c => c.Offset);
            highSource = "side";
        }
        if (lowCandidates.Count > 0)
        {
            low = lowCandidates.Min(c => c.Offset);
            lowSource = "side";
        }

        return new SideExtents(low, high, lowSource, highSource, merged);
    }

    // ================================================================== soft bag

    private static LuggageObjectFit FitSoft(Vector3[] points, LuggageFitConfig cfg, string modeRequested)
    {
        int n = points.Length;
        int minPoints = Math.Max(60, cfg.MinObjectPoints / 2);
        if (n < minPoints)
        {
            return LuggageObjectFit.Failed("soft", "too few object points for a soft-bag fit", modeRequested, n);
        }

        var z = new float[n];
        for (int i = 0; i < n; i++) z[i] = points[i].Z;
        double zHigh = LuggageGeometry.Percentile(z, 0.997);
        if (zHigh <= cfg.MinHeightMeters)
        {
            return LuggageObjectFit.Failed("soft", "object too flat / no height", modeRequested, n);
        }

        double g = cfg.GridCellMeters;
        if (g <= 0) throw new ArgumentOutOfRangeException(nameof(cfg), "GridCellMeters must be positive.");

        int rXy = Math.Max(1, (int)Math.Round((cfg.XyOpenMeters / 2.0) / g));
        int rHandle = Math.Max(1, (int)Math.Round((cfg.HandleOpenMeters / 2.0) / g));
        int pad = Math.Max(rXy, rHandle) + 2;

        int minIx = int.MaxValue, minIy = int.MaxValue, maxIx = int.MinValue, maxIy = int.MinValue;
        var rawIx = new int[n];
        var rawIy = new int[n];
        for (int i = 0; i < n; i++)
        {
            rawIx[i] = (int)Math.Floor(points[i].X / g);
            rawIy[i] = (int)Math.Floor(points[i].Y / g);
            if (rawIx[i] < minIx) minIx = rawIx[i];
            if (rawIx[i] > maxIx) maxIx = rawIx[i];
            if (rawIy[i] < minIy) minIy = rawIy[i];
            if (rawIy[i] > maxIy) maxIy = rawIy[i];
        }

        var ix = new int[n];
        var iy = new int[n];
        for (int i = 0; i < n; i++)
        {
            ix[i] = rawIx[i] - (minIx - pad);
            iy[i] = rawIy[i] - (minIy - pad);
        }

        int nx = (maxIx - minIx) + (2 * pad) + 1;
        int ny = (maxIy - minIy) + (2 * pad) + 1;
        if ((long)nx * ny > 25_000_000)
        {
            return LuggageObjectFit.Failed("soft", "object footprint is too large for the occupancy grid", modeRequested, n);
        }

        var heightMap = new double[ny * nx];
        for (int i = 0; i < n; i++)
        {
            int idx = (iy[i] * nx) + ix[i];
            if (points[i].Z > heightMap[idx]) heightMap[idx] = points[i].Z;
        }

        var occupancy = new bool[heightMap.Length];
        int occupancyCells = 0;
        for (int i = 0; i < heightMap.Length; i++)
        {
            if (heightMap[i] > 0)
            {
                occupancy[i] = true;
                occupancyCells++;
            }
        }

        // XY occupancy: close tiny gaps, then open away thin side protrusions (straps).
        var closed = LuggageGeometry.BinaryClosingSquare3(occupancy, ny, nx);
        var body = LuggageGeometry.BinaryOpening(closed, ny, nx, rXy);
        body = LuggageGeometry.FillHoles(body, ny, nx);
        bool usedFallbackFootprint = false;
        if (CountTrue(body) < 8)
        {
            body = closed;
            usedFallbackFootprint = true;
        }

        // Height map: greyscale opening removes narrow high ridges (handles).
        // The engine's cloud is stride-decimated, so a 4 mm cell can be empty between two samples.
        // Those gaps are filled from neighbouring samples (original samples are never overwritten)
        // within the footprint dilated by the fill radius, so the opening sees the same continuous
        // surface it sees on LuggageBound3D's full-resolution cloud.
        int fillRadius = Math.Max(1, cfg.SparseFillCells);
        var fillMask = LuggageGeometry.BinaryDilate(closed, ny, nx, fillRadius);
        var dilatedHeight = LuggageGeometry.GreyDilate(heightMap, ny, nx, fillRadius);
        var surface = new double[heightMap.Length];
        for (int i = 0; i < surface.Length; i++)
        {
            surface[i] = heightMap[i] > 0
                ? heightMap[i]
                : (fillMask[i] ? dilatedHeight[i] : 0.0);
        }

        var openedHeight = LuggageGeometry.GreyOpening(surface, ny, nx, rHandle);
        var values = new List<double>();
        for (int i = 0; i < openedHeight.Length; i++)
        {
            if (body[i] && openedHeight[i] > 0) values.Add(openedHeight[i]);
        }
        if (values.Count < 8)
        {
            values.Clear();
            for (int i = 0; i < openedHeight.Length; i++)
            {
                if (openedHeight[i] > 0) values.Add(openedHeight[i]);
            }
            body = occupancy;
            usedFallbackFootprint = true;
        }
        if (values.Count < 8)
        {
            return LuggageObjectFit.Failed("soft", "height map is empty", modeRequested, n);
        }

        double height = LuggageGeometry.Percentile(values.ToArray(), cfg.HeightPercentile);
        if (height <= cfg.MinHeightMeters)
        {
            return LuggageObjectFit.Failed(
                "soft", "non-positive height above the floor", modeRequested, n,
                new Dictionary<string, object?> { ["height_m"] = height });
        }

        // Footprint rectangle from the continuous 3-D points that survive the XY opening.
        // LuggageBound3D takes the PCA axes here, but PCA is biased when the opened mask cuts the
        // corners of a rotated footprint and the cloud samples vertical walls much more densely
        // than the top (measured ~8 deg yaw error -> ~15 % breadth error). The minimum-area
        // rectangle of the same points is insensitive to point density and matches the box fit.
        var bodyPoints = new List<Vector2>(n / 2);
        for (int i = 0; i < n; i++)
        {
            if (body[(iy[i] * nx) + ix[i]]) bodyPoints.Add(new Vector2(points[i].X, points[i].Y));
        }
        if (bodyPoints.Count < 3)
        {
            bodyPoints = points.Select(p => new Vector2(p.X, p.Y)).ToList();
            usedFallbackFootprint = true;
        }

        LuggageGeometry.Rect2D rect;
        try
        {
            rect = LuggageGeometry.MinAreaRect(bodyPoints, trim: 0.0);
        }
        catch (Exception ex)
        {
            return LuggageObjectFit.Failed("soft", $"footprint rectangle failed: {ex.Message}", modeRequested, n);
        }

        double length = rect.L;
        double breadth = rect.B;
        double yaw = rect.YawRadians;
        double cx = rect.CenterX;
        double cy = rect.CenterY;

        if (length <= 0.01 || breadth <= 0.01)
        {
            return LuggageObjectFit.Failed("soft", "degenerate footprint", modeRequested, n);
        }

        var (cornersXy, cornersFloor) = BoxCorners(cx, cy, length, breadth, yaw, height);

        var occupiedValues = new List<double>();
        for (int i = 0; i < heightMap.Length; i++)
        {
            if (occupancy[i]) occupiedValues.Add(heightMap[i]);
        }
        double heightBefore = occupiedValues.Count > 0
            ? LuggageGeometry.Percentile(occupiedValues.ToArray(), cfg.HeightPercentile)
            : 0;

        var warnings = new List<string>
        {
            $"Soft mode: handles/protrusions narrower than the ~{cfg.HandleOpenMeters * 1000:F0} mm opening kernel are suppressed; wider rigid parts remain."
        };
        if (usedFallbackFootprint)
        {
            warnings.Add("Footprint opening removed too much; used the un-opened footprint.");
        }

        var diagnostics = new Dictionary<string, object?>
        {
            ["n_points"] = n,
            ["grid_cell_mm"] = g * 1000.0,
            ["grid_shape"] = $"{ny}x{nx}",
            ["body_cells"] = CountTrue(body),
            ["occupancy_cells"] = occupancyCells,
            ["body_points"] = bodyPoints.Count,
            ["xy_open_kernel_mm"] = cfg.XyOpenMeters * 1000.0,
            ["handle_open_kernel_mm"] = cfg.HandleOpenMeters * 1000.0,
            ["sparse_fill_cells"] = fillRadius,
            ["height_percentile"] = cfg.HeightPercentile,
            ["height_before_open_m"] = heightBefore,
            ["height_after_open_m"] = height,
            ["handle_removal_m"] = Math.Max(0.0, heightBefore - height),
            ["footprint_orientation"] = "minimum-area rectangle of body points after XY opening",
            ["footprint_center_xy"] = $"{cx:F4},{cy:F4}",
            ["fallback_footprint"] = usedFallbackFootprint,
            ["method"] = "XY occupancy opening + height-map grey opening + footprint min-area rectangle"
        };

        return new LuggageObjectFit(
            Ok: true,
            Reason: string.Empty,
            Mode: "soft",
            ModeRequested: modeRequested,
            L: length,
            B: breadth,
            H: height,
            Volume: length * breadth * height,
            YawRadians: yaw,
            CenterX: cx,
            CenterY: cy,
            CornersXy: cornersXy,
            CornersFloor: cornersFloor,
            PointCount: n,
            TopInlierFraction: 0,
            TopPlaneRmsMeters: 0,
            TopTiltDegrees: 0,
            Diagnostics: diagnostics,
            Warnings: warnings);
    }

    // ================================================================== auto selection

    private static LuggageObjectFit FitAuto(Vector3[] points, LuggageFitConfig cfg, int seed)
    {
        var box = FitBox(points, cfg, seed, "auto");
        var soft = FitSoft(points, cfg, "auto");

        if (!box.Ok && !soft.Ok)
        {
            return LuggageObjectFit.Failed(
                "auto",
                $"box: {box.Reason}; soft: {soft.Reason}",
                "auto",
                Math.Max(box.PointCount, soft.PointCount),
                new Dictionary<string, object?> { ["auto"] = "neither method succeeded" });
        }

        if (!box.Ok)
        {
            return WithAuto(soft, $"soft chosen (box failed: {box.Reason})",
                new Dictionary<string, object?>
                {
                    ["auto_candidates"] = "box failed, soft ok",
                    ["auto_box_reason"] = box.Reason
                });
        }

        if (!soft.Ok)
        {
            return WithAuto(box, $"box chosen (soft failed: {soft.Reason})",
                new Dictionary<string, object?>
                {
                    ["auto_candidates"] = "box ok, soft failed",
                    ["auto_soft_reason"] = soft.Reason
                });
        }

        double areaRatio = (box.L * box.B) / Math.Max(soft.L * soft.B, 1e-12);
        var reasons = new List<string>();
        bool isHard = true;

        if (box.TopInlierFraction < cfg.HardMinTopFraction)
        {
            isHard = false;
            reasons.Add($"top fraction {box.TopInlierFraction:F2} < {cfg.HardMinTopFraction:F2}");
        }
        if (areaRatio < cfg.HardMinAreaRatio)
        {
            isHard = false;
            reasons.Add($"top area ratio {areaRatio:F2} < {cfg.HardMinAreaRatio:F2}");
        }
        if (box.TopPlaneRmsMeters > cfg.HardMaxTopRmsMeters)
        {
            isHard = false;
            reasons.Add($"top rms {box.TopPlaneRmsMeters * 1000:F1} mm too high");
        }
        if (box.TopTiltDegrees > cfg.TopTiltDegrees)
        {
            isHard = false;
            reasons.Add($"top tilt {box.TopTiltDegrees:F1} deg too high");
        }

        var candidates = new Dictionary<string, object?>
        {
            ["box"] = $"L={box.L:F3} B={box.B:F3} H={box.H:F3}",
            ["soft"] = $"L={soft.L:F3} B={soft.B:F3} H={soft.H:F3}",
            ["top_inlier_frac"] = box.TopInlierFraction,
            ["top_area_ratio"] = areaRatio,
            ["criteria"] = "box chosen when flat-top fraction, area ratio, rms and tilt pass",
            ["reasons"] = string.Join("; ", reasons)
        };

        return isHard
            ? WithAuto(box, "box chosen: consistent flat top + full footprint", candidates)
            : WithAuto(soft, "soft chosen: " + string.Join("; ", reasons), candidates);
    }

    private static LuggageObjectFit WithAuto(
        LuggageObjectFit fit,
        string decision,
        IReadOnlyDictionary<string, object?> extra)
    {
        var diagnostics = new Dictionary<string, object?>(fit.Diagnostics)
        {
            ["auto_decision"] = decision
        };
        foreach (var (key, value) in extra) diagnostics[key] = value;
        return fit with { Diagnostics = diagnostics };
    }

    // ================================================================== shared helpers

    private static (Vector2[] Xy, Vector3[] Floor) BoxCorners(
        double cx,
        double cy,
        double length,
        double breadth,
        double yaw,
        double height)
    {
        double c = Math.Cos(yaw), s = Math.Sin(yaw);
        var u = new Vector2((float)c, (float)s);
        var v = new Vector2((float)-s, (float)c);
        var local = new (double X, double Y)[]
        {
            (-length / 2, -breadth / 2),
            (length / 2, -breadth / 2),
            (length / 2, breadth / 2),
            (-length / 2, breadth / 2)
        };

        var xy = new Vector2[4];
        var floor = new Vector3[8];
        for (int i = 0; i < 4; i++)
        {
            float x = (float)(cx + (local[i].X * u.X) + (local[i].Y * v.X));
            float y = (float)(cy + (local[i].X * u.Y) + (local[i].Y * v.Y));
            xy[i] = new Vector2(x, y);
            floor[i] = new Vector3(x, y, 0);
            floor[i + 4] = new Vector3(x, y, (float)height);
        }
        return (xy, floor);
    }

    private static int CountTrue(bool[] values)
    {
        int count = 0;
        for (int i = 0; i < values.Length; i++) if (values[i]) count++;
        return count;
    }
}
