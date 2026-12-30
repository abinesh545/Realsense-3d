using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement.DualCamera;

/// <summary>Tuning of the dual-camera fused measurement. Defaults suit D405 cameras 0.5–1 m above the floor.</summary>
public sealed record FusedMeasurementOptions(
    double FloorCutMeters = 0.015,
    double MaxHeightMeters = 2.0,
    double MinRangeMeters = 0.07,
    double MaxRangeMeters = 1.6,
    double SceneRadiusMeters = 2.5,
    int MaxPointsPerView = 120_000,
    double PointVoxelMeters = 0.004,
    double ClusterCellMeters = 0.02,
    int MinVoxelsPerCell = 2,
    int MinObjectVoxels = 150,
    double FootprintTrim = 0.001,
    double HeightPercentile = 0.998,
    double VolumeCellMeters = 0.01,
    int MaxCarveVoxels = 4_000_000,
    bool CrossViewFilter = true,
    // Lateral free-space margin of the cross-view filter. Must exceed the cameras' residual calibration offset\r
    // (typically 1–2 cm) or the filter carves the object's rim (hardware, 255 mm carton, 7 captures: 204–242 at 6 mm, 235–279 at 20 mm, 236–268 at 14 mm). Too wide lets the
    // stereo 'fattened' rim of the other camera back in.
    double CrossViewMarginMeters = 0.014,
    double BoardMarginMeters = CalibrationTargetMask.DefaultMarginMeters,
    double BoardMaxHeightMeters = CalibrationTargetMask.DefaultMaxHeightMeters,
    double MinCameraShare = 0.05,
    double WorkingRangeMeters = 1.2,
    bool AutoLevelFloor = true,
    // Off by default: with the cameras on opposite sides of the object there is rarely enough shared wall to fix
    // X/Y reliably (on hardware it returned different answers run to run). Recalibrate instead.
    bool AutoRegister = false,
    double ConnectivityCellMeters = 0.012,
    double MinComponentShare = 0.03,
    double ClutterMinHeightMeters = 0.03,
    double ClutterMaxHeightMeters = 0.05,
    double ClutterMarginMeters = 0.01,
    // Spatial noise filter: a 4 mm voxel needs at least this many occupied neighbours (26-neighbourhood). Real
    // surfaces have 8+; flying pixels, speckle and multipath ghosts have 0–2.
    int SpatialMinNeighbours = 3,
    int DisplayMaxPoints = 90_000);

/// <summary>
/// Input of one fused measurement. <see cref="Views"/>[0] is the primary camera: the operator ROI is drawn on its
/// image and the result's camera-space box corners are expressed in its frame.
/// </summary>
public sealed record FusedMeasurementRequest(
    IReadOnlyList<FusedDepthView> Views,
    string ObjectCategory = "Box / Package",
    MeasurementMode Mode = MeasurementMode.ExternalDimensions,
    Guid? CalibrationProfileId = null,
    OperatorBoundaryCorrection? Correction = null,
    FusedMeasurementOptions? Options = null,
    MeasurementRegion? Region = null);

public sealed record FusedMeasurementOutcome(
    MeasurementResult Result,
    Vector3[] ObjectPointsWorld,
    byte[] ObjectColorsRgb,
    FusedVolumeSummary? Summary,
    IReadOnlyList<FusedDepthView>? AlignedViews = null,
    LabeledPointCloud? Display = null,
    Models.ObjectModelFit? Model = null);

/// <summary>
/// Dual-camera measurement in the shared ArUco world frame (floor = Z 0, +Z up):
/// <list type="number">
/// <item>Each camera's median depth image is turned into world points (depth-discontinuity pixels dropped, the board
/// footprint and the floor removed).</item>
/// <item>Cross-view free-space check: a point from one camera is discarded when another camera looks straight through
/// that position (flying pixels, multipath and ghost edges never survive both views).</item>
/// <item>Points are merged on a 4 mm voxel grid; the object is the largest connected footprint, preferring one both
/// cameras see and that lies in their shared field of view.</item>
/// <item>L × W: minimum-area rectangle of the fused footprint (gravity aligned). H: robust top percentile.</item>
/// <item>Volumes: box (L × W × H), envelope (height map, solid to the floor) and occupied (envelope with every voxel
/// either camera can see through carved away — removes the open frame / wheel gaps of a trolley).</item>
/// </list>
/// </summary>
public static class FusedMeasurementEngine
{
    private const int MaxCameras = 8;

    private struct VoxelAcc
    {
        public double X, Y, Z;
        public int Count;
        public int R, G, B;
        public int CamMask;
    }

    private readonly record struct ScenePoint(Vector3 P, byte R, byte G, byte B, int Cam);

    public static FusedMeasurementOutcome Measure(FusedMeasurementRequest request)
    {
        if (request.Views.Count == 0) throw new ArgumentException("At least one camera view is required.", nameof(request));
        if (request.Views.Count > MaxCameras) throw new ArgumentException($"At most {MaxCameras} cameras are supported.", nameof(request));
        var o = request.Options ?? new FusedMeasurementOptions();
        var warnings = new List<string>();
        var region = request.Region is { Enabled: true } rg ? rg : null;

        // ---------------------------------------------------------------- 0. measure-time drift correction
        var alignment = FusedViewAligner.Align(request.Views, o.AutoLevelFloor, o.AutoRegister);
        var views = alignment.Views;
        warnings.AddRange(alignment.Warnings);
        string? alignmentNote = alignment.Notes.Count > 0 ? string.Join("; ", alignment.Notes) : null;

        // ---------------------------------------------------------------- 1. per-camera world points
        var sharedCenter = region is not null ? new Vector2((float)region.CenterX, (float)region.CenterY) : SharedViewCenter(views);
        var scene = new List<ScenePoint>(views.Count * Math.Min(o.MaxPointsPerView, 150_000) / 3);
        var scenePerCam = new int[views.Count];
        var rejectedPerCam = new int[views.Count];
        var backgroundPerCam = new int[views.Count];
        var residuals = new List<float>();
        var correction = request.Correction is { IsActive: true } c ? c : null;
        var display = new DisplayCollector(o.DisplayMaxPoints);

        for (int ci = 0; ci < views.Count; ci++)
        {
            CollectViewPoints(views, ci, o, sharedCenter, correction, region, scene, residuals, display, out scenePerCam[ci], out rejectedPerCam[ci], out backgroundPerCam[ci]);
        }

        // ---------------------------------------------------------------- 2. voxel merge + spatial noise filter
        double vs = o.PointVoxelMeters;
        var voxelIndex = new Dictionary<long, int>(scene.Count / 2);
        var rawVoxels = new List<VoxelAcc>(scene.Count / 2);
        var rawKeys = new List<long>(scene.Count / 2);
        foreach (var sp in scene)
        {
            long key = VoxelKey(sp.P, vs);
            if (!voxelIndex.TryGetValue(key, out int idx))
            {
                idx = rawVoxels.Count;
                voxelIndex[key] = idx;
                rawVoxels.Add(default);
                rawKeys.Add(key);
            }
            var acc = rawVoxels[idx];
            acc.X += sp.P.X; acc.Y += sp.P.Y; acc.Z += sp.P.Z;
            acc.R += sp.R; acc.G += sp.G; acc.B += sp.B;
            acc.Count++;
            acc.CamMask |= 1 << sp.Cam;
            rawVoxels[idx] = acc;
        }

        var voxels = new List<VoxelAcc>(rawVoxels.Count);
        int noiseVoxels = 0;
        const long mask21 = (1L << 21) - 1;
        for (int i = 0; i < rawVoxels.Count; i++)
        {
            int neighbours = 0;
            if (o.SpatialMinNeighbours > 0)
            {
                long k = rawKeys[i];
                long ix = (k >> 42) & mask21, iy = (k >> 21) & mask21, iz = k & mask21;
                for (long dx = -1; dx <= 1 && neighbours < o.SpatialMinNeighbours; dx++)
                    for (long dy = -1; dy <= 1 && neighbours < o.SpatialMinNeighbours; dy++)
                        for (long dz = -1; dz <= 1; dz++)
                        {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            if (voxelIndex.ContainsKey(((ix + dx) << 42) | ((iy + dy) << 21) | (iz + dz))) neighbours++;
                        }
            }
            var a = rawVoxels[i];
            if (o.SpatialMinNeighbours > 0 && neighbours < o.SpatialMinNeighbours)
            {
                noiseVoxels++;
                display.Add(new Vector3((float)(a.X / a.Count), (float)(a.Y / a.Count), (float)(a.Z / a.Count)), PointRole.Noise, force: true);
                continue;
            }
            voxels.Add(a);
        }

        var vPos = new Vector3[voxels.Count];
        for (int i = 0; i < voxels.Count; i++)
        {
            var a = voxels[i];
            vPos[i] = new Vector3((float)(a.X / a.Count), (float)(a.Y / a.Count), (float)(a.Z / a.Count));
        }

        // ---------------------------------------------------------------- 3. object isolation
        var selected = SelectObject(vPos, voxels, views.Count, o, sharedCenter, out int componentCount);
        int detached = 0;
        if (selected.Count >= o.MinObjectVoxels)
        {
            int before = selected.Count;
            selected = KeepConnected3D(selected, vPos, o.ConnectivityCellMeters, o.MinComponentShare);
            selected = TrimFloorClutter(selected, vPos, o);
            selected = KeepConnected3D(selected, vPos, o.ConnectivityCellMeters, o.MinComponentShare);
            detached = before - selected.Count;
        }
        var isObject = new bool[vPos.Length];
        foreach (int i in selected) isObject[i] = true;
        for (int i = 0; i < vPos.Length; i++)
            if (!isObject[i])
            {
                // Carpet fuzz and floor noise just above the floor cut belong to the floor, not to "other objects".
                var role = vPos[i].Z < o.ClutterMaxHeightMeters ? PointRole.Floor : PointRole.Clutter;
                display.Add(vPos[i], role, force: role == PointRole.Clutter);
            }

        string serials = string.Join(" + ", views.Select(v => v.SerialNumber));
        bool backgroundApplied = views.Any(v => v.BackgroundMask is not null);
        double validDepth = views.Average(v => v.ValidDepthPercentage);

        if (selected.Count < o.MinObjectVoxels)
        {
            string why = voxels.Count == 0
                ? (backgroundApplied
                    ? "Nothing new compared with the empty scene. Place the object in view of both cameras, or capture the empty scene again if the object was already there."
                    : region is not null
                    ? "No points above the floor inside the crop box. Move or enlarge the crop box in the 3D viewer, or switch it off."
                    : "No points above the floor in either camera's view. Place the object in the shared field of view of both cameras.")
                : $"No object large enough was found above the floor ({selected.Count} voxels in the best of {componentCount} regions).";
            return Failed(request, serials, validDepth, why, display.Build());
        }

        var objPts = new Vector3[selected.Count];
        var objCols = new byte[selected.Count * 3];
        var objMasks = new int[selected.Count];
        var objSupport = new int[selected.Count];
        var objPerCam = new int[views.Count];
        var cellMasks = new Dictionary<long, int>();
        float shareCell = (float)o.ClusterCellMeters;
        for (int k = 0; k < selected.Count; k++)
        {
            int i = selected[k];
            objPts[k] = vPos[i];
            var a = voxels[i];
            objCols[(k * 3) + 0] = (byte)(a.R / a.Count);
            objCols[(k * 3) + 1] = (byte)(a.G / a.Count);
            objCols[(k * 3) + 2] = (byte)(a.B / a.Count);
            objMasks[k] = a.CamMask;
            objSupport[k] = a.Count;
            for (int ci = 0; ci < views.Count; ci++)
            {
                if ((a.CamMask & (1 << ci)) != 0) objPerCam[ci]++;
            }
            long cellKey = ((long)MathF.Floor(objPts[k].X / shareCell) << 32) ^ (uint)(int)MathF.Floor(objPts[k].Y / shareCell);
            cellMasks[cellKey] = cellMasks.GetValueOrDefault(cellKey) | a.CamMask;
        }
        // Coverage overlap on the 2 cm footprint grid: share of the object's footprint seen by two or more cameras.
        int bothCells = cellMasks.Values.Count(m => (m & (m - 1)) != 0);
        double bothPct = cellMasks.Count > 0 ? bothCells * 100.0 / cellMasks.Count : 0;

        // ---------------------------------------------------------------- 4. category model
        var model = Models.ObjectModelRegistry.For(request.ObjectCategory);
        Models.ObjectModelFit fit;
        try
        {
            fit = model.Fit(new Models.FusedObjectCloud(objPts, objMasks, objSupport, views, o));
        }
        catch (ArgumentException ex)
        {
            return Failed(request, serials, validDepth, $"Degenerate object footprint: {ex.Message}", display.Build());
        }
        warnings.AddRange(fit.Warnings);
        for (int k = 0; k < objPts.Length; k++) display.Add(objPts[k], fit.Roles[k], force: true);

        var rect = fit.Footprint;
        double heightM = fit.HeightMeters;
        var obb = BuildBox(rect, heightM, views[0].WorldToCamera);

        // ---------------------------------------------------------------- 5. volumes
        var vol = ComputeVolumes(objPts, rect, views, o);
        var mainBody = fit.MainBody;

        // ---------------------------------------------------------------- 6. quality
        int edgePoints = CountTruncationRiskPoints(objPts, views);
        bool boundaryComplete = edgePoints <= Math.Max(25, objPts.Length / 100);
        if (!boundaryComplete)
            warnings.Add($"The object runs off the edge of every camera's image ({edgePoints} points at the image borders): dimensions are a lower bound. Move it toward the middle of the shared view or raise the cameras.");

        if (region is not null && TouchesRegionWall(objPts, region))
            warnings.Add("The object touches a side of the crop box: part of it may be cut off. Enlarge the crop box in the 3D viewer.");

        var distances = new List<double>();
        for (int ci = 0; ci < views.Count; ci++)
        {
            var cam = views[ci].CameraPositionWorld;
            var d = objPts.Where((_, k) => k % 7 == 0).Select(p => (double)Vector3.Distance(p, cam)).OrderBy(x => x).ToArray();
            if (d.Length > 0) distances.Add(d[d.Length / 2]);
        }
        double medianDist = distances.Count > 0 ? distances.Average() : 0;
        bool inRange = medianDist <= o.WorkingRangeMeters;
        if (!inRange)
            warnings.Add($"The object is {medianDist * 100:F0} cm from the cameras on average (beyond {o.WorkingRangeMeters * 100:F0} cm): D405 depth noise grows quickly with distance.");

        for (int ci = 0; ci < views.Count; ci++)
        {
            double share = objPerCam[ci] / (double)selected.Count;
            if (views.Count > 1 && share < o.MinCameraShare)
                warnings.Add($"{views[ci].Label} sees almost none of the object ({share * 100:F0}% of its points): this is effectively a single-camera measurement. Place the object where both cameras see it.");
        }

        double residualMm = Median(residuals) * 1000.0;
        if (residuals.Count >= 50 && residualMm > 8.0)
            warnings.Add($"The cameras disagree by {residualMm:F1} mm (median) on surfaces both see. Re-run Master Calibration with the board visible to both cameras.");

        for (int ci = 0; ci < views.Count; ci++)
        {
            int total = scenePerCam[ci];
            if (total > 500 && rejectedPerCam[ci] > total * 0.35)
                warnings.Add($"{views[ci].Label}: {rejectedPerCam[ci] * 100 / total}% of its above-floor points were contradicted by the other camera (reflections, flying pixels or a calibration shift).");
        }

        double residualForUncertainty = residuals.Count >= 50 ? residualMm : 3.0;
        double uncertaintyMm = Math.Sqrt(Math.Pow(10.0 * medianDist, 2) + Math.Pow(residualForUncertainty, 2) + 1.0);

        bool dimsOk = rect.L >= 0.015 && rect.W >= 0.015 && heightM >= 0.015;
        if (!dimsOk) warnings.Add("The isolated object is smaller than 15 mm in at least one direction.");
        bool isValid = dimsOk && boundaryComplete;

        double baselineMm = views.Count >= 2 ? Vector3.Distance(views[0].CameraPositionWorld, views[1].CameraPositionWorld) * 1000.0 : 0;
        var contributions = views.Select((v, ci) => new FusedCameraContribution(
            v.SerialNumber, v.Label, v.FramesUsed, v.ValidDepthPercentage, scenePerCam[ci], objPerCam[ci], rejectedPerCam[ci])).ToList();
        int noiseTotal = noiseVoxels + rejectedPerCam.Sum() + views.Sum(v => v.UnstablePixels);

        var summary = new FusedVolumeSummary(
            CameraCount: views.Count,
            BoxVolumeLitres: rect.L * rect.W * heightM * 1000.0,
            EnvelopeVolumeLitres: vol.EnvelopeM3 * 1000.0,
            OccupiedVolumeLitres: vol.OccupiedM3 * 1000.0,
            FootprintAreaM2: vol.FootprintM2,
            VoxelSizeMm: vol.CellMeters * 1000.0,
            FloorCutMm: o.FloorCutMeters * 1000.0,
            CameraBaselineMm: baselineMm,
            BothCamerasPercentage: bothPct,
            CrossViewResidualMm: residuals.Count > 0 ? residualMm : double.NaN,
            Cameras: contributions,
            AlignmentNote: alignmentNote,
            DetachedVoxels: detached,
            ModelName: fit.ModelName,
            Features: fit.Features,
            ModelFitScore: fit.FitScore,
            ModelNote: string.Join(" ", new[] { model.Rule }.Concat(fit.Notes)),
            NoisePointsRemoved: noiseTotal,
            RegionApplied: region is not null,
            BackgroundPointsRemoved: backgroundPerCam.Sum(),
            BackgroundApplied: backgroundApplied);

        var quality = new MeasurementQualityReport(
            ValidDepthPercentage: validDepth,
            ObjectPointCount: selected.Count,
            IsBoundaryComplete: boundaryComplete,
            IsWithinWorkingRange: inRange,
            MedianObjectDistanceMeters: medianDist,
            RepeatabilitySpreadMm: 0,
            CalibrationStatus: CalibrationStatus.WorldCalibrated,
            EstimatedUncertaintyMm: uncertaintyMm,
            IsAcceptable: isValid,
            Warnings: warnings);

        string notes = $"Dual-camera fused, {fit.ModelName} model ({views.Count} cameras, {selected.Count:N0} object voxels, {summary.BothCamerasPercentage:F0}% seen by both). " +
                       $"Box {summary.BoxVolumeLitres:F1} L, envelope {summary.EnvelopeVolumeLitres:F1} L, occupied {summary.OccupiedVolumeLitres:F1} L.";

        var result = new MeasurementResult(
            MeasurementId: Guid.NewGuid(),
            TimestampUtc: DateTimeOffset.UtcNow,
            ObjectCategory: request.ObjectCategory,
            Mode: request.Mode,
            LengthMm: rect.L * 1000.0,
            WidthMm: rect.W * 1000.0,
            HeightMm: heightM * 1000.0,
            CameraSerialNumber: serials,
            CalibrationProfileId: request.CalibrationProfileId,
            ValidDepthPercentage: validDepth,
            IsValid: isValid,
            ValidationNotes: notes,
            BoundingBox: obb,
            Quality: quality,
            ObjectPointCount: selected.Count,
            MainBody: mainBody,
            OperatorCorrected: correction is not null || region is not null,
            Fused: summary);

        return new FusedMeasurementOutcome(result, objPts, objCols, summary, views, display.Build(), fit);
    }

    /// <summary>Collects a bounded, evenly thinned set of points with their roles for the 3D viewer.</summary>
    private sealed class DisplayCollector(int max)
    {
        private readonly List<Vector3> _pts = new(Math.Min(max, 100_000));
        private readonly List<PointRole> _roles = new(Math.Min(max, 100_000));
        private int _tick;

        /// <summary>Background roles (floor, board, outside) are thinned; <paramref name="force"/> keeps every point.</summary>
        public void Add(Vector3 p, PointRole role, bool force = false)
        {
            if (!force && (_tick++ % 3) != 0) return;
            _pts.Add(p);
            _roles.Add(role);
        }

        public LabeledPointCloud Build()
        {
            if (_pts.Count <= max) return new LabeledPointCloud(_pts.ToArray(), _roles.ToArray());
            // Keep every object point; thin the background to fit the budget.
            int objects = _roles.Count(r => (byte)r < 10);
            int room = Math.Max(0, max - objects);
            int background = _pts.Count - objects;
            double keep = background > 0 ? room / (double)background : 0;
            var p = new List<Vector3>(max);
            var r = new List<PointRole>(max);
            double acc = 0;
            for (int i = 0; i < _pts.Count; i++)
            {
                if ((byte)_roles[i] < 10) { p.Add(_pts[i]); r.Add(_roles[i]); continue; }
                acc += keep;
                if (acc >= 1) { acc -= 1; p.Add(_pts[i]); r.Add(_roles[i]); }
            }
            return new LabeledPointCloud(p.ToArray(), r.ToArray());
        }
    }

    private static bool TouchesRegionWall(Vector3[] pts, MeasurementRegion region)
    {
        var shrunk = region with { LengthX = region.LengthX - 0.02, WidthY = region.WidthY - 0.02, ZMax = region.ZMax - 0.01 };
        int outside = 0;
        foreach (var p in pts) if (!shrunk.Contains(p with { Z = Math.Max(p.Z, (float)shrunk.ZMin) })) outside++;
        return outside > Math.Max(20, pts.Length / 200);
    }

    // ==================================================================== step 1 helpers

    /// <summary>Mean XY where the cameras' optical axes hit the floor: the middle of the shared field of view.</summary>
    public static Vector2 SharedViewCenter(IReadOnlyList<FusedDepthView> views)
    {
        var sum = Vector2.Zero;
        int n = 0;
        foreach (var v in views)
        {
            var c = v.CameraPositionWorld;
            var dir = Vector3.TransformNormal(Vector3.UnitZ, v.CameraToWorld);
            if (dir.Z < -0.05f && c.Z > 0)
            {
                float t = -c.Z / dir.Z;
                sum += new Vector2(c.X + (dir.X * t), c.Y + (dir.Y * t));
            }
            else
            {
                sum += new Vector2(c.X, c.Y);
            }
            n++;
        }
        return n > 0 ? sum / n : Vector2.Zero;
    }

    private static void CollectViewPoints(
        IReadOnlyList<FusedDepthView> views,
        int ci,
        FusedMeasurementOptions o,
        Vector2 sharedCenter,
        OperatorBoundaryCorrection? correction,
        MeasurementRegion? region,
        List<ScenePoint> scene,
        List<float> residuals,
        DisplayCollector display,
        out int scenePoints,
        out int rejected,
        out int background)
    {
        var view = views[ci];
        var intr = view.Intrinsics;
        int w = view.Width, h = view.Height;
        int stride = Math.Max(1, (int)Math.Ceiling(Math.Sqrt((double)w * h / Math.Max(1000, o.MaxPointsPerView))));
        float minZ = (float)o.MinRangeMeters, maxZ = (float)o.MaxRangeMeters;
        float floorCut = (float)o.FloorCutMeters, maxH = (float)o.MaxHeightMeters;
        float radius2 = (float)(o.SceneRadiusMeters * o.SceneRadiusMeters);

        // Board footprint in world (board frame: X in [0, W], Y in [-H, 0]).
        Matrix4x4? worldToBoard = null;
        float bw = 0, bh = 0;
        if (view.WorldPose is { } pose)
        {
            worldToBoard = ArucoPoseMath.ToRowVectorMatrix(ArucoPoseMath.InvertRigid(ArucoPoseMath.BoardPlacementMatrix(pose.BoardPlacement)));
            bw = (float)pose.Board.BoardWidthMeters;
            bh = (float)pose.Board.BoardHeightMeters;
        }
        float bm = (float)o.BoardMarginMeters, bzMax = (float)o.BoardMaxHeightMeters;

        // Operator ROI lives in the primary camera's colour image.
        var primary = views[0];
        bool includeOnly = correction?.Mode == BoundaryCorrectionMode.IncludeOnly;
        float roiScaleX = 1f, roiScaleY = 1f;
        if (correction is not null && primary.ReferenceFrame is { ColorWidth: > 0 } pf)
        {
            roiScaleX = (float)pf.ColorWidth / primary.Width;
            roiScaleY = (float)pf.ColorHeight / primary.Height;
        }

        var frame = view.ReferenceFrame;
        bool hasColor = frame is { ColorData.Length: > 0, ColorWidth: > 0 };
        float colScaleX = hasColor ? (float)frame!.ColorWidth / w : 1f;
        float colScaleY = hasColor ? (float)frame!.ColorHeight / h : 1f;
        bool isBgr = hasColor && frame!.ColorFormat == Core.Camera.CameraPixelFormat.Bgr24;

        scenePoints = 0;
        rejected = 0;
        background = 0;
        var backgroundMask = view.BackgroundMask;
        int residualTick = 0;

        for (int y = 0; y < h; y += stride)
        {
            for (int x = 0; x < w; x += stride)
            {
                float d = view.DepthMeters[(y * w) + x];
                if (d <= 0 || d < minZ || d > maxZ) continue;
                if (IsDepthEdge(view, x, y, d)) continue;

                var pc = new Vector3((x - intr.Ppx) / intr.Fx * d, (y - intr.Ppy) / intr.Fy * d, d);
                var pw = Vector3.Transform(pc, view.CameraToWorld);
                float dx = pw.X - sharedCenter.X, dy = pw.Y - sharedCenter.Y;
                if ((dx * dx) + (dy * dy) > radius2) continue;
                bool isBackground = backgroundMask is not null && backgroundMask[(y * w) + x];
                if (pw.Z < floorCut || pw.Z > maxH)
                {
                    if (isBackground) continue; // subtracted: the measurement cloud shows only what is new
                    if (pw.Z < floorCut && pw.Z > -0.03f) display.Add(pw, PointRole.Floor);
                    continue;
                }

                // Image subtraction: this pixel already looked like this in the empty scene.
                if (isBackground)
                {
                    background++;
                    continue;
                }

                if (worldToBoard is { } wtb && pw.Z < bzMax)
                {
                    var pb = Vector3.Transform(pw, wtb);
                    if (pb.X >= -bm && pb.X <= bw + bm && pb.Y >= -bh - bm && pb.Y <= bm)
                    {
                        display.Add(pw, PointRole.Board);
                        continue;
                    }
                }

                if (region is not null && !region.Contains(pw))
                {
                    display.Add(pw, PointRole.OutsideRegion);
                    continue;
                }

                scenePoints++;

                if (correction is not null)
                {
                    bool inside = primary.Project(pw, out float pu, out float pv, out _)
                                  && primary.IsInsideImage(pu, pv)
                                  && correction.Region!.Contains(pu * roiScaleX, pv * roiScaleY);
                    if (inside != includeOnly) continue;
                }

                if (o.CrossViewFilter && views.Count > 1)
                {
                    bool contradicted = false;
                    for (int oi = 0; oi < views.Count && !contradicted; oi++)
                    {
                        if (oi == ci) continue;
                        contradicted = SeesThroughPoint(views[oi], pw, o.CrossViewMarginMeters);
                    }
                    if (contradicted)
                    {
                        rejected++;
                        display.Add(pw, PointRole.Noise);
                        continue;
                    }
                }

                // Cross-camera agreement sample: where another camera sees this same surface, how far apart are they?
                if (views.Count > 1 && (residualTick++ % 5) == 0 && residuals.Count < 200_000)
                {
                    for (int oi = 0; oi < views.Count; oi++)
                    {
                        if (oi == ci) continue;
                        var ov = views[oi];
                        if (!ov.Project(pw, out float ou, out float ovv, out float oz) || !ov.IsInsideImage(ou, ovv)) continue;
                        float od = ov.DepthAt((int)(ou + 0.5f), (int)(ovv + 0.5f));
                        if (od > 0 && MathF.Abs(od - oz) < 0.03f) residuals.Add(MathF.Abs(od - oz));
                    }
                }

                byte r = 180, g = 195, b = 210;
                if (hasColor)
                {
                    int cx = Math.Clamp((int)(x * colScaleX), 0, frame!.ColorWidth - 1);
                    int cy = Math.Clamp((int)(y * colScaleY), 0, frame.ColorHeight - 1);
                    int cp = (cy * frame.ColorStride) + (cx * 3);
                    if (cp + 2 < frame.ColorData.Length)
                    {
                        if (isBgr) { b = frame.ColorData[cp]; g = frame.ColorData[cp + 1]; r = frame.ColorData[cp + 2]; }
                        else { r = frame.ColorData[cp]; g = frame.ColorData[cp + 1]; b = frame.ColorData[cp + 2]; }
                    }
                }

                scene.Add(new ScenePoint(pw, r, g, b, ci));
            }
        }
    }

    /// <summary>
    /// True when the pixel sits on a depth discontinuity (object silhouette): such pixels are where stereo produces
    /// "flying" points between the object and the floor behind it.
    /// </summary>
    private static bool IsDepthEdge(FusedDepthView view, int x, int y, float d)
    {
        float thr = MathF.Max(0.010f, 0.025f * d);
        int w = view.Width, h = view.Height;
        var depth = view.DepthMeters;
        if (x > 0) { float n = depth[(y * w) + x - 1]; if (n > 0 && MathF.Abs(n - d) > thr) return true; }
        if (x < w - 1) { float n = depth[(y * w) + x + 1]; if (n > 0 && MathF.Abs(n - d) > thr) return true; }
        if (y > 0) { float n = depth[((y - 1) * w) + x]; if (n > 0 && MathF.Abs(n - d) > thr) return true; }
        if (y < h - 1) { float n = depth[((y + 1) * w) + x]; if (n > 0 && MathF.Abs(n - d) > thr) return true; }
        return false;
    }

    /// <summary>
    /// Free-space test for a point seen by another camera: true only when every valid depth sample in a small window
    /// around the point's projection lies clearly behind the point, i.e. this camera looks straight through it.
    /// Occluded or unknown positions are never contradicted.
    /// </summary>
    internal static bool SeesThroughPoint(FusedDepthView view, Vector3 world, double marginMeters = 0.006)
    {
        if (!view.Project(world, out float u, out float v, out float z)) return false;
        if (!view.IsInsideImage(u, v, 1)) return false;
        // The window is the lateral margin (metres at the point's depth): a point is contradicted only when this camera
        // sees free space all around it, so a residual calibration offset between the cameras cannot carve away the
        // rim of an object (the other camera's surface sits within the margin).
        int r = Math.Clamp((int)MathF.Ceiling((float)marginMeters * view.Intrinsics.Fx / z), 1, 24);
        int step = Math.Max(1, r / 5);
        float tol = 0.015f + (0.02f * z);
        int cu = (int)(u + 0.5f), cv = (int)(v + 0.5f);
        int valid = 0, samples = 0;
        for (int yy = cv - r; yy <= cv + r; yy += step)
        {
            if (yy < 0 || yy >= view.Height) continue;
            for (int xx = cu - r; xx <= cu + r; xx += step)
            {
                if (xx < 0 || xx >= view.Width) continue;
                samples++;
                float d = view.DepthAt(xx, yy);
                if (d <= 0) continue;
                if (d <= z + tol) return false;
                valid++;
            }
        }
        return valid >= Math.Max(3, samples / 3);
    }

    private static long VoxelKey(Vector3 p, double size)
    {
        long ix = (long)Math.Floor(p.X / size) + (1 << 20);
        long iy = (long)Math.Floor(p.Y / size) + (1 << 20);
        long iz = (long)Math.Floor(p.Z / size) + (1 << 20);
        return (ix << 42) | (iy << 21) | iz;
    }

    /// <summary>
    /// Object points that sit at (or beyond) the image border of every camera: where the object may continue outside
    /// all views. A point near one camera's border but well inside another camera's image is safe.
    /// </summary>
    private static int CountTruncationRiskPoints(Vector3[] pts, IReadOnlyList<FusedDepthView> views)
    {
        int risky = 0;
        foreach (var p in pts)
        {
            bool safe = false;
            foreach (var v in views)
            {
                float margin = MathF.Max(6f, 0.02f * v.Width);
                if (v.Project(p, out float u, out float vv, out _) && v.IsInsideImage(u, vv, margin))
                {
                    safe = true;
                    break;
                }
            }
            if (!safe) risky++;
        }
        return risky;
    }

    /// <summary>
    /// Removes low floor clutter that touches the object: cables, straps, tripod feet, the edge of a mat. Columns whose
    /// top stays below the clutter height (12% of the object height, clamped to 3–5 cm) and that lie more than
    /// <see cref="FusedMeasurementOptions.ClutterMarginMeters"/> outside the object's raised footprint are dropped.
    /// Wheels, feet and handles at real height, or under the body, are kept.
    /// </summary>
    private static List<int> TrimFloorClutter(List<int> selected, Vector3[] pos, FusedMeasurementOptions o)
    {
        if (selected.Count == 0 || o.ClutterMaxHeightMeters <= 0) return selected;
        var zs = selected.Select(i => pos[i].Z).OrderBy(z => z).ToArray();
        float height = zs[(int)((zs.Length - 1) * 0.99)];
        float thr = Math.Clamp(0.12f * height, (float)o.ClutterMinHeightMeters, (float)o.ClutterMaxHeightMeters);
        if (height < thr * 2) return selected; // the object itself is low: nothing to tell apart

        const float cell = 0.01f;
        long Key(Vector3 p) => ((long)MathF.Floor(p.X / cell) << 32) ^ (uint)(int)MathF.Floor(p.Y / cell);
        var top = new Dictionary<long, float>();
        foreach (int i in selected)
        {
            long k = Key(pos[i]);
            top[k] = MathF.Max(top.GetValueOrDefault(k), pos[i].Z);
        }

        int margin = Math.Max(1, (int)Math.Round(o.ClutterMarginMeters / cell));
        var raised = new HashSet<(int X, int Y)>();
        foreach (var kv in top)
        {
            if (kv.Value < thr) continue;
            int cx = (int)(kv.Key >> 32), cy = (int)(uint)kv.Key;
            for (int dy = -margin; dy <= margin; dy++)
                for (int dx = -margin; dx <= margin; dx++)
                    raised.Add((cx + dx, cy + dy));
        }

        var keep = new List<int>(selected.Count);
        foreach (int i in selected)
        {
            var p = pos[i];
            if (raised.Contains(((int)MathF.Floor(p.X / cell), (int)MathF.Floor(p.Y / cell)))) keep.Add(i);
        }
        return keep.Count >= o.MinObjectVoxels ? keep : selected;
    }

    /// <summary>
    /// 3D connected components (26-neighbourhood on a coarse grid) of the selected voxels. Keeps every component of at
    /// least <paramref name="minShare"/> of the largest one, so pieces floating above or beside the object (ghost
    /// points, a hand, a cable in mid-air) do not set the height or footprint.
    /// </summary>
    private static List<int> KeepConnected3D(List<int> selected, Vector3[] pos, double cell, double minShare)
    {
        var cellIndex = new Dictionary<long, int>();
        var cellOfVoxel = new int[selected.Count];
        for (int k = 0; k < selected.Count; k++)
        {
            long key = VoxelKey(pos[selected[k]], cell);
            if (!cellIndex.TryGetValue(key, out int ci))
            {
                ci = cellIndex.Count;
                cellIndex[key] = ci;
            }
            cellOfVoxel[k] = ci;
        }

        var keys = new long[cellIndex.Count];
        foreach (var kv in cellIndex) keys[kv.Value] = kv.Key;
        var comp = new int[keys.Length];
        Array.Fill(comp, -1);
        var sizes = new List<int>();
        var queue = new Queue<int>();
        const long mask = (1L << 21) - 1;
        for (int start = 0; start < keys.Length; start++)
        {
            if (comp[start] >= 0) continue;
            int id = sizes.Count;
            sizes.Add(0);
            comp[start] = id;
            queue.Enqueue(start);
            while (queue.Count > 0)
            {
                int cur = queue.Dequeue();
                sizes[id]++;
                long k = keys[cur];
                long ix = (k >> 42) & mask, iy = (k >> 21) & mask, iz = k & mask;
                for (long dx = -1; dx <= 1; dx++)
                    for (long dy = -1; dy <= 1; dy++)
                        for (long dz = -1; dz <= 1; dz++)
                        {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            long nk = ((ix + dx) << 42) | ((iy + dy) << 21) | (iz + dz);
                            if (cellIndex.TryGetValue(nk, out int n) && comp[n] < 0)
                            {
                                comp[n] = id;
                                queue.Enqueue(n);
                            }
                        }
            }
        }

        if (sizes.Count <= 1) return selected;
        // Component size measured in voxels, not cells.
        var voxelCount = new int[sizes.Count];
        for (int k = 0; k < selected.Count; k++) voxelCount[comp[cellOfVoxel[k]]]++;
        int largest = voxelCount.Max();
        var keep = new List<int>(selected.Count);
        for (int k = 0; k < selected.Count; k++)
        {
            if (voxelCount[comp[cellOfVoxel[k]]] >= largest * minShare) keep.Add(selected[k]);
        }
        return keep;
    }

    // ==================================================================== step 3: object selection

    private static List<int> SelectObject(
        Vector3[] pos,
        List<VoxelAcc> voxels,
        int cameraCount,
        FusedMeasurementOptions o,
        Vector2 sharedCenter,
        out int componentCount)
    {
        componentCount = 0;
        if (pos.Length == 0) return [];

        float cell = (float)o.ClusterCellMeters;
        float minX = float.MaxValue, minY = float.MaxValue, maxX = float.MinValue, maxY = float.MinValue;
        foreach (var p in pos)
        {
            minX = MathF.Min(minX, p.X); maxX = MathF.Max(maxX, p.X);
            minY = MathF.Min(minY, p.Y); maxY = MathF.Max(maxY, p.Y);
        }
        int cols = (int)((maxX - minX) / cell) + 3;
        int rows = (int)((maxY - minY) / cell) + 3;
        var cellOf = new int[pos.Length];
        var counts = new int[cols * rows];
        for (int i = 0; i < pos.Length; i++)
        {
            int cx = (int)((pos[i].X - minX) / cell) + 1;
            int cy = (int)((pos[i].Y - minY) / cell) + 1;
            int c = (cy * cols) + cx;
            cellOf[i] = c;
            counts[c]++;
        }

        var occupied = new bool[cols * rows];
        for (int c = 0; c < counts.Length; c++) occupied[c] = counts[c] >= o.MinVoxelsPerCell;

        // Bridge 1-cell gaps (thin trolley bars, handle tubes, straps) before labelling.
        var bridged = LuggageGeometry.BinaryDilate(occupied, rows, cols, 1);
        var label = new int[cols * rows];
        var queue = new Queue<int>();
        int next = 0;
        for (int c = 0; c < label.Length; c++)
        {
            if (!bridged[c] || label[c] != 0) continue;
            next++;
            label[c] = next;
            queue.Enqueue(c);
            while (queue.Count > 0)
            {
                int cur = queue.Dequeue();
                int cx = cur % cols, cy = cur / cols;
                for (int dy = -1; dy <= 1; dy++)
                {
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int nx = cx + dx, ny = cy + dy;
                        if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
                        int n = (ny * cols) + nx;
                        if (!bridged[n] || label[n] != 0) continue;
                        label[n] = next;
                        queue.Enqueue(n);
                    }
                }
            }
        }
        componentCount = next;
        if (next == 0) return [];

        var compVoxels = new int[next + 1];
        var compCam = new int[(next + 1) * cameraCount];
        var compSum = new Vector2[next + 1];
        for (int i = 0; i < pos.Length; i++)
        {
            int c = cellOf[i];
            if (!occupied[c]) continue;
            int l = label[c];
            compVoxels[l]++;
            compSum[l] += new Vector2(pos[i].X, pos[i].Y);
            int mask = voxels[i].CamMask;
            for (int ci = 0; ci < cameraCount; ci++)
                if ((mask & (1 << ci)) != 0) compCam[(l * cameraCount) + ci]++;
        }

        int best = 0;
        double bestScore = 0;
        for (int l = 1; l <= next; l++)
        {
            if (compVoxels[l] == 0) continue;
            double minShare = 1.0;
            for (int ci = 0; ci < cameraCount; ci++)
                minShare = Math.Min(minShare, compCam[(l * cameraCount) + ci] / (double)compVoxels[l]);
            double viewFactor = cameraCount < 2 || minShare >= o.MinCameraShare ? 1.0 : 0.3;
            var centroid = compSum[l] / compVoxels[l];
            double dist = Vector2.Distance(centroid, sharedCenter);
            double score = compVoxels[l] * viewFactor / (1.0 + (dist / 0.6));
            if (score > bestScore)
            {
                bestScore = score;
                best = l;
            }
        }

        var selected = new List<int>(compVoxels[best]);
        for (int i = 0; i < pos.Length; i++)
        {
            int c = cellOf[i];
            if (occupied[c] && label[c] == best) selected.Add(i);
        }
        return selected;
    }

    // ==================================================================== step 4: box

    internal static OrientedBoundingBox3D BuildBox(Models.FloorRect rect, double heightM, Matrix4x4 worldToPrimaryCamera)
    {
        var axisL = new Vector3(rect.U.X, rect.U.Y, 0);
        var axisW = new Vector3(rect.V.X, rect.V.Y, 0);
        var hVec = new Vector3(0, 0, (float)heightM);
        var bottom = rect.Corners.Select(c => new Vector3(c.X, c.Y, 0f)).ToArray();
        Vector3[] floor = [bottom[0], bottom[1], bottom[2], bottom[3], bottom[0] + hVec, bottom[1] + hVec, bottom[2] + hVec, bottom[3] + hVec];
        var cam = floor.Select(p => Vector3.Transform(p, worldToPrimaryCamera)).ToArray();
        return new OrientedBoundingBox3D(
            CenterFloorMeters: new Vector3(rect.Center, (float)(heightM * 0.5)),
            AxisLengthFloor: axisL,
            AxisWidthFloor: axisW,
            LengthMeters: rect.L,
            WidthMeters: rect.W,
            HeightMeters: heightM,
            YawRadians: rect.YawRadians,
            CornersFloorMeters: floor,
            CornersCameraMeters: cam);
    }

    // ==================================================================== step 5: volumes

    private readonly record struct VolumeResult(double EnvelopeM3, double OccupiedM3, double FootprintM2, double CellMeters);

    private static VolumeResult ComputeVolumes(Vector3[] pts, Models.FloorRect rect, IReadOnlyList<FusedDepthView> views, FusedMeasurementOptions o)
    {
        double cell = o.VolumeCellMeters;
        double pad = 2 * cell;
        double u0 = rect.LoU - pad, v0 = rect.LoV - pad;
        int cols = Math.Max(1, (int)Math.Ceiling((rect.HiU - rect.LoU + (2 * pad)) / cell));
        int rows = Math.Max(1, (int)Math.Ceiling((rect.HiV - rect.LoV + (2 * pad)) / cell));
        var U = rect.U;
        var V = rect.V;

        var top = new double[cols * rows];
        var seen = new bool[cols * rows];
        foreach (var p in pts)
        {
            double su = (p.X * U.X) + (p.Y * U.Y);
            double sv = (p.X * V.X) + (p.Y * V.Y);
            int cx = (int)((su - u0) / cell), cy = (int)((sv - v0) / cell);
            if (cx < 0 || cy < 0 || cx >= cols || cy >= rows) continue;
            int c = (cy * cols) + cx;
            seen[c] = true;
            if (p.Z > top[c]) top[c] = p.Z;
        }

        // Footprint: observed columns, small gaps closed, enclosed holes filled.
        var mask = LuggageGeometry.FillHoles(LuggageGeometry.BinaryClosingSquare3(seen, rows, cols), rows, cols);

        // Keep only columns whose centre lies inside the fitted rectangle: edge columns that the object only partly
        // covers then count half of the time on average instead of always (unbiased area).
        for (int c = 0; c < mask.Length; c++)
        {
            if (!mask[c]) continue;
            double cu = u0 + (((c % cols) + 0.5) * cell), cv = v0 + (((c / cols) + 0.5) * cell);
            if (cu < rect.LoU || cu > rect.HiU || cv < rect.LoV || cv > rect.HiV) mask[c] = false;
        }

        // Columns inside the footprint without a top observation get the mean of their known neighbours.
        var known = (bool[])seen.Clone();
        for (int pass = 0; pass < 60; pass++)
        {
            bool changed = false, missing = false;
            var update = new List<(int Cell, double Top)>();
            for (int c = 0; c < mask.Length; c++)
            {
                if (!mask[c] || known[c]) continue;
                missing = true;
                int cx = c % cols, cy = c / cols;
                double sum = 0;
                int n = 0;
                for (int dy = -1; dy <= 1; dy++)
                {
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int nx = cx + dx, ny = cy + dy;
                        if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
                        int nc = (ny * cols) + nx;
                        if (known[nc]) { sum += top[nc]; n++; }
                    }
                }
                if (n > 0) update.Add((c, sum / n));
            }
            foreach (var (uc, t) in update)
            {
                top[uc] = t;
                known[uc] = true;
                changed = true;
            }
            if (!missing || !changed) break;
        }

        double area = cell * cell;
        double envelope = 0, footprint = 0;
        long estVoxels = 0;
        for (int c = 0; c < mask.Length; c++)
        {
            if (!mask[c] || !known[c]) continue;
            envelope += top[c] * area;
            footprint += area;
            estVoxels += (long)Math.Ceiling(Math.Max(0, top[c] - o.FloorCutMeters) / cell);
        }

        // Space carving inside the envelope: a voxel is empty when any camera sees past it.
        double vz = cell * Math.Max(1, Math.Ceiling(estVoxels / (double)Math.Max(1, o.MaxCarveVoxels)));
        double occupied = 0;
        double floorCut = o.FloorCutMeters;
        for (int c = 0; c < mask.Length; c++)
        {
            if (!mask[c] || !known[c] || top[c] <= 0) continue;
            int cx = c % cols, cy = c / cols;
            double su = u0 + ((cx + 0.5) * cell), sv = v0 + ((cy + 0.5) * cell);
            float wx = (float)((su * U.X) + (sv * V.X));
            float wy = (float)((su * U.Y) + (sv * V.Y));

            double t = top[c];
            if (t <= floorCut)
            {
                occupied += t * area;
                continue;
            }

            bool lowestOccupied = false;
            bool first = true;
            for (double z0 = floorCut; z0 < t; z0 += vz)
            {
                double z1 = Math.Min(t, z0 + vz);
                var center = new Vector3(wx, wy, (float)(0.5 * (z0 + z1)));
                bool free = false;
                foreach (var view in views)
                {
                    if (SeesThroughVoxel(view, center, cell, z1 - z0)) { free = true; break; }
                }
                if (!free) occupied += (z1 - z0) * area;
                if (first) { lowestOccupied = !free; first = false; }
            }
            // The slab under the floor cut is never measured: it belongs to the object where the column above it does.
            if (lowestOccupied) occupied += floorCut * area;
        }

        return new VolumeResult(envelope, occupied, footprint, cell);
    }

    /// <summary>True when the camera sees clearly behind this voxel (nearest depth in a 3×3 window is past it).</summary>
    internal static bool SeesThroughVoxel(FusedDepthView view, Vector3 center, double cell, double height)
    {
        if (!view.Project(center, out float u, out float v, out float z)) return false;
        if (!view.IsInsideImage(u, v, 1)) return false;
        float halfDiag = 0.5f * MathF.Sqrt((float)((2 * cell * cell) + (height * height)));
        float tol = halfDiag + 0.008f + (0.012f * z);
        int cu = (int)(u + 0.5f), cv = (int)(v + 0.5f);
        float nearest = float.MaxValue;
        int valid = 0;
        for (int yy = cv - 1; yy <= cv + 1; yy++)
        {
            for (int xx = cu - 1; xx <= cu + 1; xx++)
            {
                if (xx < 0 || yy < 0 || xx >= view.Width || yy >= view.Height) continue;
                float d = view.DepthAt(xx, yy);
                if (d <= 0) continue;
                valid++;
                if (d < nearest) nearest = d;
            }
        }
        return valid >= 3 && nearest > z + tol;
    }

    // ==================================================================== helpers

    private static double Median(List<float> values)
    {
        if (values.Count == 0) return double.NaN;
        var arr = values.ToArray();
        Array.Sort(arr);
        return arr[arr.Length / 2];
    }

    private static FusedMeasurementOutcome Failed(FusedMeasurementRequest request, string serials, double validDepth, string why, LabeledPointCloud? display = null)
    {
        var quality = new MeasurementQualityReport(validDepth, 0, false, false, 0, 0, CalibrationStatus.WorldCalibrated, 0, false, [why]);
        var result = new MeasurementResult(
            Guid.NewGuid(), DateTimeOffset.UtcNow, request.ObjectCategory, request.Mode,
            0, 0, 0, serials, request.CalibrationProfileId, validDepth, false, why,
            Quality: quality);
        return new FusedMeasurementOutcome(result, [], [], null, Display: display);
    }
}
