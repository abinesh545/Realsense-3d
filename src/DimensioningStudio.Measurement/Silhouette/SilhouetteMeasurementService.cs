using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement.DepthAnything;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Vision.Aruco;

namespace DimensioningStudio.Measurement.Silhouette;

/// <summary>Per-camera diagnostics of a silhouette measurement.</summary>
public sealed record SilhouetteCameraReport(
    string Label,
    string SerialNumber,
    int SilhouettePixels,
    double SilhouettePercentage,
    int RealSensePixelsKept,
    int HolesFilledByHull,
    bool UsedColor,
    bool TouchesImageBorder);

/// <summary>Result of the silhouette (visual hull + free-space carving) method.</summary>
public sealed record SilhouetteMeasurementOutcome(
    FusedMeasurementOutcome Measurement,
    IReadOnlyList<FusedDepthView> Views,
    IReadOnlyList<SilhouetteCameraReport> Cameras,
    double VoxelSizeMm,
    int HullVoxels,
    double HullVolumeLitres,
    BgraImage Overlay,
    BgraImage SilhouetteImage,
    IReadOnlyList<string> Warnings);

/// <summary>A carved occupancy grid in the ArUco world frame (metres, floor Z = 0).</summary>
public sealed class VoxelHull
{
    public VoxelHull(Vector3 origin, float voxel, int nx, int ny, int nz)
    {
        Origin = origin;
        Voxel = voxel;
        Nx = nx;
        Ny = ny;
        Nz = nz;
        Occupied = new bool[nx * ny * nz];
    }

    public Vector3 Origin { get; }
    public float Voxel { get; }
    public int Nx { get; }
    public int Ny { get; }
    public int Nz { get; }
    public bool[] Occupied { get; }
    public Vector3 Max => Origin + new Vector3(Nx, Ny, Nz) * Voxel;
    public int Index(int x, int y, int z) => (((z * Ny) + y) * Nx) + x;
    public Vector3 Center(int x, int y, int z) => Origin + new Vector3(x + 0.5f, y + 0.5f, z + 0.5f) * Voxel;
    public int Count => Occupied.Count(o => o);

    public bool IsOccupied(Vector3 p)
    {
        var q = (p - Origin) / Voxel;
        int x = (int)MathF.Floor(q.X), y = (int)MathF.Floor(q.Y), z = (int)MathF.Floor(q.Z);
        return x >= 0 && y >= 0 && z >= 0 && x < Nx && y < Ny && z < Nz && Occupied[Index(x, y, z)];
    }
}

/// <summary>
/// Silhouette method: measures from the OUTLINE of the object in every camera instead of from depth alone, so black,
/// shiny and very dark bags (where RealSense has no depth) still get their full extent.
/// <list type="number">
/// <item>Silhouettes: each camera's image is compared with its empty scene — RealSense depth where it exists now and in
/// the empty scene, the colour image everywhere else (exposure-compensated). Shadows, small colour changes and
/// specks are removed, holes inside the object are filled.</item>
/// <item>Visual hull: a voxel grid over the shared floor area keeps only voxels that project inside the silhouette of
/// every camera (the object must be fully visible in all cameras).</item>
/// <item>Free-space carving: voxels in front of a surface RealSense measured are empty space and are carved too —
/// this removes most of the over-estimate a hull of two oblique views has.</item>
/// <item>The hull is rendered back into every camera as a depth image (RealSense depth where it agrees with the hull,
/// hull depth in RealSense holes) and measured by the same engine as the other methods, so L × W × H, main body,
/// volumes, the overlay and the 3D view are consistent with RealSense, Depth Anything V3 and Fusion.</item>
/// </list>
/// </summary>
public static class SilhouetteMeasurementService
{
    public const string MethodName = "Silhouette (visual hull)";
    public const int MinCameras = 2;

    /// <summary>A colour-only blob smaller than this share of the image, not confirmed by depth, is not the object.</summary>
    public const double ColorOnlyBlobMaxFraction = 0.02;

    /// <summary>Any silhouette region smaller than this share of the image is a speck.</summary>
    public const double MinRegionFraction = 0.0008;

    /// <summary>Silhouettes are grown by this many pixels for carving (calibration error between cameras).</summary>
    public const int CarveDilationPx = 2;

    /// <summary>Hull grid budget (voxels) and voxel-size limits (metres).</summary>
    public const int MaxVoxels = 6_000_000;
    public const float MinVoxel = 0.003f, MaxVoxel = 0.012f;

    public static SilhouetteMeasurementOutcome Measure(
        IReadOnlyList<DualCameraCapture> captures,
        string objectCategory,
        MeasurementMode mode,
        AppSettings settings,
        Func<string, BackgroundModel?> backgroundFor,
        MeasurementRegion? region = null)
    {
        var usable = captures.Where(c => c.Frames.Count > 0 && DualCameraMeasurementService.HasWorldCalibration(c.Calibration)).ToList();
        if (usable.Count < MinCameras)
            throw new InvalidOperationException(
                $"The silhouette method needs at least {MinCameras} cameras with an ArUco world calibration (it intersects the outlines seen from different sides). Found {usable.Count}.");

        var rsViews = usable.Select(c => FusedDepthView.FromFrames(
            c.SerialNumber, c.Label, c.Frames,
            FloorCalibrator.ArrayToMatrix(c.Calibration.CameraToFloorTransform4x4), c.Calibration.WorldPose)).ToList();
        return MeasureViews(rsViews, usable[0].Calibration.Id, objectCategory, mode, DualCameraMeasurementService.OptionsFrom(settings), backgroundFor, region);
    }

    /// <summary>Silhouette measurement from prepared RealSense views (also used by the tests).</summary>
    public static SilhouetteMeasurementOutcome MeasureViews(
        IReadOnlyList<FusedDepthView> rsViews,
        Guid calibrationId,
        string objectCategory,
        MeasurementMode mode,
        FusedMeasurementOptions options,
        Func<string, BackgroundModel?> backgroundFor,
        MeasurementRegion? region = null)
    {
        var warnings = new List<string>();
        var silhouettes = new List<bool[]>();
        var reports = new List<(string Label, string Serial, int Pixels, bool Color, bool Border)>();
        foreach (var v in rsViews)
        {
            var model = backgroundFor(v.SerialNumber)
                ?? throw new InvalidOperationException($"No empty scene for {v.Label}. The silhouette method cuts the object out against the empty scene: clear the area and click Capture Empty Scene first.");
            if (model.Width != v.Width || model.Height != v.Height)
                throw new InvalidOperationException($"The empty scene of {v.Label} was captured at {model.Width}×{model.Height} but the camera now runs at {v.Width}×{v.Height}. Capture the empty scene again.");
            var sil = ExtractSilhouette(model, v.DepthMeters, v.ReferenceFrame, v.Width, v.Height, out bool usedColor);
            int px = sil.Count(s => s);
            if (px == 0)
                throw new InvalidOperationException($"{v.Label} sees nothing that differs from the empty scene. Place the object where every camera sees it, or capture the empty scene again.");
            bool border = TouchesBorder(sil, v.Width, v.Height);
            if (border) warnings.Add($"{v.Label}: the object touches the edge of the image — it must be fully visible in every camera for the silhouette method.");
            if (!usedColor) warnings.Add($"{v.Label}: the empty scene has no colour image, so only RealSense depth shapes the silhouette. Capture Empty Scene again for the full silhouette.");
            silhouettes.Add(sil);
            reports.Add((v.Label, v.SerialNumber, px, usedColor, border));
        }

        var hull = Carve(rsViews, silhouettes, region);
        KeepMainComponents(hull);
        int hullVoxels = hull.Count;
        if (hullVoxels == 0)
            throw new InvalidOperationException("The cameras' silhouettes do not overlap in 3D: check that every camera sees the object and that the cameras were calibrated together (Master Calibration).");

        // Render the hull into every camera and measure with the shared engine.
        var views = new List<FusedDepthView>();
        var cams = new List<SilhouetteCameraReport>();
        for (int i = 0; i < rsViews.Count; i++)
        {
            var v = rsViews[i];
            var (depth, kept, filled) = RenderView(v, silhouettes[i], hull);
            var background = new bool[v.Width * v.Height];
            for (int k = 0; k < background.Length; k++) background[k] = !silhouettes[i][k];
            views.Add(new FusedDepthView(v.SerialNumber, v.Label, v.Intrinsics, depth, v.CameraToWorld, v.WorldPose, v.ReferenceFrame, v.FramesUsed, v.UnstablePixels)
            {
                BackgroundMask = background
            });
            var r = reports[i];
            cams.Add(new SilhouetteCameraReport(r.Label, r.Serial, r.Pixels, r.Pixels * 100.0 / (v.Width * v.Height), kept, filled, r.Color, r.Border));
        }

        var outcome = FusedMeasurementEngine.Measure(new FusedMeasurementRequest(views, objectCategory, mode, calibrationId, null, options, region));
        var notes = new List<string>(warnings);
        if (outcome.Result.Quality is { } q)
            outcome = outcome with { Result = outcome.Result with { Quality = q with { Warnings = [.. notes, .. q.Warnings] } } };
        outcome = outcome with { Result = outcome.Result with { ValidationNotes = $"[{MethodName}] {outcome.Result.ValidationNotes}" } };

        var shown = outcome.AlignedViews ?? views;
        var overlay = DualCameraMeasurementService.RenderOverlay(shown, outcome);
        var silImage = DepthPreview.Compose(rsViews.Select((v, i) => RenderSilhouette(v, silhouettes[i], views[i].DepthMeters)).ToList());
        double hullLitres = hullVoxels * Math.Pow(hull.Voxel, 3) * 1000.0;
        return new SilhouetteMeasurementOutcome(outcome, shown, cams, hull.Voxel * 1000.0, hullVoxels, hullLitres, overlay, silImage, warnings);
    }

    // ================================================================ 1. silhouettes

    /// <summary>
    /// Object silhouette of one camera: true = the pixel shows something that is not in the empty scene.
    /// RealSense depth decides where it exists now and in the empty scene (shadows on the floor keep the floor's
    /// depth, so they are not the object); the colour decides everywhere else.
    /// </summary>
    public static bool[] ExtractSilhouette(BackgroundModel model, float[] rsDepth, CapturedFrameSet? frame, int w, int h, out bool usedColor)
    {
        int n = w * h;
        byte[]? now = model.HasColor && frame is not null && FrameColor.IsAligned(frame, w, h) ? FrameColor.ToRgb(frame) : null;
        usedColor = now is not null;
        var bg = model.MedianColorRgb;
        float gain = now is not null ? BackgroundSubtractor.ExposureGain(model, rsDepth, now, bg!) : 1f;
        int tol = BackgroundModel.ColorToleranceRgb;

        var fg = new bool[n];
        var confirmed = new bool[n];
        for (int i = 0; i < n; i++)
        {
            float rs = i < rsDepth.Length ? rsDepth[i] : 0f;
            if (rs > 0 && model.HasDepthAt(i))
            {
                fg[i] = !model.IsBackground(i, rs);
                confirmed[i] = fg[i];
            }
            else if (now is not null)
            {
                int p = i * 3;
                fg[i] = Math.Abs((now[p] * gain) - bg![p]) > tol
                        || Math.Abs((now[p + 1] * gain) - bg[p + 1]) > tol
                        || Math.Abs((now[p + 2] * gain) - bg[p + 2]) > tol;
            }
        }

        Open(fg, w, h);
        CleanRegions(fg, confirmed, w, h);
        FillHoles(fg, w, h);
        return fg;
    }

    /// <summary>3×3 opening (erode then dilate): removes one-pixel noise and thin colour fringes.</summary>
    private static void Open(bool[] fg, int w, int h)
    {
        var eroded = Morph(fg, w, h, erode: true, 1);
        var opened = Morph(eroded, w, h, erode: false, 1);
        Array.Copy(opened, fg, fg.Length);
    }

    internal static bool[] Morph(bool[] src, int w, int h, bool erode, int radius)
    {
        var dst = new bool[src.Length];
        for (int y = 0; y < h; y++)
        {
            for (int x = 0; x < w; x++)
            {
                bool v = erode;
                for (int yy = Math.Max(0, y - radius); yy <= Math.Min(h - 1, y + radius) && v == erode; yy++)
                    for (int xx = Math.Max(0, x - radius); xx <= Math.Min(w - 1, x + radius); xx++)
                    {
                        bool s = src[(yy * w) + xx];
                        if (erode && !s) { v = false; break; }
                        if (!erode && s) { v = true; break; }
                    }
                dst[(y * w) + x] = v;
            }
        }
        return dst;
    }

    /// <summary>Drops specks and colour-only blobs (shadows, reflections, lighting changes) not confirmed by depth.</summary>
    private static void CleanRegions(bool[] fg, bool[] confirmed, int w, int h)
    {
        int n = w * h;
        int minSize = Math.Max(20, (int)(n * MinRegionFraction));
        int colorOnlyMax = (int)(n * ColorOnlyBlobMaxFraction);
        var visited = new bool[n];
        var stack = new Stack<int>();
        var region = new List<int>();
        for (int s = 0; s < n; s++)
        {
            if (!fg[s] || visited[s]) continue;
            region.Clear();
            bool hasDepth = false;
            visited[s] = true;
            stack.Push(s);
            while (stack.Count > 0)
            {
                int i = stack.Pop();
                region.Add(i);
                hasDepth |= confirmed[i];
                int x = i % w, y = i / w;
                for (int yy = Math.Max(0, y - 1); yy <= Math.Min(h - 1, y + 1); yy++)
                    for (int xx = Math.Max(0, x - 1); xx <= Math.Min(w - 1, x + 1); xx++)
                    {
                        int j = (yy * w) + xx;
                        if (!fg[j] || visited[j]) continue;
                        visited[j] = true;
                        stack.Push(j);
                    }
            }
            if (region.Count < minSize || (!hasDepth && region.Count < colorOnlyMax))
                foreach (int i in region) fg[i] = false;
        }
    }

    /// <summary>Background pixels enclosed by the object (logos, reflections, straps matching the floor) become object.</summary>
    private static void FillHoles(bool[] fg, int w, int h)
    {
        var outside = new bool[w * h];
        var stack = new Stack<int>();
        void Seed(int i)
        {
            if (fg[i] || outside[i]) return;
            outside[i] = true;
            stack.Push(i);
        }
        for (int x = 0; x < w; x++) { Seed(x); Seed(((h - 1) * w) + x); }
        for (int y = 0; y < h; y++) { Seed(y * w); Seed((y * w) + w - 1); }
        while (stack.Count > 0)
        {
            int i = stack.Pop();
            int x = i % w, y = i / w;
            if (x > 0) Seed(i - 1);
            if (x < w - 1) Seed(i + 1);
            if (y > 0) Seed(i - w);
            if (y < h - 1) Seed(i + w);
        }
        for (int i = 0; i < fg.Length; i++) if (!fg[i] && !outside[i]) fg[i] = true;
    }

    private static bool TouchesBorder(bool[] sil, int w, int h)
    {
        int count = 0;
        for (int x = 0; x < w; x++) { if (sil[x]) count++; if (sil[((h - 1) * w) + x]) count++; }
        for (int y = 0; y < h; y++) { if (sil[y * w]) count++; if (sil[(y * w) + w - 1]) count++; }
        return count > 8;
    }

    // ================================================================ 2–3. visual hull + free-space carving

    /// <summary>
    /// Carves the voxel grid: a voxel stays only if, in EVERY camera, it projects inside the image and inside the
    /// (slightly grown) silhouette, and is not in front of the surface RealSense measured there (free space).
    /// </summary>
    public static VoxelHull Carve(IReadOnlyList<FusedDepthView> views, IReadOnlyList<bool[]> silhouettes, MeasurementRegion? region = null)
    {
        // Height range: floor to just below the lowest camera.
        float zMax = Math.Min(1.6f, views.Min(v => v.CameraPositionWorld.Z) - 0.08f);
        if (region is { Enabled: true } r) zMax = Math.Min(zMax, (float)r.ZMax);
        if (zMax <= 0.02f) throw new InvalidOperationException("The cameras are too low above the floor for the silhouette method.");

        // Floor area: intersection of every camera's silhouette cone between the floor and zMax.
        float minX = float.NegativeInfinity, minY = float.NegativeInfinity, maxX = float.PositiveInfinity, maxY = float.PositiveInfinity;
        for (int i = 0; i < views.Count; i++)
        {
            var v = views[i];
            var (a, b) = SilhouetteFootprint(v, silhouettes[i], zMax);
            minX = Math.Max(minX, a.X); minY = Math.Max(minY, a.Y);
            maxX = Math.Min(maxX, b.X); maxY = Math.Min(maxY, b.Y);
        }
        var crop = region is { Enabled: true } rg ? rg : null;
        if (crop is not null)
        {
            var corners = crop.Corners();
            minX = Math.Max(minX, corners.Min(c => c.X)); maxX = Math.Min(maxX, corners.Max(c => c.X));
            minY = Math.Max(minY, corners.Min(c => c.Y)); maxY = Math.Min(maxY, corners.Max(c => c.Y));
        }
        if (!(maxX > minX && maxY > minY))
            throw new InvalidOperationException("The cameras do not see the object in the same place: check that both cameras see it fully and that they were calibrated together.");

        float sx = maxX - minX, sy = maxY - minY;
        float voxel = Math.Clamp(MathF.Cbrt(sx * sy * zMax / MaxVoxels), MinVoxel, MaxVoxel);
        int nx = Math.Max(1, (int)MathF.Ceiling(sx / voxel));
        int ny = Math.Max(1, (int)MathF.Ceiling(sy / voxel));
        int nz = Math.Max(1, (int)MathF.Ceiling(zMax / voxel));
        var hull = new VoxelHull(new Vector3(minX, minY, 0f), voxel, nx, ny, nz);

        var grown = silhouettes.Select((s, i) => SilhouetteMeasurementService.Morph(s, views[i].Width, views[i].Height, erode: false, CarveDilationPx)).ToList();
        var nearDepth = views.Select(v => NearestSurface(v, FreeSpaceRadiusPx)).ToList();

        Parallel.For(0, nz, z =>
        {
            for (int y = 0; y < ny; y++)
            {
                for (int x = 0; x < nx; x++)
                {
                    var c = hull.Center(x, y, z);
                    if (crop is not null && !crop.Contains(c)) continue;
                    bool keep = true;
                    for (int vi = 0; vi < views.Count && keep; vi++)
                    {
                        var v = views[vi];
                        if (!v.Project(c, out float u, out float vv, out float zc) || !v.IsInsideImage(u, vv)) { keep = false; break; }
                        int p = ((int)MathF.Round(vv) * v.Width) + (int)MathF.Round(u);
                        if (!grown[vi][p]) { keep = false; break; }
                        float d = nearDepth[vi][p];
                        // Free space: the camera measured a surface behind this voxel.
                        if (d > 0 && zc < d - FreeSpaceTolerance(d, voxel)) keep = false;
                    }
                    if (keep) hull.Occupied[hull.Index(x, y, z)] = true;
                }
            }
        });
        return hull;
    }

    /// <summary>A voxel is free space only when it is clearly in front of the measured surface (D405 noise grows with z²).</summary>
    public static float FreeSpaceTolerance(float depth, float voxel) => MathF.Max(0.008f, 1.5f * voxel) + (0.012f * depth * depth);

    /// <summary>
    /// Neighbourhood radius (px) of the free-space test; see <see cref="NearestSurface"/>. 1 (3×3) is right: larger
    /// radii let the object's own depth shield the floor next to it, so the hull grows at the edges (tested).
    /// </summary>
    public const int FreeSpaceRadiusPx = 1;

    /// <summary>Radius (px) in which a depth-less object pixel looks for RealSense depth of the same object.</summary>
    public const int InpaintRadiusPx = 3;

    /// <summary>
    /// Per pixel, the NEAREST valid RealSense depth within <paramref name="radius"/> pixels (0 = none). Using the
    /// nearest surface keeps carving conservative — it never removes space behind the closest measured surface, so
    /// object edges are safe — while dark objects with patchy depth (seams, zips, texture) still get their empty
    /// space above and beside them carved between the depth samples. Separable min filter (rows, then columns).
    /// </summary>
    private static float[] NearestSurface(FusedDepthView v, int radius)
    {
        int w = v.Width, h = v.Height;
        var src = v.DepthMeters;
        var rows = new float[w * h];
        Parallel.For(0, h, y =>
        {
            for (int x = 0; x < w; x++)
            {
                float m = float.MaxValue;
                for (int xx = Math.Max(0, x - radius); xx <= Math.Min(w - 1, x + radius); xx++)
                {
                    float d = src[(y * w) + xx];
                    if (d > 0 && d < m) m = d;
                }
                rows[(y * w) + x] = m;
            }
        });
        var dst = new float[w * h];
        Parallel.For(0, w, x =>
        {
            for (int y = 0; y < h; y++)
            {
                float m = float.MaxValue;
                for (int yy = Math.Max(0, y - radius); yy <= Math.Min(h - 1, y + radius); yy++)
                {
                    float d = rows[(yy * w) + x];
                    if (d < m) m = d;
                }
                dst[(y * w) + x] = m == float.MaxValue ? 0 : m;
            }
        });
        return dst;
    }

    /// <summary>Floor-plane bounding rectangle of a camera's silhouette rays between z = 0 and z = zMax.</summary>
    private static (Vector2 Min, Vector2 Max) SilhouetteFootprint(FusedDepthView v, bool[] sil, float zMax)
    {
        var k = v.Intrinsics;
        var cam = v.CameraPositionWorld;
        float minX = float.MaxValue, minY = float.MaxValue, maxX = float.MinValue, maxY = float.MinValue;
        int step = Math.Max(1, Math.Min(v.Width, v.Height) / 240);
        for (int y = 0; y < v.Height; y += step)
        {
            for (int x = 0; x < v.Width; x += step)
            {
                if (!sil[(y * v.Width) + x]) continue;
                var dir = Vector3.TransformNormal(new Vector3((x - k.Ppx) / k.Fx, (y - k.Ppy) / k.Fy, 1f), v.CameraToWorld);
                foreach (float plane in new[] { 0f, zMax })
                {
                    if (MathF.Abs(dir.Z) < 1e-6f) continue;
                    float t = (plane - cam.Z) / dir.Z;
                    if (t <= 0) continue;
                    var p = cam + (dir * t);
                    minX = MathF.Min(minX, p.X); minY = MathF.Min(minY, p.Y);
                    maxX = MathF.Max(maxX, p.X); maxY = MathF.Max(maxY, p.Y);
                }
            }
        }
        if (minX == float.MaxValue) return (new Vector2(1, 1), new Vector2(-1, -1));
        return (new Vector2(minX - 0.01f, minY - 0.01f), new Vector2(maxX + 0.01f, maxY + 0.01f));
    }

    /// <summary>Keeps the hull's main 6-connected parts (≥ 15 % of the largest): drops floating carving leftovers.</summary>
    private static void KeepMainComponents(VoxelHull hull)
    {
        var label = new int[hull.Occupied.Length];
        var sizes = new List<int> { 0 };
        var stack = new Stack<int>();
        int plane = hull.Nx * hull.Ny;
        for (int s = 0; s < label.Length; s++)
        {
            if (!hull.Occupied[s] || label[s] != 0) continue;
            int id = sizes.Count, size = 0;
            label[s] = id;
            stack.Push(s);
            while (stack.Count > 0)
            {
                int i = stack.Pop();
                size++;
                int x = i % hull.Nx, y = i / hull.Nx % hull.Ny, z = i / plane;
                void Visit(int j)
                {
                    if (!hull.Occupied[j] || label[j] != 0) return;
                    label[j] = id;
                    stack.Push(j);
                }
                if (x > 0) Visit(i - 1);
                if (x < hull.Nx - 1) Visit(i + 1);
                if (y > 0) Visit(i - hull.Nx);
                if (y < hull.Ny - 1) Visit(i + hull.Nx);
                if (z > 0) Visit(i - plane);
                if (z < hull.Nz - 1) Visit(i + plane);
            }
            sizes.Add(size);
        }
        if (sizes.Count <= 1) return;
        int largest = sizes.Max();
        for (int i = 0; i < label.Length; i++)
            if (label[i] != 0 && sizes[label[i]] < 0.15 * largest) hull.Occupied[i] = false;
    }

    // ================================================================ 4. render hull into the cameras

    /// <summary>
    /// Depth image of a camera after the silhouette method: inside the silhouette the first hull voxel along each
    /// pixel ray (RealSense depth when it agrees with the hull — it is sharper); outside it the RealSense depth of the
    /// scene (kept for floor levelling, masked as background).
    /// </summary>
    public static (float[] Depth, int RealSenseKept, int HolesFilled) RenderView(FusedDepthView v, bool[] sil, VoxelHull hull)
    {
        int w = v.Width, h = v.Height;
        var k = v.Intrinsics;
        var cam = v.CameraPositionWorld;
        var lo = hull.Origin;
        var hi = hull.Max;
        var depth = new float[w * h];
        int kept = 0, filled = 0;
        var keptLock = new object();
        Parallel.For(0, h, y =>
        {
            int localKept = 0, localFilled = 0;
            for (int x = 0; x < w; x++)
            {
                int i = (y * w) + x;
                float rs = v.DepthMeters[i];
                if (!sil[i])
                {
                    depth[i] = rs;
                    continue;
                }
                // Ray in world coordinates; parameter t = camera-space depth (direction has camera z = 1).
                var dir = Vector3.TransformNormal(new Vector3((x - k.Ppx) / k.Fx, (y - k.Ppy) / k.Fy, 1f), v.CameraToWorld);
                if (!RayBox(cam, dir, lo, hi, out float t0, out float t1)) continue;
                float step = 0.5f * hull.Voxel / dir.Length();
                float hit = 0;
                for (float t = Math.Max(t0, 0.05f); t <= t1; t += step)
                {
                    if (hull.IsOccupied(cam + (dir * t)))
                    {
                        hit = t;
                        break;
                    }
                }
                if (hit <= 0) continue;
                float agree = Math.Max(2f * hull.Voxel, 0.01f);
                if (rs > 0 && Math.Abs(rs - hit) <= agree + FreeSpaceTolerance(rs, hull.Voxel))
                {
                    depth[i] = rs;
                    localKept++;
                    continue;
                }
                if (rs <= 0)
                {
                    // RealSense hole on the object (dark / shiny patch). The true surface is at or behind the hull's
                    // front (the hull contains the object): when nearby pixels of the same object have RealSense
                    // depth consistent with that, use their median — sharper than the hull, which is too fat where
                    // no camera carved it. Fully black objects (no neighbours) keep the hull surface.
                    float near = NeighbourObjectDepth(v, sil, x, y, InpaintRadiusPx);
                    depth[i] = near > 0 && near >= hit - agree ? near : hit;
                    localFilled++;
                }
                else
                {
                    depth[i] = hit;
                }
            }
            lock (keptLock)
            {
                kept += localKept;
                filled += localFilled;
            }
        });
        return (depth, kept, filled);
    }

    /// <summary>Median RealSense depth of silhouette pixels within the radius (0 when fewer than 3 samples).</summary>
    private static float NeighbourObjectDepth(FusedDepthView v, bool[] sil, int x, int y, int radius)
    {
        Span<float> samples = stackalloc float[(2 * radius + 1) * (2 * radius + 1)];
        int n = 0;
        for (int yy = Math.Max(0, y - radius); yy <= Math.Min(v.Height - 1, y + radius); yy++)
            for (int xx = Math.Max(0, x - radius); xx <= Math.Min(v.Width - 1, x + radius); xx++)
            {
                int j = (yy * v.Width) + xx;
                float d = v.DepthMeters[j];
                if (d > 0 && sil[j]) samples[n++] = d;
            }
        if (n < 3) return 0;
        var s = samples[..n];
        s.Sort();
        return s[n / 2];
    }

    private static bool RayBox(Vector3 o, Vector3 d, Vector3 lo, Vector3 hi, out float t0, out float t1)
    {
        t0 = 0f;
        t1 = float.MaxValue;
        for (int a = 0; a < 3; a++)
        {
            float oa = a == 0 ? o.X : a == 1 ? o.Y : o.Z;
            float da = a == 0 ? d.X : a == 1 ? d.Y : d.Z;
            float la = a == 0 ? lo.X : a == 1 ? lo.Y : lo.Z;
            float ha = a == 0 ? hi.X : a == 1 ? hi.Y : hi.Z;
            if (MathF.Abs(da) < 1e-9f)
            {
                if (oa < la || oa > ha) return false;
                continue;
            }
            float ta = (la - oa) / da, tb = (ha - oa) / da;
            if (ta > tb) (ta, tb) = (tb, ta);
            t0 = MathF.Max(t0, ta);
            t1 = MathF.Min(t1, tb);
            if (t0 > t1) return false;
        }
        return true;
    }

    /// <summary>Camera image with the silhouette tinted cyan and hull-filled RealSense holes tinted green; the rest dimmed.</summary>
    private static BgraImage RenderSilhouette(FusedDepthView v, bool[] sil, float[] silDepth)
    {
        int w = v.Width, h = v.Height;
        var px = new byte[w * h * 4];
        var f = v.ReferenceFrame;
        byte[]? rgb = f is not null && FrameColor.IsAligned(f, w, h) ? FrameColor.ToRgb(f) : null;
        for (int i = 0; i < w * h; i++)
        {
            byte r = 90, g = 90, b = 90;
            if (rgb is not null) { r = rgb[i * 3]; g = rgb[(i * 3) + 1]; b = rgb[(i * 3) + 2]; }
            int o = i * 4;
            if (!sil[i])
            {
                px[o] = (byte)(b * 0.3); px[o + 1] = (byte)(g * 0.3); px[o + 2] = (byte)(r * 0.3);
            }
            else if (v.DepthMeters[i] <= 0 && silDepth[i] > 0)
            {
                px[o] = (byte)((b * 0.45) + (0x22 * 0.55)); px[o + 1] = (byte)((g * 0.45) + (0xC5 * 0.55)); px[o + 2] = (byte)((r * 0.45) + (0x5E * 0.55));
            }
            else
            {
                px[o] = (byte)((b * 0.5) + (0xD1 * 0.5)); px[o + 1] = (byte)((g * 0.5) + (0xC2 * 0.5)); px[o + 2] = (byte)(r * 0.5);
            }
            px[o + 3] = 255;
        }
        return new BgraImage(px, w, h);
    }
}
