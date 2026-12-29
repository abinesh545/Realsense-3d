using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Measurement;

namespace DimensioningStudio.Tests;

/// <summary>
/// Deterministic synthetic RGB-D scenes (floor + objects) shared by the Phase 5–7 tests.
/// </summary>
internal static class TestScenes
{
    public const int ImageWidth = 848;
    public const int ImageHeight = 480;
    public const float Fx = 440f;
    public const float Fy = 440f;
    public const float DefaultCameraHeight = 1.10f;
    public const float DefaultTiltFromVerticalDeg = 12f;
    public const float SceneFocal = 360f;

    public static Matrix4x4 FloorToCamera(float cameraHeightMeters = DefaultCameraHeight, float tiltFromVerticalDeg = DefaultTiltFromVerticalDeg)
    {
        float rad = (180f - tiltFromVerticalDeg) * MathF.PI / 180f;
        return Matrix4x4.CreateRotationX(rad) * Matrix4x4.CreateTranslation(0, 0, cameraHeightMeters);
    }

    public static CameraIntrinsics Intrinsics(int width = ImageWidth, int height = ImageHeight, float? fx = null, float? fy = null)
        => new(width, height, fx ?? Fx, fy ?? Fy, width * 0.5f, height * 0.5f, "None", []);

    /// <summary>Intrinsics used by the irregular-object scenes (slightly wider FOV so full carry-on luggage fits the frame).</summary>
    public static CameraIntrinsics SceneIntrinsics => Intrinsics(ImageWidth, ImageHeight, SceneFocal, SceneFocal);

    public static PointCloudData MakeCloud(IEnumerable<Vector3> points, string serial = "TEST-CAM", int sampledPixelCount = -1)
    {
        var arr = points.ToArray();
        return new PointCloudData
        {
            Points = arr,
            ColorsRgb = new byte[arr.Length * 3],
            SourceWidth = ImageWidth,
            SourceHeight = ImageHeight,
            SampledPixelCount = sampledPixelCount < 0 ? arr.Length : sampledPixelCount,
            FilteredOutCount = 0,
            PixelStride = 1,
            MinBoundsMeters = Vector3.Zero,
            MaxBoundsMeters = Vector3.Zero,
            MeanDepthMeters = 0.5f,
            GenerationMilliseconds = 0,
            TimestampUtc = DateTimeOffset.UtcNow,
            CameraSerialNumber = serial,
            IsSimulated = true
        };
    }

    public static void AddFloorGrid(List<Vector3> points, float xMin, float xMax, float yMin, float yMax, float step)
    {
        for (float x = xMin; x <= xMax + 1e-5f; x += step)
        {
            for (float y = yMin; y <= yMax + 1e-5f; y += step)
            {
                points.Add(new Vector3(x, y, 0f));
            }
        }
    }

    /// <summary>
    /// Adds a sampled rectangular box surface (top / sides / optional bottom) in floor coordinates.
    /// </summary>
    public static void AddBoxSurface(
        List<Vector3> points,
        Vector3 center,
        Vector3 size,
        float spacing,
        bool includeTop = true,
        bool includeSides = true,
        bool includeBottom = false,
        Matrix4x4? yawRotation = null)
    {
        float hx = size.X * 0.5f, hy = size.Y * 0.5f, hz = size.Z * 0.5f;
        int nx = Math.Max(2, (int)MathF.Round(size.X / spacing));
        int ny = Math.Max(2, (int)MathF.Round(size.Y / spacing));
        int nz = Math.Max(2, (int)MathF.Round(size.Z / spacing));

        void Add(float lx, float ly, float lz)
        {
            var p = new Vector3(lx, ly, lz);
            if (yawRotation is { } rot) p = Vector3.Transform(p, rot);
            points.Add(p + center);
        }

        if (includeTop)
            for (int ix = 0; ix <= nx; ix++)
                for (int iy = 0; iy <= ny; iy++)
                    Add(-hx + (size.X * ix / nx), -hy + (size.Y * iy / ny), hz);

        if (includeBottom)
            for (int ix = 0; ix <= nx; ix++)
                for (int iy = 0; iy <= ny; iy++)
                    Add(-hx + (size.X * ix / nx), -hy + (size.Y * iy / ny), -hz);

        if (includeSides)
        {
            for (int ix = 0; ix <= nx; ix++)
            {
                float x = -hx + (size.X * ix / nx);
                for (int iz = 0; iz <= nz; iz++)
                {
                    float z = -hz + (size.Z * iz / nz);
                    Add(x, -hy, z);
                    Add(x, hy, z);
                }
            }
            for (int iy = 0; iy <= ny; iy++)
            {
                float y = -hy + (size.Y * iy / ny);
                for (int iz = 0; iz <= nz; iz++)
                {
                    float z = -hz + (size.Z * iz / nz);
                    Add(-hx, y, z);
                    Add(hx, y, z);
                }
            }
        }
    }

    public static CalibrationProfile BuildCalibration(PointCloudData cloud, string serial = "TEST-CAM", double minInlierRatio = 0.08)
    {
        var calibrator = new FloorCalibrator();
        // The synthetic scenes are object-heavy (floor is a minority of points), so use more RANSAC
        // iterations than the app default (where calibration is captured on an empty floor).
        var plane = calibrator.EstimateFloorPlane(cloud, new RansacPlaneOptions(MaxIterations: 2500, MinInlierRatio: minInlierRatio));
        var camToFloor = calibrator.BuildCameraToFloorTransform(plane);
        return new CalibrationProfile(
            Id: Guid.NewGuid(),
            Name: "SyntheticCal",
            CameraSerialNumber: serial,
            CreatedUtc: DateTimeOffset.UtcNow,
            Status: CalibrationStatus.Validated,
            FloorPlane: plane,
            CameraToFloorTransform4x4: FloorCalibrator.MatrixToArray(camToFloor),
            MountingNotes: null);
    }

    /// <summary>
    /// Deterministic Fisher–Yates shuffle: real depth clouds are not grouped by surface, and grouped
    /// ordering can alias with RANSAC's uniform subsampling in synthetic tests.
    /// </summary>
    public static void DeterministicShuffle<T>(IList<T> list, int seed = 12345)
    {
        var rng = new Random(seed);
        for (int i = list.Count - 1; i > 0; i--)
        {
            int j = rng.Next(i + 1);
            (list[i], list[j]) = (list[j], list[i]);
        }
    }

    private static PointCloudData TransformSceneToCamera(List<Vector3> floorPoints, Matrix4x4 floorToCam, string serial)
    {
        DeterministicShuffle(floorPoints);
        var camPts = new List<Vector3>(floorPoints.Count);
        foreach (var p in floorPoints) camPts.Add(Vector3.Transform(p, floorToCam));
        return MakeCloud(camPts, serial);
    }

    // ------------------------------------------------------------------ suitcase scene

    public const float SuitcaseShellL = 0.36f;
    public const float SuitcaseShellW = 0.22f;
    public const float SuitcaseShellH = 0.42f;
    public const float SuitcaseWheelHeight = 0.04f;
    public const float SuitcaseTotalHeight = 0.60f;   // wheels 0.04 + shell 0.42 + telescopic handle 0.14
    public const float SuitcaseExternalLength = 0.382f; // shell 0.36 + side carry handle 0.022 on +X

    /// <summary>
    /// Standing carry-on suitcase: shell 360×220×420 mm raised 40 mm on four wheels, a telescopic
    /// handle up to 600 mm and a 22 mm thick side carry handle protruding on +X.
    /// </summary>
    public static (PointCloudData Cloud, CalibrationProfile Calibration, List<Vector3> ObjectFloorPoints) BuildSuitcaseScene(
        float yawDeg = 0f,
        float cameraHeight = DefaultCameraHeight,
        bool includeSideHandle = true,
        bool includeWheels = true,
        bool includeTelescopicHandle = true)
    {
        var floorToCam = FloorToCamera(cameraHeight);
        var yaw = Matrix4x4.CreateRotationZ(yawDeg * MathF.PI / 180f);

        var floorPts = new List<Vector3>();
        AddFloorGrid(floorPts, -0.6f, 0.6f, -0.35f, 0.35f, 0.02f);

        var obj = new List<Vector3>();
        Vector3 P(float x, float y, float z) => Vector3.Transform(new Vector3(x, y, z), yaw);
        float shellBase = includeWheels ? SuitcaseWheelHeight : 0f;
        float shellCenterZ = shellBase + (SuitcaseShellH * 0.5f);
        AddBoxSurface(obj, P(0, 0, shellCenterZ), new Vector3(SuitcaseShellL, SuitcaseShellW, SuitcaseShellH), 0.01f, yawRotation: yaw);

        if (includeWheels)
        {
            foreach (float sx in new[] { -0.14f, 0.14f })
            {
                foreach (float sy in new[] { -0.07f, 0.07f })
                {
                    AddBoxSurface(obj, P(sx, sy, 0.02f), new Vector3(0.05f, 0.03f, 0.04f), 0.008f, yawRotation: yaw);
                }
            }
        }

        float shellTop = shellBase + SuitcaseShellH;
        if (includeTelescopicHandle)
        {
            // Two posts + grip bar rising 0.14 m above the shell (total height 0.60 m).
            foreach (float sx in new[] { -0.06f, 0.06f })
            {
                AddBoxSurface(obj, P(sx, -0.08f, shellTop + 0.0575f), new Vector3(0.016f, 0.016f, 0.115f), 0.008f, yawRotation: yaw);
            }
            AddBoxSurface(obj, P(0f, -0.08f, shellTop + 0.1275f), new Vector3(0.16f, 0.03f, 0.025f), 0.008f, yawRotation: yaw);

            // Top carry handle (small footprint on top of the shell).
            AddBoxSurface(obj, P(0f, 0.03f, shellTop + 0.015f), new Vector3(0.12f, 0.02f, 0.03f), 0.01f, yawRotation: yaw);
        }

        if (includeSideHandle)
        {
            // Side carry handle protruding 22 mm on +X between z = 0.2525 and 0.2875.
            AddBoxSurface(obj, P((SuitcaseShellL * 0.5f) + 0.011f, 0f, shellBase + 0.23f), new Vector3(0.022f, 0.10f, 0.035f), 0.01f, yawRotation: yaw);
        }

        var allFloor = new List<Vector3>(floorPts.Count + obj.Count);
        allFloor.AddRange(floorPts);
        allFloor.AddRange(obj);

        var cloud = TransformSceneToCamera(allFloor, floorToCam, "TEST-SUITCASE");
        var calibration = BuildCalibration(cloud, "TEST-SUITCASE");
        return (cloud, calibration, obj);
    }

    // ------------------------------------------------------------------ duffel bag scene

    public const float DuffelBodyL = 0.52f;
    public const float DuffelBodyW = 0.30f;
    public const float DuffelBodyH = 0.28f;
    public const float DuffelTotalLength = 0.60f;   // shoulder strap extends 40 mm past each end
    public const float DuffelTotalWidth = 0.335f;   // strap protrudes 35 mm on +Y
    public const float DuffelTotalHeight = 0.37f;   // top handles rise 90 mm above the body

    /// <summary>
    /// Soft duffel bag lying on the floor: 520×300×280 mm body, two thin top handles rising to 370 mm,
    /// and a thin shoulder strap (35 mm wide) lying on the floor and extending to 600 mm overall length.
    /// </summary>
    public static (PointCloudData Cloud, CalibrationProfile Calibration, List<Vector3> ObjectFloorPoints) BuildDuffelScene(
        float yawDeg = 0f,
        float cameraHeight = DefaultCameraHeight,
        bool includeStraps = true)
    {
        var floorToCam = FloorToCamera(cameraHeight);
        var yaw = Matrix4x4.CreateRotationZ(yawDeg * MathF.PI / 180f);

        var floorPts = new List<Vector3>();
        AddFloorGrid(floorPts, -0.6f, 0.6f, -0.35f, 0.35f, 0.02f);

        var obj = new List<Vector3>();
        Vector3 P(float x, float y, float z) => Vector3.Transform(new Vector3(x, y, z), yaw);
        AddBoxSurface(obj, P(0, 0, DuffelBodyH * 0.5f), new Vector3(DuffelBodyL, DuffelBodyW, DuffelBodyH), 0.01f, yawRotation: yaw);

        if (includeStraps)
        {
            // Two thin top carry handles.
            foreach (float sy in new[] { -0.0625f, 0.0625f })
            {
                AddBoxSurface(obj, P(0f, sy, DuffelBodyH + 0.045f), new Vector3(0.16f, 0.015f, 0.09f), 0.01f, yawRotation: yaw);
            }

            // Thin shoulder strap lying on the floor, protruding on +Y and extending 40 mm past both ends.
            AddBoxSurface(obj, P(0f, (DuffelBodyW * 0.5f) + 0.0175f, 0.01f), new Vector3(DuffelTotalLength, 0.035f, 0.02f), 0.01f, yawRotation: yaw);
        }

        var allFloor = new List<Vector3>(floorPts.Count + obj.Count);
        allFloor.AddRange(floorPts);
        allFloor.AddRange(obj);

        var cloud = TransformSceneToCamera(allFloor, floorToCam, "TEST-DUFFEL");
        var calibration = BuildCalibration(cloud, "TEST-DUFFEL");
        return (cloud, calibration, obj);
    }

    // ------------------------------------------------------------------ soft bag scene

    public const float SoftBagBodyL = 0.52f;
    public const float SoftBagBodyW = 0.30f;
    public const float SoftBagBodyH = 0.28f;
    public const float SoftBagArchMeters = 0.030f;
    public const float SoftBagTotalHeight = 0.37f;   // top handles rise ~90 mm above the shell

    /// <summary>
    /// Soft bag lying on the floor: 520×300×280 mm body with a gently arched top (30 mm lower at the
    /// long edges, so there is no dominant flat top face) and two thin 15 mm top carry handles rising
    /// to 370 mm. The handles are narrower than the soft fit's 36 mm height-opening kernel.
    /// </summary>
    public static (PointCloudData Cloud, CalibrationProfile Calibration, List<Vector3> ObjectFloorPoints) BuildSoftBagScene(
        float yawDeg = 0f,
        float cameraHeight = DefaultCameraHeight,
        bool includeHandles = true)
    {
        var floorToCam = FloorToCamera(cameraHeight);
        var yaw = Matrix4x4.CreateRotationZ(yawDeg * MathF.PI / 180f);

        var floorPts = new List<Vector3>();
        AddFloorGrid(floorPts, -0.6f, 0.6f, -0.35f, 0.35f, 0.02f);

        float hl = SoftBagBodyL * 0.5f, hw = SoftBagBodyW * 0.5f;
        float TopZ(float y) => SoftBagBodyH - (SoftBagArchMeters * (2f * y / SoftBagBodyW) * (2f * y / SoftBagBodyW));
        Vector3 P(float x, float y, float z) => Vector3.Transform(new Vector3(x, y, z), yaw);

        var obj = new List<Vector3>();
        const float spacing = 0.01f;

        // Arched top surface.
        for (float x = -hl; x <= hl + 1e-5f; x += spacing)
        {
            for (float y = -hw; y <= hw + 1e-5f; y += spacing)
            {
                obj.Add(P(x, y, TopZ(y)));
            }
        }

        // Long side walls (y = ±hw) and short end walls (x = ±hl).
        for (float x = -hl; x <= hl + 1e-5f; x += spacing)
        {
            float top = TopZ(hw);
            for (float z = 0.01f; z <= top + 1e-5f; z += spacing)
            {
                obj.Add(P(x, -hw, z));
                obj.Add(P(x, hw, z));
            }
        }
        for (float y = -hw; y <= hw + 1e-5f; y += spacing)
        {
            float top = TopZ(y);
            for (float z = 0.01f; z <= top + 1e-5f; z += spacing)
            {
                obj.Add(P(-hl, y, z));
                obj.Add(P(hl, y, z));
            }
        }

        if (includeHandles)
        {
            // Two thin top carry handles (15 mm wide in Y).
            foreach (float sy in new[] { -0.0625f, 0.0625f })
            {
                AddBoxSurface(obj, P(0f, sy, TopZ(sy) + 0.045f), new Vector3(0.16f, 0.015f, 0.09f), 0.01f, yawRotation: yaw);
            }
        }

        var allFloor = new List<Vector3>(floorPts.Count + obj.Count);
        allFloor.AddRange(floorPts);
        allFloor.AddRange(obj);

        var cloud = TransformSceneToCamera(allFloor, floorToCam, "TEST-SOFTBAG");
        var calibration = BuildCalibration(cloud, "TEST-SOFTBAG");
        return (cloud, calibration, obj);
    }

    // ------------------------------------------------------------------ rectangular box scene

    public static (PointCloudData Cloud, CalibrationProfile Calibration) BuildBoxScene(
        float boxL, float boxW, float boxH, float yawDeg = 0f, float cameraHeight = 0.45f)
    {
        float rad = (180f - 12f) * MathF.PI / 180f;
        var floorToCam = Matrix4x4.CreateRotationX(rad) * Matrix4x4.CreateTranslation(0, 0, cameraHeight);
        var yaw = Matrix4x4.CreateRotationZ(yawDeg * MathF.PI / 180f);

        var pts = new List<Vector3>();
        for (int ix = -15; ix <= 15; ix++)
        {
            for (int iy = -15; iy <= 15; iy++)
            {
                pts.Add(Vector3.Transform(new Vector3(ix * 0.025f, iy * 0.025f, 0f), floorToCam));
            }
        }

        for (int ix = 0; ix <= 20; ix++)
        {
            for (int iy = 0; iy <= 14; iy++)
            {
                float lx = ((ix / 20f) - 0.5f) * boxL;
                float ly = ((iy / 14f) - 0.5f) * boxW;
                var fp = Vector3.Transform(new Vector3(lx, ly, boxH), yaw);
                pts.Add(Vector3.Transform(fp, floorToCam));
            }
        }

        DeterministicShuffle(pts, 777);
        var cloud = MakeCloud(pts, "TEST-BOX");
        var calibration = BuildCalibration(cloud, "TEST-BOX", minInlierRatio: 0.40);
        return (cloud, calibration);
    }

    // ------------------------------------------------------------------ camera projection helpers

    public static bool TryProject(Vector3 cameraPoint, CameraIntrinsics intrinsics, out float u, out float v)
    {
        if (cameraPoint.Z <= 1e-4f) { u = v = 0; return false; }
        u = ((cameraPoint.X / cameraPoint.Z) * intrinsics.Fx) + intrinsics.Ppx;
        v = ((cameraPoint.Y / cameraPoint.Z) * intrinsics.Fy) + intrinsics.Ppy;
        return true;
    }

    /// <summary>Projects world/floor-frame points to an image pixel rectangle using the generator's floor-to-camera transform.</summary>
    public static ImageRegion ProjectFloorPointsToRegion(IEnumerable<Vector3> floorPoints, Matrix4x4 floorToCamera, CameraIntrinsics intrinsics, int pad = 2)
    {
        int minU = int.MaxValue, minV = int.MaxValue, maxU = int.MinValue, maxV = int.MinValue;
        foreach (var fp in floorPoints)
        {
            var cam = Vector3.Transform(fp, floorToCamera);
            if (!TryProject(cam, intrinsics, out float u, out float v)) continue;
            minU = Math.Min(minU, (int)MathF.Floor(u));
            maxU = Math.Max(maxU, (int)MathF.Ceiling(u));
            minV = Math.Min(minV, (int)MathF.Floor(v));
            maxV = Math.Max(maxV, (int)MathF.Ceiling(v));
        }

        return new ImageRegion(
            Math.Max(0, minU - pad),
            Math.Max(0, minV - pad),
            Math.Max(1, maxU - minU + (2 * pad)),
            Math.Max(1, maxV - minV + (2 * pad)));
    }

    /// <summary>
    /// Renders a synthetic depth frame (z-buffer) and a painted BGR24 color image from a camera-space point cloud.
    /// </summary>
    public static (ushort[] Depth, float Scale, byte[] ColorBgr, CameraIntrinsics Intrinsics) RenderFrame(
        PointCloudData cloud,
        Matrix4x4 cameraToFloor,
        int width = 160,
        int height = 120,
        float scaleMeters = 0.0001f,
        int splatRadius = 0)
    {
        var intrinsics = Intrinsics(width, height, 110f * width / 160f, 110f * height / 120f);
        var zBuffer = new float[width * height];
        Array.Fill(zBuffer, float.MaxValue);

        foreach (var p in cloud.Points)
        {
            if (!TryProject(p, intrinsics, out float u, out float v)) continue;
            int cx = (int)MathF.Round(u);
            int cy = (int)MathF.Round(v);
            for (int dy = -splatRadius; dy <= splatRadius; dy++)
            {
                int py = cy + dy;
                if (py < 0 || py >= height) continue;
                for (int dx = -splatRadius; dx <= splatRadius; dx++)
                {
                    int px = cx + dx;
                    if (px < 0 || px >= width) continue;
                    int idx = (py * width) + px;
                    if (p.Z < zBuffer[idx]) zBuffer[idx] = p.Z;
                }
            }
        }

        var depth = new ushort[width * height];
        var color = new byte[width * height * 3];
        for (int i = 0; i < depth.Length; i++)
        {
            // Background: dark concrete-like gray.
            color[(i * 3) + 0] = 52;
            color[(i * 3) + 1] = 56;
            color[(i * 3) + 2] = 62;

            if (zBuffer[i] >= float.MaxValue) continue;
            depth[i] = (ushort)Math.Clamp((int)MathF.Round(zBuffer[i] / scaleMeters), 1, 65535);
        }

        // Paint pixels whose deprojected point is above the floor as a contrasting warm object color.
        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
                int idx = (y * width) + x;
                if (depth[idx] == 0) continue;
                float z = depth[idx] * scaleMeters;
                var pCam = new Vector3((x - intrinsics.Ppx) / intrinsics.Fx * z, (y - intrinsics.Ppy) / intrinsics.Fy * z, z);
                var pFloor = Vector3.Transform(pCam, cameraToFloor);
                if (pFloor.Z > 0.02f)
                {
                    color[(idx * 3) + 0] = 40;   // B
                    color[(idx * 3) + 1] = 120;  // G
                    color[(idx * 3) + 2] = 205;  // R  (warm orange suitcase)
                }
            }
        }

        return (depth, scaleMeters, color, intrinsics);
    }

    public static SegmentationRequest BuildSegmentationRequest(
        PointCloudData cloud,
        Matrix4x4 cameraToFloor,
        OperatorBoundaryCorrection? correction = null,
        int width = 160,
        int height = 120,
        int splatRadius = 0)
    {
        var (depth, scale, color, intrinsics) = RenderFrame(cloud, cameraToFloor, width, height, splatRadius: splatRadius);
        return new SegmentationRequest(
            ColorBgr24: color,
            ColorWidth: width,
            ColorHeight: height,
            ColorStride: width * 3,
            DepthData: depth,
            DepthWidth: width,
            DepthHeight: height,
            DepthScaleMeters: scale,
            Intrinsics: intrinsics,
            CameraToFloor: cameraToFloor,
            Correction: correction);
    }

    public static string FindRepositoryFile(string relativePath)
    {
        var dir = new DirectoryInfo(AppContext.BaseDirectory);
        while (dir is not null)
        {
            string candidate = Path.Combine(dir.FullName, relativePath);
            if (File.Exists(candidate)) return candidate;
            if (File.Exists(Path.Combine(dir.FullName, "DimensioningStudio.sln")))
            {
                string slnCandidate = Path.Combine(dir.FullName, relativePath);
                if (File.Exists(slnCandidate)) return slnCandidate;
            }
            dir = dir.Parent;
        }
        return Path.Combine(AppContext.BaseDirectory, relativePath);
    }
}
