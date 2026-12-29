using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using OpenCvSharp;
using OpenCvSharp.Aruco;

namespace DimensioningStudio.Tests;

/// <summary>
/// Deterministic ArUco test scenes: projects the supplied printed target (assets/aruco/aruco_target.png)
/// into a virtual 848x480 camera with a known camera-to-world pose, so detection + PnP + world-pose math
/// can be verified end-to-end against ground truth.
/// </summary>
internal static class ArucoTestScenes
{
    public const int Width = 848;
    public const int Height = 480;
    public static readonly ArucoBoardDefinition DefaultBoard = new();

    /// <summary>Board centre in the flipped board/world frame (origin = marker 0 top-left corner).</summary>
    public static Vector3 BoardCenterWorld
    {
        get
        {
            var b = DefaultBoard;
            return new Vector3((float)(b.BoardWidthMeters * 0.5), (float)(-b.BoardHeightMeters * 0.5), 0f);
        }
    }

    public static string TargetImagePath => TestScenes.FindRepositoryFile(Path.Combine("assets", "aruco", "aruco_target.png"));

    public static CameraIntrinsics Intrinsics(float fx = 430f, float fy = 430f) =>
        new(Width, Height, fx, fy, Width * 0.5f, Height * 0.5f, "None", []);

    /// <summary>
    /// Builds a row-vector camera-to-world transform for a camera at <paramref name="position"/> looking at
    /// <paramref name="lookAt"/> with optional roll about the optical axis. World: Z up, floor Z = 0.
    /// </summary>
    public static Matrix4x4 LookAtCamera(Vector3 position, Vector3 lookAt, double rollDeg = 0)
    {
        Vector3 z = Vector3.Normalize(lookAt - position);        // optical axis in world
        Vector3 x = Vector3.Normalize(Vector3.Cross(z, Vector3.UnitY));
        Vector3 y = Vector3.Cross(z, x);                         // camera down (image +Y)

        if (Math.Abs(rollDeg) > 1e-9)
        {
            double rho = rollDeg * Math.PI / 180.0;
            double c = Math.Cos(rho), s = Math.Sin(rho);
            Vector3 xr = (x * (float)c) + (y * (float)s);
            Vector3 yr = (-x * (float)s) + (y * (float)c);
            x = xr; y = yr;
        }

        // Column-vector T_W_C = [x y z | position]
        var t = new double[4, 4];
        t[0, 0] = x.X; t[1, 0] = x.Y; t[2, 0] = x.Z;
        t[0, 1] = y.X; t[1, 1] = y.Y; t[2, 1] = y.Z;
        t[0, 2] = z.X; t[1, 2] = z.Y; t[2, 2] = z.Z;
        t[0, 3] = position.X; t[1, 3] = position.Y; t[2, 3] = position.Z;
        t[3, 3] = 1;
        return ArucoPoseMath.ToRowVectorMatrix(t);
    }

    public static bool TryProject(Vector3 worldPoint, Matrix4x4 cameraToWorld, CameraIntrinsics intr, out Point2f pixel)
    {
        // p_cam = p_world * inv(M)  (row-vector convention)
        var worldToCam = ArucoPoseMath.ArrayToMatrix(ArucoPoseMath.MatrixToArray(cameraToWorld));
        InvertRigidInPlace(ref worldToCam);
        var pc = Vector3.Transform(worldPoint, worldToCam);
        if (pc.Z <= 1e-4f) { pixel = default; return false; }
        pixel = new Point2f(
            ((pc.X / pc.Z) * intr.Fx) + intr.Ppx,
            ((pc.Y / pc.Z) * intr.Fy) + intr.Ppy);
        return true;
    }

    private static void InvertRigidInPlace(ref Matrix4x4 m)
    {
        var t = ArucoPoseMath.ToColumnMatrix(m);
        var inv = ArucoPoseMath.InvertRigid(t);
        m = ArucoPoseMath.ToRowVectorMatrix(inv);
    }

    private static Point2f[] OuterBoardCornersInTargetImage(Mat graySource)
    {
        // Use OpenCV's detector directly (independent of the code under test) to locate markers 0, 2, 9, 11
        // and derive the four outer corners of the printed board in the source image.
        using var dict = CvAruco.GetPredefinedDictionary(PredefinedDictionaryName.Dict5X5_50);
        var p = new DetectorParameters { CornerRefinementMethod = CornerRefineMethod.Subpix, CornerRefinementWinSize = 5, CornerRefinementMaxIterations = 30 };
        CvAruco.DetectMarkers(graySource, dict, out Point2f[][] corners, out int[] ids, p, out _);

        Point2f CornerOf(int id, int cornerIndex)
        {
            for (int i = 0; i < ids.Length; i++)
                if (ids[i] == id) return corners[i][cornerIndex];
            throw new InvalidOperationException($"Marker {id} not found in the target image.");
        }

        return
        [
            CornerOf(0, 0),   // top-left
            CornerOf(2, 1),   // top-right
            CornerOf(11, 2),  // bottom-right
            CornerOf(9, 3)    // bottom-left
        ];
    }

    /// <summary>
    /// Renders the printed target as seen by a camera with the given ground-truth pose (grayscale 848x480).
    /// </summary>
    public static Mat RenderBoardMat(
        Matrix4x4 cameraToWorld,
        CameraIntrinsics? intrinsics = null,
        double background = 70,
        double noiseSigma = 0,
        int seed = 7)
    {
        intrinsics ??= Intrinsics();
        var board = DefaultBoard;
        using var src = Cv2.ImRead(TargetImagePath, ImreadModes.Grayscale);
        if (src.Empty()) throw new FileNotFoundException("ArUco target image not found.", TargetImagePath);

        var srcCorners = OuterBoardCornersInTargetImage(src);
        float boardW = (float)board.BoardWidthMeters;
        float boardH = (float)board.BoardHeightMeters;

        // World (flipped board) positions of the source quad corners: marker 0 TL, marker 2 TR,
        // marker 11 BR and marker 9 BL. The flip (X, -Y) makes the board occupy X in [0, boardW],
        // Y in [-boardH, 0].
        Vector3[] worldCorners =
        [
            new(0f, 0f, 0f),                                        // marker 0 TL
            new(boardW, 0f, 0f),                                    // marker 2 TR
            new(boardW, -boardH, 0f),                               // marker 11 BR
            new(0f, -boardH, 0f)                                    // marker 9 BL
        ];

        var dstCorners = new Point2f[4];
        for (int i = 0; i < 4; i++)
        {
            if (!TryProject(worldCorners[i], cameraToWorld, intrinsics, out dstCorners[i]))
                throw new InvalidOperationException("Board corner projects behind the camera.");
        }

        using var h = Cv2.GetPerspectiveTransform(srcCorners, dstCorners);
        var dst = new Mat(Height, Width, MatType.CV_8UC1, new Scalar(background));
        Cv2.WarpPerspective(src, dst, h, new Size(Width, Height), InterpolationFlags.Linear, BorderTypes.Constant, new Scalar(background));

        if (noiseSigma > 0)
        {
            using var noise = new Mat(dst.Size(), dst.Type());
            Cv2.Randn(noise, new Scalar(0), new Scalar(noiseSigma));
            using var noisy = new Mat();
            Cv2.Add(dst, noise, noisy);
            dst.Dispose();
            dst = noisy.Clone();
        }

        return dst;
    }

    /// <summary>Converts a grayscale image to a BGR24 CapturedFrameSet with zero depth (pose tests only need colour).</summary>
    public static CapturedFrameSet ToFrame(Mat gray, CameraIntrinsics? intrinsics = null, string serial = "TEST-ARUCO")
    {
        intrinsics ??= Intrinsics();
        int w = gray.Width, h = gray.Height;
        var grayBytes = new byte[w * h];
        System.Runtime.InteropServices.Marshal.Copy(gray.Data, grayBytes, 0, grayBytes.Length);
        var bgr = new byte[w * h * 3];
        for (int i = 0; i < grayBytes.Length; i++)
        {
            byte v = grayBytes[i];
            bgr[i * 3] = v;
            bgr[(i * 3) + 1] = v;
            bgr[(i * 3) + 2] = v;
        }

        return new CapturedFrameSet
        {
            SerialNumber = serial,
            SourceKind = CameraSourceKind.RealSenseHardware,
            FrameNumber = 1,
            TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = bgr,
            ColorWidth = w,
            ColorHeight = h,
            ColorStride = w * 3,
            ColorFormat = CameraPixelFormat.Bgr24,
            DepthData = new ushort[w * h],
            DepthWidth = w,
            DepthHeight = h,
            DepthScaleMeters = 0.0001f,
            IsDepthAlignedToColor = true,
            ColorIntrinsics = intrinsics,
            DepthIntrinsics = intrinsics,
            Quality = DepthQualityMetrics.Empty,
            MeasuredFps = 30
        };
    }

    public static CapturedFrameSet RenderBoardFrame(Matrix4x4 cameraToWorld, CameraIntrinsics? intrinsics = null, double noiseSigma = 0)
    {
        using var mat = RenderBoardMat(cameraToWorld, intrinsics, noiseSigma: noiseSigma);
        return ToFrame(mat, intrinsics);
    }

    /// <summary>Fills a rectangle of the grayscale frame with the background value (used to hide markers).</summary>
    public static void MaskRegion(Mat gray, Rect region, byte value = 70) =>
        Cv2.Rectangle(gray, region, new Scalar(value), -1);
}
