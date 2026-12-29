using System.Numerics;

namespace DimensioningStudio.Core.Calibration;

/// <summary>
/// Supported ArUco predefined dictionaries (mirrors the OpenCV names used by the robotics script).
/// </summary>
public enum ArucoDictionaryKind
{
    Dict5X5_50,
    Dict5X5_100,
    Dict5X5_250,
    Dict4X4_50,
    Dict4X4_100,
    Dict6X6_50,
    Dict6X6_100
}

/// <summary>
/// Physical definition of the printed ArUco GridBoard placed on the floor.
/// Defaults match the supplied target: 3 columns x 4 rows of 55 mm DICT_5X5_50 markers with 5.5 mm gaps
/// (board outer size 176.0 x 236.5 mm, IDs 0..11 row-major).
/// Marker IDs run row-major from <see cref="FirstMarkerId"/> (top-left) to FirstMarkerId + TotalMarkers - 1.
/// A single marker is simply a 1 x 1 board.
/// </summary>
public sealed record ArucoBoardDefinition(
    ArucoDictionaryKind Dictionary = ArucoDictionaryKind.Dict5X5_50,
    int MarkersX = 3,
    int MarkersY = 4,
    double MarkerSizeMeters = 0.055,
    double MarkerGapMeters = 0.0055,
    int MinMarkers = 4,
    int FirstMarkerId = 0)
{
    public const double DefaultMarkerSizeMeters = 0.055;
    public const double DefaultMarkerGapMeters = 0.0055;

    public int TotalMarkers => Math.Max(0, MarkersX * MarkersY);

    public int LastMarkerId => FirstMarkerId + TotalMarkers - 1;

    /// <summary>True when the dictionary ID belongs to this board.</summary>
    public bool IsBoardMarker(int markerId) => markerId >= FirstMarkerId && markerId <= LastMarkerId;

    /// <summary>Row-major position (0 = top-left) of a dictionary ID on this board, or -1 when it is not on the board.</summary>
    public int BoardIndexOf(int markerId) => IsBoardMarker(markerId) ? markerId - FirstMarkerId : -1;

    /// <summary>Markers needed before the pose is solved (at least 1, at most the whole board).</summary>
    public int RequiredMarkers => Math.Clamp(MinMarkers, 1, Math.Max(1, TotalMarkers));

    /// <summary>Board outer width (X) in metres: N markers plus N-1 gaps.</summary>
    public double BoardWidthMeters => (MarkersX * MarkerSizeMeters) + (Math.Max(0, MarkersX - 1) * MarkerGapMeters);

    /// <summary>Board outer height (Y) in metres: N markers plus N-1 gaps.</summary>
    public double BoardHeightMeters => (MarkersY * MarkerSizeMeters) + (Math.Max(0, MarkersY - 1) * MarkerGapMeters);

    public string IdRangeText => TotalMarkers == 1 ? $"ID {FirstMarkerId}" : $"IDs {FirstMarkerId}–{LastMarkerId}";

    public string Describe() => TotalMarkers == 1
        ? $"{Dictionary} single marker {IdRangeText}, {MarkerSizeMeters * 1000:F1} mm"
        : $"{Dictionary} {MarkersX}x{MarkersY} {IdRangeText}, {MarkerSizeMeters * 1000:F1} mm markers / {MarkerGapMeters * 1000:F1} mm gap " +
          $"({BoardWidthMeters * 1000:F1} x {BoardHeightMeters * 1000:F1} mm)";
}

/// <summary>A named printed calibration target the operator can pick in Master Calibration.</summary>
public sealed record ArucoBoardPreset(string Key, string DisplayName, string Description, ArucoBoardDefinition Board)
{
    public override string ToString() => DisplayName;
}

/// <summary>The printed targets supported out of the box.</summary>
public static class ArucoBoardPresets
{
    /// <summary>Original target: 3 x 4 grid, 55 mm markers, 5.5 mm gap, IDs 0–11.</summary>
    public static readonly ArucoBoardPreset Grid3x4_55mm = new(
        "grid3x4-55",
        "Grid 3×4 · 55 mm · IDs 0–11",
        "Original 12-marker board: 55 mm markers, 5.5 mm gap (176 × 236.5 mm).",
        new ArucoBoardDefinition(ArucoDictionaryKind.Dict5X5_50, 3, 4, 0.055, 0.0055, MinMarkers: 4, FirstMarkerId: 0));

    /// <summary>aruco_2x2_ids1-4_90mm_A4.pdf: 2 x 2 grid, 90 mm markers, 10 mm gap, IDs 1–4.</summary>
    public static readonly ArucoBoardPreset Grid2x2_90mm = new(
        "grid2x2-90",
        "Grid 2×2 · 90 mm · IDs 1–4",
        "Four 90 mm markers with a 10 mm gap (190 × 190 mm). ID 1 top-left, 2 top-right, 3 bottom-left, 4 bottom-right.",
        new ArucoBoardDefinition(ArucoDictionaryKind.Dict5X5_50, 2, 2, 0.090, 0.010, MinMarkers: 2, FirstMarkerId: 1));

    /// <summary>big_marker_160mm_A4.pdf: one 160 mm marker (ID 1); the 20 mm checker strips are decoration.</summary>
    public static readonly ArucoBoardPreset Single160mm = new(
        "single-160",
        "Single marker · 160 mm · ID 1",
        "One large 160 mm marker (ID 1). The 20 mm checker strips above and below are not used for the pose.",
        new ArucoBoardDefinition(ArucoDictionaryKind.Dict5X5_50, 1, 1, 0.160, 0.0, MinMarkers: 1, FirstMarkerId: 1));

    public static IReadOnlyList<ArucoBoardPreset> All { get; } = [Grid3x4_55mm, Grid2x2_90mm, Single160mm];

    /// <summary>The preset whose board equals <paramref name="board"/>, or null for a custom board.</summary>
    public static ArucoBoardPreset? Match(ArucoBoardDefinition board) => All.FirstOrDefault(p => p.Board == board);
}

/// <summary>
/// Where the board frame sits in the world (metres / degrees). Defaults place the board frame at the
/// world origin. Board frame convention (matches the robotics script's T_W_B with identity default):
/// origin = top-left corner of marker 0 (OpenCV GridBoard object origin), +X to the right along the top
/// row of markers, +Y "up" the board away from row 3 toward row 0, +Z out of the floor toward the camera.
/// The printed board therefore occupies X in [0, board width] and Y in [-board height, 0], Z = 0.
/// Roll/Pitch/Yaw use fixed-axis Rz(yaw)*Ry(pitch)*Rx(roll) (ROS sxyz convention).
/// </summary>
public sealed record BoardWorldPlacement(
    double XMeters = 0,
    double YMeters = 0,
    double ZMeters = 0,
    double RollDeg = 0,
    double PitchDeg = 0,
    double YawDeg = 0)
{
    public static readonly BoardWorldPlacement Origin = new();
}

/// <summary>One detected ArUco marker: integer ID and four sub-pixel image corners (TL, TR, BR, BL).</summary>
public sealed record ArucoMarkerDetection(int Id, Vector2[] CornersPx);

/// <summary>Summary of ArUco detection / pose solving on a single colour frame.</summary>
public sealed record ArucoFrameDetection(
    int ImageWidth,
    int ImageHeight,
    IReadOnlyList<ArucoMarkerDetection> Markers,
    int BoardMarkersDetected,
    int BoardMarkersTotal,
    bool PoseSolved,
    double ReprojectionErrorPx,
    double BoardDistanceMeters,
    string Message);

/// <summary>
/// Camera pose in the world frame (floor plane Z = 0, +Z up), derived from a row-vector camera-to-world
/// transform (p_world = Vector3.Transform(p_cam, M), same convention as CameraToFloorTransform4x4).
/// </summary>
public sealed record CameraPoseInWorld(
    Vector3 PositionMeters,
    Vector3 OpticalAxisWorld,
    Vector3 RightAxisWorld,
    Vector3 UpAxisWorld,
    double HeightAboveFloorMeters,
    double YawDeg,
    double TiltTowardXDeg,
    double TiltTowardYDeg,
    double TiltFromNadirDeg,
    double OpticalFrameRollDeg,
    double OpticalFramePitchDeg,
    double OpticalFrameYawDeg);

/// <summary>
/// ArUco-derived world calibration persisted inside a <see cref="CalibrationProfile"/>.
/// World frame = floor plane anchored to the board: origin at marker 0's top-left corner (OpenCV GridBoard
/// object origin), +X along the board's top row, +Y up the board, +Z out of the floor toward the camera
/// (after the 180 degree flip around board X, exactly like the robotics script's T_W_C = inv(T_C_B)).
/// </summary>
public sealed record WorldPoseCalibration(
    ArucoBoardDefinition Board,
    BoardWorldPlacement BoardPlacement,
    double[] CameraToWorldTransform4x4,
    double[] WorldToCameraTransform4x4,
    Vector3 CameraPositionWorldMeters,
    double CameraYawDeg,
    double CameraTiltTowardXDeg,
    double CameraTiltTowardYDeg,
    double CameraTiltFromNadirDeg,
    double OpticalFrameRollDeg,
    double OpticalFramePitchDeg,
    double OpticalFrameYawDeg,
    double CameraHeightAboveFloorMeters,
    double ReprojectionErrorPx,
    double MedianBoardDistanceMeters,
    int FramesCaptured,
    int FramesUsed,
    int MarkersDetectedInBestFrame,
    int MarkersTotal,
    int[] DetectedMarkerIds,
    double TranslationSpreadMm,
    double RotationSpreadDeg,
    string[] Warnings,
    DateTimeOffset CapturedUtc);

/// <summary>
/// Result of running ArUco world-pose estimation over one or more captured RGB frames.
/// </summary>
public sealed record ArucoWorldPoseResult(
    WorldPoseCalibration Pose,
    FloorPlaneParameters FloorPlane,
    Matrix4x4 CameraToWorld,
    Matrix4x4 WorldToCamera,
    IReadOnlyList<ArucoFrameDetection> FrameDetections);

/// <summary>
/// Pure math helpers shared by the ArUco pose estimator, the calibration UI, the 3D viewer and tests.
/// Conventions:
///  - Column-vector 4x4 matrices T satisfy p_dst = T * p_src (rotation R in the upper-left 3x3, translation t in column 3).
///  - Row-vector System.Numerics matrices M satisfy p_dst = Vector3.Transform(p_src, M) and M = transpose(T).
/// </summary>
public static class ArucoPoseMath
{
    /// <summary>
    /// Object points (board raw frame, metres, Z = 0) for every marker corner in board-index order (index =
    /// dictionary ID − FirstMarkerId), matching the OpenCV <c>GridBoard</c> layout exactly (aruco_board.cpp): row-major from the top-left marker,
    /// each marker TL, TR, BR, BL, raw frame origin at marker 0's top-left corner, X to the right, Y down
    /// (image convention) before the 180 degree flip around X.
    /// </summary>
    public static Vector3[] BuildBoardObjectPoints(ArucoBoardDefinition board)
    {
        int total = board.TotalMarkers;
        var pts = new Vector3[total * 4];
        double l = board.MarkerSizeMeters;
        double step = board.MarkerSizeMeters + board.MarkerGapMeters;

        for (int id = 0; id < total; id++)
        {
            int col = id % board.MarkersX;
            int row = id / board.MarkersX;
            float tx = (float)(col * step);
            float ty = (float)(row * step);
            int b = id * 4;
            pts[b + 0] = new Vector3(tx, ty, 0f);
            pts[b + 1] = new Vector3(tx + (float)l, ty, 0f);
            pts[b + 2] = new Vector3(tx + (float)l, ty + (float)l, 0f);
            pts[b + 3] = new Vector3(tx, ty + (float)l, 0f);
        }

        return pts;
    }

    /// <summary>Column-vector 4x4 for the board placement in the world frame: p_world = T_W_B * p_board.</summary>
    public static double[,] BoardPlacementMatrix(BoardWorldPlacement p)
    {
        double rx = p.RollDeg * Math.PI / 180.0;
        double ry = p.PitchDeg * Math.PI / 180.0;
        double rz = p.YawDeg * Math.PI / 180.0;

        // R = Rz(yaw) * Ry(pitch) * Rx(roll)
        double cx = Math.Cos(rx), sx = Math.Sin(rx);
        double cy = Math.Cos(ry), sy = Math.Sin(ry);
        double cz = Math.Cos(rz), sz = Math.Sin(rz);

        return new[,]
        {
            { cz * cy, (cz * sy * sx) - (sz * cx), (cz * sy * cx) + (sz * sx), p.XMeters },
            { sz * cy, (sz * sy * sx) + (cz * cx), (sz * sy * cx) - (cz * sx), p.YMeters },
            { -sy,     cy * sx,                    cy * cx,                   p.ZMeters },
            { 0,       0,                          0,                         1 }
        };
    }

    public static double[,] Multiply(double[,] a, double[,] b)
    {
        var r = new double[4, 4];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
            {
                double s = 0;
                for (int k = 0; k < 4; k++) s += a[i, k] * b[k, j];
                r[i, j] = s;
            }
        return r;
    }

    public static double[,] Transpose(double[,] a)
    {
        var r = new double[4, 4];
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                r[i, j] = a[j, i];
        return r;
    }

    /// <summary>Inverse of a rigid transform [R | t] (R orthonormal): [R^T | -R^T t].</summary>
    public static double[,] InvertRigid(double[,] t)
    {
        var r = new double[4, 4];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                r[i, j] = t[j, i];
        for (int i = 0; i < 3; i++)
            r[i, 3] = -(r[i, 0] * t[0, 3] + r[i, 1] * t[1, 3] + r[i, 2] * t[2, 3]);
        r[3, 3] = 1;
        return r;
    }

    /// <summary>Converts a column-vector 4x4 transform into the row-vector System.Numerics matrix (transpose).</summary>
    public static Matrix4x4 ToRowVectorMatrix(double[,] t) => new(
        (float)t[0, 0], (float)t[1, 0], (float)t[2, 0], (float)t[3, 0],
        (float)t[0, 1], (float)t[1, 1], (float)t[2, 1], (float)t[3, 1],
        (float)t[0, 2], (float)t[1, 2], (float)t[2, 2], (float)t[3, 2],
        (float)t[0, 3], (float)t[1, 3], (float)t[2, 3], (float)t[3, 3]);

    /// <summary>Converts a row-vector System.Numerics matrix back into a column-vector 4x4 double matrix.</summary>
    public static double[,] ToColumnMatrix(Matrix4x4 m) => new double[,]
    {
        { m.M11, m.M21, m.M31, m.M41 },
        { m.M12, m.M22, m.M32, m.M42 },
        { m.M13, m.M23, m.M33, m.M43 },
        { m.M14, m.M24, m.M34, m.M44 }
    };

    public static double[] MatrixToArray(Matrix4x4 m) =>
    [
        m.M11, m.M12, m.M13, m.M14,
        m.M21, m.M22, m.M23, m.M24,
        m.M31, m.M32, m.M33, m.M34,
        m.M41, m.M42, m.M43, m.M44
    ];

    /// <summary>
    /// Camera orientation in the world as Z-Y-X (yaw, pitch, roll) Euler angles of the camera-to-world rotation
    /// (camera frame: +X right, +Y down, +Z optical axis). A camera looking straight down has roll ≈ ±180°.
    /// </summary>
    public static (double RollDeg, double PitchDeg, double YawDeg) EulerZyxDeg(Matrix4x4 cameraToWorld)
    {
        // Row-vector matrix: row i = camera axis i in world, so column-vector R[r, c] = M[c, r].
        double r00 = cameraToWorld.M11, r10 = cameraToWorld.M12, r20 = cameraToWorld.M13;
        double r21 = cameraToWorld.M23, r22 = cameraToWorld.M33;
        double pitch = Math.Asin(Math.Clamp(-r20, -1.0, 1.0));
        double yaw = Math.Atan2(r10, r00);
        double roll = Math.Atan2(r21, r22);
        const double toDeg = 180.0 / Math.PI;
        return (roll * toDeg, pitch * toDeg, yaw * toDeg);
    }

    /// <summary>
    /// Pose of camera B expressed in camera A's frame: translation (metres, in A's axes), straight-line baseline
    /// and the total rotation angle between the two cameras.
    /// </summary>
    public static (Vector3 TranslationInA, double BaselineMeters, double RotationDeg) RelativePose(Matrix4x4 aToWorld, Matrix4x4 bToWorld)
    {
        if (!Matrix4x4.Invert(aToWorld, out var worldToA)) return (Vector3.Zero, 0, 0);
        var bToA = bToWorld * worldToA; // p_A = p_B · M_B · M_A⁻¹
        var t = new Vector3(bToA.M41, bToA.M42, bToA.M43);
        double trace = bToA.M11 + bToA.M22 + bToA.M33;
        double angle = Math.Acos(Math.Clamp((trace - 1.0) * 0.5, -1.0, 1.0)) * 180.0 / Math.PI;
        return (t, t.Length(), angle);
    }

    public static Matrix4x4 ArrayToMatrix(double[] a)
    {
        if (a.Length != 16) return Matrix4x4.Identity;
        return new Matrix4x4(
            (float)a[0], (float)a[1], (float)a[2], (float)a[3],
            (float)a[4], (float)a[5], (float)a[6], (float)a[7],
            (float)a[8], (float)a[9], (float)a[10], (float)a[11],
            (float)a[12], (float)a[13], (float)a[14], (float)a[15]);
    }

    /// <summary>
    /// Extracts the floor plane (world Z = 0) expressed in camera coordinates from a row-vector
    /// camera-to-world transform. Normal (A, B, C) is unit length and oriented toward the camera (D &gt; 0).
    /// </summary>
    public static FloorPlaneParameters FloorPlaneFromCameraToWorld(
        Matrix4x4 cameraToWorld,
        int markersDetected = 0,
        int markersTotal = 0,
        double rmsMeters = 0)
    {
        // p_world.z = x*M13 + y*M23 + z*M33 + M43  ->  floor plane: A x + B y + C z + D = 0
        double a = cameraToWorld.M13, b = cameraToWorld.M23, c = cameraToWorld.M33, d = cameraToWorld.M43;
        double len = Math.Sqrt((a * a) + (b * b) + (c * c));
        if (len > 1e-9)
        {
            a /= len; b /= len; c /= len; d /= len;
        }
        if (d < 0)
        {
            a = -a; b = -b; c = -c; d = -d;
        }

        double ratio = markersTotal > 0 ? (double)markersDetected / markersTotal : 1.0;
        return new FloorPlaneParameters(
            A: a,
            B: b,
            C: c,
            D: d,
            InlierRatio: Math.Round(ratio, 4),
            RmsErrorMeters: Math.Round(Math.Max(0, rmsMeters), 6),
            InlierCount: markersDetected,
            TotalPoints: markersTotal);
    }

    /// <summary>
    /// Describes the camera pose in the world/floor frame from a row-vector camera-to-world transform.
    /// </summary>
    public static CameraPoseInWorld DescribeCameraPose(Matrix4x4 cameraToWorld)
    {
        // Column-vector world<-camera rotation R = transpose of the upper-left 3x3 of M.
        double r00 = cameraToWorld.M11, r01 = cameraToWorld.M21, r02 = cameraToWorld.M31;
        double r10 = cameraToWorld.M12, r11 = cameraToWorld.M22, r12 = cameraToWorld.M32;
        double r20 = cameraToWorld.M13, r21 = cameraToWorld.M23, r22 = cameraToWorld.M33;

        var pos = new Vector3(cameraToWorld.M41, cameraToWorld.M42, cameraToWorld.M43);
        var optical = Vector3.Normalize(new Vector3((float)r02, (float)r12, (float)r22)); // camera +Z in world
        var right = Vector3.Normalize(new Vector3((float)r00, (float)r10, (float)r20));   // camera +X in world
        var camDown = new Vector3((float)r01, (float)r11, (float)r21);
        var up = Vector3.Normalize(-camDown);                                              // camera body up

        double height = cameraToWorld.M43;
        double yaw = Math.Atan2(-up.X, up.Y) * 180.0 / Math.PI;
        double tiltX = Math.Atan2(optical.X, -optical.Z) * 180.0 / Math.PI;
        double tiltY = Math.Atan2(optical.Y, -optical.Z) * 180.0 / Math.PI;
        double nadir = Math.Acos(Math.Clamp(-optical.Z, -1.0, 1.0)) * 180.0 / Math.PI;

        // ROS optical-frame ZYX Euler angles of R (roll, pitch, yaw).
        double pitch = Math.Asin(Math.Clamp(-r20, -1.0, 1.0));
        double roll, optYaw;
        if (Math.Abs(Math.Cos(pitch)) > 1e-6)
        {
            roll = Math.Atan2(r21, r22);
            optYaw = Math.Atan2(r10, r00);
        }
        else
        {
            roll = Math.Atan2(-r12, r11);
            optYaw = 0;
        }

        return new CameraPoseInWorld(
            PositionMeters: pos,
            OpticalAxisWorld: optical,
            RightAxisWorld: right,
            UpAxisWorld: up,
            HeightAboveFloorMeters: height,
            YawDeg: yaw,
            TiltTowardXDeg: tiltX,
            TiltTowardYDeg: tiltY,
            TiltFromNadirDeg: nadir,
            OpticalFrameRollDeg: roll * 180.0 / Math.PI,
            OpticalFramePitchDeg: pitch * 180.0 / Math.PI,
            OpticalFrameYawDeg: optYaw * 180.0 / Math.PI);
    }

    /// <summary>Converts a 3x3 rotation matrix to a unit quaternion (w, x, y, z).</summary>
    public static double[] RotationToQuaternion(double[,] r)
    {
        double trace = r[0, 0] + r[1, 1] + r[2, 2];
        double w, x, y, z;
        if (trace > 0)
        {
            double s = Math.Sqrt(trace + 1.0) * 2.0;
            w = 0.25 * s;
            x = (r[2, 1] - r[1, 2]) / s;
            y = (r[0, 2] - r[2, 0]) / s;
            z = (r[1, 0] - r[0, 1]) / s;
        }
        else if (r[0, 0] > r[1, 1] && r[0, 0] > r[2, 2])
        {
            double s = Math.Sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0;
            w = (r[2, 1] - r[1, 2]) / s;
            x = 0.25 * s;
            y = (r[0, 1] + r[1, 0]) / s;
            z = (r[0, 2] + r[2, 0]) / s;
        }
        else if (r[1, 1] > r[2, 2])
        {
            double s = Math.Sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0;
            w = (r[0, 2] - r[2, 0]) / s;
            x = (r[0, 1] + r[1, 0]) / s;
            y = 0.25 * s;
            z = (r[1, 2] + r[2, 1]) / s;
        }
        else
        {
            double s = Math.Sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0;
            w = (r[1, 0] - r[0, 1]) / s;
            x = (r[0, 2] + r[2, 0]) / s;
            y = (r[1, 2] + r[2, 1]) / s;
            z = 0.25 * s;
        }

        double n = Math.Sqrt((w * w) + (x * x) + (y * y) + (z * z));
        return [w / n, x / n, y / n, z / n];
    }

    /// <summary>Converts a unit quaternion (w, x, y, z) to a 3x3 rotation matrix.</summary>
    public static double[,] QuaternionToRotation(double[] q)
    {
        double w = q[0], x = q[1], y = q[2], z = q[3];
        return new[,]
        {
            { 1 - (2 * ((y * y) + (z * z))), 2 * ((x * y) - (z * w)),       2 * ((x * z) + (y * w)) },
            { 2 * ((x * y) + (z * w)),       1 - (2 * ((x * x) + (z * z))), 2 * ((y * z) - (x * w)) },
            { 2 * ((x * z) - (y * w)),       2 * ((y * z) + (x * w)),       1 - (2 * ((x * x) + (y * y))) }
        };
    }

    /// <summary>
    /// Markley quaternion average of rotation matrices (used to average per-frame board poses without
    /// Euler-angle wrap-around artefacts). Returns a 3x3 rotation matrix.
    /// </summary>
    public static double[,] AverageRotations(IReadOnlyList<double[,]> rotations)
    {
        if (rotations.Count == 0) return new double[,] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        if (rotations.Count == 1) return rotations[0];

        // 4x4 accumulator M = sum(q q^T), with a tiny diagonal regulariser for numerical safety.
        var m = new double[4, 4];
        foreach (var r in rotations)
        {
            var q = RotationToQuaternion(r);
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                    m[i, j] += q[i] * q[j];
        }
        for (int i = 0; i < 4; i++) m[i, i] += 1e-12;

        // Dominant eigenvector by power iteration seeded with the normalised first quaternion sum.
        var v = new double[4];
        foreach (var r in rotations)
        {
            var q = RotationToQuaternion(r);
            for (int i = 0; i < 4; i++) v[i] += q[i];
        }
        double vn = Math.Sqrt((v[0] * v[0]) + (v[1] * v[1]) + (v[2] * v[2]) + (v[3] * v[3]));
        if (vn < 1e-9) v = [1, 0, 0, 0];
        else for (int i = 0; i < 4; i++) v[i] /= vn;

        for (int iter = 0; iter < 100; iter++)
        {
            var next = new double[4];
            for (int i = 0; i < 4; i++)
                for (int j = 0; j < 4; j++)
                    next[i] += m[i, j] * v[j];
            double n = Math.Sqrt((next[0] * next[0]) + (next[1] * next[1]) + (next[2] * next[2]) + (next[3] * next[3]));
            if (n < 1e-15) break;
            for (int i = 0; i < 4; i++) next[i] /= n;
            double dot = 0;
            for (int i = 0; i < 4; i++) dot += next[i] * v[i];
            v = next;
            if (Math.Abs(dot) > 1.0 - 1e-15) break;
        }

        return QuaternionToRotation(v);
    }

    /// <summary>Geodesic angle between two rotation matrices in degrees.</summary>
    public static double RotationAngleDeg(double[,] a, double[,] b)
    {
        double trace = 0;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                trace += a[i, j] * b[i, j];
        double cos = Math.Clamp((trace - 1.0) * 0.5, -1.0, 1.0);
        return Math.Acos(cos) * 180.0 / Math.PI;
    }
}
