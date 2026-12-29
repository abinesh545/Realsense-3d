using System.Numerics;
using System.Runtime.InteropServices;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using OpenCvSharp;
using OpenCvSharp.Aruco;

namespace DimensioningStudio.Vision.Aruco;

/// <summary>
/// ArUco GridBoard detector and camera world-pose solver (port of the robotics
/// <c>aruco_world_pose_detector.py</c> pipeline):
///  1. detect markers with DICT_5X5_50 (sub-pixel corner refinement),
///  2. match the detected marker corners to the known board layout,
///  3. solve planar PnP (SOLVEPNP_ITERATIVE) to get the board pose in the colour camera frame,
///  4. apply the 180 degree flip around board X so board +Z points out of the floor toward the camera,
///  5. T_W_C = T_W_B * inv(T_C_B) gives the camera pose in the floor/world frame (board origin = world origin).
/// Multiple frames are averaged in SE(3) (translation mean + Markley quaternion mean) before building the
/// persisted camera-to-world transform.
/// </summary>
public sealed class ArucoBoardPoseEstimator
{
    /// <summary>A board pose fitted with more reprojection error than this (px) does not match the selected layout.</summary>
    public const double MaxConsistentRmsPx = 4.0;

    private readonly object _detectLock = new();

    /// <summary>180 degrees around board X: flips Y and Z so board +Z (and world +Z) points toward the camera.</summary>
    private static readonly double[,] FlipX = { { 1, 0, 0 }, { 0, -1, 0 }, { 0, 0, -1 } };

    /// <summary>Detects board markers in a single frame and solves the board pose (no averaging).</summary>
    public ArucoFrameDetection Detect(CapturedFrameSet frame, ArucoBoardDefinition board)
    {
        var pose = DetectInternal(frame, board, out var summary);
        return summary;
    }

    /// <summary>
    /// Runs detection and pose solving on every frame, averages the valid board poses and returns the
    /// camera-to-world (floor/ArUco) calibration. Throws <see cref="InvalidOperationException"/> when no
    /// frame contains enough markers to solve the board pose.
    /// </summary>
    public ArucoWorldPoseResult EstimateWorldPose(
        IReadOnlyList<CapturedFrameSet> frames,
        ArucoBoardDefinition board,
        BoardWorldPlacement? placement = null,
        double idealMinRangeMeters = 0.07,
        double idealMaxRangeMeters = 0.50)
    {
        if (frames.Count == 0)
            throw new InvalidOperationException("No camera frames were captured.");
        ValidateBoard(board);

        placement ??= BoardWorldPlacement.Origin;
        var detections = new List<ArucoFrameDetection>(frames.Count);
        var poses = new List<FrameBoardPose>();

        foreach (var frame in frames)
        {
            var pose = DetectInternal(frame, board, out var summary);
            detections.Add(summary);
            if (pose is not null) poses.Add(pose);
        }

        if (poses.Count == 0)
        {
            int best = detections.Count > 0 ? detections.Max(d => d.BoardMarkersDetected) : 0;
            throw new InvalidOperationException(
                $"ArUco board pose not solved: best frame saw {best}/{board.TotalMarkers} board markers ({board.IdRangeText}) " +
                $"(minimum {board.RequiredMarkers} required). Place the whole board in view, sharp and well-lit, then retry.");
        }

        // Average board pose in the camera frame: translation mean + quaternion mean of R_board.
        double tx = 0, ty = 0, tz = 0;
        foreach (var p in poses) { tx += p.Translation.X; ty += p.Translation.Y; tz += p.Translation.Z; }
        tx /= poses.Count; ty /= poses.Count; tz /= poses.Count;
        var avgT = new Vector3((float)tx, (float)ty, (float)tz);

        var rotations = poses.Select(p => p.RBoard).ToList();
        var avgR = ArucoPoseMath.AverageRotations(rotations);

        double transSpreadMm = 0;
        if (poses.Count > 1)
        {
            double sumSq = 0;
            foreach (var p in poses)
            {
                double dx = p.Translation.X - tx, dy = p.Translation.Y - ty, dz = p.Translation.Z - tz;
                sumSq += (dx * dx) + (dy * dy) + (dz * dz);
            }
            transSpreadMm = Math.Sqrt(sumSq / poses.Count) * 1000.0;
        }

        double rotSpreadDeg = 0;
        if (poses.Count > 1)
        {
            rotSpreadDeg = poses.Max(p => ArucoPoseMath.RotationAngleDeg(p.RBoard, avgR));
        }

        // T_C_B (board -> camera, after flip) = [R_board | t].
        var tCB = new double[4, 4];
        for (int i = 0; i < 3; i++)
        {
            tCB[i, 0] = avgR[i, 0];
            tCB[i, 1] = avgR[i, 1];
            tCB[i, 2] = avgR[i, 2];
        }
        tCB[0, 3] = tx; tCB[1, 3] = ty; tCB[2, 3] = tz; tCB[3, 3] = 1;

        // T_W_C = T_W_B * inv(T_C_B); row-vector app matrix M = transpose(T_W_C).
        var tWB = ArucoPoseMath.BoardPlacementMatrix(placement);
        var tCBInv = ArucoPoseMath.InvertRigid(tCB);
        var tWC = ArucoPoseMath.Multiply(tWB, tCBInv);
        var camToWorld = ArucoPoseMath.ToRowVectorMatrix(tWC);
        var worldToCam = ArucoPoseMath.ToRowVectorMatrix(ArucoPoseMath.InvertRigid(tWC));

        var camPose = ArucoPoseMath.DescribeCameraPose(camToWorld);

        double avgRmsPx = poses.Average(p => p.ReprojectionErrorPx);
        double[] distances = poses.Select(p => p.DistanceMeters).OrderBy(d => d).ToArray();
        double medianDistance = distances[distances.Length / 2];
        double fx = frames[0].ColorIntrinsics.Fx > 1 ? frames[0].ColorIntrinsics.Fx : 440.0;
        double fy = frames[0].ColorIntrinsics.Fy > 1 ? frames[0].ColorIntrinsics.Fy : 440.0;
        double rmsMeters = avgRmsPx * medianDistance / (0.5 * (fx + fy));

        int bestMarkers = detections.Max(d => d.BoardMarkersDetected);
        var ids = poses.SelectMany(p => p.BoardIds).Distinct().OrderBy(i => i).ToArray();
        var floorPlane = ArucoPoseMath.FloorPlaneFromCameraToWorld(camToWorld, bestMarkers, board.TotalMarkers, rmsMeters);

        var warnings = new List<string>();
        if (bestMarkers < board.TotalMarkers)
            warnings.Add($"Only {bestMarkers}/{board.TotalMarkers} board markers were visible in the best frame; keep the whole board in view for maximum accuracy.");
        if (avgRmsPx > 1.5)
            warnings.Add($"High reprojection error ({avgRmsPx:F2} px). Check print scale, focus and motion blur.");
        if (medianDistance > idealMaxRangeMeters)
            warnings.Add($"Board distance {medianDistance * 100:F1} cm exceeds the D405 ideal range ({idealMaxRangeMeters * 100:F0} cm). Expect higher uncertainty.");
        if (medianDistance < idealMinRangeMeters)
            warnings.Add($"Board distance {medianDistance * 100:F1} cm is closer than the D405 ideal minimum ({idealMinRangeMeters * 100:F0} cm).");
        if (poses.Count < frames.Count)
            warnings.Add($"{frames.Count - poses.Count} of {frames.Count} frames had too few markers and were skipped.");
        if (transSpreadMm > 5.0)
            warnings.Add($"Pose translation varied by {transSpreadMm:F1} mm (std) across frames. Stabilise the camera and avoid motion blur.");
        if (rotSpreadDeg > 0.5)
            warnings.Add($"Pose rotation varied by up to {rotSpreadDeg:F2} deg across frames. Stabilise the camera and avoid motion blur.");

        var worldPose = new WorldPoseCalibration(
            Board: board,
            BoardPlacement: placement,
            CameraToWorldTransform4x4: ArucoPoseMath.MatrixToArray(camToWorld),
            WorldToCameraTransform4x4: ArucoPoseMath.MatrixToArray(worldToCam),
            CameraPositionWorldMeters: camPose.PositionMeters,
            CameraYawDeg: camPose.YawDeg,
            CameraTiltTowardXDeg: camPose.TiltTowardXDeg,
            CameraTiltTowardYDeg: camPose.TiltTowardYDeg,
            CameraTiltFromNadirDeg: camPose.TiltFromNadirDeg,
            OpticalFrameRollDeg: camPose.OpticalFrameRollDeg,
            OpticalFramePitchDeg: camPose.OpticalFramePitchDeg,
            OpticalFrameYawDeg: camPose.OpticalFrameYawDeg,
            CameraHeightAboveFloorMeters: camPose.HeightAboveFloorMeters,
            ReprojectionErrorPx: Math.Round(avgRmsPx, 3),
            MedianBoardDistanceMeters: Math.Round(medianDistance, 4),
            FramesCaptured: frames.Count,
            FramesUsed: poses.Count,
            MarkersDetectedInBestFrame: bestMarkers,
            MarkersTotal: board.TotalMarkers,
            DetectedMarkerIds: ids,
            TranslationSpreadMm: Math.Round(transSpreadMm, 3),
            RotationSpreadDeg: Math.Round(rotSpreadDeg, 4),
            Warnings: warnings.ToArray(),
            CapturedUtc: DateTimeOffset.UtcNow);

        return new ArucoWorldPoseResult(worldPose, floorPlane, camToWorld, worldToCam, detections);
    }

    /// <summary>
    /// Renders the board's canonical printed layout (white margin, black markers) as an 8-bit grayscale image.
    /// Used for tests and for on-screen preview of the configured board.
    /// </summary>
    public Mat RenderBoardImage(ArucoBoardDefinition board, int pixelsPerMillimetre = 8, int marginMm = 8)
    {
        ValidateBoard(board);
        double mmToPx = pixelsPerMillimetre;
        int boardW = (int)Math.Ceiling(board.BoardWidthMeters * 1000 * mmToPx);
        int boardH = (int)Math.Ceiling(board.BoardHeightMeters * 1000 * mmToPx);
        int margin = (int)Math.Round(marginMm * mmToPx);
        int markerPx = (int)Math.Round(board.MarkerSizeMeters * 1000 * mmToPx);
        int stepPx = (int)Math.Round((board.MarkerSizeMeters + board.MarkerGapMeters) * 1000 * mmToPx);

        var image = new Mat(boardH + (2 * margin), boardW + (2 * margin), MatType.CV_8UC1, new Scalar(255));
        using var dict = CvAruco.GetPredefinedDictionary(MapDictionary(board.Dictionary));
        for (int index = 0; index < board.TotalMarkers; index++)
        {
            int col = index % board.MarkersX;
            int row = index / board.MarkersX;
            using var marker = new Mat();
            dict.GenerateImageMarker(board.FirstMarkerId + index, markerPx, marker, 1);
            int x = margin + (col * stepPx);
            int y = margin + (row * stepPx);
            var roi = new Rect(x, y, markerPx, markerPx);
            using var dst = new Mat(image, roi);
            marker.CopyTo(dst);
        }
        return image;
    }

    // ------------------------------------------------------------------ internals

    private sealed record FrameBoardPose(
        ArucoFrameDetection Summary,
        double[,] RBoard,
        Vector3 Translation,
        double ReprojectionErrorPx,
        double DistanceMeters,
        int[] BoardIds);

    private static void ValidateBoard(ArucoBoardDefinition board)
    {
        if (board.MarkersX < 1 || board.MarkersY < 1)
            throw new ArgumentException("ArUco board must have at least one marker in X and Y.");
        if (board.MarkerSizeMeters <= 0.001 || board.MarkerSizeMeters > 1.0)
            throw new ArgumentException("ArUco marker size must be between 1 mm and 1000 mm.");
        if (board.MarkerGapMeters < 0 || board.MarkerGapMeters > 1.0)
            throw new ArgumentException("ArUco marker gap must be between 0 and 1000 mm.");
        if (board.FirstMarkerId < 0)
            throw new ArgumentException("ArUco first marker ID must be 0 or greater.");
    }

    private static PredefinedDictionaryName MapDictionary(ArucoDictionaryKind kind) => kind switch
    {
        ArucoDictionaryKind.Dict5X5_50 => PredefinedDictionaryName.Dict5X5_50,
        ArucoDictionaryKind.Dict5X5_100 => PredefinedDictionaryName.Dict5X5_100,
        ArucoDictionaryKind.Dict5X5_250 => PredefinedDictionaryName.Dict5X5_250,
        ArucoDictionaryKind.Dict4X4_50 => PredefinedDictionaryName.Dict4X4_50,
        ArucoDictionaryKind.Dict4X4_100 => PredefinedDictionaryName.Dict4X4_100,
        ArucoDictionaryKind.Dict6X6_50 => PredefinedDictionaryName.Dict6X6_50,
        ArucoDictionaryKind.Dict6X6_100 => PredefinedDictionaryName.Dict6X6_100,
        _ => PredefinedDictionaryName.Dict5X5_50
    };

    private FrameBoardPose? DetectInternal(CapturedFrameSet frame, ArucoBoardDefinition board, out ArucoFrameDetection summary)
    {
        ValidateBoard(board);
        int w = frame.ColorWidth, h = frame.ColorHeight;
        if (frame.ColorData.Length == 0 || w <= 0 || h <= 0)
        {
            summary = new ArucoFrameDetection(w, h, [], 0, board.TotalMarkers, false, 0, 0, "No colour image data in frame.");
            return null;
        }

        byte[] gray = ToGrayscale(frame);
        Point2f[][] corners;
        int[] ids;
        lock (_detectLock)
        {
            using var grayMat = new Mat(h, w, MatType.CV_8UC1);
            Marshal.Copy(gray, 0, grayMat.Data, gray.Length);
            using var dict = CvAruco.GetPredefinedDictionary(MapDictionary(board.Dictionary));
            var parameters = new DetectorParameters
            {
                CornerRefinementMethod = CornerRefineMethod.Subpix,
                CornerRefinementWinSize = 5,
                CornerRefinementMaxIterations = 30
            };
            CvAruco.DetectMarkers(grayMat, dict, out corners, out ids, parameters, out _);
        }

        var markers = new List<ArucoMarkerDetection>();
        int total = board.TotalMarkers;
        var seen = new HashSet<int>();
        var matchedIds = new List<int>();
        var matchedCorners = new List<Point2f[]>();

        if (ids is not null && corners is not null)
        {
            for (int i = 0; i < ids.Length && i < corners.Length; i++)
            {
                int id = ids[i];
                var c = corners[i];
                if (c is null || c.Length < 4) continue;
                markers.Add(new ArucoMarkerDetection(id,
                [
                    new Vector2(c[0].X, c[0].Y),
                    new Vector2(c[1].X, c[1].Y),
                    new Vector2(c[2].X, c[2].Y),
                    new Vector2(c[3].X, c[3].Y)
                ]));

                if (board.IsBoardMarker(id) && seen.Add(id))
                {
                    matchedIds.Add(id);
                    matchedCorners.Add(c);
                }
            }
        }

        int boardDetected = matchedIds.Count;
        int required = board.RequiredMarkers;
        if (boardDetected < required)
        {
            int others = markers.Count - boardDetected;
            string otherHint = others > 0
                ? $" {others} other marker(s) seen (IDs {string.Join(",", markers.Where(m => !board.IsBoardMarker(m.Id)).Select(m => m.Id).Distinct().OrderBy(i => i))}) — is the right board selected?"
                : string.Empty;
            string msg = boardDetected == 0
                ? $"No board markers detected (0/{total}, {board.IdRangeText}). Point the camera at the printed ArUco board, fill a good part of the frame and avoid glare.{otherHint}"
                : $"Only {boardDetected}/{total} board markers detected (minimum {required} required). Keep the whole board inside the frame.{otherHint}";
            summary = new ArucoFrameDetection(w, h, markers, boardDetected, total, false, 0, 0, msg);
            return null;
        }

        // Camera intrinsics of the colour stream (aligned depth shares this frame).
        var intr = frame.ColorIntrinsics;
        if (intr is null || intr.Fx <= 1e-3 || intr.Fy <= 1e-3)
        {
            summary = new ArucoFrameDetection(w, h, markers, boardDetected, total, false, 0, 0, "Camera intrinsics are not available for the colour frame.");
            return null;
        }

        // Intrinsics may be reported for a different resolution than the colour frame; rescale if needed.
        double sx = intr.Width > 0 ? (double)w / intr.Width : 1.0;
        double sy = intr.Height > 0 ? (double)h / intr.Height : 1.0;
        double fx = intr.Fx * sx, fy = intr.Fy * sy, cx = intr.Ppx * sx, cy = intr.Ppy * sy;
        double[,] cameraMatrix = { { fx, 0, cx }, { 0, fy, cy }, { 0, 0, 1 } };
        double[] distCoeffs = BuildDistortionCoefficients(intr);

        // Match board object points (raw OpenCV GridBoard frame: X right, Y down, Z into the board).
        var boardPoints = ArucoPoseMath.BuildBoardObjectPoints(board);
        var objectPoints = new List<Point3f>(boardDetected * 4);
        var imagePoints = new List<Point2f>(boardDetected * 4);
        for (int k = 0; k < matchedIds.Count; k++)
        {
            int index = board.BoardIndexOf(matchedIds[k]);
            var c = matchedCorners[k];
            for (int j = 0; j < 4; j++)
            {
                var op = boardPoints[(index * 4) + j];
                objectPoints.Add(new Point3f(op.X, op.Y, op.Z));
                imagePoints.Add(c[j]);
            }
        }

        double[] rvec = [], tvec = [];
        try
        {
            // All object points are coplanar. With only one or two markers (4–8 points) the iterative solver can
            // settle in the mirrored planar solution; IPPE is the analytic planar solver and picks the right one.
            // Larger boards keep the iterative solver the calibration was validated with.
            // cv::SOLVEPNP_IPPE == 6 (not exposed by the OpenCvSharp enum).
            var flags = boardDetected <= 2 ? (SolvePnPFlags)6 : SolvePnPFlags.Iterative;
            // OpenCvSharp exposes the managed SolvePnP overload with ref rvec/tvec.
            Cv2.SolvePnP(objectPoints, imagePoints, cameraMatrix, distCoeffs, ref rvec, ref tvec, false, flags);
        }
        catch (Exception ex)
        {
            summary = new ArucoFrameDetection(w, h, markers, boardDetected, total, false, 0, 0, $"PnP pose solve failed: {ex.Message}");
            return null;
        }

        if (rvec is null || tvec is null || tvec.Length < 3 || !double.IsFinite(tvec[2]) || tvec[2] <= 1e-4)
        {
            summary = new ArucoFrameDetection(w, h, markers, boardDetected, total, false, 0, 0, "PnP returned an invalid board pose (board not in front of the camera).");
            return null;
        }

        Cv2.Rodrigues(rvec, out double[,] rRaw, out _);

        // R_board = R_raw @ diag(1, -1, -1): flips board Y and Z so +Z points out of the floor toward the camera.
        var rBoard = new double[3, 3];
        for (int i = 0; i < 3; i++)
        {
            rBoard[i, 0] = rRaw[i, 0];
            rBoard[i, 1] = -rRaw[i, 1];
            rBoard[i, 2] = -rRaw[i, 2];
        }

        // Board must face the camera: camera (origin) lies on the +Z side of the board plane.
        double nx = rBoard[0, 2], ny = rBoard[1, 2], nz = rBoard[2, 2];
        double toCamDot = -(nx * tvec[0]) - (ny * tvec[1]) - (nz * tvec[2]);
        if (toCamDot <= 0)
        {
            summary = new ArucoFrameDetection(w, h, markers, boardDetected, total, false, 0, 0, "Solved board pose faces away from the camera; retry with the printed side facing the camera.");
            return null;
        }

        // Reprojection RMS in pixels.
        double rms = ComputeReprojectionRms(objectPoints, imagePoints, rvec, tvec, cameraMatrix, distCoeffs);
        double distance = Math.Sqrt((tvec[0] * tvec[0]) + (tvec[1] * tvec[1]) + (tvec[2] * tvec[2]));

        // Geometry consistency: markers with the right IDs but a different layout (e.g. the 2x2 board's IDs 1–4 read
        // as part of the 3x4 board) still "solve", but with a large reprojection error. Reject instead of calibrating
        // against the wrong geometry.
        if (boardDetected >= 2 && rms > MaxConsistentRmsPx)
        {
            string msg = $"Markers {string.Join(",", matchedIds.OrderBy(i => i))} found, but they do not match the selected board's layout " +
                         $"(reprojection RMS {rms:F1} px). Select the board that is actually printed, or check marker size and gap.";
            summary = new ArucoFrameDetection(w, h, markers, boardDetected, total, false, Math.Round(rms, 3), Math.Round(distance, 4), msg);
            return null;
        }

        string message = $"Board pose solved from {boardDetected}/{total} markers (IDs {string.Join(",", matchedIds.OrderBy(i => i))}), " +
                         $"distance {distance * 100:F1} cm, reprojection RMS {rms:F2} px.";
        int foreign = markers.Count(m => !board.IsBoardMarker(m.Id));
        if (foreign > 0)
        {
            message += $" Note: {foreign} other marker(s) also in view (IDs {string.Join(",", markers.Where(m => !board.IsBoardMarker(m.Id)).Select(m => m.Id).Distinct().OrderBy(i => i))}) — make sure the selected board is the printed one.";
        }
        summary = new ArucoFrameDetection(w, h, markers, boardDetected, total, true, Math.Round(rms, 3), Math.Round(distance, 4), message);
        return new FrameBoardPose(
            summary,
            rBoard,
            new Vector3((float)tvec[0], (float)tvec[1], (float)tvec[2]),
            rms,
            distance,
            matchedIds.ToArray());
    }

    private static double ComputeReprojectionRms(
        List<Point3f> objectPoints,
        List<Point2f> imagePoints,
        double[] rvec,
        double[] tvec,
        double[,] cameraMatrix,
        double[] distCoeffs)
    {
        try
        {
            Cv2.ProjectPoints(objectPoints, rvec, tvec, cameraMatrix, distCoeffs, out Point2f[] projected, out _, 0);
            double sum = 0;
            int n = Math.Min(projected.Length, imagePoints.Count);
            for (int i = 0; i < n; i++)
            {
                double dx = projected[i].X - imagePoints[i].X;
                double dy = projected[i].Y - imagePoints[i].Y;
                sum += (dx * dx) + (dy * dy);
            }
            return n > 0 ? Math.Sqrt(sum / n) : 0;
        }
        catch
        {
            return 0;
        }
    }

    /// <summary>
    /// RealSense colour streams report "Brown Conrady" (k1, k2, p1, p2, k3) or "None"; depth-aligned streams
    /// may report "Inverse Brown Conrady" whose coefficients are not directly OpenCV's distortion vector.
    /// </summary>
    private static double[] BuildDistortionCoefficients(CameraIntrinsics intr)
    {
        var coeffs = intr.Coefficients;
        bool brownConrady = intr.DistortionModel is not null &&
                            intr.DistortionModel.Contains("Brown", StringComparison.OrdinalIgnoreCase) &&
                            !intr.DistortionModel.Contains("Inverse", StringComparison.OrdinalIgnoreCase) &&
                            coeffs is { Length: >= 4 };
        if (!brownConrady) return [0, 0, 0, 0, 0];

        var d = new double[5];
        for (int i = 0; i < 5 && i < coeffs.Length; i++) d[i] = coeffs[i];
        return d;
    }

    /// <summary>Converts a BGR24 or RGB24 frame into a tightly packed 8-bit grayscale buffer (BT.601 luma).</summary>
    private static byte[] ToGrayscale(CapturedFrameSet frame)
    {
        int w = frame.ColorWidth, h = frame.ColorHeight;
        int stride = frame.ColorStride;
        byte[] src = frame.ColorData;
        bool isBgr = frame.ColorFormat == CameraPixelFormat.Bgr24;
        var gray = new byte[w * h];
        for (int y = 0; y < h; y++)
        {
            int row = y * stride;
            int outRow = y * w;
            for (int x = 0; x < w; x++)
            {
                int p = row + (x * 3);
                if (p + 2 >= src.Length)
                {
                    gray[outRow + x] = 0;
                    continue;
                }
                int c0 = src[p], c1 = src[p + 1], c2 = src[p + 2];
                int b = isBgr ? c0 : c2;
                int r = isBgr ? c2 : c0;
                gray[outRow + x] = (byte)((r * 77 + c1 * 150 + b * 29) >> 8);
            }
        }
        return gray;
    }
}
