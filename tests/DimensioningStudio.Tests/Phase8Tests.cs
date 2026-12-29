using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Data;
using DimensioningStudio.Vision.Aruco;
using OpenCvSharp;
using Xunit;

namespace DimensioningStudio.Tests;

public sealed class ArucoPoseMathTests
{
    [Fact]
    public void BuildBoardObjectPoints_DefaultBoard_MatchesPrintedLayout()
    {
        var board = new ArucoBoardDefinition();
        Assert.Equal(12, board.TotalMarkers);
        Assert.Equal(0.176, board.BoardWidthMeters, precision: 6);   // 3 * 55 + 2 * 5.5 mm
        Assert.Equal(0.2365, board.BoardHeightMeters, precision: 6); // 4 * 55 + 3 * 5.5 mm

        var pts = ArucoPoseMath.BuildBoardObjectPoints(board);
        Assert.Equal(48, pts.Length);

        // Marker 0 top-left corner is the raw OpenCV GridBoard origin (X right, Y down).
        Assert.Equal(0f, pts[0].X, precision: 6);
        Assert.Equal(0f, pts[0].Y, precision: 6);
        Assert.Equal(0f, pts[0].Z, precision: 6);

        // Marker 0 bottom-right corner.
        Assert.Equal(0.055f, pts[2].X, precision: 5);
        Assert.Equal(0.055f, pts[2].Y, precision: 5);

        // Marker 11 (last, bottom-right): step = 55 + 5.5 = 60.5 mm.
        Assert.Equal(0.121f, pts[44].X, precision: 4);
        Assert.Equal(0.1815f, pts[44].Y, precision: 4);
        var last = pts[47];
        Assert.Equal(0.121f, last.X, precision: 4);
        Assert.Equal(0.2365f, last.Y, precision: 4);
        Assert.Equal(0.176f, pts[46].X, precision: 4);
        Assert.Equal(0.2365f, pts[46].Y, precision: 4);

        // Marker 1 is one column to the right: step = 60.5 mm.
        Assert.Equal(pts[0].X + 0.0605f, pts[4].X, precision: 4);
        Assert.Equal(pts[0].Y, pts[4].Y, precision: 4);
        // Marker 3 is one row down.
        Assert.Equal(pts[0].X, pts[12].X, precision: 4);
        Assert.Equal(pts[0].Y + 0.0605f, pts[12].Y, precision: 4);
    }

    [Fact]
    public void DescribeCameraPose_StraightDownAligned_IsZeroYawZeroTilt()
    {
        // Camera at 40 cm above board centre, looking straight down, image up aligned with world +Y.
        var tWC = new double[,]
        {
            { 1, 0, 0, 0 },
            { 0, -1, 0, 0 },
            { 0, 0, -1, 0.40 },
            { 0, 0, 0, 1 }
        };
        var m = ArucoPoseMath.ToRowVectorMatrix(tWC);
        var pose = ArucoPoseMath.DescribeCameraPose(m);

        Assert.Equal(0.40, pose.HeightAboveFloorMeters, precision: 5);
        Assert.Equal(0, pose.YawDeg, precision: 4);
        Assert.Equal(0, pose.TiltTowardXDeg, precision: 4);
        Assert.Equal(0, pose.TiltTowardYDeg, precision: 4);
        Assert.Equal(0, pose.TiltFromNadirDeg, precision: 4);
        Assert.Equal(-1f, pose.OpticalAxisWorld.Z, precision: 5);
        Assert.Equal(1f, pose.RightAxisWorld.X, precision: 5);
        Assert.Equal(1f, pose.UpAxisWorld.Y, precision: 5);

        var plane = ArucoPoseMath.FloorPlaneFromCameraToWorld(m, 12, 12, 0.0003);
        // Floor is camera-frame z = 0.40: -z + 0.40 = 0 -> normal (0,0,-1) toward camera, D = 0.40.
        Assert.Equal(0, plane.A, precision: 5);
        Assert.Equal(0, plane.B, precision: 5);
        Assert.Equal(-1, plane.C, precision: 5);
        Assert.Equal(0.40, plane.D, precision: 5);
        Assert.Equal(0.40, plane.CameraHeightMeters, precision: 5);
        Assert.Equal(1.0, plane.InlierRatio, precision: 4);
    }

    [Fact]
    public void DescribeCameraPose_TiltedAndYawed_ReportsPhysicalAngles()
    {
        var camToWorld = ArucoTestScenes.LookAtCamera(new Vector3(0.03f, -0.02f, 0.38f), new Vector3(0.0f, 0.01f, 0.0f), rollDeg: 8);
        var pose = ArucoPoseMath.DescribeCameraPose(camToWorld);

        Assert.InRange(pose.HeightAboveFloorMeters, 0.379, 0.381);
        Assert.InRange(pose.TiltFromNadirDeg, 3.0, 9.0);
        Assert.InRange(pose.YawDeg, -20, 20);
        Assert.InRange(Math.Abs(pose.OpticalAxisWorld.Z), 0.98, 1.0);

        // Every floor point (world Z = 0) must satisfy the derived camera-frame plane equation.
        var plane = ArucoPoseMath.FloorPlaneFromCameraToWorld(camToWorld, 12, 12, 0);
        foreach (var wp in new[] { new Vector3(-0.08f, 0.11f, 0f), new Vector3(0.08f, -0.11f, 0f), new Vector3(0.05f, 0.02f, 0f) })
        {
            var cam = Vector3.Transform(wp, ArucoPoseMath.ArrayToMatrix(ArucoPoseMath.MatrixToArray(ArucoPoseMath.ToRowVectorMatrix(ArucoPoseMath.InvertRigid(ArucoPoseMath.ToColumnMatrix(camToWorld))))));
            Assert.InRange(plane.SignedDistance(cam), -1e-4, 1e-4);
        }
    }

    [Fact]
    public void AverageRotations_WithNoiseAroundIdentity_StaysUnitAndClose()
    {
        var r1 = new double[,] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        double a = 0.02; // radians
        var r2 = new double[,] { { Math.Cos(a), -Math.Sin(a), 0 }, { Math.Sin(a), Math.Cos(a), 0 }, { 0, 0, 1 } };
        var avg = ArucoPoseMath.AverageRotations([r1, r2]);

        double det = (avg[0, 0] * ((avg[1, 1] * avg[2, 2]) - (avg[1, 2] * avg[2, 1])))
                   - (avg[0, 1] * ((avg[1, 0] * avg[2, 2]) - (avg[1, 2] * avg[2, 0])))
                   + (avg[0, 2] * ((avg[1, 0] * avg[2, 1]) - (avg[1, 1] * avg[2, 0])));
        Assert.InRange(det, 0.9999, 1.0001);
        Assert.InRange(ArucoPoseMath.RotationAngleDeg(avg, r1), 0.3, 0.9); // about half of 1.146 deg
    }
}

public sealed class ArucoBoardPoseEstimatorTests
{
    private static readonly ArucoBoardDefinition Board = new();

    [Fact]
    public void Detect_OnSuppliedTargetImage_FindsAllTwelveMarkersAndSolvesPose()
    {
        using var mat = Cv2.ImRead(ArucoTestScenes.TargetImagePath, ImreadModes.Grayscale);
        Assert.False(mat.Empty());

        // The printed target is 720x940 px; pretend it is a camera frame with plausible D405 intrinsics.
        var intr = new CameraIntrinsics(mat.Width, mat.Height, 430f, 430f, mat.Width * 0.5f, mat.Height * 0.5f, "None", []);
        var frame = ArucoTestScenes.ToFrame(mat, intr);
        var estimator = new ArucoBoardPoseEstimator();

        var det = estimator.Detect(frame, Board);
        Assert.Equal(12, det.BoardMarkersDetected);
        Assert.Equal(12, det.Markers.Count);
        Assert.Equal(Enumerable.Range(0, 12).ToArray(), det.Markers.Select(m => m.Id).OrderBy(i => i).ToArray());
        Assert.True(det.PoseSolved, det.Message);
        Assert.InRange(det.ReprojectionErrorPx, 0.0, 1.0);
        Assert.InRange(det.BoardDistanceMeters, 0.08, 0.50);
    }

    [Fact]
    public void EstimateWorldPose_SyntheticTiltedView_RecoversGroundTruthCameraPose()
    {
        var intr = ArucoTestScenes.Intrinsics();
        var camToWorld = ArucoTestScenes.LookAtCamera(new Vector3(0.03f, -0.02f, 0.38f), ArucoTestScenes.BoardCenterWorld + new Vector3(0f, 0f, 0f), rollDeg: 8);
        var expected = ArucoPoseMath.DescribeCameraPose(camToWorld);
        var frame = ArucoTestScenes.RenderBoardFrame(camToWorld, intr, noiseSigma: 1.0);

        var estimator = new ArucoBoardPoseEstimator();
        var result = estimator.EstimateWorldPose([frame, frame, frame], Board);

        Assert.Equal(12, result.Pose.MarkersDetectedInBestFrame);
        Assert.Equal(12, result.Pose.MarkersTotal);
        Assert.Equal(3, result.Pose.FramesUsed);
        Assert.True(result.Pose.ReprojectionErrorPx < 0.8, $"RMS {result.Pose.ReprojectionErrorPx} px");
        Assert.Empty(result.Pose.Warnings);

        // Camera position / height recovered to a couple of millimetres.
        Assert.True(Vector3.Distance(result.Pose.CameraPositionWorldMeters, expected.PositionMeters) < 0.003f,
            $"got pos {result.Pose.CameraPositionWorldMeters}, expected {expected.PositionMeters}; " +
            $"yaw {result.Pose.CameraYawDeg:F2}/{expected.YawDeg:F2} tilt {result.Pose.CameraTiltFromNadirDeg:F2}/{expected.TiltFromNadirDeg:F2} " +
            $"tiltX {result.Pose.CameraTiltTowardXDeg:F2}/{expected.TiltTowardXDeg:F2} tiltY {result.Pose.CameraTiltTowardYDeg:F2}/{expected.TiltTowardYDeg:F2} " +
            $"rms {result.Pose.ReprojectionErrorPx} dist {result.Pose.MedianBoardDistanceMeters}");
        Assert.InRange(result.Pose.CameraHeightAboveFloorMeters, expected.HeightAboveFloorMeters - 0.003, expected.HeightAboveFloorMeters + 0.003);
        Assert.InRange(Math.Abs(result.Pose.CameraYawDeg - expected.YawDeg), 0, 0.4);
        Assert.InRange(Math.Abs(result.Pose.CameraTiltFromNadirDeg - expected.TiltFromNadirDeg), 0, 0.4);
        Assert.InRange(Math.Abs(result.Pose.CameraTiltTowardXDeg - expected.TiltTowardXDeg), 0, 0.4);
        Assert.InRange(Math.Abs(result.Pose.CameraTiltTowardYDeg - expected.TiltTowardYDeg), 0, 0.4);

        // Persisted transforms are consistent inverses and map the board's floor plane to world Z = 0.
        var camToWorldOut = ArucoPoseMath.ArrayToMatrix(result.Pose.CameraToWorldTransform4x4);
        var worldToCam = ArucoPoseMath.ArrayToMatrix(result.Pose.WorldToCameraTransform4x4);
        var roundTrip = camToWorldOut * worldToCam;
        Assert.Equal(1f, roundTrip.M11, precision: 4);
        Assert.Equal(1f, roundTrip.M44, precision: 4);
        Assert.InRange(roundTrip.M41, -1e-3f, 1e-3f);

        // World frame = flipped board frame (placement identity): every board corner must lie on the floor
        // (Z = 0) inside the printed rectangle X in [0, 0.176], Y in [-0.2365, 0], and in front of the camera.
        var pts = ArucoPoseMath.BuildBoardObjectPoints(Board);
        foreach (int idx in new[] { 0, 5, 23, 47 })
        {
            var raw = pts[idx];
            var boardPt = new Vector3(raw.X, -raw.Y, -raw.Z);
            Assert.InRange(boardPt.Z, -1e-4f, 1e-4f);
            Assert.InRange(boardPt.X, -0.002f, 0.178f);
            Assert.InRange(boardPt.Y, -0.2385f, 0.002f);
            var camPt = Vector3.Transform(boardPt, worldToCam);
            Assert.True(camPt.Z > 0.05f, $"Board corner {idx} must be in front of the camera (z={camPt.Z:F3}).");
        }
        // The estimated camera position equals the ground-truth position to a couple of millimetres.
        Assert.True(Vector3.Distance(result.Pose.CameraPositionWorldMeters, expected.PositionMeters) < 0.003f);

        // Floor plane in camera coordinates agrees with the ground truth camera-to-world transform.
        var gtPlane = ArucoPoseMath.FloorPlaneFromCameraToWorld(camToWorld);
        double dot = Math.Abs(Vector3.Dot(result.FloorPlane.Normal, gtPlane.Normal));
        Assert.True(dot > 0.9999, $"Plane normal dot {dot}");
        Assert.InRange(result.FloorPlane.D, gtPlane.D - 0.003, gtPlane.D + 0.003);
        Assert.Equal(1.0, result.FloorPlane.InlierRatio, precision: 3);
        Assert.True(result.FloorPlane.D > 0, "Plane normal must point toward the camera.");
    }

    [Fact]
    public void EstimateWorldPose_PartialBoard_StillSolvesButWarnsAboutMissingMarkers()
    {
        var intr = ArucoTestScenes.Intrinsics();
        var camToWorld = ArucoTestScenes.LookAtCamera(ArucoTestScenes.BoardCenterWorld + new Vector3(0f, 0f, 0.42f), ArucoTestScenes.BoardCenterWorld);
        using var mat = ArucoTestScenes.RenderBoardMat(camToWorld, intr);
        // Straight-down view at 42 cm above the board centre: marker 11 (bottom-right) projects around
        // x 458..514, y 305..361 px. Masking it leaves 11 of 12 board markers visible.
        ArucoTestScenes.MaskRegion(mat, new Rect(455, 300, 68, 68));
        var frame = ArucoTestScenes.ToFrame(mat, intr);

        var estimator = new ArucoBoardPoseEstimator();
        var result = estimator.EstimateWorldPose([frame], Board);

        Assert.InRange(result.Pose.MarkersDetectedInBestFrame, 6, 11);
        Assert.Contains(result.Pose.Warnings, w => w.Contains("board markers were visible"));
        Assert.InRange(result.Pose.CameraHeightAboveFloorMeters, 0.414, 0.426);
    }

    [Fact]
    public void EstimateWorldPose_NoBoard_ThrowsClearMessage()
    {
        var intr = ArucoTestScenes.Intrinsics();
        using var blank = new Mat(ArucoTestScenes.Height, ArucoTestScenes.Width, MatType.CV_8UC1, new Scalar(80));
        var frame = ArucoTestScenes.ToFrame(blank, intr);
        var estimator = new ArucoBoardPoseEstimator();

        var det = estimator.Detect(frame, Board);
        Assert.False(det.PoseSolved);
        Assert.Equal(0, det.BoardMarkersDetected);
        Assert.Contains("0/12", det.Message);

        var ex = Assert.Throws<InvalidOperationException>(() => estimator.EstimateWorldPose([frame], Board));
        Assert.Contains("not solved", ex.Message);
        Assert.Contains("0/12", ex.Message);
    }

    [Fact]
    public void EstimateWorldPose_BoardPlacement_OffsetsAndRotatesWorldOrigin()
    {
        var intr = ArucoTestScenes.Intrinsics();
        var camToWorld = ArucoTestScenes.LookAtCamera(ArucoTestScenes.BoardCenterWorld + new Vector3(0f, 0f, 0.40f), ArucoTestScenes.BoardCenterWorld);
        var frame = ArucoTestScenes.RenderBoardFrame(camToWorld, intr);
        var estimator = new ArucoBoardPoseEstimator();

        // Board frame moved +100 mm along world X and yawed 90 deg: the camera (which stays above the
        // physical board centre) must appear at world Rz(90)*(0.088, -0.11825, 0.40) + (0.10, 0, 0)
        // = (0.21825, 0.088, 0.40) with yaw ~90 deg in the new world frame.
        var placement = new BoardWorldPlacement(XMeters: 0.10, YawDeg: 90);
        var result = estimator.EstimateWorldPose([frame], Board, placement);

        var expectedPos = new Vector3(0.21825f, 0.088f, 0.40f);
        Assert.True(Vector3.Distance(result.Pose.CameraPositionWorldMeters, expectedPos) < 0.004f,
            $"got {result.Pose.CameraPositionWorldMeters}, expected {expectedPos}");
        Assert.InRange(result.Pose.CameraHeightAboveFloorMeters, 0.397, 0.403);
        double yawErr = Math.Abs(((result.Pose.CameraYawDeg - 90 + 540) % 360) - 180);
        Assert.True(yawErr < 0.5, $"Expected yaw ~90 deg, got {result.Pose.CameraYawDeg:F2}");
    }

    [Fact]
    public void EstimateWorldPose_MultipleFramesWithJitter_AveragesAndReportsSpread()
    {
        var intr = ArucoTestScenes.Intrinsics();
        var poseA = ArucoTestScenes.LookAtCamera(ArucoTestScenes.BoardCenterWorld + new Vector3(0f, 0f, 0.398f), ArucoTestScenes.BoardCenterWorld);
        var poseB = ArucoTestScenes.LookAtCamera(ArucoTestScenes.BoardCenterWorld + new Vector3(0f, 0f, 0.402f), ArucoTestScenes.BoardCenterWorld);
        var frameA = ArucoTestScenes.RenderBoardFrame(poseA, intr);
        var frameB = ArucoTestScenes.RenderBoardFrame(poseB, intr);

        var estimator = new ArucoBoardPoseEstimator();
        var result = estimator.EstimateWorldPose([frameA, frameB], Board);

        Assert.Equal(2, result.Pose.FramesUsed);
        Assert.InRange(result.Pose.CameraHeightAboveFloorMeters, 0.397, 0.403);
        Assert.InRange(result.Pose.TranslationSpreadMm, 0.5, 4.0);
        Assert.InRange(result.Pose.RotationSpreadDeg, 0.0, 1.0);
        Assert.Equal(2, result.FrameDetections.Count);
        Assert.All(result.FrameDetections, d => Assert.True(d.PoseSolved));
    }

    [Fact]
    public void RenderBoardImage_GeneratedBoard_IsDetectedByEstimator()
    {
        var estimator = new ArucoBoardPoseEstimator();
        using var boardImg = estimator.RenderBoardImage(Board, pixelsPerMillimetre: 6, marginMm: 6);
        // The canonical board render is seen by a virtual camera at 0.4 m (approximate: scale image to 848x480).
        using var frameImg = new Mat(ArucoTestScenes.Height, ArucoTestScenes.Width, MatType.CV_8UC1, new Scalar(70));
        double scale = Math.Min((ArucoTestScenes.Width - 40.0) / boardImg.Width, (ArucoTestScenes.Height - 40.0) / boardImg.Height);
        var resized = boardImg.Resize(new Size((int)(boardImg.Width * scale), (int)(boardImg.Height * scale)), 0, 0, InterpolationFlags.Area);
        var roi = new Rect((ArucoTestScenes.Width - resized.Width) / 2, (ArucoTestScenes.Height - resized.Height) / 2, resized.Width, resized.Height);
        using (var dst = new Mat(frameImg, roi)) resized.CopyTo(dst);
        resized.Dispose();

        var frame = ArucoTestScenes.ToFrame(frameImg);
        var det = estimator.Detect(frame, Board);
        Assert.Equal(12, det.BoardMarkersDetected);
        Assert.True(det.PoseSolved, det.Message);
    }
}

public sealed class ArucoVisualizerTests
{
    [Fact]
    public void OverlayAndWorldMap_RenderValidBgraImages_ForSolvedFrame()
    {
        var intr = ArucoTestScenes.Intrinsics();
        var camToWorld = ArucoTestScenes.LookAtCamera(
            ArucoTestScenes.BoardCenterWorld + new Vector3(0.03f, -0.02f, 0.36f),
            ArucoTestScenes.BoardCenterWorld);
        var frame = ArucoTestScenes.RenderBoardFrame(camToWorld, intr);
        var board = ArucoTestScenes.DefaultBoard;
        var estimator = new ArucoBoardPoseEstimator();

        var det = estimator.Detect(frame, board);
        Assert.True(det.PoseSolved, det.Message);

        var overlay = ArucoOverlayRenderer.Render(frame, det, board);
        Assert.Equal(frame.ColorWidth, overlay.Width);
        Assert.Equal(frame.ColorHeight, overlay.Height);
        Assert.Equal(overlay.Width * overlay.Height * 4, overlay.Pixels.Length);
        Assert.True(overlay.Pixels.Distinct().Count() > 20);

        var result = estimator.EstimateWorldPose([frame], board);
        var map = ArucoWorldMapRenderer.Render(result.Pose);
        Assert.Equal(420, map.Width);
        Assert.Equal(420, map.Height);
        Assert.Equal(map.Width * map.Height * 4, map.Pixels.Length);
        Assert.True(map.Pixels.Distinct().Count() > 5);

        // PNG writer round-trips the BGRA buffer.
        string path = Path.Combine(Path.GetTempPath(), $"dimstudio-aruco-map-{Guid.NewGuid():N}.png");
        try
        {
            ArucoImageIo.SavePng(map, path);
            using var readBack = Cv2.ImRead(path, ImreadModes.Unchanged);
            Assert.False(readBack.Empty());
            Assert.Equal(map.Width, readBack.Width);
            Assert.Equal(map.Height, readBack.Height);
        }
        finally
        {
            try { if (File.Exists(path)) File.Delete(path); } catch { /* best-effort temp cleanup */ }
        }
    }

    [Fact]
    public void Overlay_NoBoardFrame_ReturnsBlankFrameWithStatusBanner()
    {
        using var blank = new Mat(ArucoTestScenes.Height, ArucoTestScenes.Width, MatType.CV_8UC1, Scalar.All(40));
        var frame = ArucoTestScenes.ToFrame(blank);
        var board = ArucoTestScenes.DefaultBoard;
        var det = new ArucoBoardPoseEstimator().Detect(frame, board);
        Assert.False(det.PoseSolved);

        var overlay = ArucoOverlayRenderer.Render(frame, det, board);
        Assert.Equal(frame.ColorWidth, overlay.Width);
        Assert.Equal(frame.ColorHeight, overlay.Height);
        Assert.Equal(overlay.Width * overlay.Height * 4, overlay.Pixels.Length);
        // The banner changes pixels in the top-left corner relative to the flat grey background.
        int firstPixel = ((20 * overlay.Width) + 12) * 4;
        Assert.NotEqual(40, overlay.Pixels[firstPixel]);
    }
}

public sealed class ArucoPersistenceTests
{
    [Fact]
    public async Task SqliteCalibrationRepository_RoundTripsProfileWithWorldPose()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"dimstudio-aruco-{Guid.NewGuid():N}");
        try
        {
            Directory.CreateDirectory(tempDir);
            var db = new SqliteDatabase(Path.Combine(tempDir, "test.db"));
            var repo = new SqliteCalibrationRepository(db);

            var camToWorld = ArucoTestScenes.LookAtCamera(new Vector3(0.02f, -0.01f, 0.41f), new Vector3(0.0f, 0.0f, 0.0f), rollDeg: 4);
            var pose = ArucoPoseMath.DescribeCameraPose(camToWorld);
            var board = new ArucoBoardDefinition();
            var worldPose = new WorldPoseCalibration(
                Board: board,
                BoardPlacement: BoardWorldPlacement.Origin,
                CameraToWorldTransform4x4: ArucoPoseMath.MatrixToArray(camToWorld),
                WorldToCameraTransform4x4: ArucoPoseMath.MatrixToArray(ArucoPoseMath.ArrayToMatrix(ArucoPoseMath.MatrixToArray(camToWorld))),
                CameraPositionWorldMeters: pose.PositionMeters,
                CameraYawDeg: pose.YawDeg,
                CameraTiltTowardXDeg: pose.TiltTowardXDeg,
                CameraTiltTowardYDeg: pose.TiltTowardYDeg,
                CameraTiltFromNadirDeg: pose.TiltFromNadirDeg,
                OpticalFrameRollDeg: pose.OpticalFrameRollDeg,
                OpticalFramePitchDeg: pose.OpticalFramePitchDeg,
                OpticalFrameYawDeg: pose.OpticalFrameYawDeg,
                CameraHeightAboveFloorMeters: pose.HeightAboveFloorMeters,
                ReprojectionErrorPx: 0.31,
                MedianBoardDistanceMeters: 0.41,
                FramesCaptured: 8,
                FramesUsed: 8,
                MarkersDetectedInBestFrame: 12,
                MarkersTotal: 12,
                DetectedMarkerIds: Enumerable.Range(0, 12).ToArray(),
                TranslationSpreadMm: 0.42,
                RotationSpreadDeg: 0.08,
                Warnings: [],
                CapturedUtc: DateTimeOffset.UtcNow);

            var plane = ArucoPoseMath.FloorPlaneFromCameraToWorld(camToWorld, 12, 12, 0.0003);
            var profile = new CalibrationProfile(
                Id: Guid.NewGuid(),
                Name: "ArUco-World-Test",
                CameraSerialNumber: "SN-ARUCO-1",
                CreatedUtc: DateTimeOffset.UtcNow,
                Status: CalibrationStatus.FloorDetectedOnly,
                FloorPlane: plane,
                CameraToFloorTransform4x4: worldPose.CameraToWorldTransform4x4,
                MountingNotes: "board on floor",
                WorldReference: WorldReferenceKind.ArUcoMarker,
                FiducialNotes: "DICT_5X5_50 3x4",
                WorldPose: worldPose);

            await repo.SaveAsync(profile);
            var loaded = await repo.GetLatestForCameraAsync("SN-ARUCO-1");

            Assert.NotNull(loaded);
            Assert.Equal(WorldReferenceKind.ArUcoMarker, loaded!.WorldReference);
            Assert.NotNull(loaded.WorldPose);
            Assert.Equal(ArucoDictionaryKind.Dict5X5_50, loaded.WorldPose!.Board.Dictionary);
            Assert.Equal(12, loaded.WorldPose.MarkersDetectedInBestFrame);
            Assert.Equal(0.31, loaded.WorldPose.ReprojectionErrorPx, precision: 6);
            Assert.Equal(profile.CameraToFloorTransform4x4[12], loaded.CameraToFloorTransform4x4[12], precision: 6);
            Assert.Equal(plane.D, loaded.FloorPlane!.D, precision: 6);
        }
        finally
        {
            Microsoft.Data.Sqlite.SqliteConnection.ClearAllPools();
            try
            {
                if (Directory.Exists(tempDir)) Directory.Delete(tempDir, recursive: true);
            }
            catch
            {
                // Best-effort cleanup of temp files (SQLite may still hold the handle briefly).
            }
        }
    }
}
