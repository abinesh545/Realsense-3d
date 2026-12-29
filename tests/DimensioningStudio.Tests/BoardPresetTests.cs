using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Vision.Aruco;
using OpenCvSharp;
using OpenCvSharp.Aruco;
using Xunit;

namespace DimensioningStudio.Tests;

/// <summary>
/// The three selectable printed boards (3x4 55 mm, 2x2 90 mm IDs 1–4, single 160 mm ID 1) are detected and
/// their pose recovered against ground truth, using a board image generated from the preset itself.
/// </summary>
public sealed class BoardPresetTests
{
    public static TheoryData<string> PresetKeys()
    {
        var data = new TheoryData<string>();
        foreach (var p in ArucoBoardPresets.All) data.Add(p.Key);
        return data;
    }

    [Fact]
    public void Presets_MatchPrintedGeometry()
    {
        var b2 = ArucoBoardPresets.Grid2x2_90mm.Board;
        Assert.Equal(4, b2.TotalMarkers);
        Assert.Equal(1, b2.FirstMarkerId);
        Assert.Equal(4, b2.LastMarkerId);
        Assert.Equal(0.190, b2.BoardWidthMeters, precision: 6);
        Assert.Equal(0.190, b2.BoardHeightMeters, precision: 6);
        Assert.False(b2.IsBoardMarker(0));
        Assert.True(b2.IsBoardMarker(4));
        Assert.Equal(3, b2.BoardIndexOf(4));

        var b1 = ArucoBoardPresets.Single160mm.Board;
        Assert.Equal(1, b1.TotalMarkers);
        Assert.Equal(1, b1.RequiredMarkers);
        Assert.Equal(0.160, b1.BoardWidthMeters, precision: 6);
        Assert.True(b1.IsBoardMarker(1));
        Assert.False(b1.IsBoardMarker(2));

        Assert.Same(ArucoBoardPresets.Grid3x4_55mm, ArucoBoardPresets.Match(new ArucoBoardDefinition()));
        Assert.Same(ArucoBoardPresets.Grid2x2_90mm, ArucoBoardPresets.Match(b2 with { }));
    }

    [Fact]
    public void Dict5x5_Id1_MatchesThePrintedBigMarkerPattern()
    {
        // Inner 5x5 bits read from big_marker_160mm_A4.pdf (1 = white).
        int[,] expected =
        {
            { 0, 0, 0, 0, 1 },
            { 1, 1, 0, 0, 0 },
            { 0, 0, 0, 0, 1 },
            { 1, 0, 1, 1, 1 },
            { 0, 0, 1, 1, 0 },
        };
        using var dict = CvAruco.GetPredefinedDictionary(PredefinedDictionaryName.Dict5X5_50);
        using var marker = new Mat();
        dict.GenerateImageMarker(1, 7 * 10, marker, 1); // 1-cell border + 5 bits, 10 px per cell
        for (int r = 0; r < 5; r++)
            for (int c = 0; c < 5; c++)
            {
                byte v = marker.At<byte>(((r + 1) * 10) + 5, ((c + 1) * 10) + 5);
                Assert.Equal(expected[r, c], v > 127 ? 1 : 0);
            }
    }

    [Theory]
    [MemberData(nameof(PresetKeys))]
    public void Preset_RenderedTiltedView_RecoversGroundTruthCameraPose(string key)
    {
        var board = ArucoBoardPresets.All.Single(p => p.Key == key).Board;
        var intr = ArucoTestScenes.Intrinsics();
        var center = new Vector3((float)(board.BoardWidthMeters * 0.5), (float)(-board.BoardHeightMeters * 0.5), 0f);
        // Distance scaled so the board fills a similar share of the frame for every preset.
        float dist = (float)(Math.Max(board.BoardWidthMeters, board.BoardHeightMeters) * 1.7);
        var camToWorld = ArucoTestScenes.LookAtCamera(center + new Vector3(0.04f * dist, -0.06f * dist, dist), center, rollDeg: 12);
        var expected = ArucoPoseMath.DescribeCameraPose(camToWorld);

        var estimator = new ArucoBoardPoseEstimator();
        using var gray = RenderPreset(estimator, board, camToWorld, intr);
        var frame = ArucoTestScenes.ToFrame(gray, intr);

        var det = estimator.Detect(frame, board);
        Assert.True(det.PoseSolved, det.Message);
        Assert.Equal(board.TotalMarkers, det.BoardMarkersDetected);

        var result = estimator.EstimateWorldPose([frame, frame], board);
        float err = Vector3.Distance(result.Pose.CameraPositionWorldMeters, expected.PositionMeters);
        Assert.True(err < 0.004f, $"{key}: got {result.Pose.CameraPositionWorldMeters}, expected {expected.PositionMeters} (err {err * 1000:F1} mm)");
        Assert.InRange(Math.Abs(result.Pose.CameraTiltFromNadirDeg - expected.TiltFromNadirDeg), 0, 0.8);
        Assert.InRange(Math.Abs(result.Pose.CameraYawDeg - expected.YawDeg), 0, 0.8);
    }

    [Fact]
    public void WrongBoardSelected_ReportsOtherMarkerIds()
    {
        var b2 = ArucoBoardPresets.Grid2x2_90mm.Board;
        var intr = ArucoTestScenes.Intrinsics();
        var camToWorld = ArucoTestScenes.LookAtCamera(new Vector3(0.095f, -0.095f, 0.33f), new Vector3(0.095f, -0.095f, 0f));
        var estimator = new ArucoBoardPoseEstimator();
        using var gray = RenderPreset(estimator, b2, camToWorld, intr);

        // The 2x2 board (IDs 1–4) is in view but a board with disjoint IDs is selected: the message must name
        // the IDs that were seen so the operator can pick the right preset.
        var disjoint = new ArucoBoardDefinition(MarkersX: 1, MarkersY: 1, MarkerSizeMeters: 0.1, MarkerGapMeters: 0, MinMarkers: 1, FirstMarkerId: 30);
        var det = estimator.Detect(ArucoTestScenes.ToFrame(gray, intr), disjoint);
        Assert.False(det.PoseSolved);
        Assert.Contains("0/1", det.Message);
        Assert.Contains("1,2,3,4", det.Message);
    }

    /// <summary>Projects the preset's generated board image into the virtual camera.</summary>
    private static Mat RenderPreset(ArucoBoardPoseEstimator estimator, ArucoBoardDefinition board, Matrix4x4 camToWorld, Core.Camera.CameraIntrinsics intr)
    {
        const int ppmm = 6, marginMm = 10;
        using var src = estimator.RenderBoardImage(board, ppmm, marginMm);
        float m = marginMm * ppmm;
        float wPx = (float)(board.BoardWidthMeters * 1000 * ppmm);
        float hPx = (float)(board.BoardHeightMeters * 1000 * ppmm);
        Point2f[] srcCorners = [new(m, m), new(m + wPx, m), new(m + wPx, m + hPx), new(m, m + hPx)];
        float w = (float)board.BoardWidthMeters, h = (float)board.BoardHeightMeters;
        Vector3[] world = [new(0, 0, 0), new(w, 0, 0), new(w, -h, 0), new(0, -h, 0)];
        var dst = new Point2f[4];
        for (int i = 0; i < 4; i++)
            Assert.True(ArucoTestScenes.TryProject(world[i], camToWorld, intr, out dst[i]));
        using var hm = Cv2.GetPerspectiveTransform(srcCorners, dst);
        var outMat = new Mat(ArucoTestScenes.Height, ArucoTestScenes.Width, MatType.CV_8UC1, new Scalar(70));
        Cv2.WarpPerspective(src, outMat, hm, new Size(ArucoTestScenes.Width, ArucoTestScenes.Height),
            InterpolationFlags.Linear, BorderTypes.Constant, new Scalar(70));
        return outMat;
    }
}
