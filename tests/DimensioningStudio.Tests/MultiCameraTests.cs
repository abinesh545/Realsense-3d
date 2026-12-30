using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

/// <summary>Per-camera calibration bookkeeping, camera preferences and 6-DoF / relative pose math.</summary>
public sealed class MultiCameraTests
{
    private static CalibrationProfile Profile(string serial, string name = "p") => new(
        Id: Guid.NewGuid(),
        Name: name,
        CameraSerialNumber: serial,
        CreatedUtc: DateTimeOffset.UtcNow,
        Status: CalibrationStatus.FloorDetectedOnly,
        FloorPlane: null,
        CameraToFloorTransform4x4: ArucoPoseMath.MatrixToArray(Matrix4x4.Identity),
        MountingNotes: null);

    [Fact]
    public void ActiveCalibration_KeepsOneProfilePerCamera_AndFollowsTheSelectedCamera()
    {
        var svc = new ActiveCalibrationService();
        int changes = 0;
        svc.ActiveProfileChanged += (_, _) => changes++;

        svc.SelectCamera("A");
        var a = Profile("A");
        var b = Profile("B");
        svc.SetActiveProfile(a);
        svc.SetProfile("B", b); // second camera: registered, does not replace the primary's profile

        Assert.Same(a, svc.ActiveProfile);
        Assert.Same(b, svc.GetProfile("b"));
        Assert.Equal(2, svc.ProfilesByCamera.Count);

        svc.SelectCamera("B");
        Assert.Same(b, svc.ActiveProfile);

        svc.SelectCamera("C"); // uncalibrated camera: another camera's pose must not be used
        Assert.Null(svc.ActiveProfile);

        svc.SelectCamera("A");
        Assert.Same(a, svc.ActiveProfile);
        Assert.True(changes >= 4);
    }

    [Fact]
    public void CameraPreferences_AssignStableSlotsAndLabels()
    {
        var s = new AppSettings();
        var p1 = s.GetOrAddCamera("262422272263");
        var p2 = s.GetOrAddCamera("262622274776");
        Assert.Same(p1, s.GetOrAddCamera("262422272263"));
        Assert.Equal("CAM 1", p1.Label);
        Assert.Equal("CAM 2", p2.Label);
        Assert.Equal(1, s.CameraIndexOf("262622274776"));
        Assert.Equal(-1, s.CameraIndexOf("unknown"));
        Assert.Equal(848, p2.ToStreamProfileConfig().ColorWidth);
    }

    [Fact]
    public void WorldMap_DrawsEveryCameraInItsColour()
    {
        var board = ArucoBoardPresets.Grid2x2_90mm.Board;
        var center = new Vector3(0.095f, -0.095f, 0f);
        var estimator = new DimensioningStudio.Vision.Aruco.ArucoBoardPoseEstimator();
        WorldPoseCalibration PoseFor(Vector3 eye)
        {
            var camToWorld = ArucoTestScenes.LookAtCamera(eye, center);
            using var src = estimator.RenderBoardImage(board, 6, 10);
            // Reuse the preset renderer path through a real solve so the pose record is fully populated.
            var intr = ArucoTestScenes.Intrinsics();
            using var gray = new OpenCvSharp.Mat(ArucoTestScenes.Height, ArucoTestScenes.Width, OpenCvSharp.MatType.CV_8UC1, new OpenCvSharp.Scalar(70));
            float m = 60, w = 190 * 6, h = 190 * 6;
            OpenCvSharp.Point2f[] s = [new(m, m), new(m + w, m), new(m + w, m + h), new(m, m + h)];
            Vector3[] world = [new(0, 0, 0), new(0.19f, 0, 0), new(0.19f, -0.19f, 0), new(0, -0.19f, 0)];
            var d = new OpenCvSharp.Point2f[4];
            for (int i = 0; i < 4; i++) Assert.True(ArucoTestScenes.TryProject(world[i], camToWorld, intr, out d[i]));
            using var hm = OpenCvSharp.Cv2.GetPerspectiveTransform(s, d);
            OpenCvSharp.Cv2.WarpPerspective(src, gray, hm, gray.Size(), OpenCvSharp.InterpolationFlags.Linear, OpenCvSharp.BorderTypes.Constant, new OpenCvSharp.Scalar(70));
            var frame = ArucoTestScenes.ToFrame(gray, intr);
            return estimator.EstimateWorldPose([frame, frame], board).Pose;
        }

        var a = PoseFor(center + new Vector3(-0.15f, -0.05f, 0.32f));
        var b = PoseFor(center + new Vector3(0.18f, 0.04f, 0.34f));
        var img = DimensioningStudio.Vision.Aruco.ArucoWorldMapRenderer.Render(
        [
            new("CAM 1", a, 0x0B, 0x9E, 0xF5),
            new("CAM 2", b, 0xFA, 0x8B, 0xA7)
        ]);
        Assert.Equal(420 * 420 * 4, img.Pixels.Length);

        bool HasColour(byte bl, byte g, byte r)
        {
            for (int i = 0; i < img.Pixels.Length; i += 4)
                if (img.Pixels[i] == bl && img.Pixels[i + 1] == g && img.Pixels[i + 2] == r) return true;
            return false;
        }
        Assert.True(HasColour(0x0B, 0x9E, 0xF5), "CAM 1 colour missing");
        Assert.True(HasColour(0xFA, 0x8B, 0xA7), "CAM 2 colour missing");
    }

    [Fact]
    public void Euler_And_RelativePose_MatchKnownCameras()
    {
        // Camera A: 60 cm above the board looking straight down. Camera B: 40 cm to +X, same height, tilted.
        var center = new Vector3(0.095f, -0.095f, 0f);
        var a = ArucoTestScenes.LookAtCamera(center + new Vector3(0.001f, 0, 0.6f), center);
        var b = ArucoTestScenes.LookAtCamera(center + new Vector3(0.4f, 0, 0.6f), center);

        var (rollA, pitchA, _) = ArucoPoseMath.EulerZyxDeg(a);
        Assert.InRange(Math.Abs(Math.Abs(rollA) - 180), 0, 1.0); // looking down = optical axis flipped
        Assert.InRange(Math.Abs(pitchA), 0, 1.0);

        var (t, baseline, rot) = ArucoPoseMath.RelativePose(a, b);
        Assert.Equal(0.399, baseline, precision: 2);
        Assert.Equal(baseline, t.Length(), precision: 4);
        double expected = Math.Atan2(0.4, 0.6) * 180 / Math.PI; // B is turned toward the same look-at point
        Assert.InRange(rot, expected - 1.5, expected + 1.5);

        var (_, selfBaseline, selfRot) = ArucoPoseMath.RelativePose(a, a);
        Assert.InRange(selfBaseline, 0, 1e-5);
        Assert.InRange(selfRot, 0, 0.1);
    }
}
