using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

/// <summary>
/// ArUco world frame vs. depth floor: the PnP floor can be offset/tilted from the depth floor by more than the
/// 12 mm object threshold. These tests pin the refinement that snaps Z = 0 to the depth floor and the board mask.
/// </summary>
public class WorldCalibrationRefinementTests
{
    // Camera 0.58 m above a floor seen straight down: floor plane in camera frame is z = 0.58 (normal toward camera = -Z).
    private const float CameraHeight = 0.58f;

    private static PointCloudData Cloud(IEnumerable<Vector3> pts)
    {
        var arr = pts.ToArray();
        return new PointCloudData
        {
            Points = arr, ColorsRgb = [], SourceWidth = 848, SourceHeight = 480, SampledPixelCount = arr.Length,
            FilteredOutCount = 0, PixelStride = 1, MinBoundsMeters = Vector3.Zero, MaxBoundsMeters = Vector3.Zero,
            MeanDepthMeters = 0, GenerationMilliseconds = 0, TimestampUtc = DateTimeOffset.UtcNow,
            CameraSerialNumber = "test", IsSimulated = true
        };
    }

    private static IEnumerable<Vector3> Floor(float depth)
    {
        for (float x = -0.30f; x <= 0.30f; x += 0.01f)
            for (float y = -0.20f; y <= 0.20f; y += 0.01f)
                yield return new Vector3(x, y, depth);
    }

    /// <summary>Camera-to-world for a camera looking straight down from <paramref name="height"/> (world +Z up).</summary>
    private static Matrix4x4 LookDown(float height, float tiltDeg = 0f)
    {
        // camera X -> world X, camera Y (down in image) -> world -Y, camera Z (forward) -> world -Z
        var m = new Matrix4x4(
            1, 0, 0, 0,
            0, -1, 0, 0,
            0, 0, -1, 0,
            0, 0, height, 1);
        return tiltDeg == 0 ? m : m * Matrix4x4.CreateRotationX(tiltDeg * MathF.PI / 180f);
    }

    [Fact]
    public void Refine_snaps_world_z0_to_the_depth_floor_and_keeps_origin_xy()
    {
        // ArUco thinks the floor is 8 mm lower and tilted 1 degree relative to where depth sees it.
        var aruco = LookDown(CameraHeight + 0.008f, tiltDeg: 1.0f);
        var plane = ArucoPoseMath.FloorPlaneFromCameraToWorld(aruco);
        var cloud = Cloud(Floor(CameraHeight));

        // Before refinement the depth floor is visibly off Z = 0 at the edges.
        float worstBefore = cloud.Points.Max(p => MathF.Abs(Vector3.Transform(p, aruco).Z));
        Assert.True(worstBefore > 0.008f);

        var r = ArucoDepthFloorRefiner.Refine(aruco, plane, cloud);

        Assert.True(r.Applied, r.Message);
        float worstAfter = cloud.Points.Max(p => MathF.Abs(Vector3.Transform(p, r.CameraToWorld).Z));
        Assert.True(worstAfter < 0.001f, $"floor still {worstAfter * 1000:F2} mm off Z = 0");
        Assert.InRange(r.FloorPlane.CameraHeightMeters, CameraHeight - 0.001, CameraHeight + 0.001);

        // A box top 150 mm above the floor measures 150 mm after refinement.
        var boxTop = new Vector3(0.05f, 0.02f, CameraHeight - 0.150f);
        Assert.InRange(Vector3.Transform(boxTop, r.CameraToWorld).Z, 0.149f, 0.151f);
    }

    [Fact]
    public void Refine_keeps_aruco_frame_when_depth_disagrees_wildly()
    {
        var aruco = LookDown(CameraHeight);
        var plane = ArucoPoseMath.FloorPlaneFromCameraToWorld(aruco);
        var cloud = Cloud(Floor(CameraHeight - 0.035f)); // 35 mm offset: inside the search band and offset limit -> refined
        var far = Cloud(Floor(CameraHeight - 0.20f));    // nothing near the board plane -> keep the ArUco frame

        Assert.True(ArucoDepthFloorRefiner.Refine(aruco, plane, cloud).Applied);
        var r = ArucoDepthFloorRefiner.Refine(aruco, plane, far);
        Assert.False(r.Applied);
        Assert.Equal(aruco, r.CameraToWorld);
    }

    [Fact]
    public void Board_mask_removes_low_board_noise_but_keeps_objects_on_the_board()
    {
        var camToWorld = LookDown(CameraHeight);
        var board = new ArucoBoardDefinition();
        var pose = new WorldPoseCalibration(
            board, BoardWorldPlacement.Origin, ArucoPoseMath.MatrixToArray(camToWorld), ArucoPoseMath.MatrixToArray(camToWorld),
            Vector3.Zero, 0, 0, 0, 0, 0, 0, 0, CameraHeight, 0, CameraHeight, 1, 1, 12, 12, [], 0, 0, [], DateTimeOffset.UtcNow);

        // World point -> camera point for this look-down camera: (x, y, z) -> (x, -y, H - z).
        Vector3 Cam(float x, float y, float z) => new(x, -y, CameraHeight - z);
        var speckleOnBoard = Cam(0.08f, -0.10f, 0.020f);  // board noise 20 mm up, inside footprint
        var boxOnBoard = Cam(0.08f, -0.10f, 0.120f);      // object standing on the board
        var floorNoiseOffBoard = Cam(0.40f, 0.10f, 0.020f); // outside the footprint: left to the separator

        var filtered = CalibrationTargetMask.RemoveBoard(Cloud([speckleOnBoard, boxOnBoard, floorNoiseOffBoard]), camToWorld, pose);

        Assert.DoesNotContain(speckleOnBoard, filtered.Points);
        Assert.Contains(boxOnBoard, filtered.Points);
        Assert.Contains(floorNoiseOffBoard, filtered.Points);
    }
}
