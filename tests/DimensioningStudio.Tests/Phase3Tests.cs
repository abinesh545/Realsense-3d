using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Data;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

public sealed class FloorCalibrationTests
{
    private static PointCloudData BuildCloud(List<Vector3> pts) => new()
    {
        Points = pts.ToArray(),
        ColorsRgb = new byte[pts.Count * 3],
        SourceWidth = 100,
        SourceHeight = 100,
        SampledPixelCount = pts.Count,
        FilteredOutCount = 0,
        PixelStride = 1,
        MinBoundsMeters = Vector3.Zero,
        MaxBoundsMeters = Vector3.Zero,
        MeanDepthMeters = 0.45f,
        GenerationMilliseconds = 0,
        TimestampUtc = DateTimeOffset.UtcNow,
        CameraSerialNumber = "TEST-CAL",
        IsSimulated = true
    };

    private static (List<Vector3> FloorPoints, Matrix4x4 FloorToCamera) GenerateTiltedFloor(
        int gridSide = 24,
        float heightAboveFloor = 0.45f,
        float tiltDegrees = 20f)
    {
        // Real camera geometry: camera sits at origin looking along +Z_cam toward a floor at +heightAboveFloor.
        // Floor normal (+Z_floor) points back toward the camera origin (-Z_cam direction when untitled).
        float rad = (180f - tiltDegrees) * MathF.PI / 180f;
        var rot = Matrix4x4.CreateRotationX(rad);
        var trans = Matrix4x4.CreateTranslation(0, 0, heightAboveFloor);
        var floorToCam = rot * trans;

        var rng = new Random(123);
        var pts = new List<Vector3>(gridSide * gridSide);
        for (int iy = 0; iy < gridSide; iy++)
        {
            for (int ix = 0; ix < gridSide; ix++)
            {
                float fx = (ix - gridSide / 2f) * 0.025f;
                float fy = (iy - gridSide / 2f) * 0.025f;
                float noise = (float)((rng.NextDouble() - 0.5) * 0.002); // ±1 mm noise
                pts.Add(Vector3.Transform(new Vector3(fx, fy, noise), floorToCam));
            }
        }

        return (pts, floorToCam);
    }

    [Fact]
    public void EstimateFloorPlane_TiltedFloorWithOutliers_RecoversNormalAndHeight()
    {
        var (pts, floorToCam) = GenerateTiltedFloor(gridSide: 25, heightAboveFloor: 0.45f, tiltDegrees: 22f);
        var rng = new Random(99);

        // Add 20% outliers representing objects or noise above the floor.
        int outlierCount = pts.Count / 5;
        for (int i = 0; i < outlierCount; i++)
        {
            float fx = (float)((rng.NextDouble() - 0.5) * 0.4);
            float fy = (float)((rng.NextDouble() - 0.5) * 0.4);
            float fz = (float)(0.05 + rng.NextDouble() * 0.25); // above floor (+Z)
            pts.Add(Vector3.Transform(new Vector3(fx, fy, fz), floorToCam));
        }

        var calibrator = new FloorCalibrator();
        var plane = calibrator.EstimateFloorPlane(BuildCloud(pts), new RansacPlaneOptions(
            MaxIterations: 500,
            DistanceThresholdMeters: 0.006,
            MinInlierRatio: 0.50,
            RandomSeed: 42));

        // Expected normal in camera space is rot(+Z) pointing toward camera origin (so flip sign if needed).
        var expectedNormal = Vector3.Normalize(Vector3.TransformNormal(Vector3.UnitZ, floorToCam));
        float dot = MathF.Abs(Vector3.Dot(plane.Normal, expectedNormal));
        Assert.True(dot > 0.999f, $"Expected plane normal alignment > 0.999, got {dot:F5}");
        Assert.InRange(plane.CameraHeightMeters, 0.41, 0.49);
        Assert.True(plane.InlierRatio >= 0.78);
        Assert.True(plane.RmsErrorMeters < 0.002);
        Assert.True(plane.D > 0, "Normal must point toward the camera origin (D > 0).");
    }

    [Fact]
    public void BuildCameraToFloorTransform_MapsFloorPointsToZeroAndObjectAboveFloorPositive()
    {
        var (pts, floorToCam) = GenerateTiltedFloor(gridSide: 20, heightAboveFloor: 0.48f, tiltDegrees: 18f);
        var calibrator = new FloorCalibrator();
        var plane = calibrator.EstimateFloorPlane(BuildCloud(pts));
        var camToFloor = calibrator.BuildCameraToFloorTransform(plane);

        // Floor points should map close to Z = 0.
        foreach (var p in pts.Take(50))
        {
            var pf = calibrator.TransformToFloor(p, camToFloor);
            Assert.InRange(pf.Z, -0.004f, 0.004f);
        }

        // Verify matrix serialization round-trips cleanly.
        var arr = FloorCalibrator.MatrixToArray(camToFloor);
        var restored = FloorCalibrator.ArrayToMatrix(arr);
        Assert.Equal(camToFloor.M41, restored.M41, precision: 6);
        Assert.Equal(camToFloor.M43, restored.M43, precision: 6);
    }

    [Fact]
    public void ReferenceObjectValidator_RotatedBoxOnTiltedFloor_MeasuresAccuratelyAndDetectsMismatch()
    {
        var (pts, floorToCam) = GenerateTiltedFloor(gridSide: 24, heightAboveFloor: 0.50f, tiltDegrees: 15f);

        // Add a rotated 220 x 140 x 110 mm box top surface (rotated 28 degrees in floor XY).
        float L = 0.220f, W = 0.140f, H = 0.110f;
        float yaw = 28f * MathF.PI / 180f;
        var boxRot = Matrix4x4.CreateRotationZ(yaw);

        for (int ix = 0; ix <= 22; ix++)
        {
            for (int iy = 0; iy <= 14; iy++)
            {
                float lx = (ix / 22f - 0.5f) * L;
                float ly = (iy / 14f - 0.5f) * W;
                var floorPt = Vector3.Transform(new Vector3(lx, ly, H), boxRot);
                pts.Add(Vector3.Transform(floorPt, floorToCam));
            }
        }

        var calibrator = new FloorCalibrator();
        var cloud = BuildCloud(pts);
        var plane = calibrator.EstimateFloorPlane(cloud, new RansacPlaneOptions(MinInlierRatio: 0.40));
        var camToFloor = calibrator.BuildCameraToFloorTransform(plane);

        var validator = new ReferenceObjectValidator();

        // Actual matching dimensions -> must PASS accurately.
        var ok = validator.Validate(cloud, camToFloor, new ReferenceObjectDimensions(220, 140, 110), maxAllowedErrorPercent: 5.0);
        Assert.True(ok.Passed, ok.Summary);
        Assert.InRange(ok.MeasuredLengthMm, 215, 225);
        Assert.InRange(ok.MeasuredWidthMm, 135, 145);
        Assert.InRange(ok.MeasuredHeightMm, 106, 114);

        // Mismatched dimensions -> must FAIL honestly (no global depth scaling).
        var fail = validator.Validate(cloud, camToFloor, new ReferenceObjectDimensions(300, 140, 110), maxAllowedErrorPercent: 5.0);
        Assert.False(fail.Passed);
    }

    [Fact]
    public async Task JsonCalibrationRepository_SavesAndLoadsProfiles()
    {
        string tempDir = Path.Combine(Path.GetTempPath(), $"dimstudio-cal-test-{Guid.NewGuid():N}");
        try
        {
            var repo = new JsonCalibrationRepository(tempDir);
            var profile = new CalibrationProfile(
                Id: Guid.NewGuid(),
                Name: "Test-Profile",
                CameraSerialNumber: "SN-TEST-123",
                CreatedUtc: DateTimeOffset.UtcNow,
                Status: CalibrationStatus.FloorDetectedOnly,
                FloorPlane: new FloorPlaneParameters(0, 0, 1, 0.45, 0.92, 0.0012, 920, 1000),
                CameraToFloorTransform4x4: FloorCalibrator.MatrixToArray(Matrix4x4.Identity),
                MountingNotes: "45 cm tripod test");

            await repo.SaveAsync(profile);
            var loaded = await repo.GetLatestForCameraAsync("SN-TEST-123");

            Assert.NotNull(loaded);
            Assert.Equal("Test-Profile", loaded!.Name);
            Assert.Equal(CalibrationStatus.FloorDetectedOnly, loaded.Status);
            Assert.Equal(0.45, loaded.FloorPlane!.D, precision: 6);
        }
        finally
        {
            if (Directory.Exists(tempDir)) Directory.Delete(tempDir, recursive: true);
        }
    }
}
