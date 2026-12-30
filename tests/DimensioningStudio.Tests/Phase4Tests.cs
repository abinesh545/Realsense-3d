using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

public sealed class RectangularMeasurementTests
{
    private static (PointCloudData Cloud, CalibrationProfile Calibration, CameraIntrinsics Intrinsics) BuildSceneWithRotatedBox(
        float boxL,
        float boxW,
        float boxH,
        float yawDegrees,
        bool addStraySpecks = false,
        bool addSmallerSecondCluster = false,
        float boxOffsetX = 0f)
    {
        float heightAboveFloor = 0.45f;
        float rad = (180f - 12f) * MathF.PI / 180f;
        var floorToCam = Matrix4x4.CreateRotationX(rad) * Matrix4x4.CreateTranslation(0, 0, heightAboveFloor);

        var pts = new List<Vector3>();

        // Dense floor grid (Z = 0 in floor space).
        for (int ix = -15; ix <= 15; ix++)
        {
            for (int iy = -15; iy <= 15; iy++)
            {
                pts.Add(Vector3.Transform(new Vector3(ix * 0.025f, iy * 0.025f, 0f), floorToCam));
            }
        }

        // Rotated rectangular box top surface.
        var boxRot = Matrix4x4.CreateRotationZ(yawDegrees * MathF.PI / 180f);
        for (int ix = 0; ix <= 20; ix++)
        {
            for (int iy = 0; iy <= 14; iy++)
            {
                float lx = (ix / 20f - 0.5f) * boxL;
                float ly = (iy / 14f - 0.5f) * boxW;
                var fp = Vector3.Transform(new Vector3(lx, ly, boxH), boxRot) + new Vector3(boxOffsetX, 0, 0);
                pts.Add(Vector3.Transform(fp, floorToCam));
            }
        }

        if (addStraySpecks)
        {
            // Isolated noise specks floating high above box that must be filtered out.
            pts.Add(Vector3.Transform(new Vector3(0.05f, 0.02f, boxH + 0.18f), floorToCam));
            pts.Add(Vector3.Transform(new Vector3(-0.08f, -0.04f, boxH + 0.22f), floorToCam));
            pts.Add(Vector3.Transform(new Vector3(0.32f, 0.28f, 0.14f), floorToCam));
        }

        if (addSmallerSecondCluster)
        {
            // Small secondary clutter cluster (6x6) further away that must be ignored.
            for (int ix = 0; ix < 6; ix++)
            {
                for (int iy = 0; iy < 6; iy++)
                {
                    var fp = new Vector3(0.30f + ix * 0.01f, 0.25f + iy * 0.01f, 0.06f);
                    pts.Add(Vector3.Transform(fp, floorToCam));
                }
            }
        }

        var cloud = new PointCloudData
        {
            Points = pts.ToArray(),
            ColorsRgb = new byte[pts.Count * 3],
            SourceWidth = 848,
            SourceHeight = 480,
            SampledPixelCount = pts.Count,
            FilteredOutCount = 0,
            PixelStride = 1,
            MinBoundsMeters = Vector3.Zero,
            MaxBoundsMeters = Vector3.Zero,
            MeanDepthMeters = 0.40f,
            GenerationMilliseconds = 0,
            TimestampUtc = DateTimeOffset.UtcNow,
            CameraSerialNumber = "TEST-OBB",
            IsSimulated = true
        };

        var calibrator = new FloorCalibrator();
        var plane = calibrator.EstimateFloorPlane(cloud, new RansacPlaneOptions(MinInlierRatio: 0.40));
        var camToFloor = calibrator.BuildCameraToFloorTransform(plane);

        var profile = new CalibrationProfile(
            Id: Guid.NewGuid(),
            Name: "TestCal",
            CameraSerialNumber: "TEST-OBB",
            CreatedUtc: DateTimeOffset.UtcNow,
            Status: CalibrationStatus.Validated,
            FloorPlane: plane,
            CameraToFloorTransform4x4: FloorCalibrator.MatrixToArray(camToFloor),
            MountingNotes: null);

        var intrinsics = new CameraIntrinsics(848, 480, 440f, 440f, 424f, 240f, "None", []);
        return (cloud, profile, intrinsics);
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(35f)]
    [InlineData(72f)]
    public void MeasureObject_RotatedRectangularBox_IsRotationInvariant(float yawDeg)
    {
        var (cloud, cal, intr) = BuildSceneWithRotatedBox(0.240f, 0.160f, 0.120f, yawDeg);
        var engine = new DimensionMeasurementEngine();

        var result = engine.MeasureObject(cloud, cal, intr, null);

        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.InRange(result.LengthMm, 236, 244);
        Assert.InRange(result.WidthMm, 156, 164);
        Assert.InRange(result.HeightMm, 116, 124);
        Assert.NotNull(result.BoundingBox);
        Assert.Equal(8, result.BoundingBox!.CornersCameraMeters.Length);
        Assert.InRange(result.BoundingBoxVolumeLitres, 4.3, 4.9); // 0.24*0.16*0.12 = 4.608 L
    }

    [Fact]
    public void MeasureObject_RemovesOutliersAndIgnoresSmallerClutterCluster()
    {
        var (cloud, cal, intr) = BuildSceneWithRotatedBox(
            0.220f, 0.140f, 0.100f, yawDegrees: 18f,
            addStraySpecks: true, addSmallerSecondCluster: true);
        var engine = new DimensionMeasurementEngine();

        var result = engine.MeasureObject(cloud, cal, intr, null);

        Assert.True(result.IsValid, result.ValidationNotes);
        Assert.InRange(result.LengthMm, 215, 225);
        Assert.InRange(result.WidthMm, 135, 145);
        Assert.InRange(result.HeightMm, 96, 104);
        Assert.Contains(result.Quality!.Warnings, w => w.Contains("2 separate clusters"));
    }

    [Fact]
    public void MeasureObject_FlagsBoundaryTruncation_WhenObjectNearImageEdge()
    {
        // Shift box strongly in +X so it touches the right border of the 848x480 image.
        var (cloud, cal, intr) = BuildSceneWithRotatedBox(0.220f, 0.140f, 0.100f, yawDegrees: 0f, boxOffsetX: 0.30f);
        var engine = new DimensionMeasurementEngine();

        var result = engine.MeasureObject(cloud, cal, intr, null);

        Assert.False(result.IsValid);
        Assert.False(result.Quality!.IsBoundaryComplete);
        Assert.Contains(result.Quality.Warnings, w => w.Contains("boundary"));
    }

    [Fact]
    public void MeasureObject_InsufficientDataOrEmptyFloor_ReturnsInvalidResult()
    {
        var (cloud, cal, intr) = BuildSceneWithRotatedBox(0.0f, 0.0f, 0.0f, yawDegrees: 0f);
        var engine = new DimensionMeasurementEngine();

        var result = engine.MeasureObject(cloud, cal, intr, null);

        Assert.False(result.IsValid);
        Assert.Equal(0, result.LengthMm);
        Assert.Null(result.BoundingBox);
    }

    [Fact]
    public void MeasureObject_WithoutCalibration_RefusesToProduceDimensions()
    {
        var (cloud, cal, intr) = BuildSceneWithRotatedBox(0.20f, 0.15f, 0.10f, yawDegrees: 0f);
        var uncalibrated = cal with { Status = CalibrationStatus.NotCalibrated };
        var engine = new DimensionMeasurementEngine();

        var result = engine.MeasureObject(cloud, uncalibrated, intr, null);

        Assert.False(result.IsValid);
        Assert.Null(result.BoundingBox);
    }
}
