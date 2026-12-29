using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Vision.Aruco;

namespace DimensioningStudio.Measurement;

/// <summary>Result of the one-step ArUco board world calibration used by Master Calibration and the probe.</summary>
public sealed record WorldCalibrationOutcome(
    ArucoWorldPoseResult Aruco,
    DepthFloorRefinement Refinement,
    WorldPoseCalibration Pose,
    FloorPlaneParameters FloorPlane,
    double[] CameraToWorldTransform4x4)
{
    /// <summary>Builds the calibration profile that Measurement Studio consumes.</summary>
    public CalibrationProfile ToProfile(string name, CapturedFrameSet sample, StreamProfileConfig? config, string? notes = null) => new(
        Id: Guid.NewGuid(),
        Name: name,
        CameraSerialNumber: sample.SerialNumber,
        CreatedUtc: DateTimeOffset.UtcNow,
        Status: CalibrationStatus.WorldCalibrated,
        FloorPlane: FloorPlane,
        CameraToFloorTransform4x4: CameraToWorldTransform4x4,
        MountingNotes: notes,
        Intrinsics: sample.DepthIntrinsics,
        DepthConfig: config,
        WorldReference: WorldReferenceKind.ArUcoMarker,
        FiducialNotes: Pose.Board.Describe(),
        ValidationResult: null,
        FramesAveraged: Pose.FramesUsed,
        WorldPose: Pose);
}

/// <summary>
/// ArUco board world calibration: PnP board pose (origin, X/Y, yaw) followed by depth floor refinement
/// (Z = 0 is where the depth sensor sees the floor). One implementation for the app and the probe.
/// </summary>
public sealed class WorldCalibrationService
{
    private readonly ArucoBoardPoseEstimator _estimator;
    private readonly IPointCloudGenerator _generator;

    public WorldCalibrationService(ArucoBoardPoseEstimator estimator, IPointCloudGenerator generator)
    {
        _estimator = estimator;
        _generator = generator;
    }

    public WorldCalibrationOutcome Calibrate(
        IReadOnlyList<CapturedFrameSet> frames,
        ArucoBoardDefinition board,
        BoardWorldPlacement? placement = null,
        bool refineFloorWithDepth = true)
    {
        var aruco = _estimator.EstimateWorldPose(frames, board, placement);

        var cloudOpts = new PointCloudGenerationOptions(
            PixelStride: 4, MinDistanceMeters: 0.05, MaxDistanceMeters: 1.5, MaxPointCount: 30_000, EnableOutlierFilter: true);
        var points = new List<Vector3>();
        foreach (var f in frames.TakeLast(Math.Min(frames.Count, 4)))
            points.AddRange(_generator.Generate(f, cloudOpts).Points);
        var cloud = new PointCloudData
        {
            Points = points.ToArray(),
            ColorsRgb = [],
            SourceWidth = frames[0].DepthWidth,
            SourceHeight = frames[0].DepthHeight,
            SampledPixelCount = points.Count,
            FilteredOutCount = 0,
            PixelStride = cloudOpts.PixelStride,
            MinBoundsMeters = Vector3.Zero,
            MaxBoundsMeters = Vector3.Zero,
            MeanDepthMeters = 0,
            GenerationMilliseconds = 0,
            TimestampUtc = DateTimeOffset.UtcNow,
            CameraSerialNumber = frames[0].SerialNumber,
            IsSimulated = frames[0].SourceKind == CameraSourceKind.Simulated
        };

        var refinement = refineFloorWithDepth
            ? ArucoDepthFloorRefiner.Refine(aruco.CameraToWorld, aruco.FloorPlane, cloud)
            : new DepthFloorRefinement(false, aruco.CameraToWorld, aruco.FloorPlane, 0, 0, 0, 0, "Depth floor refinement disabled.");

        var pose = aruco.Pose;
        if (refinement.Applied)
        {
            var camToWorld = refinement.CameraToWorld;
            Matrix4x4.Invert(camToWorld, out var worldToCam);
            var cam = ArucoPoseMath.DescribeCameraPose(camToWorld);
            pose = pose with
            {
                CameraToWorldTransform4x4 = ArucoPoseMath.MatrixToArray(camToWorld),
                WorldToCameraTransform4x4 = ArucoPoseMath.MatrixToArray(worldToCam),
                CameraPositionWorldMeters = cam.PositionMeters,
                CameraYawDeg = cam.YawDeg,
                CameraTiltTowardXDeg = cam.TiltTowardXDeg,
                CameraTiltTowardYDeg = cam.TiltTowardYDeg,
                CameraTiltFromNadirDeg = cam.TiltFromNadirDeg,
                OpticalFrameRollDeg = cam.OpticalFrameRollDeg,
                OpticalFramePitchDeg = cam.OpticalFramePitchDeg,
                OpticalFrameYawDeg = cam.OpticalFrameYawDeg,
                CameraHeightAboveFloorMeters = cam.HeightAboveFloorMeters
            };
        }
        else
        {
            pose = pose with { Warnings = [.. pose.Warnings, refinement.Message] };
        }

        return new WorldCalibrationOutcome(
            aruco, refinement, pose, refinement.FloorPlane, ArucoPoseMath.MatrixToArray(refinement.CameraToWorld));
    }
}
