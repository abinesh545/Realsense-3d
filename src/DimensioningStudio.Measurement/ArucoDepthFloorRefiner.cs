using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>Outcome of snapping an ArUco (RGB/PnP) world frame onto the depth-measured floor.</summary>
public sealed record DepthFloorRefinement(
    bool Applied,
    Matrix4x4 CameraToWorld,
    FloorPlaneParameters FloorPlane,
    double OffsetAtBoardMm,
    double TiltCorrectionDeg,
    double FloorRmsMm,
    double FloorInlierPercent,
    string Message);

/// <summary>
/// The ArUco board gives a repeatable world origin, X/Y axes and yaw, but its floor plane comes from the
/// colour image (PnP). Objects are measured from the depth stream, and at D405 working distances the depth
/// floor sits several millimetres above/below and slightly tilted relative to that PnP plane. With a 12 mm
/// "above floor" threshold that mismatch turns large floor areas (and the board itself) into "object" points
/// and the measurement explodes. This refiner keeps the ArUco origin/yaw and replaces Z = 0 with the floor
/// plane fitted (RANSAC + least squares) to the depth points that lie near the ArUco floor.
/// </summary>
public static class ArucoDepthFloorRefiner
{
    public static DepthFloorRefinement Refine(
        Matrix4x4 arucoCameraToWorld,
        FloorPlaneParameters arucoPlane,
        PointCloudData depthCloud,
        double searchBandMeters = 0.045,
        double ransacThresholdMeters = 0.005,
        double maxTiltCorrectionDeg = 6.0,
        double maxOffsetMeters = 0.04)
    {
        DepthFloorRefinement Keep(string why) =>
            new(false, arucoCameraToWorld, arucoPlane, 0, 0, 0, 0, why);

        // 1. Depth points close to the ArUco floor (floor + board, excludes object tops).
        var near = new List<Vector3>(depthCloud.PointCount);
        foreach (var p in depthCloud.Points)
        {
            float z = Vector3.Transform(p, arucoCameraToWorld).Z;
            if (MathF.Abs(z) <= searchBandMeters) near.Add(p);
        }

        if (near.Count < 300)
            return Keep($"Depth floor refinement skipped: only {near.Count} depth points near the board plane.");

        // 2. Robust plane fit in the camera frame.
        FloorPlaneParameters plane;
        try
        {
            var subset = new PointCloudData
            {
                Points = near.ToArray(),
                ColorsRgb = [],
                SourceWidth = depthCloud.SourceWidth,
                SourceHeight = depthCloud.SourceHeight,
                SampledPixelCount = near.Count,
                FilteredOutCount = 0,
                PixelStride = depthCloud.PixelStride,
                MinBoundsMeters = Vector3.Zero,
                MaxBoundsMeters = Vector3.Zero,
                MeanDepthMeters = 0,
                GenerationMilliseconds = 0,
                TimestampUtc = depthCloud.TimestampUtc,
                CameraSerialNumber = depthCloud.CameraSerialNumber,
                IsSimulated = depthCloud.IsSimulated
            };
            plane = new FloorCalibrator().EstimateFloorPlane(subset, new RansacPlaneOptions(
                MaxIterations: 600,
                DistanceThresholdMeters: ransacThresholdMeters,
                MinInlierRatio: 0.35,
                MinPointsRequired: 200,
                RandomSeed: 12345));
        }
        catch (Exception ex)
        {
            return Keep($"Depth floor refinement skipped: {ex.Message}");
        }

        var n = Vector3.Normalize(plane.Normal);           // toward the camera (D > 0)
        float d = (float)plane.D;

        // ArUco world axes / origin expressed in camera coordinates (row-vector M: columns = world axes).
        var m = arucoCameraToWorld;
        var arucoX = new Vector3(m.M11, m.M21, m.M31);
        var arucoZ = new Vector3(m.M13, m.M23, m.M33);
        if (!Matrix4x4.Invert(m, out var worldToCam))
            return Keep("Depth floor refinement skipped: ArUco transform is not invertible.");
        var originCam = Vector3.Transform(Vector3.Zero, worldToCam);

        double tiltDeg = Math.Acos(Math.Clamp(Vector3.Dot(n, Vector3.Normalize(arucoZ)), -1f, 1f)) * 180.0 / Math.PI;
        float originDist = Vector3.Dot(n, originCam) + d; // signed distance of board origin above the depth floor
        if (tiltDeg > maxTiltCorrectionDeg || MathF.Abs(originDist) > maxOffsetMeters)
        {
            return Keep(
                $"Depth floor disagrees too much with the ArUco plane (tilt {tiltDeg:F1}°, offset {originDist * 1000:F0} mm); " +
                "kept the ArUco plane. Check that the board lies flat on the floor.");
        }

        // 3. New world frame: Z = depth floor normal, X = ArUco X projected onto that floor, origin = board origin on that floor.
        var x = arucoX - (Vector3.Dot(arucoX, n) * n);
        if (x.LengthSquared() < 1e-8f)
            return Keep("Depth floor refinement skipped: degenerate board X axis.");
        x = Vector3.Normalize(x);
        var y = Vector3.Normalize(Vector3.Cross(n, x));
        var origin = originCam - (originDist * n);

        var refined = new Matrix4x4(
            x.X, y.X, n.X, 0f,
            x.Y, y.Y, n.Y, 0f,
            x.Z, y.Z, n.Z, 0f,
            -Vector3.Dot(origin, x), -Vector3.Dot(origin, y), -Vector3.Dot(origin, n), 1f);

        return new DepthFloorRefinement(
            Applied: true,
            CameraToWorld: refined,
            FloorPlane: plane,
            OffsetAtBoardMm: originDist * 1000.0,
            TiltCorrectionDeg: tiltDeg,
            FloorRmsMm: plane.RmsErrorMeters * 1000.0,
            FloorInlierPercent: plane.InlierRatio * 100.0,
            Message:
                $"Floor snapped to depth: board-origin offset {originDist * 1000:+0.0;-0.0} mm, tilt correction {tiltDeg:F2}°, " +
                $"floor RMS {plane.RmsErrorMeters * 1000:F1} mm ({plane.InlierRatio * 100:F0}% inliers). ArUco origin/yaw kept.");
    }
}
