using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Removes the printed ArUco calibration board from measurement clouds. The board's high-contrast pattern
/// produces speckled stereo depth that rises 10–30 mm above the floor and would otherwise merge with a
/// nearby object. Only points that are both over the board footprint (plus a paper margin) and low
/// (below <see cref="DefaultMaxHeightMeters"/>) are removed, so an object placed on the board stays measurable.
/// </summary>
public static class CalibrationTargetMask
{
    public const double DefaultMarginMeters = 0.025;
    public const double DefaultMaxHeightMeters = 0.035;

    public static PointCloudData RemoveBoard(
        PointCloudData cloud,
        Matrix4x4 cameraToWorld,
        WorldPoseCalibration? pose,
        double marginMeters = DefaultMarginMeters,
        double maxHeightMeters = DefaultMaxHeightMeters)
    {
        if (pose is null || cloud.PointCount == 0) return cloud;

        // World -> board frame (board occupies X in [0, W], Y in [-H, 0], Z = 0).
        var worldToBoard = ArucoPoseMath.ToRowVectorMatrix(
            ArucoPoseMath.InvertRigid(ArucoPoseMath.BoardPlacementMatrix(pose.BoardPlacement)));
        float w = (float)pose.Board.BoardWidthMeters, h = (float)pose.Board.BoardHeightMeters;
        float m = (float)marginMeters, zMax = (float)maxHeightMeters;

        var keep = new List<int>(cloud.PointCount);
        for (int i = 0; i < cloud.Points.Length; i++)
        {
            var pw = Vector3.Transform(cloud.Points[i], cameraToWorld);
            var pb = Vector3.Transform(pw, worldToBoard);
            bool overBoard = pb.X >= -m && pb.X <= w + m && pb.Y >= -h - m && pb.Y <= m;
            if (!(overBoard && pw.Z < zMax)) keep.Add(i);
        }

        if (keep.Count == cloud.PointCount) return cloud;

        bool hasColors = cloud.ColorsRgb.Length >= cloud.PointCount * 3;
        var pts = new Vector3[keep.Count];
        var cols = hasColors ? new byte[keep.Count * 3] : [];
        for (int k = 0; k < keep.Count; k++)
        {
            int i = keep[k];
            pts[k] = cloud.Points[i];
            if (hasColors)
            {
                cols[(k * 3) + 0] = cloud.ColorsRgb[(i * 3) + 0];
                cols[(k * 3) + 1] = cloud.ColorsRgb[(i * 3) + 1];
                cols[(k * 3) + 2] = cloud.ColorsRgb[(i * 3) + 2];
            }
        }

        return new PointCloudData
        {
            Points = pts,
            ColorsRgb = cols,
            SourceWidth = cloud.SourceWidth,
            SourceHeight = cloud.SourceHeight,
            SampledPixelCount = cloud.SampledPixelCount,
            FilteredOutCount = cloud.FilteredOutCount + (cloud.PointCount - keep.Count),
            PixelStride = cloud.PixelStride,
            MinBoundsMeters = cloud.MinBoundsMeters,
            MaxBoundsMeters = cloud.MaxBoundsMeters,
            MeanDepthMeters = cloud.MeanDepthMeters,
            GenerationMilliseconds = cloud.GenerationMilliseconds,
            TimestampUtc = cloud.TimestampUtc,
            CameraSerialNumber = cloud.CameraSerialNumber,
            IsSimulated = cloud.IsSimulated
        };
    }
}
