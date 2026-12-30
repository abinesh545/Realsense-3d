using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Applies the 3D crop box to a single camera's frames: every depth pixel whose world point (floor / ArUco frame)
/// lies outside the box is cleared, so the single-camera pipeline only sees what the operator selected.
/// Floor pixels (world Z below 2 cm) are always kept: the pipeline needs the floor around the object.
/// </summary>
public static class RegionDepthMask
{
    public const float FloorKeepMeters = 0.02f;

    public static List<CapturedFrameSet> Apply(IReadOnlyList<CapturedFrameSet> frames, Matrix4x4 cameraToWorld, MeasurementRegion region, out int clearedPixels)
    {
        clearedPixels = 0;
        var output = new List<CapturedFrameSet>(frames.Count);
        foreach (var f in frames)
        {
            var intr = f.DepthIntrinsics;
            int w = f.DepthWidth, h = f.DepthHeight;
            float sx = intr.Width > 0 ? (float)intr.Width / w : 1f, sy = intr.Height > 0 ? (float)intr.Height / h : 1f;
            var depth = (ushort[])f.DepthData.Clone();
            int cleared = 0;
            for (int y = 0; y < h; y++)
            {
                for (int x = 0; x < w; x++)
                {
                    int i = (y * w) + x;
                    if (depth[i] == 0) continue;
                    float d = depth[i] * f.DepthScaleMeters;
                    float u = x * sx, v = y * sy;
                    var pc = new Vector3((u - intr.Ppx) / intr.Fx * d, (v - intr.Ppy) / intr.Fy * d, d);
                    var pw = Vector3.Transform(pc, cameraToWorld);
                    // The floor (anywhere) is kept: the single pipeline re-fits the floor plane from it.
                    if (pw.Z > FloorKeepMeters && !region.Contains(pw))
                    {
                        depth[i] = 0;
                        cleared++;
                    }
                }
            }
            clearedPixels = Math.Max(clearedPixels, cleared);
            output.Add(new CapturedFrameSet
            {
                SerialNumber = f.SerialNumber, SourceKind = f.SourceKind, FrameNumber = f.FrameNumber, TimestampUtc = f.TimestampUtc,
                ColorData = f.ColorData, ColorWidth = f.ColorWidth, ColorHeight = f.ColorHeight, ColorStride = f.ColorStride, ColorFormat = f.ColorFormat,
                DepthData = depth, DepthWidth = w, DepthHeight = h, DepthScaleMeters = f.DepthScaleMeters, IsDepthAlignedToColor = f.IsDepthAlignedToColor,
                ColorIntrinsics = f.ColorIntrinsics, DepthIntrinsics = f.DepthIntrinsics, Quality = f.Quality, MeasuredFps = f.MeasuredFps
            });
        }
        return output;
    }
}
