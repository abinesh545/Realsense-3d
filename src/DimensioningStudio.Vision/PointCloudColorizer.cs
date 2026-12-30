using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Vision;

/// <summary>
/// Generates deterministic RGB display colors for a point cloud based on depth or elevation.
/// </summary>
public static class PointCloudColorizer
{
    public static (byte R, byte G, byte B) DepthToRgb(float value, float minValue, float maxValue)
    {
        float range = MathF.Max(0.01f, maxValue - minValue);
        float t = Math.Clamp((value - minValue) / range, 0f, 1f);
        float r = Math.Clamp(1.5f - MathF.Abs((4f * t) - 3f), 0f, 1f);
        float g = Math.Clamp(1.5f - MathF.Abs((4f * t) - 2f), 0f, 1f);
        float b = Math.Clamp(1.5f - MathF.Abs((4f * t) - 1f), 0f, 1f);
        return ((byte)(r * 255f), (byte)(g * 255f), (byte)(b * 255f));
    }

    public static byte[] ComputeDisplayColors(PointCloudData cloud, PointCloudColorMode mode)
    {
        if (mode == PointCloudColorMode.RgbColor && cloud.ColorsRgb.Length == cloud.PointCount * 3)
        {
            return cloud.ColorsRgb;
        }

        var result = new byte[cloud.PointCount * 3];
        if (cloud.PointCount == 0) return result;

        if (mode == PointCloudColorMode.ElevationZ)
        {
            // Camera frame: +Y is down, so negate Y to show vertical elevation nicely before floor calibration.
            float minElev = -cloud.MaxBoundsMeters.Y;
            float maxElev = -cloud.MinBoundsMeters.Y;
            for (int i = 0; i < cloud.PointCount; i++)
            {
                var (r, g, b) = DepthToRgb(-cloud.Points[i].Y, minElev, maxElev);
                int idx = i * 3;
                result[idx] = r;
                result[idx + 1] = g;
                result[idx + 2] = b;
            }
        }
        else
        {
            float minZ = cloud.MinBoundsMeters.Z;
            float maxZ = cloud.MaxBoundsMeters.Z;
            for (int i = 0; i < cloud.PointCount; i++)
            {
                var (r, g, b) = DepthToRgb(cloud.Points[i].Z, minZ, maxZ);
                int idx = i * 3;
                result[idx] = r;
                result[idx + 1] = g;
                result[idx + 2] = b;
            }
        }

        return result;
    }
}
