using System.Diagnostics;
using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Vision;

/// <summary>
/// Deprojects synchronized RGB-D frames into metric 3D point clouds using camera intrinsics.
/// Performs range clipping, optional local depth-jump outlier rejection, and stride decimation.
/// Coordinate convention (camera frame): +X right, +Y down, +Z forward away from lens (meters).
/// </summary>
public sealed class PointCloudGenerator : IPointCloudGenerator
{
    public Vector3 DeprojectPixel(int pixelX, int pixelY, float depthMeters, CameraIntrinsics intrinsics)
    {
        float x = (pixelX - intrinsics.Ppx) / intrinsics.Fx * depthMeters;
        float y = (pixelY - intrinsics.Ppy) / intrinsics.Fy * depthMeters;
        return new Vector3(x, y, depthMeters);
    }

    public PointCloudData Generate(CapturedFrameSet frame, PointCloudGenerationOptions? options = null)
    {
        var opts = options ?? new PointCloudGenerationOptions();
        int width = frame.DepthWidth;
        int height = frame.DepthHeight;
        var depth = frame.DepthData;
        var intrinsics = frame.DepthIntrinsics;

        if (width <= 0 || height <= 0 || depth.Length == 0 ||
            intrinsics.Fx <= 1e-4f || intrinsics.Fy <= 1e-4f || frame.DepthScaleMeters <= 0f)
        {
            return PointCloudData.Empty;
        }

        var sw = Stopwatch.StartNew();

        int stride = Math.Max(1, opts.PixelStride);
        int estimatedMax = ((width + stride - 1) / stride) * ((height + stride - 1) / stride);

        // Automatically increase stride if the configured cap would otherwise be exceeded.
        if (opts.MaxPointCount > 0 && estimatedMax > opts.MaxPointCount)
        {
            double scale = Math.Sqrt((double)estimatedMax / opts.MaxPointCount);
            stride = Math.Max(stride, (int)Math.Ceiling(stride * scale));
            estimatedMax = ((width + stride - 1) / stride) * ((height + stride - 1) / stride);
        }

        var points = new List<Vector3>(Math.Min(estimatedMax, Math.Max(1, opts.MaxPointCount)));
        var colors = new List<byte>(points.Capacity * 3);

        float scaleMeters = frame.DepthScaleMeters;
        float minZ = (float)Math.Max(0.01, opts.MinDistanceMeters);
        float maxZ = (float)Math.Max(minZ + 0.05, opts.MaxDistanceMeters);
        float invFx = 1.0f / intrinsics.Fx;
        float invFy = 1.0f / intrinsics.Fy;
        float ppx = intrinsics.Ppx;
        float ppy = intrinsics.Ppy;
        float jumpThresh = (float)Math.Max(0.005, opts.DepthJumpThresholdMeters);

        bool canMapColor = frame.ColorData.Length > 0 && frame.ColorWidth > 0 && frame.ColorHeight > 0;
        bool sameSize = canMapColor && frame.ColorWidth == width && frame.ColorHeight == height;
        float colorScaleX = canMapColor ? (float)frame.ColorWidth / width : 1f;
        float colorScaleY = canMapColor ? (float)frame.ColorHeight / height : 1f;
        bool isBgr = frame.ColorFormat == CameraPixelFormat.Bgr24;

        int sampled = 0;
        int filtered = 0;

        float minX = float.MaxValue, minY = float.MaxValue, minDepth = float.MaxValue;
        float maxX = float.MinValue, maxY = float.MinValue, maxDepth = float.MinValue;
        double sumZ = 0;

        for (int y = 0; y < height; y += stride)
        {
            int dRow = y * width;
            int cy = sameSize ? y : Math.Clamp((int)(y * colorScaleY), 0, Math.Max(0, frame.ColorHeight - 1));
            int cRow = cy * frame.ColorStride;

            for (int x = 0; x < width; x += stride)
            {
                sampled++;
                ushort raw = depth[dRow + x];
                if (raw == 0)
                {
                    filtered++;
                    continue;
                }

                float z = raw * scaleMeters;
                if (!float.IsFinite(z) || z < minZ || z > maxZ)
                {
                    filtered++;
                    continue;
                }

                if (opts.EnableOutlierFilter && IsIsolatedDepthJump(depth, width, height, x, y, z, scaleMeters, jumpThresh))
                {
                    filtered++;
                    continue;
                }

                float px = (x - ppx) * invFx * z;
                float py = (y - ppy) * invFy * z;

                points.Add(new Vector3(px, py, z));
                sumZ += z;

                if (px < minX) minX = px;
                if (py < minY) minY = py;
                if (z < minDepth) minDepth = z;
                if (px > maxX) maxX = px;
                if (py > maxY) maxY = py;
                if (z > maxDepth) maxDepth = z;

                if (canMapColor)
                {
                    int cx = sameSize ? x : Math.Clamp((int)(x * colorScaleX), 0, frame.ColorWidth - 1);
                    int cp = cRow + (cx * 3);
                    if (cp + 2 < frame.ColorData.Length)
                    {
                        if (isBgr)
                        {
                            colors.Add(frame.ColorData[cp + 2]); // R
                            colors.Add(frame.ColorData[cp + 1]); // G
                            colors.Add(frame.ColorData[cp]);     // B
                        }
                        else
                        {
                            colors.Add(frame.ColorData[cp]);     // R
                            colors.Add(frame.ColorData[cp + 1]); // G
                            colors.Add(frame.ColorData[cp + 2]); // B
                        }
                    }
                    else
                    {
                        colors.Add(180); colors.Add(195); colors.Add(210);
                    }
                }
                else
                {
                    colors.Add(180); colors.Add(195); colors.Add(210);
                }

                if (opts.MaxPointCount > 0 && points.Count >= opts.MaxPointCount)
                {
                    goto Done;
                }
            }
        }

    Done:
        sw.Stop();

        if (points.Count == 0)
        {
            return new PointCloudData
            {
                Points = [],
                ColorsRgb = [],
                SourceWidth = width,
                SourceHeight = height,
                SampledPixelCount = sampled,
                FilteredOutCount = filtered,
                PixelStride = stride,
                MinBoundsMeters = Vector3.Zero,
                MaxBoundsMeters = Vector3.Zero,
                MeanDepthMeters = 0,
                GenerationMilliseconds = Math.Round(sw.Elapsed.TotalMilliseconds, 2),
                TimestampUtc = frame.TimestampUtc,
                CameraSerialNumber = frame.SerialNumber,
                IsSimulated = frame.SourceKind == CameraSourceKind.Simulated
            };
        }

        return new PointCloudData
        {
            Points = points.ToArray(),
            ColorsRgb = colors.ToArray(),
            SourceWidth = width,
            SourceHeight = height,
            SampledPixelCount = sampled,
            FilteredOutCount = filtered,
            PixelStride = stride,
            MinBoundsMeters = new Vector3(minX, minY, minDepth),
            MaxBoundsMeters = new Vector3(maxX, maxY, maxDepth),
            MeanDepthMeters = (float)(sumZ / points.Count),
            GenerationMilliseconds = Math.Round(sw.Elapsed.TotalMilliseconds, 2),
            TimestampUtc = frame.TimestampUtc,
            CameraSerialNumber = frame.SerialNumber,
            IsSimulated = frame.SourceKind == CameraSourceKind.Simulated
        };
    }

    private static bool IsIsolatedDepthJump(
        ushort[] depth,
        int width,
        int height,
        int x,
        int y,
        float centerZ,
        float scaleMeters,
        float thresholdMeters)
    {
        int closeNeighbors = 0;
        int validNeighbors = 0;

        for (int dy = -1; dy <= 1; dy++)
        {
            int ny = y + dy;
            if (ny < 0 || ny >= height) continue;
            int row = ny * width;
            for (int dx = -1; dx <= 1; dx++)
            {
                if (dx == 0 && dy == 0) continue;
                int nx = x + dx;
                if (nx < 0 || nx >= width) continue;
                ushort raw = depth[row + nx];
                if (raw == 0) continue;
                validNeighbors++;
                if (MathF.Abs((raw * scaleMeters) - centerZ) <= thresholdMeters)
                {
                    closeNeighbors++;
                }
            }
        }

        // Reject isolated flying pixels along sharp depth discontinuities.
        return validNeighbors == 0 || closeNeighbors < 2;
    }
}
