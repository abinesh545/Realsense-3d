using System.Numerics;

namespace DimensioningStudio.Core.Vision;

/// <summary>
/// Coloring mode for rendering a 3D point cloud.
/// </summary>
public enum PointCloudColorMode
{
    RgbColor,
    DepthColormap,
    ElevationZ,
    /// <summary>World mode: floor, board, outside the crop box and candidate object in distinct colours; measured parts by role.</summary>
    Role,
    /// <summary>Each camera's points in that camera's colour (shows overlap and misalignment).</summary>
    PerCamera
}

/// <summary>
/// Configurable options controlling metric point-cloud generation and filtering.
/// </summary>
public sealed record PointCloudGenerationOptions(
    int PixelStride = 4,
    double MinDistanceMeters = 0.05,
    double MaxDistanceMeters = 1.50,
    int MaxPointCount = 40_000,
    bool EnableOutlierFilter = false,
    double DepthJumpThresholdMeters = 0.04);

/// <summary>
/// A metric 3D point cloud in the camera (or floor-aligned) right-handed coordinate system.
/// Positions are expressed in meters; Colors are packed BGR24/RGB24 byte triplets (RGB order: R,G,B).
/// </summary>
public sealed class PointCloudData
{
    public required Vector3[] Points { get; init; }
    public required byte[] ColorsRgb { get; init; }
    public required int SourceWidth { get; init; }
    public required int SourceHeight { get; init; }
    public required int SampledPixelCount { get; init; }
    public required int FilteredOutCount { get; init; }
    public required int PixelStride { get; init; }
    public required Vector3 MinBoundsMeters { get; init; }
    public required Vector3 MaxBoundsMeters { get; init; }
    public required float MeanDepthMeters { get; init; }
    public required double GenerationMilliseconds { get; init; }
    public required DateTimeOffset TimestampUtc { get; init; }
    public required string CameraSerialNumber { get; init; }
    public required bool IsSimulated { get; init; }

    public int PointCount => Points.Length;
    public Vector3 SizeMeters => MaxBoundsMeters - MinBoundsMeters;

    public static readonly PointCloudData Empty = new()
    {
        Points = [],
        ColorsRgb = [],
        SourceWidth = 0,
        SourceHeight = 0,
        SampledPixelCount = 0,
        FilteredOutCount = 0,
        PixelStride = 1,
        MinBoundsMeters = Vector3.Zero,
        MaxBoundsMeters = Vector3.Zero,
        MeanDepthMeters = 0,
        GenerationMilliseconds = 0,
        TimestampUtc = DateTimeOffset.UtcNow,
        CameraSerialNumber = string.Empty,
        IsSimulated = false
    };
}

/// <summary>
/// Generates metric 3D point clouds from synchronized RGB-D frames using camera intrinsics.
/// </summary>
public interface IPointCloudGenerator
{
    PointCloudData Generate(Camera.CapturedFrameSet frame, PointCloudGenerationOptions? options = null);
    Vector3 DeprojectPixel(int pixelX, int pixelY, float depthMeters, Camera.CameraIntrinsics intrinsics);
}
