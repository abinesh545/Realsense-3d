using System.Numerics;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Deterministic, AI-independent foreground segmenter: a depth pixel is foreground when its
/// deprojected 3D point lies above the calibrated floor plane inside the object height band.
/// Includes 2D morphological cleanup and largest-component isolation, then applies operator correction.
/// </summary>
public sealed class GeometricObjectSegmenter : IObjectSegmenter
{
    public string Name => "Geometric depth segmentation";
    public bool IsAiModel => false;
    public bool IsAvailable => true;
    public string StatusMessage => "Deterministic depth/floor foreground segmentation (no AI model).";

    public int CloseRadius { get; init; } = 2;
    public int OpenRadius { get; init; } = 1;
    public bool KeepLargestComponent { get; init; } = true;

    public SegmentationResult Segment(SegmentationRequest request)
    {
        int w = request.DepthWidth;
        int h = request.DepthHeight;

        if (w <= 0 || h <= 0 || request.DepthData.Length < w * h ||
            request.Intrinsics.Fx <= 1e-4f || request.Intrinsics.Fy <= 1e-4f ||
            request.DepthScaleMeters <= 0f)
        {
            return new SegmentationResult(
                Math.Max(0, w), Math.Max(0, h), new bool[Math.Max(0, w * h)],
                Name, false, "Invalid depth frame or intrinsics; empty mask produced.");
        }

        var mask = new bool[w * h];
        var intrinsics = request.Intrinsics;
        float invFx = 1f / intrinsics.Fx;
        float invFy = 1f / intrinsics.Fy;
        float ppx = intrinsics.Ppx;
        float ppy = intrinsics.Ppy;
        float scale = request.DepthScaleMeters;
        var depth = request.DepthData;
        var camToFloor = request.CameraToFloor;
        float minH = (float)request.MinHeightMeters;
        float maxH = (float)request.MaxHeightMeters;

        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            for (int x = 0; x < w; x++)
            {
                ushort raw = depth[row + x];
                if (raw == 0) continue;

                float z = raw * scale;
                if (z < 0.03f || z > 3.0f) continue;

                var pCam = new Vector3((x - ppx) * invFx * z, (y - ppy) * invFy * z, z);
                var pFloor = Vector3.Transform(pCam, camToFloor);
                if (pFloor.Z >= minH && pFloor.Z <= maxH)
                {
                    mask[row + x] = true;
                }
            }
        }

        // Fill pinhole dropouts and remove isolated depth specks.
        if (CloseRadius > 0) mask = SegmentationMaskOps.Close(mask, w, h, CloseRadius);
        if (OpenRadius > 0) mask = SegmentationMaskOps.Open(mask, w, h, OpenRadius);
        if (KeepLargestComponent) mask = SegmentationMaskOps.KeepLargestComponent(mask, w, h);

        mask = SegmentationMaskOps.ApplyCorrection(mask, w, h, request.Correction);

        return new SegmentationResult(
            w, h, mask, Name, IsAiModel,
            "Depth pixels above the calibrated floor plane inside the object height band" +
            (request.Correction is { IsActive: true } c ? $"; operator correction: {c.Describe()}." : "."));
    }
}
