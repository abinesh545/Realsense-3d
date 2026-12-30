using DimensioningStudio.Core.Camera;
using DimensioningStudio.Measurement.Silhouette;

namespace DimensioningStudio.Measurement;

/// <summary>Live placement check of one camera: is the bag fully inside this camera's image?</summary>
public sealed record PlacementCheck(
    bool HasObject,
    bool TouchesEdge,
    IReadOnlyList<string> Edges,
    double AreaPercentage,
    bool[] Outline,
    int Width,
    int Height)
{
    public bool IsGood => HasObject && !TouchesEdge;

    public string Describe(string cameraLabel) =>
        !HasObject ? $"{cameraLabel}: no object seen — place the bag in the measuring area."
        : TouchesEdge ? $"{cameraLabel}: bag cut off at the {string.Join(" and ", Edges)} edge — move it towards the centre."
        : $"{cameraLabel}: bag fully visible ({AreaPercentage:F0}% of the image).";
}

/// <summary>
/// Live placement guide: the object's outline against the empty scene (the Silhouette method's cut-out), drawn green
/// when the bag is fully inside the camera's image and red when it touches the image border — a bag cut off by the
/// image edge cannot be measured by any method. Only for the live view; measuring never uses it.
/// </summary>
public static class PlacementGuide
{
    /// <summary>Smaller blobs than this (share of the image) are not an object.</summary>
    public const double MinObjectPercentage = 0.4;

    /// <summary>Object pixels this close to the image border count as touching it.</summary>
    public const int BorderMarginPx = 3;

    /// <summary>Null when the frame cannot be checked (no empty scene for this camera, or a different image size).</summary>
    public static PlacementCheck? Analyze(BackgroundModel model, CapturedFrameSet frame)
    {
        int w = frame.DepthWidth, h = frame.DepthHeight;
        if (w != model.Width || h != model.Height || frame.DepthData.Length < w * h) return null;

        int n = w * h;
        var depth = new float[n];
        float scale = frame.DepthScaleMeters;
        for (int i = 0; i < n; i++) depth[i] = frame.DepthData[i] * scale;

        var fg = SilhouetteMeasurementService.ExtractSilhouette(model, depth, frame, w, h, out _);
        int count = 0;
        bool top = false, bottom = false, left = false, right = false;
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            for (int x = 0; x < w; x++)
            {
                if (!fg[row + x]) continue;
                count++;
                if (y < BorderMarginPx) top = true;
                if (y >= h - BorderMarginPx) bottom = true;
                if (x < BorderMarginPx) left = true;
                if (x >= w - BorderMarginPx) right = true;
            }
        }

        double pct = 100.0 * count / n;
        bool has = pct >= MinObjectPercentage;
        var edges = new List<string>();
        if (has)
        {
            if (top) edges.Add("top");
            if (bottom) edges.Add("bottom");
            if (left) edges.Add("left");
            if (right) edges.Add("right");
        }

        // Outline = object pixels with a background 4-neighbour.
        var outline = new bool[n];
        if (has)
        {
            for (int y = 0; y < h; y++)
            {
                for (int x = 0; x < w; x++)
                {
                    int i = (y * w) + x;
                    if (!fg[i]) continue;
                    if (x == 0 || y == 0 || x == w - 1 || y == h - 1 || !fg[i - 1] || !fg[i + 1] || !fg[i - w] || !fg[i + w])
                        outline[i] = true;
                }
            }
        }
        return new PlacementCheck(has, edges.Count > 0, edges, pct, outline, w, h);
    }

    /// <summary>
    /// A copy of the frame with the outline painted into the colour image (green = fully visible, red = cut off),
    /// 2 px thick. Returns the frame unchanged when the colour image is not aligned to the depth image.
    /// </summary>
    public static CapturedFrameSet Paint(CapturedFrameSet frame, PlacementCheck check)
    {
        if (!check.HasObject || frame.ColorWidth != check.Width || frame.ColorHeight != check.Height || frame.ColorFormat != CameraPixelFormat.Bgr24)
            return frame;
        var color = (byte[])frame.ColorData.Clone();
        (byte b, byte g, byte r) = check.TouchesEdge ? ((byte)40, (byte)40, (byte)235) : ((byte)70, (byte)220, (byte)60);
        int w = check.Width, h = check.Height;
        for (int y = 0; y < h; y++)
        {
            for (int x = 0; x < w; x++)
            {
                if (!check.Outline[(y * w) + x]) continue;
                for (int dy = 0; dy <= 1; dy++)
                {
                    for (int dx = 0; dx <= 1; dx++)
                    {
                        int xx = Math.Min(w - 1, x + dx), yy = Math.Min(h - 1, y + dy);
                        int p = (yy * frame.ColorStride) + (xx * 3);
                        color[p] = b;
                        color[p + 1] = g;
                        color[p + 2] = r;
                    }
                }
            }
        }
        return new CapturedFrameSet
        {
            SerialNumber = frame.SerialNumber, SourceKind = frame.SourceKind, FrameNumber = frame.FrameNumber, TimestampUtc = frame.TimestampUtc,
            ColorData = color, ColorWidth = frame.ColorWidth, ColorHeight = frame.ColorHeight, ColorStride = frame.ColorStride, ColorFormat = frame.ColorFormat,
            DepthData = frame.DepthData, DepthWidth = frame.DepthWidth, DepthHeight = frame.DepthHeight, DepthScaleMeters = frame.DepthScaleMeters,
            IsDepthAlignedToColor = frame.IsDepthAlignedToColor, ColorIntrinsics = frame.ColorIntrinsics, DepthIntrinsics = frame.DepthIntrinsics,
            Quality = frame.Quality, MeasuredFps = frame.MeasuredFps, ExposureMicroseconds = frame.ExposureMicroseconds, Gain = frame.Gain
        };
    }
}
