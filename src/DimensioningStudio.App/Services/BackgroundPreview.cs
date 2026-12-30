using DimensioningStudio.Core.Camera;
using DimensioningStudio.Measurement;

namespace DimensioningStudio.App.Services;

/// <summary>Live-preview side of image subtraction. Never used for measuring, only for what the operator sees.</summary>
public static class BackgroundPreview
{
    /// <summary>
    /// The frame with its static scene removed from the depth image and dimmed in the colour image. Returns the
    /// original frame when subtraction is off or the saved empty scene does not fit this view.
    /// </summary>
    public static CapturedFrameSet Subtract(IBackgroundService? service, CapturedFrameSet frame, bool dimColor)
    {
        if (service?.ActiveFor(frame.SerialNumber) is not { } model) return frame;
        var match = BackgroundSubtractor.Match(model, frame);
        if (!match.IsUsable) return frame;
        var cleared = BackgroundSubtractor.ClearBackground(frame, match.Mask);
        if (!dimColor || frame.ColorWidth != frame.DepthWidth || frame.ColorHeight != frame.DepthHeight || !frame.IsDepthAlignedToColor)
            return cleared;

        var color = (byte[])frame.ColorData.Clone();
        int w = frame.ColorWidth;
        for (int y = 0; y < frame.ColorHeight; y++)
        {
            int row = y * frame.ColorStride;
            for (int x = 0; x < w; x++)
            {
                // Pixels without depth cannot be judged; they stay dim so only confirmed new surfaces stand out.
                if (cleared.DepthData[(y * w) + x] != 0) continue;
                int p = row + (x * 3);
                color[p] = (byte)(color[p] >> 2);
                color[p + 1] = (byte)(color[p + 1] >> 2);
                color[p + 2] = (byte)(color[p + 2] >> 2);
            }
        }
        return new CapturedFrameSet
        {
            SerialNumber = frame.SerialNumber, SourceKind = frame.SourceKind, FrameNumber = frame.FrameNumber, TimestampUtc = frame.TimestampUtc,
            ColorData = color, ColorWidth = w, ColorHeight = frame.ColorHeight, ColorStride = frame.ColorStride, ColorFormat = frame.ColorFormat,
            DepthData = cleared.DepthData, DepthWidth = frame.DepthWidth, DepthHeight = frame.DepthHeight, DepthScaleMeters = frame.DepthScaleMeters,
            IsDepthAlignedToColor = true, ColorIntrinsics = frame.ColorIntrinsics, DepthIntrinsics = frame.DepthIntrinsics,
            Quality = frame.Quality, MeasuredFps = frame.MeasuredFps
        };
    }
}
