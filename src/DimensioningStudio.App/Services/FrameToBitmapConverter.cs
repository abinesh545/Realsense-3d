using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.App.Services;

/// <summary>
/// High-throughput helper converting CapturedFrameSet RGB/depth arrays into WPF WriteableBitmaps
/// on the UI thread with minimal allocations and a perceptual Turbo-like depth colormap.
/// </summary>
public static class FrameToBitmapConverter
{
    private static readonly byte[] DepthLut = BuildTurboColormapLut();

    public static void UpdateColorBitmap(ref WriteableBitmap? target, CapturedFrameSet frame)
    {
        if (frame.ColorWidth <= 0 || frame.ColorHeight <= 0 || frame.ColorData.Length == 0)
            return;

        if (target is null || target.PixelWidth != frame.ColorWidth || target.PixelHeight != frame.ColorHeight)
        {
            target = new WriteableBitmap(frame.ColorWidth, frame.ColorHeight, 96, 96, PixelFormats.Bgr24, null);
        }

        target.WritePixels(
            new Int32Rect(0, 0, frame.ColorWidth, frame.ColorHeight),
            frame.ColorData,
            frame.ColorStride,
            0);
    }

    public static void UpdateDepthBitmap(
        ref WriteableBitmap? target,
        ref byte[]? scratchBuffer,
        CapturedFrameSet frame,
        double minMeters,
        double maxMeters)
    {
        int w = frame.DepthWidth;
        int h = frame.DepthHeight;
        if (w <= 0 || h <= 0 || frame.DepthData.Length == 0)
            return;

        int stride = w * 3;
        int needed = stride * h;
        if (scratchBuffer is null || scratchBuffer.Length != needed)
            scratchBuffer = new byte[needed];

        if (target is null || target.PixelWidth != w || target.PixelHeight != h)
        {
            target = new WriteableBitmap(w, h, 96, 96, PixelFormats.Bgr24, null);
        }

        float scale = frame.DepthScaleMeters;
        double range = Math.Max(0.05, maxMeters - minMeters);
        var depth = frame.DepthData;

        for (int i = 0; i < w * h; i++)
        {
            int dst = i * 3;
            ushort raw = depth[i];
            if (raw == 0)
            {
                // Invalid depth rendered as dark slate so gaps are unmistakable.
                scratchBuffer[dst] = 18;
                scratchBuffer[dst + 1] = 20;
                scratchBuffer[dst + 2] = 24;
                continue;
            }

            double z = raw * scale;
            double norm = Math.Clamp((z - minMeters) / range, 0.0, 1.0);
            int lutIdx = (int)(norm * 255.0) * 3;
            // BGR order for WPF PixelFormats.Bgr24
            scratchBuffer[dst] = DepthLut[lutIdx + 2];
            scratchBuffer[dst + 1] = DepthLut[lutIdx + 1];
            scratchBuffer[dst + 2] = DepthLut[lutIdx];
        }

        target.WritePixels(new Int32Rect(0, 0, w, h), scratchBuffer, stride, 0);
    }

    public static void UpdateOverlayBitmap(
        ref WriteableBitmap? target,
        ref byte[]? scratchBuffer,
        CapturedFrameSet frame,
        double minMeters,
        double maxMeters,
        double depthAlpha = 0.45)
    {
        int w = frame.ColorWidth;
        int h = frame.ColorHeight;
        if (w <= 0 || h <= 0 || frame.DepthWidth != w || frame.DepthHeight != h)
        {
            UpdateColorBitmap(ref target, frame);
            return;
        }

        int stride = w * 3;
        int needed = stride * h;
        if (scratchBuffer is null || scratchBuffer.Length != needed)
            scratchBuffer = new byte[needed];

        if (target is null || target.PixelWidth != w || target.PixelHeight != h)
        {
            target = new WriteableBitmap(w, h, 96, 96, PixelFormats.Bgr24, null);
        }

        float scale = frame.DepthScaleMeters;
        double range = Math.Max(0.05, maxMeters - minMeters);
        double invAlpha = 1.0 - depthAlpha;
        var color = frame.ColorData;
        var depth = frame.DepthData;

        for (int y = 0; y < h; y++)
        {
            int cRow = y * frame.ColorStride;
            int dRow = y * w;
            int oRow = y * stride;
            for (int x = 0; x < w; x++)
            {
                int cp = cRow + (x * 3);
                int op = oRow + (x * 3);
                ushort raw = depth[dRow + x];
                if (raw == 0)
                {
                    scratchBuffer[op] = color[cp];
                    scratchBuffer[op + 1] = color[cp + 1];
                    scratchBuffer[op + 2] = color[cp + 2];
                    continue;
                }

                double norm = Math.Clamp(((raw * scale) - minMeters) / range, 0.0, 1.0);
                int lutIdx = (int)(norm * 255.0) * 3;

                scratchBuffer[op] = (byte)((color[cp] * invAlpha) + (DepthLut[lutIdx + 2] * depthAlpha));
                scratchBuffer[op + 1] = (byte)((color[cp + 1] * invAlpha) + (DepthLut[lutIdx + 1] * depthAlpha));
                scratchBuffer[op + 2] = (byte)((color[cp + 2] * invAlpha) + (DepthLut[lutIdx] * depthAlpha));
            }
        }

        target.WritePixels(new Int32Rect(0, 0, w, h), scratchBuffer, stride, 0);
    }

    private static byte[] BuildTurboColormapLut()
    {
        // High-contrast near(cyan/green)-to-far(amber/red/indigo) LUT so close D405 distances pop cleanly.
        var lut = new byte[256 * 3];
        for (int i = 0; i < 256; i++)
        {
            double t = i / 255.0;
            // Smooth industrial depth ramp: near = bright cyan/blue, mid = emerald/yellow, far = deep red
            double r = Math.Clamp(1.5 - Math.Abs(4.0 * t - 3.0), 0.0, 1.0);
            double g = Math.Clamp(1.5 - Math.Abs(4.0 * t - 2.0), 0.0, 1.0);
            double b = Math.Clamp(1.5 - Math.Abs(4.0 * t - 1.0), 0.0, 1.0);
            lut[i * 3] = (byte)(r * 255);
            lut[(i * 3) + 1] = (byte)(g * 255);
            lut[(i * 3) + 2] = (byte)(b * 255);
        }
        return lut;
    }
}
