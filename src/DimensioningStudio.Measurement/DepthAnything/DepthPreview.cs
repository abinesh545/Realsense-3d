using DimensioningStudio.Core.Camera;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Vision.Aruco;

namespace DimensioningStudio.Measurement.DepthAnything;

/// <summary>Images for the Depth Anything sections: colourised depth and the fusion source map.</summary>
public static class DepthPreview
{
    /// <summary>Near = red/yellow, far = blue (turbo-like), robust 2–98 % range, no data = black.</summary>
    /// <param name="background">Image subtraction mask (true = empty scene): those pixels are drawn dark grey.</param>
    public static BgraImage Colorize(float[] depth, int w, int h, bool[]? background = null)
    {
        var px = new byte[w * h * 4];
        var vals = new List<float>(w * h / 16);
        for (int i = 0; i < depth.Length; i += 16) if (depth[i] > 0) vals.Add(depth[i]);
        vals.Sort();
        float lo = vals.Count > 0 ? vals[(int)(vals.Count * 0.02)] : 0.1f;
        float hi = vals.Count > 0 ? vals[(int)(vals.Count * 0.98)] : 1f;
        if (hi - lo < 1e-3f) hi = lo + 1e-3f;
        for (int i = 0; i < w * h; i++)
        {
            int o = i * 4;
            px[o + 3] = 255;
            float z = depth[i];
            if (z <= 0) continue;
            if (background is not null && background[i])
            {
                px[o] = px[o + 1] = px[o + 2] = 38; // subtracted: part of the empty scene
                continue;
            }
            float t = 1f - Math.Clamp((z - lo) / (hi - lo), 0f, 1f);
            var (r, g, b) = Turbo(t);
            px[o] = b; px[o + 1] = g; px[o + 2] = r;
        }
        return new BgraImage(px, w, h);
    }

    /// <summary>
    /// Grey colour image with the fusion decision per pixel: blue = RealSense confirmed, orange = RealSense edge pixel
    /// replaced by Depth Anything, green = RealSense hole filled by Depth Anything, magenta = Depth Anything edges.
    /// </summary>
    internal static BgraImage SourceMap(FusedDepthView view, DepthFusionResult fusion)
    {
        int w = view.Width, h = view.Height;
        var px = new byte[w * h * 4];
        var f = view.ReferenceFrame;
        bool hasColor = f is { ColorData.Length: > 0, ColorWidth: > 0 };
        float sx = hasColor ? (float)f!.ColorWidth / w : 1, sy = hasColor ? (float)f!.ColorHeight / h : 1;
        for (int y = 0; y < h; y++)
        {
            for (int x = 0; x < w; x++)
            {
                int i = (y * w) + x, o = i * 4;
                float grey = 40;
                if (hasColor)
                {
                    int cx = Math.Min(f!.ColorWidth - 1, (int)(x * sx)), cy = Math.Min(f.ColorHeight - 1, (int)(y * sy));
                    int p = (cy * f.ColorStride) + (cx * 3);
                    if (p + 2 < f.ColorData.Length) grey = (f.ColorData[p] + f.ColorData[p + 1] + f.ColorData[p + 2]) / 3f;
                }
                grey *= 0.55f;
                (float r, float g, float b, float a) tint = fusion.Source[i] switch
                {
                    FusedPixelSource.RealSense => (60f, 140f, 255f, 0.30f),
                    FusedPixelSource.DepthAnythingEdge => (255f, 140f, 20f, 0.95f),
                    FusedPixelSource.DepthAnythingFill => (40f, 220f, 90f, 0.70f),
                    _ => (0f, 0f, 0f, 0.6f)
                };
                if (fusion.Edges[i]) tint = (235f, 40f, 235f, 0.85f);
                px[o + 2] = (byte)((grey * (1 - tint.a)) + (tint.r * tint.a));
                px[o + 1] = (byte)((grey * (1 - tint.a)) + (tint.g * tint.a));
                px[o] = (byte)((grey * (1 - tint.a)) + (tint.b * tint.a));
                px[o + 3] = 255;
            }
        }
        return new BgraImage(px, w, h);
    }

    /// <summary>Panels side by side with an 8 px gap and the camera colour strip on top (amber, violet, cyan, green).</summary>
    public static BgraImage Compose(IReadOnlyList<BgraImage> panels)
    {
        if (panels.Count == 0) return new BgraImage(new byte[4], 1, 1);
        (byte B, byte G, byte R)[] palette = [(0x0B, 0x9E, 0xF5), (0xFA, 0x8B, 0xA7), (0xEE, 0xD3, 0x22), (0x5E, 0xC5, 0x22)];
        const int gap = 8;
        int width = panels.Sum(p => p.Width) + (gap * (panels.Count - 1));
        int height = panels.Max(p => p.Height);
        var px = new byte[width * height * 4];
        for (int i = 3; i < px.Length; i += 4) px[i] = 255;
        int x0 = 0;
        for (int k = 0; k < panels.Count; k++)
        {
            var p = panels[k];
            for (int y = 0; y < p.Height; y++)
                Buffer.BlockCopy(p.Pixels, y * p.Width * 4, px, ((y * width) + x0) * 4, p.Width * 4);
            var c = palette[k % palette.Length];
            for (int y = 0; y < Math.Min(6, p.Height); y++)
                for (int x = 0; x < p.Width; x++)
                {
                    int o = ((y * width) + x0 + x) * 4;
                    px[o] = c.B; px[o + 1] = c.G; px[o + 2] = c.R;
                }
            x0 += p.Width + gap;
        }
        return new BgraImage(px, width, height);
    }

    private static (byte R, byte G, byte B) Turbo(float t)
    {
        // Polynomial approximation of Google's Turbo colormap.
        double r = 0.13572138 + (t * (4.61539260 + (t * (-42.66032258 + (t * (132.13108234 + (t * (-152.94239396 + (t * 59.28637943)))))))));
        double g = 0.09140261 + (t * (2.19418839 + (t * (4.84296658 + (t * (-14.18503333 + (t * (4.27729857 + (t * 2.82956604)))))))));
        double b = 0.10667330 + (t * (12.64194608 + (t * (-60.58204836 + (t * (110.36276771 + (t * (-89.90310912 + (t * 27.34824973)))))))));
        return ((byte)(Math.Clamp(r, 0, 1) * 255), (byte)(Math.Clamp(g, 0, 1) * 255), (byte)(Math.Clamp(b, 0, 1) * 255));
    }
}
