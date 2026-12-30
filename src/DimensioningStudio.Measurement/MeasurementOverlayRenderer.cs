using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Vision.Aruco;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Draws a measurement result onto the captured colour frame: the fitted 3D box projected into the image
/// (bottom edges cyan, top edges green, verticals yellow). Lets the operator see at a glance what was measured.
/// </summary>
public static class MeasurementOverlayRenderer
{
    /// <param name="correction">Optional operator ROI, drawn as a magenta (include) or red (exclude) rectangle.</param>
    public static BgraImage Render(CapturedFrameSet frame, MeasurementResult result, OperatorBoundaryCorrection? correction = null)
    {
        int w = frame.ColorWidth, h = frame.ColorHeight;
        var px = new byte[w * h * 4];
        for (int y = 0; y < h; y++)
        {
            int src = y * frame.ColorStride, dst = y * w * 4;
            for (int x = 0; x < w; x++)
            {
                int s = src + (x * 3);
                if (s + 2 >= frame.ColorData.Length) break;
                byte c0 = frame.ColorData[s], c1 = frame.ColorData[s + 1], c2 = frame.ColorData[s + 2];
                bool bgr = frame.ColorFormat == CameraPixelFormat.Bgr24;
                px[dst + (x * 4) + 0] = bgr ? c0 : c2;
                px[dst + (x * 4) + 1] = c1;
                px[dst + (x * 4) + 2] = bgr ? c2 : c0;
                px[dst + (x * 4) + 3] = 255;
            }
        }

        if (correction is { IsActive: true, Region: { } roi })
        {
            var r = roi.Clamp(w, h);
            byte rb = 255, rg = 0, rr = 255; // include: magenta
            if (correction.Mode == BoundaryCorrectionMode.ExcludeInside) { rb = 40; rg = 40; rr = 255; } // exclude: red
            int x0 = r.X, y0 = r.Y, x1 = Math.Max(r.X, r.X + r.Width - 1), y1 = Math.Max(r.Y, r.Y + r.Height - 1);
            DrawLine(px, w, h, x0, y0, x1, y0, rb, rg, rr, 3);
            DrawLine(px, w, h, x1, y0, x1, y1, rb, rg, rr, 3);
            DrawLine(px, w, h, x1, y1, x0, y1, rb, rg, rr, 3);
            DrawLine(px, w, h, x0, y1, x0, y0, rb, rg, rr, 3);
        }

        if (result.BoundingBox is { CornersCameraMeters.Length: 8 } box)
        {
            var intr = frame.ColorIntrinsics;
            double sx = intr.Width > 0 ? (double)w / intr.Width : 1.0;
            double sy = intr.Height > 0 ? (double)h / intr.Height : 1.0;
            (int X, int Y, bool Ok) Project(Vector3 p) => p.Z <= 0.01f
                ? (0, 0, false)
                : ((int)Math.Round(((p.X / p.Z * intr.Fx) + intr.Ppx) * sx), (int)Math.Round(((p.Y / p.Z * intr.Fy) + intr.Ppy) * sy), true);

            var c = box.CornersCameraMeters.Select(Project).ToArray();
            void Edge(int a, int b, byte bl, byte g, byte r)
            {
                if (c[a].Ok && c[b].Ok) DrawLine(px, w, h, c[a].X, c[a].Y, c[b].X, c[b].Y, bl, g, r, 2);
            }

            for (int i = 0; i < 4; i++) Edge(i, (i + 1) % 4, 255, 220, 0);           // bottom: cyan
            for (int i = 0; i < 4; i++) Edge(i, i + 4, 0, 220, 255);                 // verticals: yellow
            for (int i = 0; i < 4; i++) Edge(i + 4, ((i + 1) % 4) + 4, 60, 255, 60); // top: green
        }

        return new BgraImage(px, w, h);
    }

    private static void DrawLine(byte[] px, int w, int h, int x0, int y0, int x1, int y1, byte b, byte g, byte r, int thickness)
    {
        int dx = Math.Abs(x1 - x0), dy = -Math.Abs(y1 - y0);
        int stepX = x0 < x1 ? 1 : -1, stepY = y0 < y1 ? 1 : -1;
        int err = dx + dy;
        int guard = 0;
        while (guard++ < 20_000)
        {
            for (int oy = -thickness / 2; oy <= thickness / 2; oy++)
            {
                for (int ox = -thickness / 2; ox <= thickness / 2; ox++)
                {
                    int x = x0 + ox, y = y0 + oy;
                    if ((uint)x >= (uint)w || (uint)y >= (uint)h) continue;
                    int i = ((y * w) + x) * 4;
                    px[i] = b; px[i + 1] = g; px[i + 2] = r; px[i + 3] = 255;
                }
            }

            if (x0 == x1 && y0 == y1) break;
            int e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += stepX; }
            if (e2 <= dx) { err += dx; y0 += stepY; }
        }
    }
}
