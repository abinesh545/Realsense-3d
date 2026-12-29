using System.Numerics;
using System.Runtime.InteropServices;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using OpenCvSharp;

namespace DimensioningStudio.Vision.Aruco;

/// <summary>BGRA32 image buffer ready to be wrapped in a WPF WriteableBitmap (PixelFormats.Bgra32).</summary>
public sealed record BgraImage(byte[] Pixels, int Width, int Height);

/// <summary>Writes <see cref="BgraImage"/> buffers to disk as PNG (used by the realtime probe).</summary>
public static class ArucoImageIo
{
    public static void SavePng(BgraImage image, string path)
    {
        if (image.Width <= 0 || image.Height <= 0 || image.Pixels.Length < image.Width * image.Height * 4) return;
        string? dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        using var mat = new Mat(image.Height, image.Width, MatType.CV_8UC4);
        Marshal.Copy(image.Pixels, 0, mat.Data, image.Width * image.Height * 4);
        Cv2.ImWrite(path, mat);
    }
}

/// <summary>
/// Draws the ArUco detection result over a captured colour frame: marker outlines, decoded IDs,
/// board hull and a status banner (markers found, pose solved, reprojection RMS, board distance).
/// </summary>
public static class ArucoOverlayRenderer
{
    private static readonly Scalar BoardMarkerColor = new(0x5E, 0xC5, 0x22, 255);   // green (BGR)
    private static readonly Scalar OtherMarkerColor = new(0x0B, 0xA5, 0xF5, 255);   // amber
    private static readonly Scalar BoardHullColor = new(0xD1, 0xC2, 0x00, 255);     // cyan
    private static readonly Scalar TextColor = new(0xF5, 0xEE, 0xE8, 255);          // near-white
    private static readonly Scalar OkColor = new(0x5E, 0xC5, 0x22, 255);
    private static readonly Scalar WarnColor = new(0x0B, 0xA5, 0xF5, 255);
    private static readonly Scalar BadColor = new(0x44, 0x44, 0xEF, 255);

    /// <summary>Renders the overlay for a captured frame. Never throws for empty frames.</summary>
    public static BgraImage Render(CapturedFrameSet frame, ArucoFrameDetection detection, ArucoBoardDefinition board)
    {
        int w = frame.ColorWidth, h = frame.ColorHeight;
        if (w <= 0 || h <= 0 || frame.ColorData.Length == 0)
            return new BgraImage([], 0, 0);

        using var bgr = BuildBgrMat(frame, w, h);

        // Marker outlines, corner dots and IDs.
        var boardCorners = new List<Point>();
        foreach (var m in detection.Markers)
        {
            if (m.CornersPx.Length < 4) continue;
            bool onBoard = board.IsBoardMarker(m.Id);
            var color = onBoard ? BoardMarkerColor : OtherMarkerColor;
            var pts = new Point[4];
            for (int i = 0; i < 4; i++)
            {
                pts[i] = new Point((int)Math.Round(m.CornersPx[i].X), (int)Math.Round(m.CornersPx[i].Y));
                Cv2.Circle(bgr, pts[i], 3, color, -1, LineTypes.AntiAlias);
            }
            for (int i = 0; i < 4; i++)
                Cv2.Line(bgr, pts[i], pts[(i + 1) % 4], color, 2, LineTypes.AntiAlias);
            if (onBoard) boardCorners.AddRange(pts);

            // ID label near the marker's top-left corner.
            string label = $"ID {m.Id}";
            var org = new Point(pts[0].X, Math.Max(14, pts[0].Y - 7));
            DrawLabel(bgr, label, org, color);
        }

        // Board hull (convex hull of all visible board-marker corners).
        if (boardCorners.Count >= 4)
        {
            var hull = ConvexHull(boardCorners);
            for (int i = 0; i < hull.Count; i++)
                Cv2.Line(bgr, hull[i], hull[(i + 1) % hull.Count], BoardHullColor, 2, LineTypes.AntiAlias);
        }

        // Status banner.
        string line1 = detection.PoseSolved
            ? $"OK  {detection.BoardMarkersDetected}/{detection.BoardMarkersTotal} board markers | Dist {detection.BoardDistanceMeters * 100:F1} cm | RMS {detection.ReprojectionErrorPx:F2} px"
            : $"NOT SOLVED  {detection.BoardMarkersDetected}/{detection.BoardMarkersTotal} board markers";
        var bannerColor = detection.PoseSolved ? OkColor : BadColor;
        DrawBanner(bgr, line1, 10, 28, 0.62, bannerColor);
        if (!detection.PoseSolved && !string.IsNullOrWhiteSpace(detection.Message))
            DrawBanner(bgr, Trim(detection.Message, 86), 10, 56, 0.45, WarnColor);

        using var bgra = new Mat();
        Cv2.CvtColor(bgr, bgra, ColorConversionCodes.BGR2BGRA);
        var pixels = new byte[w * h * 4];
        Marshal.Copy(bgra.Data, pixels, 0, pixels.Length);
        return new BgraImage(pixels, w, h);
    }

    private static Mat BuildBgrMat(CapturedFrameSet frame, int w, int h)
    {
        var mat = new Mat(h, w, MatType.CV_8UC3, Scalar.All(24));
        bool isBgr = frame.ColorFormat == CameraPixelFormat.Bgr24;
        int stride = frame.ColorStride > 0 ? frame.ColorStride : w * 3;
        byte[] src = frame.ColorData;

        for (int y = 0; y < h; y++)
        {
            int rowStart = y * stride;
            if (rowStart + (w * 3) > src.Length) break;
            IntPtr dstRow = mat.Ptr(y);
            if (isBgr)
            {
                Marshal.Copy(src, rowStart, dstRow, w * 3);
            }
            else
            {
                var row = new byte[w * 3];
                for (int x = 0; x < w; x++)
                {
                    int p = rowStart + (x * 3);
                    row[(x * 3) + 0] = src[p + 2];
                    row[(x * 3) + 1] = src[p + 1];
                    row[(x * 3) + 2] = src[p + 0];
                }
                Marshal.Copy(row, 0, dstRow, w * 3);
            }
        }

        return mat;
    }

    private static void DrawLabel(Mat img, string text, Point org, Scalar color)
    {
        var size = Cv2.GetTextSize(text, HersheyFonts.HersheySimplex, 0.42, 1, out int baseline);
        var rect = new Rect(Math.Max(0, org.X - 2), Math.Max(0, org.Y - size.Height - 2), size.Width + 6, size.Height + baseline + 5);
        if (rect.Right <= img.Width && rect.Bottom <= img.Height)
        {
            using var roi = new Mat(img, rect);
            roi.SetTo(new Scalar(10, 14, 20));
        }
        Cv2.PutText(img, text, org, HersheyFonts.HersheySimplex, 0.42, color, 1, LineTypes.AntiAlias);
    }

    private static void DrawBanner(Mat img, string text, int x, int y, double scale, Scalar color)
    {
        var size = Cv2.GetTextSize(text, HersheyFonts.HersheySimplex, scale, 2, out int baseline);
        var rect = new Rect(x - 6, y - size.Height - 6, Math.Min(img.Width - x + 4, size.Width + 14), size.Height + baseline + 12);
        if (rect.Width > 0 && rect.Height > 0)
        {
            using var roi = new Mat(img, rect);
            roi.SetTo(new Scalar(12, 16, 22));
        }
        Cv2.PutText(img, text, new Point(x, y), HersheyFonts.HersheySimplex, scale, color, 2, LineTypes.AntiAlias);
    }

    private static string Trim(string s, int max) => s.Length <= max ? s : s[..(max - 1)] + "…";

    /// <summary>Andrew monotone chain convex hull (counter-clockwise) over integer pixel points.</summary>
    private static List<Point> ConvexHull(List<Point> points)
    {
        var sorted = points.Distinct().OrderBy(p => p.X).ThenBy(p => p.Y).ToList();
        if (sorted.Count <= 3) return sorted;

        static long Cross(Point o, Point a, Point b) =>
            ((long)(a.X - o.X) * (b.Y - o.Y)) - ((long)(a.Y - o.Y) * (b.X - o.X));

        var hull = new List<Point>(sorted.Count * 2);
        foreach (var p in sorted)
        {
            while (hull.Count >= 2 && Cross(hull[^2], hull[^1], p) <= 0) hull.RemoveAt(hull.Count - 1);
            hull.Add(p);
        }
        int lower = hull.Count + 1;
        for (int i = sorted.Count - 2; i >= 0; i--)
        {
            var p = sorted[i];
            while (hull.Count >= lower && Cross(hull[^2], hull[^1], p) <= 0) hull.RemoveAt(hull.Count - 1);
            hull.Add(p);
        }
        hull.RemoveAt(hull.Count - 1);
        return hull;
    }
}

/// <summary>
/// Top-down orthographic map of the world/floor frame (X right, Y up on screen, origin at the board frame
/// origin = marker 0 top-left corner). Shows the board footprint, world axes, and the camera's 3D pointer:
/// its world XY position, heading (optical-axis projection) and horizontal field of view.
/// </summary>
public static class ArucoWorldMapRenderer
{
    private static readonly Scalar Background = new(0x12, 0x0D, 0x0A, 255);   // dark
    private static readonly Scalar GridColor = new(0x2E, 0x25, 0x1C, 255);
    private static readonly Scalar BoardFill = new(0x55, 0x55, 0x1E, 255);
    private static readonly Scalar BoardEdge = new(0xD1, 0xC2, 0x00, 255);    // cyan
    private static readonly Scalar AxisX = new(0x44, 0x44, 0xEF, 255);        // red
    private static readonly Scalar AxisY = new(0x5E, 0xC5, 0x22, 255);        // green
    private static readonly Scalar TextColor = new(0xF5, 0xEE, 0xE8, 255);
    private static readonly Scalar MutedText = new(0xBD, 0xA9, 0x9B, 255);

    /// <summary>Maps world XY metres (Z ignored) onto map pixels; world +Y points up on screen.</summary>
    public sealed class MapTransform
    {
        public double MinX { get; init; }
        public double MinY { get; init; }
        public double PixelsPerMeter { get; init; }
        public int Width { get; init; }
        public int Height { get; init; }
        public int Padding { get; init; }

        public Point2f WorldToScreen(double x, double y) => new(
            (float)(Padding + ((x - MinX) * PixelsPerMeter)),
            (float)(Height - Padding - ((y - MinY) * PixelsPerMeter)));

        public Point2f WorldToScreen(Vector2 p) => WorldToScreen(p.X, p.Y);
    }

    /// <summary>Computes the fit-to-canvas transform covering the board footprint and the camera position.</summary>
    public static MapTransform ComputeTransform(
        ArucoBoardDefinition board,
        Vector2 cameraWorldXy,
        int width = 420,
        int height = 420,
        int padding = 44,
        double marginMeters = 0.12)
    {
        double minX = Math.Min(0, cameraWorldXy.X) - marginMeters;
        double maxX = Math.Max(board.BoardWidthMeters, cameraWorldXy.X) + marginMeters;
        double minY = Math.Min(-board.BoardHeightMeters, cameraWorldXy.Y) - marginMeters;
        double maxY = Math.Max(0, cameraWorldXy.Y) + marginMeters;
        double spanX = Math.Max(0.05, maxX - minX);
        double spanY = Math.Max(0.05, maxY - minY);
        double usableW = width - (2 * padding);
        double usableH = height - (2 * padding);
        double ppm = Math.Min(usableW / spanX, usableH / spanY);

        // Re-centre the fitted content.
        double contentW = spanX * ppm, contentH = spanY * ppm;
        double offsetX = (usableW - contentW) * 0.5 / ppm;
        double offsetY = (usableH - contentH) * 0.5 / ppm;

        return new MapTransform
        {
            MinX = minX - offsetX,
            MinY = minY - offsetY,
            PixelsPerMeter = ppm,
            Width = width,
            Height = height,
            Padding = padding
        };
    }

    /// <summary>One camera to draw on the map (colour as B, G, R).</summary>
    public sealed record MapCamera(string Label, WorldPoseCalibration Pose, byte B, byte G, byte R);

    public static BgraImage Render(WorldPoseCalibration pose, int width = 420, int height = 420) =>
        Render([new MapCamera("CAM", pose, 0x0B, 0xC5, 0xF5)], width, height);

    /// <summary>All calibrated cameras on one map (they share the board / world frame).</summary>
    public static BgraImage Render(IReadOnlyList<MapCamera> cameras, int width = 420, int height = 420)
    {
        if (cameras.Count == 0) throw new ArgumentException("At least one camera is required.", nameof(cameras));
        var board = cameras[0].Pose.Board;
        var poses = cameras.Select(c => ArucoPoseMath.DescribeCameraPose(ArucoPoseMath.ArrayToMatrix(c.Pose.CameraToWorldTransform4x4))).ToList();
        var minXy = new Vector2(poses.Min(p => p.PositionMeters.X), poses.Min(p => p.PositionMeters.Y));
        var maxXy = new Vector2(poses.Max(p => p.PositionMeters.X), poses.Max(p => p.PositionMeters.Y));
        var tf = ComputeTransform(board, minXy, width, height);
        if (cameras.Count > 1)
        {
            // Fit the board and every camera position.
            double minX = Math.Min(Math.Min(0, minXy.X), maxXy.X) - 0.12;
            double maxX = Math.Max(Math.Max(board.BoardWidthMeters, maxXy.X), minXy.X) + 0.12;
            double minY = Math.Min(Math.Min(-board.BoardHeightMeters, minXy.Y), maxXy.Y) - 0.12;
            double maxY = Math.Max(Math.Max(0, maxXy.Y), minXy.Y) + 0.12;
            int pad = 44;
            double ppm = Math.Min((width - (2 * pad)) / Math.Max(0.05, maxX - minX), (height - (2 * pad)) / Math.Max(0.05, maxY - minY));
            double offX = ((width - (2 * pad)) - ((maxX - minX) * ppm)) * 0.5 / ppm;
            double offY = ((height - (2 * pad)) - ((maxY - minY) * ppm)) * 0.5 / ppm;
            tf = new MapTransform { MinX = minX - offX, MinY = minY - offY, PixelsPerMeter = ppm, Width = width, Height = height, Padding = pad };
        }

        using var img = new Mat(height, width, MatType.CV_8UC4, Background);

        // 0.1 m grid.
        double x0 = Math.Floor(tf.MinX * 10) / 10, x1 = tf.MinX + ((width - (2 * tf.Padding)) / tf.PixelsPerMeter);
        double y0 = Math.Floor(tf.MinY * 10) / 10, y1 = tf.MinY + ((height - (2 * tf.Padding)) / tf.PixelsPerMeter);
        for (double gx = x0; gx <= x1 + 1e-6; gx += 0.1)
        {
            float sx = tf.WorldToScreen(gx, 0).X;
            Cv2.Line(img, new Point((int)sx, tf.Padding), new Point((int)sx, height - tf.Padding), GridColor, 1, LineTypes.AntiAlias);
        }
        for (double gy = y0; gy <= y1 + 1e-6; gy += 0.1)
        {
            float sy = tf.WorldToScreen(0, gy).Y;
            Cv2.Line(img, new Point(tf.Padding, (int)sy), new Point(width - tf.Padding, (int)sy), GridColor, 1, LineTypes.AntiAlias);
        }

        // Board footprint: X in [0, w], Y in [-h, 0].
        var bl = tf.WorldToScreen(0, -board.BoardHeightMeters);
        var br = tf.WorldToScreen(board.BoardWidthMeters, -board.BoardHeightMeters);
        var tr = tf.WorldToScreen(board.BoardWidthMeters, 0);
        var tl = tf.WorldToScreen(0, 0);
        var quad = new[] { ToPt(tl), ToPt(tr), ToPt(br), ToPt(bl) };
        Cv2.FillConvexPoly(img, quad, BoardFill, LineTypes.AntiAlias);
        for (int i = 0; i < 4; i++) Cv2.Line(img, quad[i], quad[(i + 1) % 4], BoardEdge, 2, LineTypes.AntiAlias);
        var boardCenter = tf.WorldToScreen(board.BoardWidthMeters * 0.5, -board.BoardHeightMeters * 0.5);
        Cv2.PutText(img, "ARUCO BOARD", new Point((int)boardCenter.X - 46, (int)boardCenter.Y - 4), HersheyFonts.HersheySimplex, 0.45, BoardEdge, 1, LineTypes.AntiAlias);
        Cv2.PutText(img, $"{board.BoardWidthMeters * 1000:F0} x {board.BoardHeightMeters * 1000:F0} mm", new Point((int)boardCenter.X - 46, (int)boardCenter.Y + 14), HersheyFonts.HersheySimplex, 0.38, MutedText, 1, LineTypes.AntiAlias);

        // World axes at the board origin (marker 0 top-left corner).
        var origin = ToPt(tf.WorldToScreen(0, 0));
        double axisLenPx = Math.Max(24, 0.08 * tf.PixelsPerMeter);
        DrawArrow(img, origin, new Point((int)(origin.X + axisLenPx), origin.Y), AxisX, 2);
        DrawArrow(img, origin, new Point(origin.X, (int)(origin.Y - axisLenPx)), AxisY, 2);
        Cv2.PutText(img, "+X", new Point((int)(origin.X + axisLenPx + 4), origin.Y + 4), HersheyFonts.HersheySimplex, 0.38, AxisX, 1, LineTypes.AntiAlias);
        Cv2.PutText(img, "+Y", new Point(origin.X + 4, (int)(origin.Y - axisLenPx - 4)), HersheyFonts.HersheySimplex, 0.38, AxisY, 1, LineTypes.AntiAlias);
        Cv2.Circle(img, origin, 4, TextColor, -1, LineTypes.AntiAlias);

        // Camera pointers: position + optical-axis heading + FOV wedge, one colour per camera.
        for (int ci = 0; ci < cameras.Count; ci++)
        {
            var camPose = poses[ci];
            var color = new Scalar(cameras[ci].B, cameras[ci].G, cameras[ci].R, 255);
            var camPt = ToPt(tf.WorldToScreen(camPose.PositionMeters.X, camPose.PositionMeters.Y));
            var optical = camPose.OpticalAxisWorld;
            double heading = Math.Atan2(optical.Y, optical.X);
            double fovHalf = 42.0 * Math.PI / 180.0;
            double wedgeLen = Math.Max(34, 0.16 * tf.PixelsPerMeter);
            for (int sign = -1; sign <= 1; sign += 2)
            {
                double ang = heading + (sign * fovHalf);
                // World angle -> screen angle (screen Y is flipped).
                var tip = new Point((int)(camPt.X + (Math.Cos(ang) * wedgeLen)), (int)(camPt.Y - (Math.Sin(ang) * wedgeLen)));
                Cv2.Line(img, camPt, tip, new Scalar(0x6E, 0x7A, 0x8B, 255), 1, LineTypes.AntiAlias);
            }
            var headingTip = new Point((int)(camPt.X + (Math.Cos(heading) * (wedgeLen * 0.9))), (int)(camPt.Y - (Math.Sin(heading) * (wedgeLen * 0.9))));
            DrawArrow(img, camPt, headingTip, color, 2);
            Cv2.Circle(img, camPt, 6, color, -1, LineTypes.AntiAlias);
            Cv2.Circle(img, camPt, 9, color, 1, LineTypes.AntiAlias);

            // Label: two short lines, placed on whichever side of the camera has room (away from the board centre).
            string line1 = cameras[ci].Label;
            string line2 = $"({camPose.PositionMeters.X * 100:F0}, {camPose.PositionMeters.Y * 100:F0}) H {camPose.HeightAboveFloorMeters * 100:F0} cm";
            var s1 = Cv2.GetTextSize(line1, HersheyFonts.HersheySimplex, 0.45, 1, out _);
            var s2 = Cv2.GetTextSize(line2, HersheyFonts.HersheySimplex, 0.38, 1, out _);
            int textW = Math.Max(s1.Width, s2.Width);
            bool leftSide = camPt.X > boardCenter.X;
            int labelX = leftSide ? (int)camPt.X + 14 : (int)camPt.X - 14 - textW;
            int labelY = (int)camPt.Y - 14;
            if (labelX < 6 || labelX + textW > width - 6)
            {
                // No room beside the camera on its outer side: put the label above it instead of over the board.
                labelX = (int)camPt.X - (textW / 2);
                labelY = (int)camPt.Y - 34;
            }
            labelX = Math.Clamp(labelX, 6, Math.Max(6, width - textW - 6));
            labelY = Math.Clamp(labelY, 36, height - 44);
            Cv2.PutText(img, line1, new Point(labelX, labelY), HersheyFonts.HersheySimplex, 0.45, color, 1, LineTypes.AntiAlias);
            Cv2.PutText(img, line2, new Point(labelX, labelY + 15), HersheyFonts.HersheySimplex, 0.38, color, 1, LineTypes.AntiAlias);
        }

        Cv2.PutText(img, "WORLD TOP-DOWN  (origin = board first marker TL, Z up)", new Point(12, 20), HersheyFonts.HersheySimplex, 0.42, MutedText, 1, LineTypes.AntiAlias);
        if (cameras.Count == 1)
        {
            Cv2.PutText(img, $"Yaw {poses[0].YawDeg:+0.0;-0.0} deg | Tilt from nadir {poses[0].TiltFromNadirDeg:F2} deg", new Point(12, height - 12), HersheyFonts.HersheySimplex, 0.42, MutedText, 1, LineTypes.AntiAlias);
        }
        else
        {
            double baseline = Vector3.Distance(poses[0].PositionMeters, poses[1].PositionMeters);
            Cv2.PutText(img, $"{cameras[0].Label} <-> {cameras[1].Label} baseline {baseline * 100:F1} cm", new Point(12, height - 12), HersheyFonts.HersheySimplex, 0.42, MutedText, 1, LineTypes.AntiAlias);
        }

        var pixels = new byte[width * height * 4];
        Marshal.Copy(img.Data, pixels, 0, pixels.Length);
        return new BgraImage(pixels, width, height);
    }

    private static Point ToPt(Point2f p) => new((int)Math.Round(p.X), (int)Math.Round(p.Y));

    private static void DrawArrow(Mat img, Point from, Point to, Scalar color, int thickness)
    {
        Cv2.Line(img, from, to, color, thickness, LineTypes.AntiAlias);
        double ang = Math.Atan2(to.Y - from.Y, to.X - from.X);
        const double head = 9.0;
        var left = new Point((int)(to.X - (head * Math.Cos(ang - 0.45))), (int)(to.Y - (head * Math.Sin(ang - 0.45))));
        var right = new Point((int)(to.X - (head * Math.Cos(ang + 0.45))), (int)(to.Y - (head * Math.Sin(ang + 0.45))));
        Cv2.Line(img, to, left, color, thickness, LineTypes.AntiAlias);
        Cv2.Line(img, to, right, color, thickness, LineTypes.AntiAlias);
    }
}
