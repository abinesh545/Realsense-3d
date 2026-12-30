using System.Numerics;
using System.Runtime.InteropServices;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using DimensioningStudio.Vision;
using OpenCvSharp;

namespace DimensioningStudio.RealtimeProbe;

/// <summary>Live-scene diagnostics for the ArUco world frame → measurement path.</summary>
internal static class ProbeDiagnostics
{
    /// <summary>
    /// Prints how the live depth cloud sits in the calibrated world frame: floor residual (should be ~0 mm)
    /// and a histogram of heights above the floor (object tops show up as peaks).
    /// </summary>
    public static void PrintWorldHeightProfile(IReadOnlyList<CapturedFrameSet> frames, CalibrationProfile profile, AppSettings settings)
    {
        var camToWorld = FloorCalibrator.ArrayToMatrix(profile.CameraToFloorTransform4x4);
        var gen = new PointCloudGenerator();
        var cloud = gen.Generate(frames[^1], CaptureMeasurementService.MeasurementCloudOptions(settings));

        var zs = new List<float>(cloud.PointCount);
        foreach (var p in cloud.Points) zs.Add(Vector3.Transform(p, camToWorld).Z);
        if (zs.Count == 0)
        {
            Console.WriteLine("World height profile: no points.");
            return;
        }

        var floor = zs.Where(z => MathF.Abs(z) < 0.010f).ToArray();
        double mean = floor.Length > 0 ? floor.Average() : double.NaN;
        double std = floor.Length > 1 ? Math.Sqrt(floor.Select(z => (z - mean) * (z - mean)).Average()) : double.NaN;
        Console.WriteLine($"World cloud: {zs.Count:N0} pts | floor band |Z|<10 mm: {floor.Length * 100.0 / zs.Count:F1}% of pts, mean {mean * 1000:+0.0;-0.0} mm, std {std * 1000:F1} mm");
        Console.WriteLine($"Below floor (Z < -10 mm): {zs.Count(z => z < -0.010f) * 100.0 / zs.Count:F1}% | above floor (Z > 12 mm): {zs.Count(z => z > 0.012f) * 100.0 / zs.Count:F1}%");

        var bins = new int[16];
        foreach (float z in zs)
        {
            if (z <= 0.012f) continue;
            int b = Math.Clamp((int)(z / 0.025f), 0, bins.Length - 1);
            bins[b]++;
        }
        Console.Write("Heights above floor (25 mm bins, pts): ");
        Console.WriteLine(string.Join("  ", bins.Select((n, i) => n == 0 ? null : $"{i * 25}-{(i + 1) * 25}mm:{n}").Where(s => s is not null)));
    }

    /// <summary>Saves the colour frame with above-floor pixels tinted and the measured box drawn on it.</summary>
    public static void SaveMeasurementOverlay(CapturedFrameSet frame, CalibrationProfile profile, MeasurementResult result, AppSettings settings, string path)
    {
        int w = frame.ColorWidth, h = frame.ColorHeight;
        using var img = new Mat(h, w, MatType.CV_8UC3);
        var buf = new byte[w * h * 3];
        for (int y = 0; y < h; y++) Buffer.BlockCopy(frame.ColorData, y * frame.ColorStride, buf, y * w * 3, w * 3);
        Marshal.Copy(buf, 0, img.Data, buf.Length);

        var camToWorld = FloorCalibrator.ArrayToMatrix(profile.CameraToFloorTransform4x4);
        var intr = frame.DepthIntrinsics;
        for (int y = 0; y < frame.DepthHeight; y += 2)
        {
            for (int x = 0; x < frame.DepthWidth; x += 2)
            {
                ushort raw = frame.DepthData[(y * frame.DepthWidth) + x];
                if (raw == 0) continue;
                float z = raw * frame.DepthScaleMeters;
                var pc = new Vector3((x - intr.Ppx) / intr.Fx * z, (y - intr.Ppy) / intr.Fy * z, z);
                float hz = Vector3.Transform(pc, camToWorld).Z;
                if (hz > 0.012f) img.Circle(new Point(x, y), 1, new Scalar(255, 0, 255), -1);
            }
        }

        if (result.BoundingBox is { } box && box.CornersCameraMeters.Length == 8)
        {
            Point Project(Vector3 p) => new((int)((p.X / p.Z * intr.Fx) + intr.Ppx), (int)((p.Y / p.Z * intr.Fy) + intr.Ppy));
            var c = box.CornersCameraMeters.Select(Project).ToArray();
            int[][] edges = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
            foreach (var e in edges) img.Line(c[e[0]], c[e[1]], new Scalar(0, 255, 0), 2);
        }

        img.PutText($"{result.LengthMm:F0} x {result.WidthMm:F0} x {result.HeightMm:F0} mm  valid={result.IsValid}",
            new Point(10, 28), HersheyFonts.HersheySimplex, 0.8, new Scalar(0, 255, 255), 2);
        string? dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
        Cv2.ImWrite(path, img);
    }
}
