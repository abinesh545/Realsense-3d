using System.Numerics;
using System.Text.Json;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.Measurement.DualCamera;

/// <summary>
/// Diagnostics: saves the fused engine's input views (median depth, intrinsics, pose) to a folder so a hardware
/// capture can be replayed offline. Enabled by the DS_DUMP_VIEWS environment variable (target folder).
/// </summary>
public static class FusedViewDump
{
    private sealed record Header(
        string Serial, string Label, CameraIntrinsics Intrinsics, float[] CameraToWorld,
        WorldPoseCalibration? WorldPose, int FramesUsed, int UnstablePixels);

    private sealed record ColorHeader(int Width, int Height, int Stride, CameraPixelFormat Format, CameraIntrinsics Intrinsics, bool Aligned);

    public static void SaveIfRequested(IReadOnlyList<FusedDepthView> views)
    {
        string? dir = Environment.GetEnvironmentVariable("DS_DUMP_VIEWS");
        if (string.IsNullOrWhiteSpace(dir)) return;
        try
        {
            Save(views, dir);
        }
        catch
        {
            // diagnostics only
        }
    }

    /// <summary>Raw depth bursts (uint16 per frame, concatenated) for tuning the temporal filter offline.</summary>
    public static void SaveFramesIfRequested(int index, IReadOnlyList<CapturedFrameSet> frames)
    {
        string? dir = Environment.GetEnvironmentVariable("DS_DUMP_VIEWS");
        if (string.IsNullOrWhiteSpace(dir) || frames.Count == 0) return;
        try
        {
            Directory.CreateDirectory(dir);
            using var fs = File.Create(Path.Combine(dir, $"view{index}.frames"));
            using var bw = new BinaryWriter(fs);
            bw.Write(frames.Count);
            bw.Write(frames[0].DepthWidth);
            bw.Write(frames[0].DepthHeight);
            bw.Write(frames[0].DepthScaleMeters);
            foreach (var f in frames)
                foreach (var v in f.DepthData) bw.Write(v);
        }
        catch
        {
            // diagnostics only
        }
    }

    public static (int W, int H, float Scale, ushort[][] Frames) LoadFrames(string dir, int index)
    {
        using var br = new BinaryReader(File.OpenRead(Path.Combine(dir, $"view{index}.frames")));
        int n = br.ReadInt32(), w = br.ReadInt32(), h = br.ReadInt32();
        float s = br.ReadSingle();
        var frames = new ushort[n][];
        for (int f = 0; f < n; f++)
        {
            frames[f] = new ushort[w * h];
            for (int i = 0; i < w * h; i++) frames[f][i] = br.ReadUInt16();
        }
        return (w, h, s, frames);
    }

    public static void Save(IReadOnlyList<FusedDepthView> views, string dir)
    {
        Directory.CreateDirectory(dir);
        for (int i = 0; i < views.Count; i++)
        {
            var v = views[i];
            var m = v.CameraToWorld;
            var h = new Header(v.SerialNumber, v.Label, v.Intrinsics,
                [m.M11, m.M12, m.M13, m.M14, m.M21, m.M22, m.M23, m.M24, m.M31, m.M32, m.M33, m.M34, m.M41, m.M42, m.M43, m.M44],
                v.WorldPose, v.FramesUsed, v.UnstablePixels);
            File.WriteAllText(Path.Combine(dir, $"view{i}.json"), JsonSerializer.Serialize(h));
            var bytes = new byte[v.DepthMeters.Length * 4];
            Buffer.BlockCopy(v.DepthMeters, 0, bytes, 0, bytes.Length);
            File.WriteAllBytes(Path.Combine(dir, $"view{i}.depth"), bytes);
            if (v.ReferenceFrame is { ColorData.Length: > 0 } f)
            {
                var ch = new ColorHeader(f.ColorWidth, f.ColorHeight, f.ColorStride, f.ColorFormat, f.ColorIntrinsics, f.IsDepthAlignedToColor);
                File.WriteAllText(Path.Combine(dir, $"view{i}.color.json"), JsonSerializer.Serialize(ch));
                File.WriteAllBytes(Path.Combine(dir, $"view{i}.color"), f.ColorData);
            }
        }
    }

    public static List<FusedDepthView> Load(string dir)
    {
        var list = new List<FusedDepthView>();
        for (int i = 0; File.Exists(Path.Combine(dir, $"view{i}.json")); i++)
        {
            var h = JsonSerializer.Deserialize<Header>(File.ReadAllText(Path.Combine(dir, $"view{i}.json")))!;
            var bytes = File.ReadAllBytes(Path.Combine(dir, $"view{i}.depth"));
            var depth = new float[bytes.Length / 4];
            Buffer.BlockCopy(bytes, 0, depth, 0, bytes.Length);
            var a = h.CameraToWorld;
            var m = new Matrix4x4(a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15]);
            CapturedFrameSet? frame = null;
            string cj = Path.Combine(dir, $"view{i}.color.json");
            if (File.Exists(cj))
            {
                var ch = JsonSerializer.Deserialize<ColorHeader>(File.ReadAllText(cj))!;
                frame = new CapturedFrameSet
                {
                    SerialNumber = h.Serial, SourceKind = CameraSourceKind.Simulated, FrameNumber = 0, TimestampUtc = DateTimeOffset.UtcNow,
                    ColorData = File.ReadAllBytes(Path.Combine(dir, $"view{i}.color")), ColorWidth = ch.Width, ColorHeight = ch.Height,
                    ColorStride = ch.Stride, ColorFormat = ch.Format,
                    DepthData = [], DepthWidth = h.Intrinsics.Width, DepthHeight = h.Intrinsics.Height, DepthScaleMeters = 0.0001f,
                    IsDepthAlignedToColor = ch.Aligned, ColorIntrinsics = ch.Intrinsics, DepthIntrinsics = h.Intrinsics,
                    Quality = DepthQualityMetrics.Empty, MeasuredFps = 30
                };
            }
            list.Add(new FusedDepthView(h.Serial, h.Label, h.Intrinsics, depth, m, h.WorldPose, frame, h.FramesUsed, h.UnstablePixels));
        }
        return list;
    }
}
