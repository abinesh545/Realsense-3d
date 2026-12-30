using System.Numerics;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Image subtraction: one camera's depth image of the EMPTY scene. During a measurement every pixel that is not
/// clearly nearer than this reference belongs to the static scene (floor, walls, table legs, cables) and is dropped.
/// It works in the camera's own image, so it depends only on the camera not having moved, not on the calibration.
/// </summary>
public sealed class BackgroundModel
{
    /// <summary>A pixel is foreground when it is nearer than the background by Base + PerM2 · z² (D405 stereo noise grows with z²).</summary>
    public const float ToleranceBaseMeters = 0.010f;
    public const float TolerancePerMeter2 = 0.012f;
    public const float ToleranceMaxMeters = 0.050f;
    /// <summary>How much nearer than the median the "near side" of a flickering background pixel may be.</summary>
    public const float MaxFlickerMeters = 0.10f;
    /// <summary>Holes up to this many pixels deep are filled from the surrounding background.</summary>
    public const int HoleFillPixels = 6;
    public const int MinFrames = 5;

    private readonly float[] _threshold;

    /// <param name="medianDepth">Median depth per pixel in metres, 0 = never seen.</param>
    /// <param name="nearDepth">Near side of the pixel's depth spread in metres, 0 = never seen.</param>
    public BackgroundModel(string serialNumber, int width, int height, float[] medianDepth, float[] nearDepth, DateTimeOffset capturedUtc, int framesUsed)
    {
        if (width <= 0 || height <= 0 || medianDepth.Length != width * height || nearDepth.Length != width * height)
            throw new ArgumentException("Background depth does not match its image size.");
        SerialNumber = serialNumber;
        Width = width;
        Height = height;
        MedianDepth = medianDepth;
        NearDepth = nearDepth;
        CapturedUtc = capturedUtc;
        FramesUsed = framesUsed;
        ValidPercentage = medianDepth.Count(d => d > 0) * 100.0 / medianDepth.Length;
        _threshold = BuildThreshold();
    }

    public string SerialNumber { get; }
    public int Width { get; }
    public int Height { get; }
    public float[] MedianDepth { get; }
    public float[] NearDepth { get; }
    public DateTimeOffset CapturedUtc { get; }
    public int FramesUsed { get; }
    public double ValidPercentage { get; }

    /// <summary>Tolerance at a given depth.</summary>
    public static float Tolerance(float z) => MathF.Min(ToleranceMaxMeters, ToleranceBaseMeters + (TolerancePerMeter2 * z * z));

    /// <summary>True when a valid depth sample shows the static scene. Pixels without a background are never background.</summary>
    public bool IsBackground(int index, float depthMeters) => depthMeters > 0 && depthMeters >= _threshold[index];

    /// <summary>Learns the background from a burst of frames of the empty scene.</summary>
    public static BackgroundModel Build(IReadOnlyList<CapturedFrameSet> frames)
    {
        if (frames.Count < MinFrames)
            throw new ArgumentException($"At least {MinFrames} frames are needed to learn the background (got {frames.Count}).", nameof(frames));
        var last = frames[^1];
        int w = last.DepthWidth, h = last.DepthHeight;
        var usable = frames.Where(f => f.DepthWidth == w && f.DepthHeight == h && f.DepthData.Length >= w * h).ToArray();
        if (usable.Length < MinFrames)
            throw new ArgumentException("The camera resolution changed during the background capture.", nameof(frames));

        int minValid = Math.Max(2, usable.Length / 4);
        var median = new float[w * h];
        var near = new float[w * h];
        Parallel.For(0, h, () => new float[usable.Length], (y, _, samples) =>
        {
            for (int i = y * w; i < (y + 1) * w; i++)
            {
                int k = 0;
                foreach (var f in usable)
                {
                    ushort raw = f.DepthData[i];
                    if (raw != 0) samples[k++] = raw * f.DepthScaleMeters;
                }
                if (k < minValid) continue;
                Array.Sort(samples, 0, k);
                float med = samples[k / 2];
                median[i] = med;
                near[i] = MathF.Max(samples[k / 10], med - MaxFlickerMeters);
            }
            return samples;
        }, _ => { });
        return new BackgroundModel(last.SerialNumber, w, h, median, near, DateTimeOffset.UtcNow, usable.Length);
    }

    private float[] BuildThreshold()
    {
        int w = Width, h = Height;
        var near = (float[])NearDepth.Clone();

        // Small holes (dark or shiny spots of the floor) flicker in and out later: give them their neighbours' depth.
        var next = new float[near.Length];
        for (int pass = 0; pass < HoleFillPixels; pass++)
        {
            Array.Copy(near, next, near.Length);
            for (int y = 0; y < h; y++)
            {
                for (int x = 0; x < w; x++)
                {
                    int i = (y * w) + x;
                    if (near[i] > 0) continue;
                    float m = float.MaxValue;
                    if (x > 0 && near[i - 1] > 0) m = near[i - 1];
                    if (x < w - 1 && near[i + 1] > 0) m = MathF.Min(m, near[i + 1]);
                    if (y > 0 && near[i - w] > 0) m = MathF.Min(m, near[i - w]);
                    if (y < h - 1 && near[i + w] > 0) m = MathF.Min(m, near[i + w]);
                    if (m < float.MaxValue) next[i] = m;
                }
            }
            (near, next) = (next, near);
        }

        // Nearest background depth in a 3 × 3 window: depth edges of the static scene jitter by about a pixel.
        var threshold = new float[near.Length];
        for (int y = 0; y < h; y++)
        {
            for (int x = 0; x < w; x++)
            {
                int i = (y * w) + x;
                if (near[i] <= 0)
                {
                    threshold[i] = float.MaxValue; // unknown background: keep whatever appears here
                    continue;
                }
                float m = near[i];
                for (int yy = Math.Max(0, y - 1); yy <= Math.Min(h - 1, y + 1); yy++)
                    for (int xx = Math.Max(0, x - 1); xx <= Math.Min(w - 1, x + 1); xx++)
                    {
                        float n = near[(yy * w) + xx];
                        if (n > 0 && n < m) m = n;
                    }
                threshold[i] = m - Tolerance(m);
            }
        }
        return threshold;
    }

    // ------------------------------------------------------------------ file format

    private const uint Magic = 0x31474244; // "DBG1"

    public void Save(string path)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(path)!);
        string temp = path + ".tmp";
        using (var bw = new BinaryWriter(File.Create(temp)))
        {
            bw.Write(Magic);
            bw.Write(SerialNumber);
            bw.Write(Width);
            bw.Write(Height);
            bw.Write(CapturedUtc.UtcTicks);
            bw.Write(FramesUsed);
            WriteFloats(bw, MedianDepth);
            WriteFloats(bw, NearDepth);
        }
        File.Move(temp, path, overwrite: true);
    }

    public static BackgroundModel Load(string path)
    {
        using var br = new BinaryReader(File.OpenRead(path));
        if (br.ReadUInt32() != Magic) throw new InvalidDataException("Not a background file.");
        string serial = br.ReadString();
        int w = br.ReadInt32(), h = br.ReadInt32();
        if (w is <= 0 or > 8192 || h is <= 0 or > 8192) throw new InvalidDataException("Invalid background size.");
        var utc = new DateTimeOffset(br.ReadInt64(), TimeSpan.Zero);
        int frames = br.ReadInt32();
        return new BackgroundModel(serial, w, h, ReadFloats(br, w * h), ReadFloats(br, w * h), utc, frames);
    }

    private static void WriteFloats(BinaryWriter bw, float[] data)
    {
        var bytes = new byte[data.Length * 4];
        Buffer.BlockCopy(data, 0, bytes, 0, bytes.Length);
        bw.Write(bytes);
    }

    private static float[] ReadFloats(BinaryReader br, int count)
    {
        var bytes = br.ReadBytes(count * 4);
        if (bytes.Length != count * 4) throw new InvalidDataException("Truncated background file.");
        var data = new float[count];
        Buffer.BlockCopy(bytes, 0, data, 0, bytes.Length);
        return data;
    }
}

/// <summary>Result of subtracting a background: <see cref="Mask"/> is true where the pixel shows the static scene.</summary>
/// <param name="FartherPercentage">
/// Share of comparable pixels that see clearly BEHIND the reference. Impossible for a fixed camera unless something
/// was taken away, so a large value means the camera moved.
/// </param>
public sealed record BackgroundMatch(bool[] Mask, int BackgroundPixels, int ForegroundPixels, double FartherPercentage, string? Problem)
{
    public bool IsUsable => Problem is null;
}

/// <summary>Applies a <see cref="BackgroundModel"/> to depth images.</summary>
public static class BackgroundSubtractor
{
    /// <summary>Foreground islands smaller than this (at 848 × 480, scaled with resolution) are noise, not an object.</summary>
    public const int MinIslandPixels = 60;
    public const double MovedCameraPercentage = 20.0;

    public static BackgroundMatch Match(BackgroundModel model, float[] depthMeters, int width, int height, bool removeSpecks = true)
    {
        if (model.Width != width || model.Height != height)
            return new BackgroundMatch([], 0, 0, 0,
                $"the empty scene was captured at {model.Width}×{model.Height} but the camera now runs at {width}×{height}. Capture the empty scene again");

        int n = width * height;
        var mask = new bool[n];
        int comparable = 0, farther = 0;
        for (int i = 0; i < n; i++)
        {
            float d = depthMeters[i];
            if (d <= 0) continue;
            mask[i] = model.IsBackground(i, d);
            float bg = model.MedianDepth[i];
            if (bg <= 0) continue;
            comparable++;
            if (d > bg + (3 * BackgroundModel.Tolerance(bg))) farther++;
        }

        if (removeSpecks) RemoveSpecks(mask, depthMeters, width, height);

        int back = 0, front = 0;
        for (int i = 0; i < n; i++)
        {
            if (depthMeters[i] <= 0) continue;
            if (mask[i]) back++; else front++;
        }
        double fartherPct = comparable > 0 ? farther * 100.0 / comparable : 0;
        string? problem = comparable >= 500 && fartherPct > MovedCameraPercentage
            ? $"{fartherPct:F0}% of the view lies behind the saved empty scene, so the camera or the scene has moved. Capture the empty scene again"
            : null;
        return new BackgroundMatch(mask, back, front, fartherPct, problem);
    }

    /// <summary>Background mask of a single frame (live preview).</summary>
    public static BackgroundMatch Match(BackgroundModel model, CapturedFrameSet frame, bool removeSpecks = true)
    {
        var depth = new float[frame.DepthWidth * frame.DepthHeight];
        int n = Math.Min(depth.Length, frame.DepthData.Length);
        for (int i = 0; i < n; i++) depth[i] = frame.DepthData[i] * frame.DepthScaleMeters;
        return Match(model, depth, frame.DepthWidth, frame.DepthHeight, removeSpecks);
    }

    /// <summary>Copy of the frame without its background depth pixels. <paramref name="keep"/> can protect pixels (camera-frame point).</summary>
    public static CapturedFrameSet ClearBackground(CapturedFrameSet f, bool[] mask, Func<Vector3, bool>? keep = null)
    {
        var depth = (ushort[])f.DepthData.Clone();
        var intr = f.DepthIntrinsics;
        int w = f.DepthWidth;
        float sx = intr.Width > 0 ? (float)intr.Width / w : 1f, sy = intr.Height > 0 ? (float)intr.Height / f.DepthHeight : 1f;
        for (int i = 0; i < mask.Length; i++)
        {
            if (!mask[i] || depth[i] == 0) continue;
            if (keep is not null)
            {
                float d = depth[i] * f.DepthScaleMeters;
                if (keep(new Vector3(((i % w * sx) - intr.Ppx) / intr.Fx * d, ((i / w * sy) - intr.Ppy) / intr.Fy * d, d))) continue;
            }
            depth[i] = 0;
        }
        return new CapturedFrameSet
        {
            SerialNumber = f.SerialNumber, SourceKind = f.SourceKind, FrameNumber = f.FrameNumber, TimestampUtc = f.TimestampUtc,
            ColorData = f.ColorData, ColorWidth = f.ColorWidth, ColorHeight = f.ColorHeight, ColorStride = f.ColorStride, ColorFormat = f.ColorFormat,
            DepthData = depth, DepthWidth = f.DepthWidth, DepthHeight = f.DepthHeight, DepthScaleMeters = f.DepthScaleMeters, IsDepthAlignedToColor = f.IsDepthAlignedToColor,
            ColorIntrinsics = f.ColorIntrinsics, DepthIntrinsics = f.DepthIntrinsics, Quality = f.Quality, MeasuredFps = f.MeasuredFps
        };
    }

    /// <summary>
    /// Single-camera path: clears the static scene from every frame. The floor (within 2 cm of Z = 0) is kept because
    /// that pipeline re-fits the floor around the object. Returns the input unchanged when the background does not fit.
    /// </summary>
    public static IReadOnlyList<CapturedFrameSet> Apply(
        IReadOnlyList<CapturedFrameSet> frames, BackgroundModel model, Matrix4x4 cameraToFloor, out string? problem)
    {
        problem = null;
        var output = new List<CapturedFrameSet>(frames.Count);
        foreach (var f in frames)
        {
            var match = Match(model, f);
            if (!match.IsUsable)
            {
                problem = match.Problem;
                return frames;
            }
            output.Add(ClearBackground(f, match.Mask, p => MathF.Abs(Vector3.Transform(p, cameraToFloor).Z) <= RegionDepthMask.FloorKeepMeters));
        }
        return output;
    }

    /// <summary>Turns small isolated foreground islands (8-connected) into background.</summary>
    private static void RemoveSpecks(bool[] mask, float[] depth, int w, int h)
    {
        int minSize = Math.Max(4, (int)Math.Round(MinIslandPixels * (w * (double)h) / (848.0 * 480.0)));
        var visited = new bool[mask.Length];
        var stack = new Stack<int>();
        var island = new List<int>();
        for (int s = 0; s < mask.Length; s++)
        {
            if (visited[s] || mask[s] || depth[s] <= 0) continue;
            island.Clear();
            visited[s] = true;
            stack.Push(s);
            while (stack.Count > 0)
            {
                int i = stack.Pop();
                island.Add(i);
                int x = i % w, y = i / w;
                for (int yy = Math.Max(0, y - 1); yy <= Math.Min(h - 1, y + 1); yy++)
                    for (int xx = Math.Max(0, x - 1); xx <= Math.Min(w - 1, x + 1); xx++)
                    {
                        int j = (yy * w) + xx;
                        if (visited[j] || mask[j] || depth[j] <= 0) continue;
                        visited[j] = true;
                        stack.Push(j);
                    }
            }
            if (island.Count < minSize)
                foreach (int i in island) mask[i] = true;
        }
    }
}

/// <summary>Holds the empty-scene reference of every camera and the on/off switch; shared by all pages.</summary>
public interface IBackgroundService
{
    bool Enabled { get; }
    IReadOnlyDictionary<string, BackgroundModel> Models { get; }

    /// <summary>The camera's background when subtraction is on and one was captured, otherwise null.</summary>
    BackgroundModel? ActiveFor(string serialNumber);

    event EventHandler? Changed;
    void SetEnabled(bool enabled);

    /// <summary>Stores (and saves) new backgrounds, replacing those of the same cameras.</summary>
    void SetModels(IReadOnlyList<BackgroundModel> models);

    /// <summary>Deletes every stored background and switches subtraction off.</summary>
    void Clear();
}

public sealed class BackgroundService : IBackgroundService
{
    private readonly string _folder;
    private readonly Action<bool>? _persistEnabled;
    private volatile IReadOnlyDictionary<string, BackgroundModel> _models;
    private volatile bool _enabled;

    public BackgroundService(string folder, bool enabled = false, Action<bool>? persistEnabled = null)
    {
        _folder = folder;
        _enabled = enabled;
        _persistEnabled = persistEnabled;
        var loaded = new Dictionary<string, BackgroundModel>(StringComparer.OrdinalIgnoreCase);
        if (Directory.Exists(folder))
        {
            foreach (string file in Directory.GetFiles(folder, "*.bg"))
            {
                try
                {
                    var m = BackgroundModel.Load(file);
                    loaded[m.SerialNumber] = m;
                }
                catch (Exception ex) when (ex is IOException or InvalidDataException or ArgumentException or UnauthorizedAccessException)
                {
                    // An unreadable background only means it has to be captured again.
                }
            }
        }
        _models = loaded;
    }

    public bool Enabled => _enabled;
    public IReadOnlyDictionary<string, BackgroundModel> Models => _models;
    public event EventHandler? Changed;

    public BackgroundModel? ActiveFor(string serialNumber) =>
        _enabled && _models.TryGetValue(serialNumber, out var m) ? m : null;

    public void SetEnabled(bool enabled)
    {
        if (_enabled == enabled) return;
        _enabled = enabled;
        _persistEnabled?.Invoke(enabled);
        Changed?.Invoke(this, EventArgs.Empty);
    }

    public void SetModels(IReadOnlyList<BackgroundModel> models)
    {
        foreach (var m in models) m.Save(PathFor(m.SerialNumber));
        var next = new Dictionary<string, BackgroundModel>(_models, StringComparer.OrdinalIgnoreCase);
        foreach (var m in models) next[m.SerialNumber] = m;
        _models = next;
        Changed?.Invoke(this, EventArgs.Empty);
    }

    public void Clear()
    {
        foreach (string serial in _models.Keys) File.Delete(PathFor(serial));
        _models = new Dictionary<string, BackgroundModel>(StringComparer.OrdinalIgnoreCase);
        bool wasEnabled = _enabled;
        _enabled = false;
        if (wasEnabled) _persistEnabled?.Invoke(false);
        Changed?.Invoke(this, EventArgs.Empty);
    }

    private string PathFor(string serial) =>
        Path.Combine(_folder, string.Concat(serial.Select(c => char.IsLetterOrDigit(c) ? c : '_')) + ".bg");
}
