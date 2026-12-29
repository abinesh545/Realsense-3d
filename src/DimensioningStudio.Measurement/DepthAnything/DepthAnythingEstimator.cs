using System.Diagnostics;
using DimensioningStudio.Core.Camera;
using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;

namespace DimensioningStudio.Measurement.DepthAnything;

/// <summary>What the network's output means.</summary>
public enum DepthAnythingOutputKind
{
    /// <summary>Depth Anything V2 relative models: affine-invariant inverse depth (larger = closer).</summary>
    RelativeDisparity,

    /// <summary>Depth Anything V2 metric fine-tunes (hypersim / vkitti): depth in metres (still re-aligned).</summary>
    MetricDepth
}

/// <summary>Raw network output resampled onto the camera's depth grid (aligned to colour).</summary>
public sealed record DepthAnythingPrediction(
    float[] Values,
    int Width,
    int Height,
    DepthAnythingOutputKind Kind,
    double InferenceMs,
    int InputWidth,
    int InputHeight);

/// <summary>
/// Monocular depth estimation with Depth Anything V2 exported to ONNX (default: the Apache-2.0 "Small" model,
/// <c>models/depth_anything_v2_small.onnx</c>). Runs on the ONNX Runtime CPU provider that the app already ships for
/// U²-Net. The network sees only the colour image: it produces dense, hole-free depth whose discontinuities follow
/// the image edges, but up to an unknown scale and shift — <see cref="DepthAnythingMetricAligner"/> turns it into
/// metres.
/// </summary>
public sealed class DepthAnythingEstimator : IDisposable
{
    private static readonly float[] Mean = [0.485f, 0.456f, 0.406f];
    private static readonly float[] Std = [0.229f, 0.224f, 0.225f];
    private const int PatchSize = 14;

    private readonly object _lock = new();
    private InferenceSession? _session;
    private string? _inputName;
    private int _fixedInputW, _fixedInputH;
    private string? _initError;
    private bool _disposed;

    public DepthAnythingEstimator(string modelPath, int targetShortSide = 518, DepthAnythingOutputKind? kind = null)
    {
        ModelPath = modelPath;
        TargetShortSide = Math.Max(PatchSize * 8, targetShortSide);
        Kind = kind ?? (Path.GetFileName(modelPath).Contains("metric", StringComparison.OrdinalIgnoreCase)
            ? DepthAnythingOutputKind.MetricDepth
            : DepthAnythingOutputKind.RelativeDisparity);
    }

    public string ModelPath { get; }
    public int TargetShortSide { get; }
    public DepthAnythingOutputKind Kind { get; }
    public bool IsAvailable => !_disposed && File.Exists(ModelPath) && _initError is null;

    public string StatusMessage =>
        !File.Exists(ModelPath) ? $"Depth Anything model not found: {ModelPath}" :
        _initError is not null ? $"Depth Anything model failed to load: {_initError}" :
        _session is null ? $"Depth Anything V2 found: {Path.GetFileName(ModelPath)} (loads on first use)." :
        $"Depth Anything V2 ready: {Path.GetFileName(ModelPath)} ({(Kind == DepthAnythingOutputKind.MetricDepth ? "metric" : "relative")} output, ONNX Runtime CPU).";

    /// <summary>Runs the network on <paramref name="frame"/>'s colour image and resamples the output onto its depth grid.</summary>
    public DepthAnythingPrediction Predict(CapturedFrameSet frame)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        if (frame.ColorData.Length == 0 || frame.ColorWidth <= 0 || frame.ColorHeight <= 0)
            throw new InvalidOperationException("The frame has no colour image for Depth Anything.");
        EnsureSession();

        var (inW, inH) = InputSize(frame.ColorWidth, frame.ColorHeight);
        var input = BuildInput(frame, inW, inH);
        var sw = Stopwatch.StartNew();
        float[] raw;
        int outW, outH;
        lock (_lock)
        {
            using var results = _session!.Run([NamedOnnxValue.CreateFromTensor(_inputName!, input)]);
            var tensor = results.First().AsTensor<float>();
            var dims = tensor.Dimensions.ToArray();
            if (dims.Length < 2) throw new InvalidOperationException("Unexpected Depth Anything output shape.");
            outH = dims[^2];
            outW = dims[^1];
            raw = tensor.ToArray();
        }
        sw.Stop();

        int w = frame.DepthWidth > 0 ? frame.DepthWidth : frame.ColorWidth;
        int h = frame.DepthHeight > 0 ? frame.DepthHeight : frame.ColorHeight;
        var values = Resize(raw, outW, outH, w, h);
        return new DepthAnythingPrediction(values, w, h, Kind, sw.Elapsed.TotalMilliseconds, inW, inH);
    }

    private (int W, int H) InputSize(int srcW, int srcH)
    {
        if (_fixedInputW > 0 && _fixedInputH > 0) return (_fixedInputW, _fixedInputH);
        double scale = (double)TargetShortSide / Math.Min(srcW, srcH);
        int w = Math.Max(PatchSize, (int)Math.Round(srcW * scale / PatchSize) * PatchSize);
        int h = Math.Max(PatchSize, (int)Math.Round(srcH * scale / PatchSize) * PatchSize);
        return (w, h);
    }

    private void EnsureSession()
    {
        if (_session is not null) return;
        lock (_lock)
        {
            if (_session is not null) return;
            if (_initError is not null) throw new InvalidOperationException(_initError);
            if (!File.Exists(ModelPath)) throw new FileNotFoundException("Depth Anything model not found.", ModelPath);
            try
            {
                var options = new SessionOptions
                {
                    GraphOptimizationLevel = GraphOptimizationLevel.ORT_ENABLE_ALL,
                    IntraOpNumThreads = Math.Clamp(Environment.ProcessorCount - 1, 1, 8)
                };
                _session = new InferenceSession(ModelPath, options);
                var input = _session.InputMetadata.First();
                _inputName = input.Key;
                var dims = input.Value.Dimensions;
                if (dims.Length == 4 && dims[2] > 0 && dims[3] > 0)
                {
                    _fixedInputH = dims[2];
                    _fixedInputW = dims[3];
                }
            }
            catch (Exception ex)
            {
                _initError = ex.Message;
                _session?.Dispose();
                _session = null;
                throw new InvalidOperationException($"Depth Anything model failed to load: {ex.Message}", ex);
            }
        }
    }

    private static DenseTensor<float> BuildInput(CapturedFrameSet frame, int inW, int inH)
    {
        var tensor = new DenseTensor<float>([1, 3, inH, inW]);
        var buf = tensor.Buffer.Span;
        int srcW = frame.ColorWidth, srcH = frame.ColorHeight, stride = frame.ColorStride;
        var color = frame.ColorData;
        bool bgr = frame.ColorFormat == CameraPixelFormat.Bgr24;
        int plane = inW * inH;
        int last = color.Length - 1;

        for (int oy = 0; oy < inH; oy++)
        {
            float fy = ((oy + 0.5f) * srcH / inH) - 0.5f;
            int y0 = Math.Clamp((int)MathF.Floor(fy), 0, srcH - 1);
            int y1 = Math.Min(y0 + 1, srcH - 1);
            float wy = Math.Clamp(fy - y0, 0f, 1f);
            for (int ox = 0; ox < inW; ox++)
            {
                float fx = ((ox + 0.5f) * srcW / inW) - 0.5f;
                int x0 = Math.Clamp((int)MathF.Floor(fx), 0, srcW - 1);
                int x1 = Math.Min(x0 + 1, srcW - 1);
                float wx = Math.Clamp(fx - x0, 0f, 1f);
                int p00 = (y0 * stride) + (x0 * 3), p10 = (y0 * stride) + (x1 * 3);
                int p01 = (y1 * stride) + (x0 * 3), p11 = (y1 * stride) + (x1 * 3);
                for (int c = 0; c < 3; c++)
                {
                    int off = bgr ? 2 - c : c; // network wants RGB planes
                    float top = color[Math.Min(p00 + off, last)] + ((color[Math.Min(p10 + off, last)] - color[Math.Min(p00 + off, last)]) * wx);
                    float bot = color[Math.Min(p01 + off, last)] + ((color[Math.Min(p11 + off, last)] - color[Math.Min(p01 + off, last)]) * wx);
                    float v = top + ((bot - top) * wy);
                    buf[(c * plane) + (oy * inW) + ox] = ((v / 255f) - Mean[c]) / Std[c];
                }
            }
        }
        return tensor;
    }

    /// <summary>Bilinear resample (pixel-centre aligned) of a row-major map.</summary>
    internal static float[] Resize(float[] src, int srcW, int srcH, int dstW, int dstH)
    {
        var dst = new float[dstW * dstH];
        for (int y = 0; y < dstH; y++)
        {
            float fy = ((y + 0.5f) * srcH / dstH) - 0.5f;
            int y0 = Math.Clamp((int)MathF.Floor(fy), 0, srcH - 1);
            int y1 = Math.Min(y0 + 1, srcH - 1);
            float wy = Math.Clamp(fy - y0, 0f, 1f);
            for (int x = 0; x < dstW; x++)
            {
                float fx = ((x + 0.5f) * srcW / dstW) - 0.5f;
                int x0 = Math.Clamp((int)MathF.Floor(fx), 0, srcW - 1);
                int x1 = Math.Min(x0 + 1, srcW - 1);
                float wx = Math.Clamp(fx - x0, 0f, 1f);
                float top = src[(y0 * srcW) + x0] + ((src[(y0 * srcW) + x1] - src[(y0 * srcW) + x0]) * wx);
                float bot = src[(y1 * srcW) + x0] + ((src[(y1 * srcW) + x1] - src[(y1 * srcW) + x0]) * wx);
                dst[(y * dstW) + x] = top + ((bot - top) * wy);
            }
        }
        return dst;
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        lock (_lock)
        {
            _session?.Dispose();
            _session = null;
        }
    }
}
