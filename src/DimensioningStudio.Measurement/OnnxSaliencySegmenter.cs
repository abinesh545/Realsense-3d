using System.Numerics;
using DimensioningStudio.Core.Measurement;
using Microsoft.ML.OnnxRuntime;
using Microsoft.ML.OnnxRuntime.Tensors;

namespace DimensioningStudio.Measurement;

/// <summary>
/// AI salient-object segmentation using an ONNX model (default: U²-Net portable, u2netp.onnx).
/// The model's saliency mask is gated by the calibrated depth foreground mask so that only
/// physically valid points above the floor plane can be measured. If the model file is missing,
/// fails to load, or produces a degenerate mask, the geometric fallback is used and the result is
/// explicitly labeled as a fallback (never presented as AI output).
/// </summary>
public sealed class OnnxSaliencySegmenter : IObjectSegmenter, IDisposable
{
    private static readonly float[] Mean = [0.485f, 0.456f, 0.406f];
    private static readonly float[] Std = [0.229f, 0.224f, 0.225f];

    private readonly GeometricObjectSegmenter _fallback;
    private readonly object _initLock = new();
    private InferenceSession? _session;
    private string? _inputName;
    private int _inputHeight = 320;
    private int _inputWidth = 320;
    private string? _initError;
    private bool _initAttempted;
    private bool _disposed;

    public string ModelPath { get; }
    public string? ModelFileName => string.IsNullOrEmpty(ModelPath) ? null : Path.GetFileName(ModelPath);

    public OnnxSaliencySegmenter(string? modelPath, GeometricObjectSegmenter? fallback = null)
    {
        ModelPath = modelPath ?? string.Empty;
        _fallback = fallback ?? new GeometricObjectSegmenter();
    }

    public string Name => "ONNX saliency segmentation (U²-Net) + depth gating";
    public bool IsAiModel => true;

    public bool IsAvailable
    {
        get
        {
            if (_disposed || string.IsNullOrWhiteSpace(ModelPath) || !File.Exists(ModelPath)) return false;
            return _initError is null;
        }
    }

    public string StatusMessage
    {
        get
        {
            if (string.IsNullOrWhiteSpace(ModelPath))
                return "AI segmentation model path is not configured.";
            if (!File.Exists(ModelPath))
                return $"AI segmentation model not found: {ModelPath}";
            if (_initError is not null)
                return $"AI segmentation model failed to load: {_initError}";
            return _initAttempted
                ? $"AI segmentation ready: {ModelFileName} (ONNX Runtime, {_inputWidth}×{_inputHeight} input)."
                : $"AI segmentation model found: {ModelFileName} (loads on first use).";
        }
    }

    public SegmentationResult Segment(SegmentationRequest request)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);

        // 1. Deterministic geometric foreground (depth above calibrated floor), without operator correction yet.
        var geometric = _fallback.Segment(request with { Correction = null });

        if (!TryEnsureSession(out string? error))
        {
            return BuildFallbackResult(request, geometric, error ?? "model unavailable");
        }

        int w = request.DepthWidth;
        int h = request.DepthHeight;
        if (w <= 0 || h <= 0 || request.ColorBgr24.Length == 0 || request.ColorWidth <= 0 || request.ColorHeight <= 0)
        {
            return BuildFallbackResult(request, geometric, "missing color frame");
        }

        float[] saliencyNormalized;
        int outH, outW;
        try
        {
            var input = BuildInputTensor(request);
            using var results = _session!.Run([NamedOnnxValue.CreateFromTensor(_inputName!, input)]);
            var output = results.First();
            var tensor = output.AsTensor<float>();
            var dims = tensor.Dimensions.ToArray();
            (outH, outW) = ResolveOutputSpatialDims(dims);
            int needed = outH * outW;
            var raw = tensor.ToArray();
            if (raw.Length < needed)
            {
                return BuildFallbackResult(request, geometric, "unexpected model output shape");
            }

            saliencyNormalized = NormalizeMinMax(raw, needed);
        }
        catch (Exception ex)
        {
            _initError = ex.Message;
            return BuildFallbackResult(request, geometric, $"inference failed: {ex.Message}");
        }

        // 2. Resize the saliency map to the frame and threshold at the normalized midpoint.
        var saliency = ResizeAndThreshold(saliencyNormalized, outW, outH, w, h, threshold: 0.5f);
        int salCount = SegmentationMaskOps.Count(saliency);
        double salCoverage = salCount * 100.0 / (w * h);

        if (salCoverage < 0.05 || salCoverage > 95.0)
        {
            return BuildFallbackResult(request, geometric, $"AI saliency mask degenerate ({salCoverage:F2}% coverage)");
        }

        // 3. Gate saliency by the physical depth foreground.
        var gated = new bool[w * h];
        for (int i = 0; i < gated.Length; i++)
        {
            gated[i] = saliency[i] && geometric.Mask[i];
        }

        int gatedCount = SegmentationMaskOps.Count(gated);
        int minAcceptable = Math.Max(25, (int)(w * h * 0.001));
        if (gatedCount < minAcceptable)
        {
            return BuildFallbackResult(request, geometric, $"AI saliency did not overlap the depth foreground ({gatedCount} px)");
        }

        gated = SegmentationMaskOps.KeepLargestComponent(gated, w, h);
        gated = SegmentationMaskOps.ApplyCorrection(gated, w, h, request.Correction);

        return new SegmentationResult(
            w, h, gated, Name, IsAiModel: true,
            Notes: $"AI saliency ({ModelFileName}) gated by calibrated depth foreground" +
                   (request.Correction is { IsActive: true } c ? $"; operator correction: {c.Describe()}." : "."),
            SaliencyCoveragePercent: Math.Round(salCoverage, 2),
            UsedFallback: false);
    }

    private SegmentationResult BuildFallbackResult(SegmentationRequest request, SegmentationResult geometric, string reason)
    {
        var mask = SegmentationMaskOps.ApplyCorrection(geometric.Mask, geometric.Width, geometric.Height, request.Correction);
        return new SegmentationResult(
            geometric.Width, geometric.Height, mask,
            BackendName: _fallback.Name + " (AI fallback)",
            IsAiModel: false,
            Notes: $"AI segmentation unavailable ({reason}); geometric depth segmentation used." +
                   (request.Correction is { IsActive: true } c ? $" Operator correction: {c.Describe()}." : string.Empty),
            SaliencyCoveragePercent: 0,
            UsedFallback: true);
    }

    private bool TryEnsureSession(out string? error)
    {
        if (_initError is not null) { error = _initError; return false; }
        if (_session is not null) { error = null; return true; }
        if (string.IsNullOrWhiteSpace(ModelPath) || !File.Exists(ModelPath))
        {
            error = $"model file not found ({ModelPath})";
            return false;
        }

        lock (_initLock)
        {
            if (_session is not null) { error = null; return true; }
            if (_initError is not null) { error = _initError; return false; }
            if (_disposed) { error = "segmenter disposed"; return false; }

            _initAttempted = true;
            try
            {
                var options = new SessionOptions
                {
                    GraphOptimizationLevel = GraphOptimizationLevel.ORT_ENABLE_ALL,
                    IntraOpNumThreads = Math.Clamp(Environment.ProcessorCount / 2, 1, 4)
                };
                _session = new InferenceSession(ModelPath, options);

                var input = _session.InputMetadata.First();
                _inputName = input.Key;
                var dims = input.Value.Dimensions;
                // Expected NCHW layout: [N, C, H, W]; keep the 320x320 default when dimensions are dynamic.
                if (dims.Length == 4 && dims[2] > 0 && dims[3] > 0)
                {
                    _inputHeight = dims[2];
                    _inputWidth = dims[3];
                }

                error = null;
                return true;
            }
            catch (Exception ex)
            {
                _initError = ex.Message;
                _session?.Dispose();
                _session = null;
                error = _initError;
                return false;
            }
        }
    }

    private DenseTensor<float> BuildInputTensor(SegmentationRequest request)
    {
        int inH = _inputHeight;
        int inW = _inputWidth;
        var tensor = new DenseTensor<float>([1, 3, inH, inW]);
        var buffer = tensor.Buffer.Span;

        int srcW = request.ColorWidth;
        int srcH = request.ColorHeight;
        int stride = request.ColorStride;
        var color = request.ColorBgr24;
        int plane = inH * inW;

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

                int p00 = (y0 * stride) + (x0 * 3);
                int p10 = (y0 * stride) + (x1 * 3);
                int p01 = (y1 * stride) + (x0 * 3);
                int p11 = (y1 * stride) + (x1 * 3);

                // Source is BGR24; network expects RGB planes in NCHW order.
                for (int c = 0; c < 3; c++)
                {
                    int bgrOffset = 2 - c;
                    float v00 = color[Math.Min(p00 + bgrOffset, color.Length - 1)];
                    float v10 = color[Math.Min(p10 + bgrOffset, color.Length - 1)];
                    float v01 = color[Math.Min(p01 + bgrOffset, color.Length - 1)];
                    float v11 = color[Math.Min(p11 + bgrOffset, color.Length - 1)];

                    float top = v00 + ((v10 - v00) * wx);
                    float bottom = v01 + ((v11 - v01) * wx);
                    float value = top + ((bottom - top) * wy);

                    buffer[(c * plane) + (oy * inW) + ox] = ((value / 255f) - Mean[c]) / Std[c];
                }
            }
        }

        return tensor;
    }

    private static (int Height, int Width) ResolveOutputSpatialDims(int[] dims)
    {
        // Typical layouts: [1,1,H,W], [1,H,W], [H,W].
        if (dims.Length >= 2)
        {
            int h = dims[^2];
            int w = dims[^1];
            if (h > 0 && w > 0) return (h, w);
        }
        return (320, 320);
    }

    private static float[] NormalizeMinMax(float[] raw, int count)
    {
        float min = float.MaxValue;
        float max = float.MinValue;
        for (int i = 0; i < count; i++)
        {
            float v = raw[i];
            if (!float.IsFinite(v)) continue;
            if (v < min) min = v;
            if (v > max) max = v;
        }

        var result = new float[count];
        float range = max - min;
        if (!float.IsFinite(range) || range < 1e-9f) return result;

        for (int i = 0; i < count; i++)
        {
            float v = raw[i];
            result[i] = float.IsFinite(v) ? (v - min) / range : 0f;
        }
        return result;
    }

    private static bool[] ResizeAndThreshold(float[] map, int mapW, int mapH, int dstW, int dstH, float threshold)
    {
        var result = new bool[dstW * dstH];
        for (int y = 0; y < dstH; y++)
        {
            float fy = ((y + 0.5f) * mapH / dstH) - 0.5f;
            int y0 = Math.Clamp((int)MathF.Floor(fy), 0, mapH - 1);
            int y1 = Math.Min(y0 + 1, mapH - 1);
            float wy = Math.Clamp(fy - y0, 0f, 1f);

            for (int x = 0; x < dstW; x++)
            {
                float fx = ((x + 0.5f) * mapW / dstW) - 0.5f;
                int x0 = Math.Clamp((int)MathF.Floor(fx), 0, mapW - 1);
                int x1 = Math.Min(x0 + 1, mapW - 1);
                float wx = Math.Clamp(fx - x0, 0f, 1f);

                float v00 = map[(y0 * mapW) + x0];
                float v10 = map[(y0 * mapW) + x1];
                float v01 = map[(y1 * mapW) + x0];
                float v11 = map[(y1 * mapW) + x1];

                float top = v00 + ((v10 - v00) * wx);
                float bottom = v01 + ((v11 - v01) * wx);
                float value = top + ((bottom - top) * wy);
                result[(y * dstW) + x] = value >= threshold;
            }
        }
        return result;
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        lock (_initLock)
        {
            _session?.Dispose();
            _session = null;
        }
    }
}
