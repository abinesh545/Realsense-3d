using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Chooses the active segmentation backend for irregular objects: the AI ONNX saliency model
/// when enabled and available, otherwise the deterministic geometric depth segmenter.
/// Never reports fallback output as AI output.
/// </summary>
public sealed class ObjectSegmentationService : IDisposable
{
    private readonly GeometricObjectSegmenter _geometric = new();
    private OnnxSaliencySegmenter? _ai;
    private string? _configuredPath;
    private bool _preferAi = true;
    private bool _disposed;

    public bool PreferAi => _preferAi;
    public string? ResolvedModelPath { get; private set; }
    public string? ConfiguredModelPath => _configuredPath;

    public bool IsAiAvailable => _preferAi && _ai is { IsAvailable: true };

    public IObjectSegmenter ActiveSegmenter => IsAiAvailable ? _ai! : _geometric;

    public string StatusText
    {
        get
        {
            if (!_preferAi)
                return "AI segmentation disabled in Settings — using geometric depth segmentation.";
            if (_ai is null)
                return $"AI model not found ({_configuredPath ?? "not configured"}) — using geometric depth segmentation fallback.";
            if (!_ai.IsAvailable)
                return _ai.StatusMessage + " — using geometric depth segmentation fallback.";
            return _ai.StatusMessage;
        }
    }

    public ObjectSegmentationService(string? modelPath = null, bool preferAi = true)
    {
        Configure(modelPath, preferAi);
    }

    /// <summary>
    /// Resolves the configured model path against absolute, application directory, and LocalAppData locations.
    /// </summary>
    public static string? ResolveModelPath(string? configuredPath)
    {
        if (string.IsNullOrWhiteSpace(configuredPath)) return null;
        string p = configuredPath.Trim();

        if (Path.IsPathRooted(p))
            return File.Exists(p) ? Path.GetFullPath(p) : null;

        string baseDir = AppContext.BaseDirectory;
        string appCandidate = Path.GetFullPath(Path.Combine(baseDir, p));
        if (File.Exists(appCandidate)) return appCandidate;

        string localDir = Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "DimensioningStudio");
        string localCandidate = Path.GetFullPath(Path.Combine(localDir, p));
        if (File.Exists(localCandidate)) return localCandidate;

        return null;
    }

    public void Configure(string? modelPath, bool preferAi)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);

        _configuredPath = modelPath;
        _preferAi = preferAi;

        _ai?.Dispose();
        _ai = null;
        ResolvedModelPath = null;

        if (!preferAi) return;

        ResolvedModelPath = ResolveModelPath(modelPath);
        if (ResolvedModelPath is not null)
        {
            _ai = new OnnxSaliencySegmenter(ResolvedModelPath, _geometric);
        }
    }

    public SegmentationResult Segment(SegmentationRequest request) => ActiveSegmenter.Segment(request);

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _ai?.Dispose();
        _ai = null;
    }
}
