using System.Collections.ObjectModel;
using System.Windows.Media.Imaging;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement.DepthAnything;
using DimensioningStudio.Measurement.DualCamera;

namespace DimensioningStudio.App.ViewModels;

/// <summary>How Measurement Studio captures and calculates.</summary>
public enum StudioMethod
{
    /// <summary>RealSense stereo depth (single camera or dual-camera fused, per the header switch).</summary>
    RealSense,

    /// <summary>Depth Anything V3: monocular AI depth from the colour image, scaled to metres.</summary>
    DepthAnythingV3,

    /// <summary>Fusion: RealSense metric depth + Depth Anything V3 edges and hole filling, per pixel and per dimension.</summary>
    Fusion,

    /// <summary>Silhouette: the object's outline in every camera (cut out against the empty scene) intersected in 3D,
    /// trimmed by RealSense free space — measures dark and shiny bags RealSense cannot see.</summary>
    Silhouette
}

/// <summary>Entry of the Measurement Method dropdown.</summary>
public sealed record StudioMethodOption(StudioMethod Method, string Label, string Description)
{
    public override string ToString() => Label;
}

/// <summary>How Depth Anything V3 gets its metric scale (Depth Anything V3 method).</summary>
public sealed record AnchorOption(DepthAnchorMode Mode, string Label)
{
    public override string ToString() => Label;
}

/// <summary>
/// The latest result of one measuring method. It stays on the page until that same method measures again, so
/// RealSense, Depth Anything V3 and Fusion results can be compared side by side.
/// </summary>
public sealed partial class MethodResultCard : ObservableObject
{
    public MethodResultCard(StudioMethod method, string title, string subtitle)
    {
        Method = method;
        Title = title;
        Subtitle = subtitle;
    }

    public StudioMethod Method { get; }
    public string Title { get; }
    public string Subtitle { get; }

    /// <summary>Lines under the dimensions: scale fits, per-dimension sources, comparison rows, findings.</summary>
    public ObservableCollection<string> Details { get; } = [];

    [ObservableProperty] private bool _hasResult;
    [ObservableProperty] private bool _isFocused;
    [ObservableProperty] private bool _isValid;
    [ObservableProperty] private string _statusText = "NOT MEASURED";
    [ObservableProperty] private string _timeText = string.Empty;
    [ObservableProperty] private string _dimensionsText = "—";
    [ObservableProperty] private string _volumeText = string.Empty;
    [ObservableProperty] private string _mainBodyText = string.Empty;
    [ObservableProperty] private string _camerasText = string.Empty;
    [ObservableProperty] private WriteableBitmap? _depthImage;
    [ObservableProperty] private bool _hasDepthImage;
    [ObservableProperty] private string _correctionText = string.Empty;
    [ObservableProperty] private bool _isCorrected;

    public string EmptyText => $"Not measured yet. Choose \"{Title}\" in Measurement Method and click MEASURE.";

    /// <summary>Shows this card's result in the main panels (set by the page).</summary>
    public IRelayCommand? ShowCommand { get; set; }

    // ------------------------------------------------------------------ stored result

    internal MeasurementResult? Result { get; private set; }

    /// <summary>The method's own result before any reference-box correction (what a new reference is learnt from).</summary>
    internal MeasurementResult? RawResult { get; private set; }
    internal LabeledPointCloud? Display { get; private set; }
    internal FusedMeasurementOutcome? Outcome { get; private set; }
    internal WriteableBitmap? Overlay { get; private set; }
    internal IReadOnlyList<CapturedFrameSet> Frames { get; private set; } = [];
    internal IReadOnlyList<string> Notes { get; private set; } = [];
    internal string Summary { get; private set; } = string.Empty;

    internal void Set(MeasurementResult result, LabeledPointCloud? display, FusedMeasurementOutcome? outcome, WriteableBitmap? overlay,
        IReadOnlyList<CapturedFrameSet> frames, IReadOnlyList<string> notes, IEnumerable<string> details, WriteableBitmap? depthImage,
        string cameras, string summary, DimensionUnit unit, ReferenceCorrection? correction = null)
    {
        RawResult = result;
        Result = correction is null ? result : ReferenceCorrector.Apply(result, correction);
        SetCorrectionText(correction);
        Display = display;
        Outcome = outcome;
        Overlay = overlay;
        Frames = frames;
        Notes = notes;
        Summary = correction is null ? summary
            : $"{summary} Reference-box corrected: {Result.LengthMm:F0} × {Result.WidthMm:F0} × {Result.HeightMm:F0} mm.";
        Details.Clear();
        foreach (var d in details) Details.Add(d);
        DepthImage = depthImage;
        HasDepthImage = depthImage is not null;
        CamerasText = cameras;
        TimeText = DateTime.Now.ToString("HH:mm:ss");
        HasResult = true;
        IsValid = result.IsValid;
        StatusText = result.IsValid ? "VALID" : "CHECK";
        Refresh(unit);
    }

    /// <summary>Re-applies (or removes, with null) the reference-box correction to the stored result.</summary>
    internal void Recorrect(ReferenceCorrection? correction, DimensionUnit unit)
    {
        if (RawResult is not { } raw) return;
        Result = correction is null ? raw : ReferenceCorrector.Apply(raw, correction);
        SetCorrectionText(correction);
        Refresh(unit);
    }

    private void SetCorrectionText(ReferenceCorrection? c)
    {
        IsCorrected = c is not null;
        CorrectionText = c is null ? string.Empty
            : $"Reference-box corrected (L ×{c.ScaleLength:F3}, W ×{c.ScaleWidth:F3}, H ×{c.ScaleHeight:F3})" +
              (RawResult is { } raw ? $" — raw {raw.LengthMm:F0} × {raw.WidthMm:F0} × {raw.HeightMm:F0} mm" : string.Empty);
    }

    internal void Clear()
    {
        Result = null;
        RawResult = null;
        IsCorrected = false;
        CorrectionText = string.Empty;
        Display = null;
        Outcome = null;
        Overlay = null;
        Frames = [];
        Notes = [];
        Summary = string.Empty;
        Details.Clear();
        DepthImage = null;
        HasDepthImage = false;
        HasResult = false;
        IsFocused = false;
        IsValid = false;
        StatusText = "NOT MEASURED";
        TimeText = CamerasText = VolumeText = MainBodyText = string.Empty;
        DimensionsText = "—";
    }

    /// <summary>Re-formats the dimensions in the chosen unit.</summary>
    internal void Refresh(DimensionUnit unit)
    {
        if (Result is not { } r) return;
        string u = unit switch { DimensionUnit.Centimeters => "cm", DimensionUnit.Inches => "in", _ => "mm" };
        DimensionsText = $"{Fmt(r.LengthMm, unit)} × {Fmt(r.WidthMm, unit)} × {Fmt(r.HeightMm, unit)} {u}";
        var f = r.Fused;
        VolumeText = f is not null
            ? $"Box {r.BoundingBoxVolumeLitres:F2} L  •  envelope {f.EnvelopeVolumeLitres:F2} L  •  occupied {f.OccupiedVolumeLitres:F2} L"
            : $"Box {r.BoundingBoxVolumeLitres:F2} L";
        MainBodyText = r.MainBody is { } mb
            ? $"Main body (internal): {Fmt(mb.LengthMm, unit)} × {Fmt(mb.WidthMm, unit)} × {Fmt(mb.HeightMm, unit)} {u}"
            : string.Empty;
    }

    private static string Fmt(double mm, DimensionUnit unit) => unit switch
    {
        DimensionUnit.Centimeters => (mm / 10.0).ToString("F1"),
        DimensionUnit.Inches => (mm / 25.4).ToString("F2"),
        _ => mm.ToString("F0")
    };
}
