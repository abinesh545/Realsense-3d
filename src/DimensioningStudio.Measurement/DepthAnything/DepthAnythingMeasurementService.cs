using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Vision.Aruco;

namespace DimensioningStudio.Measurement.DepthAnything;

public sealed record DepthAnythingCameraReport(
    string Label,
    string SerialNumber,
    double InferenceMs,
    int InputWidth,
    int InputHeight,
    DepthAnythingAlignment Alignment,
    DepthFusionStats? Fusion = null);

/// <summary>Section 2 — Depth Anything only.</summary>
public sealed record DepthAnythingMeasurementOutcome(
    FusedMeasurementOutcome Measurement,
    IReadOnlyList<FusedDepthView> Views,
    IReadOnlyList<DepthAnythingCameraReport> Cameras,
    BgraImage Overlay,
    BgraImage DepthImage);

/// <summary>One dimension of the collaborative result, with the method it was taken from and why.</summary>
public sealed record ReconciledDimension(string Name, double ValueMm, string Source, string Reason);

/// <summary>Section 3 — Depth Anything + RealSense.</summary>
public sealed record CollaborativeMeasurementOutcome(
    FusedMeasurementOutcome Fused,
    FusedMeasurementOutcome? RealSenseOnly,
    FusedMeasurementOutcome? DepthAnythingOnly,
    IReadOnlyList<ReconciledDimension> Final,
    double FinalBoxVolumeLitres,
    bool FinalIsValid,
    IReadOnlyList<DepthAnythingCameraReport> Cameras,
    IReadOnlyList<string> Findings,
    BgraImage Overlay,
    BgraImage SourceMap);

/// <summary>
/// Runs the two Depth Anything V3 measurement methods on bursts captured from every world-calibrated camera.
/// <para>Image subtraction: when an empty-scene reference is passed (<c>backgroundFor</c>), every view — RealSense,
/// Depth Anything and fused — gets the camera's background mask, so pixels that look exactly like the empty scene
/// (floor clutter, walls, table legs, cables) never become object points. The mask is decided on the RealSense depth
/// where it is valid and on the view's own depth in RealSense holes, so Depth Anything's hole fill is subtracted too.</para>
/// Both reuse the dual-camera fused engine (<see cref="FusedMeasurementEngine"/>: ArUco world frame, cross-view
/// filtering, category models, box / envelope / occupied volumes); they differ in the depth image each camera
/// contributes.
/// </summary>
public sealed class DepthAnythingMeasurementService : IDisposable
{
    private DepthAnythingEstimator? _estimator;
    private string? _configured;

    public DepthAnythingMeasurementService(string? modelPath = null) => Configure(modelPath);

    public string? ResolvedModelPath { get; private set; }
    public bool IsAvailable => _estimator is { IsAvailable: true };

    public string StatusText => _estimator?.StatusMessage
        ?? $"Depth Anything 3 model not found ({_configured ?? "not configured"}). Put depth_anything_v3_small.onnx (with its .onnx_data weight files) in the models folder or set the path in Settings.";

    public void Configure(string? modelPath)
    {
        if (_configured == modelPath && _estimator is not null) return;
        _configured = modelPath;
        _estimator?.Dispose();
        _estimator = null;
        ResolvedModelPath = ObjectSegmentationService.ResolveModelPath(modelPath);
        if (ResolvedModelPath is not null) _estimator = new DepthAnythingEstimator(ResolvedModelPath);
    }

    // ================================================================ section 2: Depth Anything only

    public DepthAnythingMeasurementOutcome MeasureDepthAnything(
        IReadOnlyList<DualCameraCapture> captures,
        string category,
        MeasurementMode mode,
        AppSettings settings,
        DepthAnchorMode anchor,
        MeasurementRegion? region = null,
        Func<string, BackgroundModel?>? backgroundFor = null)
    {
        var est = RequireEstimator();
        var rsViews = BuildRealSenseViews(captures);
        var predictions = rsViews.Select(v => est.Predict(v.ReferenceFrame!)).ToList();
        var (daViews, reports) = BuildDepthAnythingViews(rsViews, predictions, anchor);
        if (daViews.Count == 0)
            throw new InvalidOperationException("Depth Anything could not be scaled to metres for any camera: " +
                                                string.Join(" | ", reports.Select(r => $"{r.Label}: {r.Alignment.Failure}")));

        var bgWarnings = AttachBackgrounds(rsViews, daViews, backgroundFor);
        var outcome = RunEngine(daViews, captures, category, mode, settings, region, "Depth Anything V3", bgWarnings);
        var views = outcome.AlignedViews ?? daViews;
        var overlay = DualCameraMeasurementService.RenderOverlay(views, outcome);
        var depthImg = DepthPreview.Compose(daViews.Select(v => DepthPreview.Colorize(v.DepthMeters, v.Width, v.Height, v.BackgroundMask)).ToList());
        return new DepthAnythingMeasurementOutcome(outcome, views, reports, overlay, depthImg);
    }

    // ================================================================ section 3: Depth Anything + RealSense

    public CollaborativeMeasurementOutcome MeasureCollaborative(
        IReadOnlyList<DualCameraCapture> captures,
        string category,
        MeasurementMode mode,
        AppSettings settings,
        MeasurementRegion? region = null,
        DepthFusionOptions? fusionOptions = null,
        Func<string, BackgroundModel?>? backgroundFor = null)
    {
        var est = RequireEstimator();
        var rsViews = BuildRealSenseViews(captures);
        var predictions = rsViews.Select(v => est.Predict(v.ReferenceFrame!)).ToList();

        // Pixel-level collaboration per camera.
        var fusedViews = new List<FusedDepthView>();
        var reports = new List<DepthAnythingCameraReport>();
        var sourcePanels = new List<BgraImage>();
        for (int i = 0; i < rsViews.Count; i++)
        {
            var v = rsViews[i];
            var p = predictions[i];
            var align = DepthAnythingMetricAligner.AlignToDepth(p, v.DepthMeters);
            if (!align.Ok)
            {
                // Without a scale, Depth Anything cannot help this camera: use its RealSense depth unchanged.
                fusedViews.Add(v);
                reports.Add(new DepthAnythingCameraReport(v.Label, v.SerialNumber, p.InferenceMs, p.InputWidth, p.InputHeight, align));
                sourcePanels.Add(DepthPreview.Colorize(v.DepthMeters, v.Width, v.Height));
                continue;
            }
            var fusion = DepthFusion.Fuse(v.DepthMeters, align.MetricDepth, v.Width, v.Height, fusionOptions);
            fusedViews.Add(new FusedDepthView(v.SerialNumber, v.Label, v.Intrinsics, fusion.Depth, v.CameraToWorld, v.WorldPose, v.ReferenceFrame, v.FramesUsed));
            reports.Add(new DepthAnythingCameraReport(v.Label, v.SerialNumber, p.InferenceMs, p.InputWidth, p.InputHeight, align, fusion.Stats));
            sourcePanels.Add(DepthPreview.SourceMap(v, fusion));
        }

        var bgWarnings = AttachBackgrounds(rsViews, fusedViews, backgroundFor);
        var fused = RunEngine(fusedViews, captures, category, mode, settings, region, "Depth Anything V3 + RealSense", bgWarnings);

        // The comparison methods see the same empty-scene subtraction, so the three rows stay comparable.
        var rsMasked = rsViews.ToList();
        AttachBackgrounds(rsViews, rsMasked, backgroundFor);
        FusedMeasurementOutcome? rsOnly = TryRun(() => RunEngine(rsMasked, captures, category, mode, settings, region, null, bgWarnings));
        FusedMeasurementOutcome? daOnly = TryRun(() =>
        {
            var (daViews, _) = BuildDepthAnythingViews(rsViews, predictions, DepthAnchorMode.Auto);
            AttachBackgrounds(rsViews, daViews, backgroundFor);
            return daViews.Count > 0 ? RunEngine(daViews, captures, category, mode, settings, region, "Depth Anything V3", bgWarnings) : null;
        });

        var (final, valid, findings) = Reconcile(fused, rsOnly, daOnly, reports);
        double boxL = final[0].ValueMm * final[1].ValueMm * final[2].ValueMm / 1_000_000.0;

        var overlay = DualCameraMeasurementService.RenderOverlay(fused.AlignedViews ?? fusedViews, fused);
        return new CollaborativeMeasurementOutcome(fused, rsOnly, daOnly, final, boxL, valid, reports, findings, overlay, DepthPreview.Compose(sourcePanels));
    }

    /// <summary>
    /// Dimension-level "best of each": the pixel-fused result is the default for every dimension. A dimension falls
    /// back to RealSense only when fusion moved it far from RealSense while Depth Anything alone sides with RealSense —
    /// i.e. the two independent methods agree and the fusion is the outlier.
    /// </summary>
    public static (List<ReconciledDimension> Final, bool Valid, List<string> Findings) Reconcile(
        FusedMeasurementOutcome fused,
        FusedMeasurementOutcome? rsOnly,
        FusedMeasurementOutcome? daOnly,
        IReadOnlyList<DepthAnythingCameraReport> reports)
    {
        var f = fused.Result;
        var r = rsOnly?.Result;
        var d = daOnly?.Result;
        var findings = new List<string>();
        var final = new List<ReconciledDimension>();

        (string Name, Func<MeasurementResult, double> Get)[] dims =
        [
            ("Length", m => m.LengthMm),
            ("Width", m => m.WidthMm),
            ("Height", m => m.HeightMm)
        ];

        foreach (var (name, get) in dims)
        {
            double fv = get(f);
            if (!f.IsValid && r is { IsValid: true })
            {
                final.Add(new ReconciledDimension(name, get(r), "RealSense", "Fused measurement invalid; RealSense-only value used."));
                continue;
            }
            if (r is { IsValid: true } && d is { IsValid: true })
            {
                double rv = get(r), dv = get(d);
                double gap = Math.Abs(fv - rv);
                bool fusionOutlier = gap > Math.Max(15, 0.08 * rv) && Math.Abs(dv - rv) < Math.Abs(dv - fv);
                if (fusionOutlier)
                {
                    final.Add(new ReconciledDimension(name, rv, "RealSense", $"Fusion moved it {fv - rv:+0;-0} mm but Depth Anything alone agrees with RealSense; RealSense kept."));
                    continue;
                }
            }
            string reason = name == "Height"
                ? "Top surface from RealSense depth (confirmed by Depth Anything); holes filled by Depth Anything."
                : "Footprint from RealSense depth with silhouette pixels re-cut at Depth Anything edges.";
            if (r is { IsValid: true })
                reason += $" Δ vs RealSense-only {fv - get(r):+0;-0;0} mm.";
            final.Add(new ReconciledDimension(name, fv, "Fused", reason));
        }

        bool valid = f.IsValid || (r?.IsValid ?? false);

        // Evidence for (or against) the working hypothesis "DA gives edges, RealSense gives metric depth".
        foreach (var c in reports)
        {
            if (c.Fusion is not { } s)
            {
                findings.Add($"{c.Label}: Depth Anything could not be scaled ({c.Alignment.Failure}); RealSense used alone.");
                continue;
            }
            findings.Add($"{c.Label}: Depth Anything vs RealSense median difference {s.MedianDaVsRsMm:F1} mm ({s.MedianDaVsRsPercent:F1}%) after scaling — " +
                         "RealSense is kept as the metric reference; Depth Anything alone is not metric-accurate.");
            findings.Add($"{c.Label}: {s.AgreementPercentage:F0}% of RealSense pixels confirmed by Depth Anything; " +
                         $"{s.EdgePixelsReplaced:N0} RealSense edge pixels contradicted Depth Anything's edges and were re-cut; " +
                         $"{s.HolesFilled:N0} RealSense holes filled.");
        }
        if (r is { IsValid: true } && f.IsValid)
        {
            double dl = f.LengthMm - r.LengthMm, dw = f.WidthMm - r.WidthMm, dh = f.HeightMm - r.HeightMm;
            findings.Add($"Fused − RealSense-only: L {dl:+0;-0;0} mm, W {dw:+0;-0;0} mm, H {dh:+0;-0;0} mm. " +
                         (dl < 0 || dw < 0
                             ? "A smaller footprint means stereo edge 'fattening' was removed."
                             : "A larger footprint means Depth Anything recovered edges RealSense had lost (holes at the rim)."));
        }
        if (d is { IsValid: true } && r is { IsValid: true })
        {
            findings.Add($"Depth Anything-only − RealSense-only: L {d.LengthMm - r.LengthMm:+0;-0;0} mm, W {d.WidthMm - r.WidthMm:+0;-0;0} mm, H {d.HeightMm - r.HeightMm:+0;-0;0} mm.");
        }
        return (final, valid, findings);
    }

    // ================================================================ helpers

    /// <summary>
    /// Image subtraction for the Depth Anything V3 and Fusion methods. Replaces each view in <paramref name="views"/> with
    /// a copy that carries its camera's empty-scene mask (<see cref="BackgroundSubtractor.MatchWithColor"/>): the depth
    /// test where RealSense has depth now and in the empty scene, the colour test (true pixel subtraction) everywhere
    /// else — the dark / shiny / far pixels that only Depth Anything V3 gives depth to. Returns one warning per camera that
    /// has to be measured without subtraction; empty when subtraction is off.
    /// </summary>
    public static List<string> AttachBackgrounds(
        IReadOnlyList<FusedDepthView> realSenseViews, IList<FusedDepthView> views, Func<string, BackgroundModel?>? backgroundFor)
    {
        var warnings = new List<string>();
        if (backgroundFor is null) return warnings;
        for (int i = 0; i < views.Count; i++)
        {
            var v = views[i];
            if (backgroundFor(v.SerialNumber) is not { } model)
            {
                warnings.Add($"Image subtraction skipped for {v.Label}: no empty scene captured for this camera.");
                continue;
            }
            var rs = realSenseViews.FirstOrDefault(r => string.Equals(r.SerialNumber, v.SerialNumber, StringComparison.OrdinalIgnoreCase));
            var rsDepth = rs is not null && rs.DepthMeters.Length == v.DepthMeters.Length ? rs.DepthMeters : new float[v.DepthMeters.Length];
            // Depth test where RealSense has depth now and in the empty scene; colour test everywhere else (the
            // pixels Depth Anything V3 adds), so static clutter without RealSense depth is subtracted too.
            var match = BackgroundSubtractor.MatchWithColor(model, rsDepth, v.DepthMeters, rs?.ReferenceFrame ?? v.ReferenceFrame, v.Width, v.Height);
            if (match.IsUsable) views[i] = v.WithBackground(match.Mask);
            else warnings.Add($"Image subtraction skipped for {v.Label}: {match.Problem}.");
            if (match.IsUsable && !model.HasColor)
                warnings.Add($"{v.Label}: the saved empty scene has no colour image (captured with an older version). Capture Empty Scene again so Depth Anything V3 / Fusion can subtract dark and shiny areas too.");
        }
        return warnings.Distinct().ToList();
    }

    private DepthAnythingEstimator RequireEstimator() =>
        _estimator ?? throw new InvalidOperationException(StatusText);

    private static List<FusedDepthView> BuildRealSenseViews(IReadOnlyList<DualCameraCapture> captures)
    {
        var usable = captures.Where(c => c.Frames.Count > 0 && DualCameraMeasurementService.HasWorldCalibration(c.Calibration)).ToList();
        if (usable.Count == 0)
            throw new InvalidOperationException("No camera has both frames and a world (ArUco) calibration. Run Master Calibration with every camera.");
        return usable.Select(c => FusedDepthView.FromFrames(
            c.SerialNumber, c.Label, c.Frames,
            FloorCalibrator.ArrayToMatrix(c.Calibration.CameraToFloorTransform4x4),
            c.Calibration.WorldPose)).ToList();
    }

    private static (List<FusedDepthView> Views, List<DepthAnythingCameraReport> Reports) BuildDepthAnythingViews(
        IReadOnlyList<FusedDepthView> rsViews, IReadOnlyList<DepthAnythingPrediction> predictions, DepthAnchorMode anchor)
    {
        var views = new List<FusedDepthView>();
        var reports = new List<DepthAnythingCameraReport>();
        for (int i = 0; i < rsViews.Count; i++)
        {
            var v = rsViews[i];
            var p = predictions[i];
            var a = DepthAnythingMetricAligner.Align(p, v.Intrinsics, v.CameraToWorld, v.DepthMeters, anchor);
            reports.Add(new DepthAnythingCameraReport(v.Label, v.SerialNumber, p.InferenceMs, p.InputWidth, p.InputHeight, a));
            if (a.Ok)
                views.Add(new FusedDepthView(v.SerialNumber, v.Label, v.Intrinsics, a.MetricDepth, v.CameraToWorld, v.WorldPose, v.ReferenceFrame, 1));
        }
        return (views, reports);
    }

    private static FusedMeasurementOutcome RunEngine(
        IReadOnlyList<FusedDepthView> views,
        IReadOnlyList<DualCameraCapture> captures,
        string category,
        MeasurementMode mode,
        AppSettings settings,
        MeasurementRegion? region,
        string? methodTag,
        IReadOnlyList<string>? extraWarnings = null)
    {
        var outcome = FusedMeasurementEngine.Measure(new FusedMeasurementRequest(
            views, category, mode, captures[0].Calibration.Id, null, DualCameraMeasurementService.OptionsFrom(settings), region));
        if (extraWarnings is { Count: > 0 } && outcome.Result.Quality is { } q)
            outcome = outcome with { Result = outcome.Result with { Quality = q with { Warnings = [.. extraWarnings, .. q.Warnings] } } };
        if (methodTag is null) return outcome;
        var res = outcome.Result with { ValidationNotes = $"[{methodTag}] {outcome.Result.ValidationNotes}" };
        return outcome with { Result = res };
    }

    private static FusedMeasurementOutcome? TryRun(Func<FusedMeasurementOutcome?> f)
    {
        try { return f(); }
        catch { return null; }
    }

    public void Dispose()
    {
        _estimator?.Dispose();
        _estimator = null;
    }
}
