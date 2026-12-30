using System.Collections.Concurrent;
using System.Collections.ObjectModel;
using System.Globalization;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement;
using DimensioningStudio.Measurement.DualCamera;

namespace DimensioningStudio.App.ViewModels;

/// <summary>
/// Measurement Studio — accuracy tools: reference-box check and per-method correction, calibration health check,
/// live placement guide and "Measure with all methods".
/// </summary>
public sealed partial class MeasurementStudioViewModel
{
    // ================================================================== reference box

    [ObservableProperty] private string _referenceLengthText = string.Empty;
    [ObservableProperty] private string _referenceWidthText = string.Empty;
    [ObservableProperty] private string _referenceHeightText = string.Empty;
    [ObservableProperty] private string _referenceStatusText =
        "Measure a box of known size, enter its size, then Compare (error of every method) or Learn a correction for the method shown.";
    [ObservableProperty] private bool _isReferenceStatusError;

    /// <summary>One line per method with a learnt correction.</summary>
    public ObservableCollection<string> ReferenceCorrectionLines { get; } = [];

    /// <summary>Per-method reference comparison of the last Compare.</summary>
    public ObservableCollection<string> ReferenceComparisonLines { get; } = [];

    public bool ApplyReferenceCorrections
    {
        get => _settingsService.Current.ApplyReferenceCorrections;
        set
        {
            if (_settingsService.Current.ApplyReferenceCorrections == value) return;
            _settingsService.Current.ApplyReferenceCorrections = value;
            OnPropertyChanged();
            SaveSettingsSoon();
            ReapplyCorrections();
        }
    }

    /// <summary>The learnt correction of a method, when corrections are switched on.</summary>
    internal ReferenceCorrection? CorrectionFor(StudioMethod method)
    {
        var s = _settingsService.Current;
        return s.ApplyReferenceCorrections ? s.ReferenceCorrections.FirstOrDefault(c => c.Method == method.ToString()) : null;
    }

    private bool TryReadReference(out double l, out double w, out double h)
    {
        static bool Parse(string text, out double v) =>
            double.TryParse(text.Trim().Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out v) && v > 0;
        w = h = 0;
        if (Parse(ReferenceLengthText, out l) && Parse(ReferenceWidthText, out w) && Parse(ReferenceHeightText, out h)) return true;
        ShowReference("Enter the reference box's length, width and height in millimetres (tape-measured).", error: true);
        return false;
    }

    private void ShowReference(string text, bool error)
    {
        ReferenceStatusText = text;
        IsReferenceStatusError = error;
    }

    /// <summary>Error of every method that has a result, against the reference box.</summary>
    [RelayCommand]
    private void CompareReference()
    {
        if (!TryReadReference(out double l, out double w, out double h)) return;
        double kL = Math.Max(l, w), kW = Math.Min(l, w);
        ReferenceComparisonLines.Clear();
        foreach (var card in ResultCards)
        {
            if (card.Result is not { } r) continue;
            double mL = Math.Max(r.LengthMm, r.WidthMm), mW = Math.Min(r.LengthMm, r.WidthMm);
            static string E(double m, double k) => $"{m - k:+0.0;-0.0;0.0} mm ({(m - k) / k * 100:+0.0;-0.0;0.0}%)";
            double worst = new[] { Math.Abs(mL - kL) / kL, Math.Abs(mW - kW) / kW, Math.Abs(r.HeightMm - h) / h }.Max() * 100;
            ReferenceComparisonLines.Add(
                $"{card.Title}{(card.IsCorrected ? " (corrected)" : string.Empty)}: L {E(mL, kL)}  •  W {E(mW, kW)}  •  H {E(r.HeightMm, h)}  —  worst {worst:F1}%");
        }
        ShowReference(ReferenceComparisonLines.Count == 0
            ? "No method has a result yet. Measure the reference box first (or use Measure with all methods)."
            : $"Compared {ReferenceComparisonLines.Count} method(s) with the reference box {kL:F0} × {kW:F0} × {h:F0} mm.", ReferenceComparisonLines.Count == 0);
    }

    /// <summary>Learns the correction of the method shown in the main panels from its own (uncorrected) result.</summary>
    [RelayCommand]
    private async Task LearnReferenceAsync()
    {
        if (!TryReadReference(out double l, out double w, out double h)) return;
        var card = _focused;
        if (card?.RawResult is not { } raw)
        {
            ShowReference("Measure the reference box first: the correction is learnt from the method shown in the main panels.", error: true);
            return;
        }
        try
        {
            var c = ReferenceCorrector.Learn(card.Method.ToString(), l, w, h, raw, DateTimeOffset.UtcNow);
            var s = _settingsService.Current;
            s.ReferenceCorrections.RemoveAll(x => x.Method == c.Method);
            s.ReferenceCorrections.Add(c);
            await _settingsService.SaveAsync(s);
            ReapplyCorrections();
            ShowReference($"{card.Title}: correction learnt — {c.Describe()}." +
                          (s.ApplyReferenceCorrections ? " Applied to its results from now on." : " Switch on \"Apply corrections\" to use it."), error: false);
        }
        catch (Exception ex) when (ex is ArgumentException or InvalidOperationException)
        {
            ShowReference($"{card.Title}: {ex.Message}", error: true);
        }
    }

    [RelayCommand]
    private async Task ResetReferenceAsync()
    {
        var s = _settingsService.Current;
        if (s.ReferenceCorrections.Count == 0)
        {
            ShowReference("No corrections learnt.", error: false);
            return;
        }
        s.ReferenceCorrections.Clear();
        await _settingsService.SaveAsync(s);
        ReapplyCorrections();
        ShowReference("All reference-box corrections removed: every method shows its own result again.", error: false);
    }

    /// <summary>Re-applies the current corrections to every stored result and refreshes the list.</summary>
    private void ReapplyCorrections()
    {
        ReferenceCorrectionLines.Clear();
        foreach (var c in _settingsService.Current.ReferenceCorrections.OrderBy(c => c.Method))
            ReferenceCorrectionLines.Add($"{MethodTitle(c.Method)}: {c.Describe()}");
        foreach (var card in ResultCards) card.Recorrect(CorrectionFor(card.Method), SelectedUnit);
        if (_focused is { Result: not null } f) Focus(f);
    }

    private string MethodTitle(string method) =>
        ResultCards.FirstOrDefault(c => c.Method.ToString() == method)?.Title ?? method;

    private void SaveSettingsSoon() =>
        _ = Task.Run(async () =>
        {
            try { await _settingsService.SaveAsync(_settingsService.Current); } catch { /* best effort */ }
        });

    // ================================================================== calibration health

    [ObservableProperty] private string _calibrationHealthText = "Not checked yet. Clear the measuring area so the floor is visible and click Check Calibration.";

    /// <summary>"Unknown", "Good", "Warning" or "Bad" (colour of the status line).</summary>
    [ObservableProperty] private string _calibrationHealthLevel = "Unknown";

    public ObservableCollection<string> CalibrationHealthItems { get; } = [];

    [RelayCommand(CanExecute = nameof(CanMeasure))]
    private async Task CheckCalibrationAsync()
    {
        if (!await _measureLock.WaitAsync(0)) return;
        var previousState = State;
        try
        {
            IsBusy = true;
            NotifyCommandStates();
            if (_calibrationLoader is not null) await _calibrationLoader.LoadMissingAsync();
            CalibrationHealthLevel = "Unknown";
            CalibrationHealthText = "Checking: capturing every world-calibrated camera…";
            var captures = await CaptureWorldCamerasAsync("Calibration check", minCameras: 1);
            if (captures is null)
            {
                CalibrationHealthText = StatusMessage;
                CalibrationHealthLevel = "Bad";
                return;
            }
            var report = await Task.Run(() => CalibrationHealthChecker.Check(captures, DateTimeOffset.UtcNow));
            CalibrationHealthItems.Clear();
            foreach (var item in report.Items)
                CalibrationHealthItems.Add($"{(item.Level switch { HealthLevel.Good => "✓", HealthLevel.Warning => "!", _ => "✗" })}  {item.Text}");
            CalibrationHealthLevel = report.Level.ToString();
            CalibrationHealthText = $"{report.Summary} (checked {report.CheckedUtc.ToLocalTime():HH:mm:ss})";
            StatusMessage = CalibrationHealthText;
            IsStatusError = report.Level == HealthLevel.Bad;
            State = previousState is MeasurementState.Capturing or MeasurementState.Processing ? MeasurementState.Idle : previousState;
        }
        catch (Exception ex)
        {
            Serilog.Log.Warning(ex, "Calibration check failed.");
            CalibrationHealthLevel = "Bad";
            CalibrationHealthText = $"Calibration check failed: {ex.Message}";
        }
        finally
        {
            IsBusy = false;
            _measureLock.Release();
            NotifyCommandStates();
        }
    }

    // ================================================================== placement guide

    [ObservableProperty] private bool _showPlacementGuide = true;
    [ObservableProperty] private string _placementText = "Placement guide: capture the empty scene first, then put the bag in.";
    [ObservableProperty] private bool _isPlacementGood;

    private readonly ConcurrentDictionary<string, PlacementCheck?> _placement = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, long> _placementTicks = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, byte> _placementBusy = new(StringComparer.OrdinalIgnoreCase);
    private const int PlacementIntervalMs = 300;

    partial void OnShowPlacementGuideChanged(bool value)
    {
        _placement.Clear();
        if (!value) PlacementText = "Placement guide off.";
    }

    /// <summary>The live frame with the bag's outline painted in (green = fully visible, red = cut off by the image edge).</summary>
    private CapturedFrameSet WithPlacementGuide(CapturedFrameSet raw, CapturedFrameSet shown)
    {
        if (!ShowPlacementGuide || _backgroundService is null) return shown;
        string serial = raw.SerialNumber;
        var model = _backgroundService.Models.FirstOrDefault(kv => string.Equals(kv.Key, serial, StringComparison.OrdinalIgnoreCase)).Value;
        if (model is null)
        {
            _placement.TryRemove(serial, out _);
            return shown;
        }

        long now = Environment.TickCount64;
        if (now - _placementTicks.GetValueOrDefault(serial) >= PlacementIntervalMs && _placementBusy.TryAdd(serial, 0))
        {
            _placementTicks[serial] = now;
            _ = Task.Run(() =>
            {
                try
                {
                    _placement[serial] = PlacementGuide.Analyze(model, raw);
                    RunOnUi(RefreshPlacementText);
                }
                catch (Exception ex)
                {
                    Serilog.Log.Debug(ex, "Placement guide failed for {Serial}.", serial);
                }
                finally
                {
                    _placementBusy.TryRemove(serial, out _);
                }
            });
        }
        return _placement.GetValueOrDefault(serial) is { } check ? PlacementGuide.Paint(shown, check) : shown;
    }

    private void RefreshPlacementText()
    {
        if (!ShowPlacementGuide) return;
        var checks = _placement.Where(kv => kv.Value is not null)
            .Select(kv => (Label: _settingsService.Current.CameraLabelOf(kv.Key), Check: kv.Value!))
            .OrderBy(x => x.Label)
            .ToList();
        if (checks.Count == 0)
        {
            PlacementText = "Placement guide: capture the empty scene first, then put the bag in.";
            IsPlacementGood = false;
            return;
        }
        IsPlacementGood = checks.All(c => c.Check.IsGood);
        PlacementText = string.Join("   •   ", checks.Select(c => c.Check.Describe(c.Label)));
    }

    // ================================================================== measure with all methods

    [RelayCommand(CanExecute = nameof(CanMeasure))]
    private async Task MeasureAllAsync()
    {
        if (!await _measureLock.WaitAsync(0)) return;
        try
        {
            IsBusy = true;
            NotifyCommandStates();
            if (_calibrationLoader is not null) await _calibrationLoader.LoadMissingAsync();

            // One capture for every method, so they all measure exactly the same scene.
            var captures = await CaptureWorldCamerasAsync("All methods", minCameras: 1);
            if (captures is null) return;

            var lines = new List<string>();
            async Task Run(MethodResultCard card, Func<Task> measure)
            {
                var before = card.RawResult;
                try
                {
                    await measure();
                    lines.Add(!ReferenceEquals(card.RawResult, before) && card.Result is { } r
                        ? $"{card.Title}: {r.LengthMm:F0} × {r.WidthMm:F0} × {r.HeightMm:F0} mm{(r.IsValid ? string.Empty : " (check)")}"
                        : $"{card.Title}: not measured — {StatusMessage}");
                }
                catch (Exception ex)
                {
                    Serilog.Log.Warning(ex, "{Method} failed in Measure with all methods.", card.Title);
                    lines.Add($"{card.Title}: failed — {ex.Message}");
                }
            }

            await Run(RealSenseCard, () => MeasureRealSenseFromAsync(captures));
            if (captures.Count >= SilhouetteMeasurementServiceMinCameras)
                await Run(SilhouetteCard, () => MeasureWithSilhouetteAsync(captures));
            else
                lines.Add($"{SilhouetteCard.Title}: skipped — needs {SilhouetteMeasurementServiceMinCameras} world-calibrated cameras.");
            await Run(DepthAnythingCard, () => MeasureWithDepthAnythingAsync(fusion: false, captures));
            await Run(FusionCard, () => MeasureWithDepthAnythingAsync(fusion: true, captures));

            // Show the selected method's result (if it measured), else the first one that did.
            var show = ResultCards.FirstOrDefault(c => c.Method == SelectedMethod.Method && c.Result is not null)
                       ?? ResultCards.FirstOrDefault(c => c.Result is not null);
            if (show is not null) Focus(show);
            foreach (var line in Enumerable.Reverse(lines)) QualityWarnings.Insert(0, line);
            StatusMessage = "All methods measured the same capture:  " + string.Join("   |   ", lines);
            IsStatusError = false;
            if (ReferenceLengthText.Length > 0 && ReferenceWidthText.Length > 0 && ReferenceHeightText.Length > 0) CompareReference();
        }
        catch (Exception ex)
        {
            Serilog.Log.Error(ex, "Measure with all methods failed.");
            Fail($"Measure with all methods failed safely: {ex.Message}");
        }
        finally
        {
            IsBusy = false;
            _measureLock.Release();
            NotifyCommandStates();
        }
    }

    private static int SilhouetteMeasurementServiceMinCameras => DimensioningStudio.Measurement.Silhouette.SilhouetteMeasurementService.MinCameras;

    /// <summary>RealSense on an existing capture: dual-camera fusion when DUAL CAMERA is chosen, else the active camera.</summary>
    private async Task MeasureRealSenseFromAsync(List<DualCameraCapture> captures)
    {
        if (IsDualCameraMode && captures.Count >= 2)
        {
            _lastDualCaptures = captures;
            _lastCapturedFrames = captures[0].Frames.ToList();
            await ProcessDualAsync(captures, reprocessed: false);
            return;
        }
        var active = _cameraManager.ActiveCamera;
        var own = active is null ? null
            : captures.FirstOrDefault(c => string.Equals(c.SerialNumber, active.Info.SerialNumber, StringComparison.OrdinalIgnoreCase));
        var frames = own?.Frames.ToList();
        if (frames is null || frames.Count == 0)
        {
            frames = await FrameCapture.CaptureAsync(_cameraManager, Math.Clamp(CaptureFrameCount, 1, 15), skipFrames: 4, TimeSpan.FromSeconds(10));
            if (frames.Count == 0)
            {
                Fail("RealSense: timed out waiting for camera frames.");
                return;
            }
        }
        _lastCapturedFrames = frames;
        await ProcessFramesAsync(frames, reprocessed: false);
    }
}
