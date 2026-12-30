using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Measurement.DualCamera;

namespace DimensioningStudio.Measurement;

public enum HealthLevel
{
    Good,
    Warning,
    Bad
}

/// <summary>One finding of the calibration health check.</summary>
public sealed record HealthItem(HealthLevel Level, string Text);

/// <summary>Result of <see cref="CalibrationHealthChecker"/>.</summary>
public sealed record CalibrationHealthReport(HealthLevel Level, IReadOnlyList<HealthItem> Items, DateTimeOffset CheckedUtc)
{
    public string Summary => Level switch
    {
        HealthLevel.Good => "Calibration OK",
        HealthLevel.Warning => "Calibration usable — drift corrected automatically; recalibrate when convenient",
        _ => "Recalibrate: a camera has moved or the calibrations do not belong together"
    };
}

/// <summary>
/// Checks, from a fresh capture, that the cameras still match their saved ArUco calibration:
/// <list type="bullet">
/// <item>the floor seen by each camera still lies at Z = 0 and level (camera bumped, tripod sagged, floor changed);</item>
/// <item>the cameras still agree with each other (one camera moved: its point cloud no longer lines up);</item>
/// <item>the cameras' calibrations come from the same Master Calibration run (otherwise they are not in one frame).</item>
/// </list>
/// Small drift is corrected automatically during measuring (FusedViewAligner); this check reports how much there is.
/// </summary>
public static class CalibrationHealthChecker
{
    // Floor offset / tilt of one camera: good below, warning up to the "bad" limits (auto-corrected), bad above.
    public const double FloorGoodMm = 4, FloorBadMm = 12, TiltGoodDeg = 0.5, TiltBadDeg = 1.5;
    // Camera-to-camera agreement.
    public const double PairGoodMm = 5, PairBadMm = 15, YawGoodDeg = 0.5, YawBadDeg = 1.5;

    public static CalibrationHealthReport Check(IReadOnlyList<DualCameraCapture> captures, DateTimeOffset now)
    {
        var items = new List<HealthItem>();
        var usable = captures.Where(c => c.Frames.Count > 0 && DualCameraMeasurementService.HasWorldCalibration(c.Calibration)).ToList();
        foreach (var c in captures.Except(usable))
            items.Add(new HealthItem(HealthLevel.Bad, $"{c.Label}: no ArUco world calibration loaded. Run Master Calibration."));
        if (usable.Count == 0)
            return new CalibrationHealthReport(HealthLevel.Bad, items, now);

        // Same calibration run?
        if (usable.Count >= 2)
        {
            var times = usable.Select(c => c.Calibration.CreatedUtc).ToList();
            var spread = times.Max() - times.Min();
            items.Add(spread <= SavedCalibrationSelector.SameRunWindow
                ? new HealthItem(HealthLevel.Good, $"Calibrations from the same run ({times.Min().ToLocalTime():dd MMM HH:mm}).")
                : new HealthItem(HealthLevel.Bad, $"Calibrations are from different runs ({string.Join(", ", usable.Select(c => $"{c.Label} {c.Calibration.CreatedUtc.ToLocalTime():dd MMM HH:mm}"))}). Calibrate all cameras together."));
        }

        var views = usable.Select(c => FusedDepthView.FromFrames(
            c.SerialNumber, c.Label, c.Frames,
            FloorCalibrator.ArrayToMatrix(c.Calibration.CameraToFloorTransform4x4), c.Calibration.WorldPose)).ToList();
        var report = FusedViewAligner.Align(views, levelFloor: true, register: views.Count >= 2);

        for (int i = 0; i < views.Count; i++)
        {
            double shift = Math.Abs(report.FloorShiftMm[i]), tilt = report.FloorTiltDeg[i];
            var level = shift >= FloorBadMm || tilt >= TiltBadDeg ? HealthLevel.Bad
                : shift >= FloorGoodMm || tilt >= TiltGoodDeg ? HealthLevel.Warning : HealthLevel.Good;
            items.Add(new HealthItem(level, $"{views[i].Label}: floor {report.FloorShiftMm[i]:+0.0;-0.0;0.0} mm, tilt {tilt:F2}° from calibration."));
        }
        for (int i = 1; i < views.Count; i++)
        {
            double shift = report.RegistrationShiftMm[i], yaw = Math.Abs(report.RegistrationYawDeg[i]);
            var level = shift >= PairBadMm || yaw >= YawBadDeg ? HealthLevel.Bad
                : shift >= PairGoodMm || yaw >= YawGoodDeg ? HealthLevel.Warning : HealthLevel.Good;
            items.Add(new HealthItem(level, $"{views[0].Label} ↔ {views[i].Label}: clouds agree within {shift:F1} mm / {yaw:F2}°."));
        }
        foreach (var w in report.Warnings.Where(w => !w.Contains("drifted", StringComparison.Ordinal)))
            items.Add(new HealthItem(HealthLevel.Warning, w));

        var overall = items.Count == 0 ? HealthLevel.Good : items.Max(i => i.Level);
        return new CalibrationHealthReport(overall, items, now);
    }
}
