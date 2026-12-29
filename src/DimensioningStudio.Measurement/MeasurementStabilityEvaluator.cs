using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Computes frame-to-frame repeatability spread (in mm) across multiple independent captures
/// to detect camera shake, lighting flicker, or moving objects.
/// </summary>
public static class MeasurementStabilityEvaluator
{
    public static double ComputeRepeatabilitySpreadMm(IReadOnlyList<MeasurementResult> frameResults)
    {
        var usable = frameResults.Where(r => r.LengthMm > 0 && r.WidthMm > 0 && r.HeightMm > 0).ToList();
        if (usable.Count < 2) return 0.0;

        double spreadL = usable.Max(r => r.LengthMm) - usable.Min(r => r.LengthMm);
        double spreadW = usable.Max(r => r.WidthMm) - usable.Min(r => r.WidthMm);
        double spreadH = usable.Max(r => r.HeightMm) - usable.Min(r => r.HeightMm);

        return Math.Round(Math.Max(spreadL, Math.Max(spreadW, spreadH)), 2);
    }
}
