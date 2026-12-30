namespace DimensioningStudio.Core.Measurement;

/// <summary>
/// Per-axis scale correction of one measuring method, learnt from a reference box of known size
/// (corrected = measured × scale). Length is the longer and width the shorter floor dimension.
/// </summary>
public sealed record ReferenceCorrection(
    string Method,
    double ScaleLength,
    double ScaleWidth,
    double ScaleHeight,
    double ReferenceLengthMm,
    double ReferenceWidthMm,
    double ReferenceHeightMm,
    double MeasuredLengthMm,
    double MeasuredWidthMm,
    double MeasuredHeightMm,
    DateTimeOffset CreatedUtc)
{
    public string Describe() =>
        $"L ×{ScaleLength:F4}  W ×{ScaleWidth:F4}  H ×{ScaleHeight:F4}  (box {ReferenceLengthMm:F0} × {ReferenceWidthMm:F0} × {ReferenceHeightMm:F0} mm, {CreatedUtc.ToLocalTime():dd MMM HH:mm})";
}

/// <summary>Learns and applies <see cref="ReferenceCorrection"/>s.</summary>
public static class ReferenceCorrector
{
    /// <summary>A method that is off by more than this (per axis) is not corrected: something else is wrong.</summary>
    public const double MaxRelativeCorrection = 0.10;

    /// <summary>
    /// Scale factors from a measurement of a box of known size. Floor dimensions are matched by size (longer with
    /// longer). Fails when an axis is off by more than <see cref="MaxRelativeCorrection"/> — that is a calibration,
    /// placement or segmentation problem, not something a scale factor should hide.
    /// </summary>
    public static ReferenceCorrection Learn(string method, double knownL, double knownW, double knownH, MeasurementResult measured, DateTimeOffset now)
    {
        if (knownL <= 0 || knownW <= 0 || knownH <= 0)
            throw new ArgumentException("Enter the reference box's length, width and height in millimetres.");
        if (!measured.IsValid || measured.LengthMm <= 0 || measured.WidthMm <= 0 || measured.HeightMm <= 0)
            throw new InvalidOperationException("The reference measurement is not valid. Measure the box again (fully visible, nothing else in the area).");

        double kL = Math.Max(knownL, knownW), kW = Math.Min(knownL, knownW);
        double mL = Math.Max(measured.LengthMm, measured.WidthMm), mW = Math.Min(measured.LengthMm, measured.WidthMm);
        double sL = kL / mL, sW = kW / mW, sH = knownH / measured.HeightMm;
        foreach (var (axis, s) in new[] { ("length", sL), ("width", sW), ("height", sH) })
        {
            if (Math.Abs(s - 1) > MaxRelativeCorrection)
                throw new InvalidOperationException(
                    $"The measured {axis} is {Math.Abs(s - 1) * 100:F0}% off the reference box — too much for a correction. " +
                    "Check the calibration (Check Calibration), that the box is fully visible and the known size is right, then try again.");
        }
        return new ReferenceCorrection(method, sL, sW, sH, kL, kW, knownH, mL, mW, measured.HeightMm, now);
    }

    /// <summary>The result with corrected dimensions, main body and volumes; a note is added to the validation notes.</summary>
    public static MeasurementResult Apply(MeasurementResult r, ReferenceCorrection c)
    {
        bool lengthIsLonger = r.LengthMm >= r.WidthMm;
        double sl = lengthIsLonger ? c.ScaleLength : c.ScaleWidth;
        double sw = lengthIsLonger ? c.ScaleWidth : c.ScaleLength;
        double sh = c.ScaleHeight;
        double sv = sl * sw * sh;
        var mb = r.MainBody is { } m
            ? m with
            {
                LengthMm = m.LengthMm * sl,
                WidthMm = m.WidthMm * sw,
                HeightMm = m.HeightMm * sh,
                BaseHeightMm = m.BaseHeightMm * sh
            }
            : null;
        var fused = r.Fused is { } f
            ? f with
            {
                BoxVolumeLitres = f.BoxVolumeLitres * sv,
                EnvelopeVolumeLitres = f.EnvelopeVolumeLitres * sv,
                OccupiedVolumeLitres = f.OccupiedVolumeLitres * sv,
                FootprintAreaM2 = f.FootprintAreaM2 * sl * sw
            }
            : null;
        return r with
        {
            LengthMm = r.LengthMm * sl,
            WidthMm = r.WidthMm * sw,
            HeightMm = r.HeightMm * sh,
            MainBody = mb,
            Fused = fused,
            ValidationNotes = $"{r.ValidationNotes} [Reference-box correction ×{sl:F4} / ×{sw:F4} / ×{sh:F4}]".Trim()
        };
    }
}
