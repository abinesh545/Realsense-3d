using System.Globalization;

namespace DimensioningStudio.App.Services;

/// <summary>Signed one-decimal formatting that never prints "-+0.0" / "-0.0" for values that round to zero.</summary>
public static class PoseFormat
{
    public static string Signed(double value)
    {
        double r = Math.Round(value, 1);
        if (r == 0) r = 0; // collapses -0.0 to +0.0
        return r.ToString("+0.0;-0.0", CultureInfo.CurrentCulture);
    }

    public static string Signed(float value) => Signed((double)value);
}
