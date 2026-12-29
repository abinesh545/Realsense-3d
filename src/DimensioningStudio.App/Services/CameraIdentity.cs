using System.Windows.Media;
using DimensioningStudio.Core.Configuration;

namespace DimensioningStudio.App.Services;

/// <summary>
/// One colour per camera slot (CAM 1 amber, CAM 2 violet, …) used consistently by the camera cards,
/// calibration tiles, world map and the 3D viewer frustums.
/// </summary>
public static class CameraIdentity
{
    private static readonly Color[] Palette =
    [
        Color.FromRgb(0xF5, 0x9E, 0x0B), // amber
        Color.FromRgb(0xA7, 0x8B, 0xFA), // violet
        Color.FromRgb(0x22, 0xD3, 0xEE), // cyan
        Color.FromRgb(0x4A, 0xDE, 0x80), // green
    ];

    private static readonly SolidColorBrush[] Brushes = Palette.Select(c =>
    {
        var b = new SolidColorBrush(c);
        b.Freeze();
        return b;
    }).ToArray();

    public static Color ColorFor(int index) => Palette[Math.Max(0, index) % Palette.Length];
    public static SolidColorBrush BrushFor(int index) => Brushes[Math.Max(0, index) % Brushes.Length];

    public static Color ColorFor(AppSettings settings, string? serial) => ColorFor(Math.Max(0, settings.CameraIndexOf(serial)));
    public static SolidColorBrush BrushFor(AppSettings settings, string? serial) => BrushFor(Math.Max(0, settings.CameraIndexOf(serial)));

    /// <summary>BGR tuple for OpenCV renderers.</summary>
    public static (byte B, byte G, byte R) BgrFor(AppSettings settings, string? serial)
    {
        var c = ColorFor(settings, serial);
        return (c.B, c.G, c.R);
    }
}
