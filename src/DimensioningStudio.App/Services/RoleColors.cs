using System.Windows.Media;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.App.Services;

/// <summary>One entry of the role colour legend in the 3D viewer.</summary>
public sealed record RoleLegendItem(string Name, SolidColorBrush Brush);

/// <summary>Colours of the "Role" point-cloud mode (live scene and measured parts).</summary>
public static class RoleColors
{
    /// <summary>Live points above the floor inside the crop box (or anywhere when the box is off): the object candidate.</summary>
    public static readonly Color Candidate = Color.FromRgb(0xF5, 0x9E, 0x0B);

    public static Color For(PointRole role) => role switch
    {
        PointRole.ObjectBody => Color.FromRgb(0x22, 0xC5, 0x5E),
        PointRole.ObjectTopFace => Color.FromRgb(0x86, 0xEF, 0xAC),
        PointRole.ObjectSideFace => Color.FromRgb(0x15, 0x80, 0x3D),
        PointRole.ObjectWheels => Color.FromRgb(0xA8, 0x55, 0xF7),
        PointRole.ObjectHandle => Color.FromRgb(0xF9, 0x73, 0x16),
        PointRole.ObjectAttachment => Color.FromRgb(0xEA, 0xB3, 0x08),
        PointRole.ObjectTrimmed => Color.FromRgb(0xF4, 0x72, 0xB6),
        PointRole.Floor => Color.FromRgb(0x4B, 0x55, 0x63),
        PointRole.Board => Color.FromRgb(0x08, 0x91, 0xB2),
        PointRole.OutsideRegion => Color.FromRgb(0x33, 0x41, 0x55),
        PointRole.Clutter => Color.FromRgb(0x94, 0xA3, 0xB8),
        PointRole.Noise => Color.FromRgb(0xEF, 0x44, 0x44),
        _ => Colors.White
    };

    public static IReadOnlyList<RoleLegendItem> Legend()
    {
        RoleLegendItem Item(string name, Color c)
        {
            var b = new SolidColorBrush(c);
            b.Freeze();
            return new RoleLegendItem(name, b);
        }

        return
        [
            Item("Object candidate (live)", Candidate),
            Item("Body / shell", For(PointRole.ObjectBody)),
            Item("Top face", For(PointRole.ObjectTopFace)),
            Item("Side walls", For(PointRole.ObjectSideFace)),
            Item("Wheels / feet", For(PointRole.ObjectWheels)),
            Item("Handles", For(PointRole.ObjectHandle)),
            Item("Straps / frame", For(PointRole.ObjectAttachment)),
            Item("Trimmed (outside dims)", For(PointRole.ObjectTrimmed)),
            Item("Other objects / clutter", For(PointRole.Clutter)),
            Item("Noise (filtered)", For(PointRole.Noise)),
            Item("Floor", For(PointRole.Floor)),
            Item("Board", For(PointRole.Board)),
            Item("Outside crop box", For(PointRole.OutsideRegion))
        ];
    }
}
