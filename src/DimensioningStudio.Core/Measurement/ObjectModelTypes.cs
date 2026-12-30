using System.Numerics;

namespace DimensioningStudio.Core.Measurement;

/// <summary>
/// Operator crop box in the ArUco world frame (floor Z = 0, +Z up). It stands on the floor and can only rotate about
/// the vertical axis: centre (X, Y), yaw, length along its local X, width along its local Y and a Z range.
/// Only points inside it are considered by the dual-camera measurement.
/// </summary>
public sealed record MeasurementRegion(
    bool Enabled = false,
    double CenterX = 0.3,
    double CenterY = -0.3,
    double YawDegrees = 0,
    double LengthX = 0.8,
    double WidthY = 0.8,
    double ZMin = 0.0,
    double ZMax = 0.9)
{
    public const double MinSize = 0.05;

    /// <summary>Local +X axis (unit, horizontal).</summary>
    public Vector2 AxisX => new((float)Math.Cos(YawDegrees * Math.PI / 180.0), (float)Math.Sin(YawDegrees * Math.PI / 180.0));

    /// <summary>Local +Y axis (unit, horizontal).</summary>
    public Vector2 AxisY => new(-AxisX.Y, AxisX.X);

    public bool Contains(Vector3 p)
    {
        if (p.Z < ZMin || p.Z > ZMax) return false;
        double dx = p.X - CenterX, dy = p.Y - CenterY;
        var ax = AxisX;
        double lx = (dx * ax.X) + (dy * ax.Y);
        double ly = (-dx * ax.Y) + (dy * ax.X);
        return Math.Abs(lx) <= LengthX * 0.5 && Math.Abs(ly) <= WidthY * 0.5;
    }

    /// <summary>Box corners: 0–3 at ZMin (counter-clockwise from local −X −Y), 4–7 above them at ZMax.</summary>
    public Vector3[] Corners()
    {
        var ax = AxisX;
        var ay = AxisY;
        var c = new Vector2((float)CenterX, (float)CenterY);
        float hx = (float)(LengthX * 0.5), hy = (float)(WidthY * 0.5);
        Vector2[] xy = [c - (ax * hx) - (ay * hy), c + (ax * hx) - (ay * hy), c + (ax * hx) + (ay * hy), c - (ax * hx) + (ay * hy)];
        var result = new Vector3[8];
        for (int i = 0; i < 4; i++)
        {
            result[i] = new Vector3(xy[i], (float)ZMin);
            result[i + 4] = new Vector3(xy[i], (float)ZMax);
        }
        return result;
    }

    /// <summary>Same box with sizes clamped to sane values.</summary>
    public MeasurementRegion Normalized() => this with
    {
        LengthX = Math.Clamp(LengthX, MinSize, 5.0),
        WidthY = Math.Clamp(WidthY, MinSize, 5.0),
        ZMin = Math.Clamp(ZMin, 0.0, 2.0),
        ZMax = Math.Clamp(Math.Max(ZMax, ZMin + MinSize), MinSize, 2.5),
        YawDegrees = NormalizeYaw(YawDegrees)
    };

    public string Describe() => !Enabled
        ? "Crop box off: every point above the floor is considered."
        : $"Crop box {LengthX * 100:F0} × {WidthY * 100:F0} cm, Z {ZMin * 100:F0}–{ZMax * 100:F0} cm, yaw {YawDegrees:F0}° at ({CenterX * 100:F0}, {CenterY * 100:F0}) cm";

    private static double NormalizeYaw(double deg)
    {
        deg %= 360.0;
        if (deg > 180) deg -= 360;
        if (deg <= -180) deg += 360;
        return deg;
    }
}

/// <summary>Shares the operator crop box between the 3D viewer (where it is edited) and Measurement Studio.</summary>
public interface IMeasurementRegionService
{
    MeasurementRegion Region { get; }
    event EventHandler<MeasurementRegion>? RegionChanged;

    /// <summary>Sets the region. <paramref name="persist"/> = false while dragging (no settings write).</summary>
    void SetRegion(MeasurementRegion region, bool persist = true);
}

/// <summary>What a point in a measurement cloud is, for colouring and inspection.</summary>
public enum PointRole : byte
{
    /// <summary>Part of the measured object (generic / main body).</summary>
    ObjectBody = 0,
    ObjectTopFace = 1,
    ObjectSideFace = 2,
    ObjectWheels = 3,
    ObjectHandle = 4,
    /// <summary>Straps, small protrusions, the open frame of a cart.</summary>
    ObjectAttachment = 5,
    /// <summary>Kept with the object but outside the fitted dimensions (robust trimming).</summary>
    ObjectTrimmed = 6,
    Floor = 10,
    Board = 11,
    /// <summary>Above the floor but outside the operator crop box.</summary>
    OutsideRegion = 12,
    /// <summary>Another object or floor clutter (cable, tripod foot).</summary>
    Clutter = 13,
    /// <summary>Removed by a noise filter (temporal, spatial or cross-camera free-space test).</summary>
    Noise = 14
}

/// <summary>A measurement point cloud with one role per point (world frame).</summary>
public sealed record LabeledPointCloud(Vector3[] Points, PointRole[] Roles)
{
    public static LabeledPointCloud Empty { get; } = new([], []);
    public int Count => Points.Length;
}

/// <summary>
/// A named finding of an object model, e.g. "Wheel height: 72 mm" or "Shell (main body): 550 × 380 × 230 mm".
/// <see cref="Value"/> is NaN when the finding is only the <see cref="Note"/>.
/// </summary>
public sealed record ObjectFeature(string Name, double Value, string Unit = "mm", string? Note = null)
{
    public override string ToString()
    {
        if (double.IsNaN(Value)) return $"{Name}: {Note}";
        string v = Unit == "mm" ? $"{Value:F0} mm" : string.IsNullOrEmpty(Unit) ? $"{Value:0.#}" : $"{Value:F0} {Unit}";
        return Note is null ? $"{Name}: {v}" : $"{Name}: {v} ({Note})";
    }
}
