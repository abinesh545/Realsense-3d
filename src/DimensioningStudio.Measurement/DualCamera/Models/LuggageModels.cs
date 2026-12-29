using System.Numerics;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement.DualCamera.Models;

/// <summary>Rules of the suitcase model.</summary>
public sealed record SuitcaseModelOptions(
    double CellMeters = 0.01,
    int OpenRadiusCells = 3,
    double BodyTopQuantile = 0.98,
    double OverallTrim = 0.002,
    double OverallHeightQuantile = 0.998,
    double ProtrusionMinMeters = 0.012,
    double BaseSliceMeters = 0.01,
    double BaseCoverage = 0.6);

/// <summary>
/// Suitcase / luggage, standing or lying flat. Overall size = everything that belongs to the case (shell, wheels,
/// handles, feet) — what a sizer box must accept. The box is aligned with the shell (not pulled askew by a handle).
/// The shell (main body) is the largest blob left after removing parts thinner than ~5 cm from the top-down view;
/// anything above it is a top handle, anything below it wheels / feet, anything beside it a side handle.
/// </summary>
public sealed class SuitcaseModel(SuitcaseModelOptions? options = null) : IObjectMeasurementModel
{
    private readonly SuitcaseModelOptions _o = options ?? new SuitcaseModelOptions();

    public string Name => "Suitcase";
    public string Rule => "Suitcase: overall size incl. wheels and handles, aligned with the shell; shell size reported as main body.";

    public ObjectModelFit Fit(FusedObjectCloud cloud)
    {
        var pts = cloud.Points;
        int n = pts.Length;
        var roles = new PointRole[n];
        var features = new List<ObjectFeature>();
        var notes = new List<string>();
        var warnings = new List<string>();

        var body = ModelGeometry.FindBody(pts, _o.CellMeters, _o.OpenRadiusCells, _o.BodyTopQuantile);
        if (body is null)
            return GenericObjectModel.FitGeneric(cloud, Name, "Suitcase model: no shell found; generic fit used.");

        double yaw = body.Rect.YawRadians;
        var overall = ModelGeometry.Extents(pts, yaw, _o.OverallTrim);
        var zs = pts.Select(p => p.Z).ToArray();
        Array.Sort(zs);
        double overallH = ModelGeometry.Quantile(zs, _o.OverallHeightQuantile);

        double bodyTop = body.TopMeters;
        double bodyBase = ModelGeometry.BodyBase(pts, body.Rect, bodyTop, _o.BaseSliceMeters, _o.CellMeters, _o.BaseCoverage);
        var b = body.Rect;
        double margin = _o.CellMeters;

        int above = 0, below = 0, beside = 0, trimmed = 0;
        for (int i = 0; i < n; i++)
        {
            var p = pts[i];
            if (!overall.Contains(p, 0.002) || p.Z > overallH + 0.005) { roles[i] = PointRole.ObjectTrimmed; trimmed++; continue; }
            bool inFoot = b.Contains(p, margin);
            if (inFoot && p.Z > bodyTop + _o.ProtrusionMinMeters) { roles[i] = PointRole.ObjectHandle; above++; }
            else if (inFoot && p.Z < bodyBase - 0.003) { roles[i] = PointRole.ObjectWheels; below++; }
            else if (!inFoot) { roles[i] = PointRole.ObjectHandle; beside++; }
            else roles[i] = PointRole.ObjectBody;
        }

        double bodyH = bodyTop - bodyBase;
        var bodyN = b.Normalized();
        var mainBody = new MainBodyDimensions(bodyN.L * 1000, bodyN.W * 1000, bodyH * 1000, bodyBase * 1000, n - above - below - beside - trimmed);

        if (overallH - bodyTop > _o.ProtrusionMinMeters)
            features.Add(new ObjectFeature("Top handle above shell", (overallH - bodyTop) * 1000));
        if (bodyBase > _o.ProtrusionMinMeters)
            features.Add(new ObjectFeature("Wheels / feet below shell", bodyBase * 1000));
        AddSideProtrusions(features, overall, b, _o.ProtrusionMinMeters);
        features.Add(new ObjectFeature("Shell (main body)", double.NaN, "", $"{bodyN.L * 1000:F0} × {bodyN.W * 1000:F0} × {bodyH * 1000:F0} mm"));

        bool lyingFlat = bodyH < 0.55 * bodyN.W;
        notes.Add($"Suitcase model ({(lyingFlat ? "lying flat" : "standing")}): overall includes {above + beside} handle and {below} wheel/feet points; shell top {bodyTop * 1000:F0} mm, base {bodyBase * 1000:F0} mm.");

        double fill = body.Cells * _o.CellMeters * _o.CellMeters / Math.Max(1e-6, b.L * b.W);
        double score = Math.Clamp(fill / 0.85, 0, 1);
        if (fill < 0.6)
            warnings.Add($"Suitcase model: the shell fills only {fill * 100:F0}% of its rectangle from above. Is this a bag (try a bag category) or is part of it hidden?");

        return new ObjectModelFit(Name, overall.Normalized(), overallH, roles, mainBody, features, notes, warnings, score);
    }

    internal static void AddSideProtrusions(List<ObjectFeature> features, FloorRect overall, FloorRect body, double min)
    {
        // overall and body share the same axes (same yaw).
        double[] d = [body.LoU - overall.LoU, overall.HiU - body.HiU, body.LoV - overall.LoV, overall.HiV - body.HiV];
        for (int s = 0; s < 4; s++)
            if (d[s] > min) features.Add(new ObjectFeature($"Protrusion on the {ModelGeometry.SideName(s)} side", d[s] * 1000, "mm", "handle / wheel housing beyond the shell"));
    }
}

/// <summary>Rules of the trolley bag model.</summary>
public sealed record TrolleyBagModelOptions(
    double CellMeters = 0.01,
    int OpenRadiusCells = 3,
    double BodyTopQuantile = 0.98,
    double OverallTrim = 0.001,
    double OverallHeightQuantile = 0.999,
    double MinWheelGapMeters = 0.015,
    double BaseSliceMeters = 0.005,
    double BaseCoverage = 0.55,
    double HandleMinMeters = 0.01,
    double WheelBlobCellMeters = 0.02,
    int WheelBlobMinPoints = 6,
    double LyingHeightRatio = 0.7,
    double LyingPartMinMeters = 0.02);

/// <summary>
/// Trolley bag (wheeled cabin / check-in case standing on its wheels). Airline-sizer rules: L × W × H is the
/// overall envelope including wheels, the retracted telescopic handle, carry handles and side feet.
/// Parts are identified with explicit rules:
/// <list type="bullet">
/// <item>Wheels: the band between the floor and the shell base, where the occupancy covers only the corners.</item>
/// <item>Top handle: points above the shell top inside the footprint.</item>
/// <item>Side handles: points beside the shell footprint within the shell's height band.</item>
/// </list>
/// The shell (main body) and every part's size are reported separately.
/// </summary>
public sealed class TrolleyBagModel(TrolleyBagModelOptions? options = null) : IObjectMeasurementModel
{
    private readonly TrolleyBagModelOptions _o = options ?? new TrolleyBagModelOptions();

    public string Name => "Trolley bag";
    public string Rule => "Trolley bag: overall size incl. wheels and handles (airline sizer); shell, wheel height and handle protrusions reported separately.";

    public ObjectModelFit Fit(FusedObjectCloud cloud)
    {
        var pts = cloud.Points;
        int n = pts.Length;
        var roles = new PointRole[n];
        var features = new List<ObjectFeature>();
        var notes = new List<string>();
        var warnings = new List<string>();

        var body = ModelGeometry.FindBody(pts, _o.CellMeters, _o.OpenRadiusCells, _o.BodyTopQuantile);
        if (body is null)
            return GenericObjectModel.FitGeneric(cloud, Name, "Trolley bag model: no shell found; generic fit used.");

        var b = body.Rect;
        double yaw = b.YawRadians;
        double bodyTop = body.TopMeters;

        var overall = ModelGeometry.Extents(pts, yaw, _o.OverallTrim);
        var zs = pts.Select(p => p.Z).ToArray();
        Array.Sort(zs);
        double overallH = ModelGeometry.Quantile(zs, _o.OverallHeightQuantile);

        // Standing on its wheels a trolley bag is taller than its footprint is narrow; lying on its back it is not.
        // Lying, the rounded lower shell edge must not be mistaken for a wheel gap: wheels and the handle stick out at
        // the ends instead.
        bool lyingFlat = overallH < _o.LyingHeightRatio * Math.Min(b.L, b.W);
        double bodyBase = lyingFlat ? 0 : ModelGeometry.BodyBase(pts, b, bodyTop, _o.BaseSliceMeters, _o.CellMeters, _o.BaseCoverage);
        bool hasWheelGap = !lyingFlat && bodyBase >= _o.MinWheelGapMeters;

        var wheelPts = new List<Vector3>();
        int topHandle = 0, sideHandle = 0, trimmed = 0;
        for (int i = 0; i < n; i++)
        {
            var p = pts[i];
            if (!overall.Contains(p, 0.002) || p.Z > overallH + 0.005) { roles[i] = PointRole.ObjectTrimmed; trimmed++; continue; }
            bool inFoot = b.Contains(p, _o.CellMeters);
            if (hasWheelGap && p.Z < bodyBase - 0.002)
            {
                roles[i] = PointRole.ObjectWheels;
                wheelPts.Add(p);
            }
            else if (inFoot && p.Z > bodyTop + _o.HandleMinMeters) { roles[i] = PointRole.ObjectHandle; topHandle++; }
            else if (!inFoot) { roles[i] = PointRole.ObjectHandle; sideHandle++; }
            else roles[i] = PointRole.ObjectBody;
        }

        double shellH = bodyTop - bodyBase;
        var bn = b.Normalized();

        int wheels = wheelPts.Count > 0 ? ModelGeometry.CountBlobs(wheelPts, _o.WheelBlobCellMeters, _o.WheelBlobMinPoints) : 0;
        if (hasWheelGap)
            features.Add(new ObjectFeature("Wheel height (floor to shell)", bodyBase * 1000, "mm", wheels > 0 ? $"{wheels} wheel group(s) seen" : null));
        if (overallH - bodyTop > _o.HandleMinMeters)
            features.Add(new ObjectFeature(lyingFlat ? "Parts above the shell (lying)" : "Top handle above shell", (overallH - bodyTop) * 1000));

        if (lyingFlat)
        {
            // Each side: what sticks out beyond the shell. Two or more separate blobs spread over the side = wheels;
            // one compact blob = a handle (telescopic handle housing, carry handle).
            double[] d = [b.LoU - overall.LoU, overall.HiU - b.HiU, b.LoV - overall.LoV, overall.HiV - b.HiV];
            for (int side = 0; side < 4; side++)
            {
                if (d[side] <= _o.LyingPartMinMeters) continue;
                bool alongU = side < 2;
                bool high = side % 2 == 1;
                var idx = new List<int>();
                var tz = new List<Vector3>();
                for (int i = 0; i < n; i++)
                {
                    if (roles[i] == PointRole.ObjectTrimmed) continue;
                    var p = pts[i];
                    double s = alongU ? b.ProjU(p) : b.ProjV(p);
                    bool beyond = high ? s > (alongU ? b.HiU : b.HiV) + _o.CellMeters : s < (alongU ? b.LoU : b.LoV) - _o.CellMeters;
                    if (!beyond) continue;
                    idx.Add(i);
                    tz.Add(new Vector3((float)(alongU ? b.ProjV(p) : b.ProjU(p)), p.Z, 0));
                }
                if (idx.Count < 20) continue;
                int blobs = ModelGeometry.CountBlobs(tz, _o.WheelBlobCellMeters, _o.WheelBlobMinPoints);
                var ts = tz.Select(v => v.X).ToArray();
                Array.Sort(ts);
                double spread = ModelGeometry.Quantile(ts, 0.95) - ModelGeometry.Quantile(ts, 0.05);
                double sideLen = alongU ? b.W : b.L;
                // Lying, the case's length (its standing height) runs along the footprint's long axis: wheels and the
                // telescopic handle can only be at its ends; the long sides carry side handles / feet.
                bool isEnd = alongU ? b.L >= b.W : b.W > b.L;
                bool isWheels = isEnd && blobs >= 2 && spread >= 0.5 * sideLen;
                foreach (int i in idx) roles[i] = isWheels ? PointRole.ObjectWheels : PointRole.ObjectHandle;
                if (isWheels) wheelPts.AddRange(idx.Select(i => pts[i]));
                features.Add(new ObjectFeature(
                    $"{(isWheels ? "Wheels" : isEnd ? "Handle" : "Side handle / feet")} on the {ModelGeometry.SideName(side)} {(isEnd ? "end" : "side")}",
                    d[side] * 1000, "mm",
                    isWheels ? $"{blobs} wheel group(s), lying bag" : "beyond the shell, lying bag"));
            }
        }
        else
        {
            SuitcaseModel.AddSideProtrusions(features, overall, b, _o.HandleMinMeters);
        }
        int bodyCount = roles.Count(r => r == PointRole.ObjectBody);
        var mainBody = new MainBodyDimensions(bn.L * 1000, bn.W * 1000, shellH * 1000, bodyBase * 1000, bodyCount);
        features.Add(new ObjectFeature("Shell (main body)", double.NaN, "", $"{bn.L * 1000:F0} × {bn.W * 1000:F0} × {shellH * 1000:F0} mm"));

        if (lyingFlat)
            notes.Add("Trolley bag model: lying flat — overall L × W include the wheels and handle at the ends; H is the case's thickness.");
        else if (!hasWheelGap)
            warnings.Add("Trolley bag model: no wheel gap was found under the shell (wheels hidden or very small). Overall size is still complete.");

        notes.Add($"Trolley bag model: shell base {bodyBase * 1000:F0} mm, shell top {bodyTop * 1000:F0} mm; {wheelPts.Count} wheel, {topHandle} top-handle, {sideHandle} side-handle points.");

        double fill = body.Cells * _o.CellMeters * _o.CellMeters / Math.Max(1e-6, b.L * b.W);
        double score = Math.Clamp(fill / 0.85, 0, 1) * (hasWheelGap || lyingFlat ? 1.0 : 0.8);
        return new ObjectModelFit(Name, overall.Normalized(), overallH, roles, mainBody, features, notes, warnings, score);
    }
}

/// <summary>Rules of the soft bag model.</summary>
public sealed record SoftBagModelOptions(
    double CellMeters = 0.01,
    int OpenRadiusCells = 3,
    double BodyTopQuantile = 0.97,
    double OverallTrim = 0.005,
    double OverallHeightQuantile = 0.99,
    double AttachmentMinMeters = 0.015);

/// <summary>
/// Soft bags (backpack, handbag, duffel): deformable, with straps and handles that drape or stick out. Overall size
/// uses stronger trimming (a dangling strap tip does not set the size) and the body is the blob left after removing
/// parts thinner than ~5 cm (straps, handles). Body height uses the 95th percentile of the top (soft, uneven top).
/// </summary>
public sealed class SoftBagModel(SoftBagModelOptions? options = null) : IObjectMeasurementModel
{
    private readonly SoftBagModelOptions _o = options ?? new SoftBagModelOptions();

    public string Name => "Soft bag";
    public string Rule => "Soft bag: overall size with straps trimmed; body size without straps and handles.";

    public ObjectModelFit Fit(FusedObjectCloud cloud)
    {
        var pts = cloud.Points;
        int n = pts.Length;
        var roles = new PointRole[n];
        var features = new List<ObjectFeature>();
        var notes = new List<string>();
        var warnings = new List<string>();

        var body = ModelGeometry.FindBody(pts, _o.CellMeters, _o.OpenRadiusCells, _o.BodyTopQuantile);
        if (body is null)
            return GenericObjectModel.FitGeneric(cloud, Name, "Soft bag model: no body found; generic fit used.");

        var b = body.Rect;
        var overall = ModelGeometry.Extents(pts, b.YawRadians, _o.OverallTrim);
        var zs = pts.Select(p => p.Z).ToArray();
        Array.Sort(zs);
        double overallH = ModelGeometry.Quantile(zs, _o.OverallHeightQuantile);

        int handle = 0, straps = 0;
        for (int i = 0; i < n; i++)
        {
            var p = pts[i];
            if (!overall.Contains(p, 0.002) || p.Z > overallH + 0.005) { roles[i] = PointRole.ObjectTrimmed; continue; }
            int c = body.Map.CellIndex(p);
            bool inBody = c >= 0 && body.Mask[c];
            if (!inBody) { roles[i] = PointRole.ObjectAttachment; straps++; }
            else if (p.Z > body.TopMeters + _o.AttachmentMinMeters) { roles[i] = PointRole.ObjectHandle; handle++; }
            else roles[i] = PointRole.ObjectBody;
        }

        var bn = b.Normalized();
        var mainBody = new MainBodyDimensions(bn.L * 1000, bn.W * 1000, body.TopMeters * 1000, 0, n - handle - straps);
        if (overallH - body.TopMeters > _o.AttachmentMinMeters)
            features.Add(new ObjectFeature("Handles above body", (overallH - body.TopMeters) * 1000));
        SuitcaseModel.AddSideProtrusions(features, overall, b, _o.AttachmentMinMeters);
        features.Add(new ObjectFeature("Body (no straps / handles)", double.NaN, "", $"{bn.L * 1000:F0} × {bn.W * 1000:F0} × {body.TopMeters * 1000:F0} mm"));
        notes.Add($"Soft bag model: {straps} strap/attachment and {handle} handle points outside the body; strap tips trimmed ({_o.OverallTrim * 100:F1}%).");

        double fill = body.Cells * _o.CellMeters * _o.CellMeters / Math.Max(1e-6, b.L * b.W);
        return new ObjectModelFit(Name, overall.Normalized(), overallH, roles, mainBody, features, notes, warnings, Math.Clamp(fill / 0.75, 0, 1));
    }
}
