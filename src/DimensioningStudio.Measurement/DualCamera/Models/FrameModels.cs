using System.Numerics;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement.DualCamera.Models;

/// <summary>Rules of the luggage cart model.</summary>
public sealed record CartModelOptions(
    double FootprintTrim = 0.001,
    double HeightQuantile = 0.998,
    double DeckMinMeters = 0.04,
    double DeckMaxFraction = 0.6,
    double DeckBinMeters = 0.01,
    double HandleFraction = 0.75);

/// <summary>
/// Airport luggage cart / trolley: an open frame on wheels with a load deck and a push handle. Size = the whole
/// frame (min-area rectangle of everything, H to the top of the handle). The deck is the densest horizontal layer
/// in the lower part; points under it are wheels / chassis, points in the top quarter are the handle. The open
/// frame makes the occupied (space-carved) volume the meaningful volume, not the box.
/// </summary>
public sealed class CartModel(CartModelOptions? options = null) : IObjectMeasurementModel
{
    private readonly CartModelOptions _o = options ?? new CartModelOptions();

    public string Name => "Luggage cart";
    public string Rule => "Cart: whole frame incl. wheels and push handle; deck height reported; occupied volume excludes the open frame.";

    public ObjectModelFit Fit(FusedObjectCloud cloud)
    {
        var pts = cloud.Points;
        int n = pts.Length;
        var xy = pts.Select(p => new Vector2(p.X, p.Y)).ToList();
        LuggageGeometry.Rect2D r;
        try { r = LuggageGeometry.MinAreaRect(xy, _o.FootprintTrim); }
        catch (ArgumentException) { return GenericObjectModel.FitGeneric(cloud, Name, "Cart model: degenerate footprint; generic fit used."); }
        var rect = FloorRect.From(r);

        var zs = pts.Select(p => p.Z).ToArray();
        Array.Sort(zs);
        double h = ModelGeometry.Quantile(zs, _o.HeightQuantile);

        // Deck: densest 1 cm layer between DeckMin and DeckMaxFraction × H.
        int bins = Math.Max(1, (int)Math.Ceiling(h / _o.DeckBinMeters) + 1);
        var hist = new int[bins];
        foreach (float z in zs) hist[Math.Clamp((int)(z / _o.DeckBinMeters), 0, bins - 1)]++;
        int lo = (int)(_o.DeckMinMeters / _o.DeckBinMeters), hi = (int)(_o.DeckMaxFraction * h / _o.DeckBinMeters);
        int deck = -1;
        for (int b = Math.Max(0, lo); b <= Math.Min(bins - 1, hi); b++)
            if (deck < 0 || hist[b] > hist[deck]) deck = b;
        double deckZ = deck >= 0 ? (deck + 1) * _o.DeckBinMeters : 0;

        var roles = new PointRole[n];
        for (int i = 0; i < n; i++)
        {
            var p = pts[i];
            if (!rect.Contains(p, 0.002) || p.Z > h + 0.005) roles[i] = PointRole.ObjectTrimmed;
            else if (p.Z < deckZ - _o.DeckBinMeters) roles[i] = PointRole.ObjectWheels;
            else if (p.Z <= deckZ + 0.005) roles[i] = PointRole.ObjectTopFace;
            else if (p.Z >= _o.HandleFraction * h) roles[i] = PointRole.ObjectHandle;
            else roles[i] = PointRole.ObjectAttachment;
        }

        var features = new List<ObjectFeature>();
        if (deck >= 0) features.Add(new ObjectFeature("Deck height", deckZ * 1000));
        features.Add(new ObjectFeature("Handle top", h * 1000));
        var notes = new List<string> { $"Cart model: deck at {deckZ * 1000:F0} mm; size covers the whole frame. Use the occupied volume for load planning." };
        return new ObjectModelFit(Name, rect.Normalized(), h, roles, null, features, notes, [], 1.0);
    }
}

/// <summary>
/// Any other object: min-area rectangle of the footprint (0.1% trimmed), H = 99.8th percentile, main body by the
/// slice method. No shape assumption.
/// </summary>
public sealed class GenericObjectModel : IObjectMeasurementModel
{
    public string Name => "Generic";
    public string Rule => "Generic: smallest rectangle around the footprint, robust top height.";

    public ObjectModelFit Fit(FusedObjectCloud cloud) => FitGeneric(cloud, Name, null);

    internal static ObjectModelFit FitGeneric(FusedObjectCloud cloud, string modelName, string? fallbackWarning)
    {
        var pts = cloud.Points;
        var o = cloud.Options;
        var xy = pts.Select(p => new Vector2(p.X, p.Y)).ToList();
        var rect = FloorRect.From(LuggageGeometry.MinAreaRect(xy, o.FootprintTrim));
        var zs = pts.Select(p => p.Z).ToArray();
        Array.Sort(zs);
        double h = Math.Max(0, ModelGeometry.Quantile(zs, o.HeightPercentile));

        var roles = new PointRole[pts.Length];
        for (int i = 0; i < pts.Length; i++)
            roles[i] = rect.Contains(pts[i], 0.002) && pts[i].Z <= h + 0.005 ? PointRole.ObjectBody : PointRole.ObjectTrimmed;

        MainBodyDimensions? mainBody = null;
        try
        {
            var obb = FusedMeasurementEngine.BuildBox(rect, h, Matrix4x4.Identity);
            mainBody = MainBodyExtractor.Extract(pts, obb, new IrregularMeasurementOptions(MinObjectHeightAboveFloorMeters: o.FloorCutMeters));
        }
        catch
        {
            mainBody = null;
        }

        var warnings = fallbackWarning is null ? new List<string>() : [fallbackWarning];
        return new ObjectModelFit(modelName, rect.Normalized(), h, roles, mainBody, [], [], warnings, double.NaN);
    }
}
