using System.Numerics;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.Measurement.DualCamera.Models;

/// <summary>Rules of the colour-edge refinement of a box's top outline.</summary>
public sealed record ColorEdgeOptions(
    double SearchMeters = 0.045,
    double StepMeters = 0.001,
    double ContrastHalfWidthMeters = 0.004,
    int SamplesPerEdge = 40,
    double EdgeInnerShare = 0.7,
    double MinContrast = 18,
    double MinValidShare = 0.6,
    double AgreeMeters = 0.008);

/// <summary>Where one side's edge was found in one camera's colour image.</summary>
public readonly record struct ColorEdgeHit(int Camera, double OffsetMeters, double Contrast, bool AtFoot);

/// <summary>
/// Refines a box's footprint on the colour images. Stereo depth on plain (white) cartons erodes the top face near its
/// edges and "fattens" walls seen at a slant, so depth alone places a side ±2–4 cm off. The colour image shows the top
/// face's outline sharply (bright carton against floor or shaded wall). Each top edge, at the measured height, is
/// projected into every camera and slid in / out; the offset with the strongest bright-inside / dark-outside step wins.
/// </summary>
public static class ColorEdgeRefiner
{
    /// <summary>Per side (L−, L+, W−, W+): the outward offset to apply, or null when no camera saw a clear edge.</summary>
    public static (double? Offset, ColorEdgeHit? Best, List<ColorEdgeHit> Hits)[] Refine(
        IReadOnlyList<FusedDepthView> views, FloorRect rect, double height, ColorEdgeOptions? options = null)
    {
        var o = options ?? new ColorEdgeOptions();
        var result = new (double?, ColorEdgeHit?, List<ColorEdgeHit>)[4];
        int steps = (int)Math.Round(o.SearchMeters / o.StepMeters);
        int half = Math.Max(1, (int)Math.Round(o.ContrastHalfWidthMeters / o.StepMeters));

        for (int side = 0; side < 4; side++)
        {
            var hits = new List<ColorEdgeHit>();
            bool alongU = side < 2;
            double sign = (side % 2 == 1) ? 1.0 : -1.0;
            Vector2 outward = (alongU ? rect.U : rect.V) * (float)sign;
            Vector2 tangent = alongU ? rect.V : rect.U;
            double edgePos = alongU ? (side == 0 ? rect.LoU : rect.HiU) : (side == 2 ? rect.LoV : rect.HiV);
            double tLo = alongU ? rect.LoV : rect.LoU, tHi = alongU ? rect.HiV : rect.HiU;
            double tMid = 0.5 * (tLo + tHi), tHalf = 0.5 * (tHi - tLo) * o.EdgeInnerShare;
            Vector2 axis = alongU ? rect.U : rect.V;

            for (int ci = 0; ci < views.Count; ci++)
            {
                var view = views[ci];
                if (view.ReferenceFrame is not { ColorData.Length: > 0, ColorWidth: > 0, IsDepthAlignedToColor: true } frame) continue;
                float sx = (float)frame.ColorWidth / view.Width, sy = (float)frame.ColorHeight / view.Height;

                // Wall facing this camera: its top edge borders the (bright) wall, not the floor — use the wall's foot
                // (bright wall above / dark floor outside) instead. Wall facing away: the top edge is a silhouette.
                var mid2 = (axis * (float)edgePos) + (tangent * (float)tMid);
                var toCam = view.CameraPositionWorld - new Vector3(mid2.X, mid2.Y, (float)(0.5 * height));
                bool wallVisible = (toCam.X * outward.X) + (toCam.Y * outward.Y) > 0;
                double zEdge = wallVisible ? 0.0 : height;

                var profile = new double[(2 * steps) + 1];
                var ok = new bool[profile.Length];
                for (int k = -steps; k <= steps; k++)
                {
                    double off = k * o.StepMeters;
                    double sum = 0;
                    int valid = 0;
                    for (int j = 0; j < o.SamplesPerEdge; j++)
                    {
                        double t = tMid + (tHalf * ((2.0 * j / (o.SamplesPerEdge - 1)) - 1.0));
                        var xy = (axis * (float)edgePos) + (tangent * (float)t) + (outward * (float)off);
                        var w = new Vector3(xy.X, xy.Y, (float)zEdge);
                        if (!view.Project(w, out float u, out float v, out _)) continue;
                        float cu = u * sx, cv = v * sy;
                        if (cu < 2 || cv < 2 || cu > frame.ColorWidth - 3 || cv > frame.ColorHeight - 3) continue;
                        sum += Luma(frame, (int)(cu + 0.5f), (int)(cv + 0.5f));
                        valid++;
                    }
                    int idx = k + steps;
                    if (valid >= o.MinValidShare * o.SamplesPerEdge)
                    {
                        profile[idx] = sum / valid;
                        ok[idx] = true;
                    }
                }

                double best = double.MinValue;
                int bestIdx = -1;
                for (int i = half; i < profile.Length - half; i++)
                {
                    if (!ok[i - half] || !ok[i + half]) continue;
                    double c = profile[i - half] - profile[i + half]; // bright inside (top) → darker outside
                    if (c > best) { best = c; bestIdx = i; }
                }
                if (bestIdx < 0 || best < o.MinContrast) continue;

                // Sub-step peak.
                double frac = 0;
                if (bestIdx > half && bestIdx < profile.Length - half - 1 && ok[bestIdx - half - 1] && ok[bestIdx + half + 1])
                {
                    double cm = profile[bestIdx - 1 - half] - profile[bestIdx - 1 + half];
                    double cp = profile[bestIdx + 1 - half] - profile[bestIdx + 1 + half];
                    double den = cm - (2 * best) + cp;
                    if (Math.Abs(den) > 1e-9) frac = Math.Clamp(0.5 * (cm - cp) / den, -0.5, 0.5);
                }
                double offset = ((bestIdx - steps) + frac) * o.StepMeters;
                hits.Add(new ColorEdgeHit(ci, offset, best, wallVisible));
            }

            if (hits.Count == 0)
            {
                result[side] = (null, null, hits);
                continue;
            }
            var top = hits.OrderByDescending(h => h.Contrast).First();
            // Cameras that agree with the strongest one are averaged (weighted by contrast).
            var agree = hits.Where(h => Math.Abs(h.OffsetMeters - top.OffsetMeters) <= o.AgreeMeters).ToList();
            double wsum = agree.Sum(h => h.Contrast);
            double off2 = agree.Sum(h => h.OffsetMeters * h.Contrast) / wsum;
            result[side] = (off2, top, hits);
        }
        return result;
    }

    private static double Luma(CapturedFrameSet f, int x, int y)
    {
        double s = 0;
        int n = 0;
        for (int dy = -1; dy <= 1; dy++)
        {
            for (int dx = -1; dx <= 1; dx++)
            {
                int i = ((y + dy) * f.ColorStride) + ((x + dx) * 3);
                if (i < 0 || i + 2 >= f.ColorData.Length) continue;
                s += f.ColorData[i] + f.ColorData[i + 1] + f.ColorData[i + 2];
                n++;
            }
        }
        return n > 0 ? s / (3.0 * n) : 0;
    }
}
