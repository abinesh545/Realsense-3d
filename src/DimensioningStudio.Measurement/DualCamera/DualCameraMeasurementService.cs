using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Vision.Aruco;

namespace DimensioningStudio.Measurement.DualCamera;

/// <summary>One calibrated camera's burst of frames for a dual-camera measurement.</summary>
public sealed record DualCameraCapture(
    string SerialNumber,
    string Label,
    IReadOnlyList<CapturedFrameSet> Frames,
    CalibrationProfile Calibration);

/// <summary>
/// Dual-camera measurement method ("captured frames of every camera → one fused measurement"). The single-camera
/// method (<see cref="CaptureMeasurementService"/>) is untouched; Measurement Studio picks one or the other.
/// </summary>
public static class DualCameraMeasurementService
{
    /// <summary>True when the profile carries a usable world (ArUco) calibration for fusion.</summary>
    public static bool HasWorldCalibration(CalibrationProfile? profile) =>
        profile is { WorldPose: not null } && profile.CameraToFloorTransform4x4.Length == 16;

    public static FusedMeasurementOptions OptionsFrom(AppSettings settings) => new(
        MaxRangeMeters: Math.Max(1.2, settings.ExtendedMaxRangeMeters * 1.6),
        WorkingRangeMeters: Math.Max(1.0, settings.ExtendedMaxRangeMeters * 1.2));

    /// <summary>
    /// Builds every camera's median depth view and runs the fused engine. <paramref name="captures"/>[0] is the
    /// primary camera (ROI and camera-space box corners refer to it).
    /// </summary>
    public static FusedMeasurementOutcome Measure(
        IReadOnlyList<DualCameraCapture> captures,
        string objectCategory,
        MeasurementMode mode,
        OperatorBoundaryCorrection? correction,
        AppSettings settings,
        out IReadOnlyList<FusedDepthView> views,
        MeasurementRegion? region = null,
        Func<string, BackgroundModel?>? backgroundFor = null)
    {
        var usable = captures.Where(c => c.Frames.Count > 0 && HasWorldCalibration(c.Calibration)).ToList();
        if (usable.Count == 0)
            throw new InvalidOperationException("No camera has both frames and a world (ArUco) calibration. Run Master Calibration with every camera.");

        var built = usable.Select(c => FusedDepthView.FromFrames(
            c.SerialNumber,
            c.Label,
            c.Frames,
            FloorCalibrator.ArrayToMatrix(c.Calibration.CameraToFloorTransform4x4),
            c.Calibration.WorldPose)).ToList();
        var backgroundWarnings = ApplyBackgrounds(built, backgroundFor);
        FusedViewDump.SaveIfRequested(built);
        for (int i = 0; i < usable.Count; i++) FusedViewDump.SaveFramesIfRequested(i, usable[i].Frames);
        var outcome = FusedMeasurementEngine.Measure(new FusedMeasurementRequest(
            built, objectCategory, mode, usable[0].Calibration.Id, correction, OptionsFrom(settings), region));
        views = outcome.AlignedViews ?? built;
        if (backgroundWarnings.Count > 0 && outcome.Result.Quality is { } q)
        {
            outcome = outcome with
            {
                Result = outcome.Result with { Quality = q with { Warnings = [.. backgroundWarnings, .. q.Warnings] } }
            };
        }
        return outcome;
    }

    /// <summary>
    /// Attaches the background mask of every camera that has a usable empty-scene reference. Returns a warning for
    /// each camera that has to be measured without one.
    /// </summary>
    private static List<string> ApplyBackgrounds(List<FusedDepthView> views, Func<string, BackgroundModel?>? backgroundFor)
    {
        var warnings = new List<string>();
        if (backgroundFor is null) return warnings;
        for (int i = 0; i < views.Count; i++)
        {
            var v = views[i];
            if (backgroundFor(v.SerialNumber) is not { } model)
            {
                warnings.Add($"Image subtraction skipped for {v.Label}: no empty scene captured for this camera.");
                continue;
            }
            var match = BackgroundSubtractor.Match(model, v.DepthMeters, v.Width, v.Height);
            if (match.IsUsable) views[i] = v.WithBackground(match.Mask);
            else warnings.Add($"Image subtraction skipped for {v.Label}: {match.Problem}.");
        }
        return warnings;
    }

    /// <summary>
    /// Side-by-side colour snapshots of every camera with the fused box projected into each and the object's fused
    /// points tinted green. A coloured strip on top identifies the camera (palette order: amber, violet, cyan, green).
    /// </summary>
    public static BgraImage RenderOverlay(
        IReadOnlyList<FusedDepthView> views,
        FusedMeasurementOutcome outcome,
        OperatorBoundaryCorrection? correction = null)
    {
        var panels = new List<BgraImage>();
        for (int vi = 0; vi < views.Count; vi++)
        {
            var view = views[vi];
            if (view.ReferenceFrame is not { } frame) continue;

            var r = outcome.Result;
            if (r.BoundingBox is { CornersFloorMeters.Length: 8 } box)
            {
                var cam = box.CornersFloorMeters.Select(p => Vector3.Transform(p, view.WorldToCamera)).ToArray();
                r = r with { BoundingBox = box with { CornersCameraMeters = cam } };
            }
            var img = MeasurementOverlayRenderer.Render(frame, r, vi == 0 ? correction : null);
            TintPoints(img, view, frame, outcome.ObjectPointsWorld);
            DrawStrip(img, vi);
            panels.Add(img);
        }

        if (panels.Count == 0) return new BgraImage(new byte[4], 1, 1);
        if (panels.Count == 1) return panels[0];

        const int gap = 8;
        int width = panels.Sum(p => p.Width) + (gap * (panels.Count - 1));
        int height = panels.Max(p => p.Height);
        var px = new byte[width * height * 4];
        for (int i = 3; i < px.Length; i += 4) px[i] = 255;
        int x0 = 0;
        foreach (var p in panels)
        {
            for (int y = 0; y < p.Height; y++)
                Buffer.BlockCopy(p.Pixels, y * p.Width * 4, px, ((y * width) + x0) * 4, p.Width * 4);
            x0 += p.Width + gap;
        }
        return new BgraImage(px, width, height);
    }

    private static readonly (byte B, byte G, byte R)[] Palette =
    [
        (0x0B, 0x9E, 0xF5), // amber
        (0xFA, 0x8B, 0xA7), // violet
        (0xEE, 0xD3, 0x22), // cyan
        (0x5E, 0xC5, 0x22)  // green
    ];

    private static void DrawStrip(BgraImage img, int index)
    {
        var (b, g, r) = Palette[index % Palette.Length];
        int rows = Math.Min(8, img.Height);
        for (int y = 0; y < rows; y++)
        {
            for (int x = 0; x < img.Width; x++)
            {
                int o = ((y * img.Width) + x) * 4;
                img.Pixels[o] = b; img.Pixels[o + 1] = g; img.Pixels[o + 2] = r;
            }
        }
    }

    private static void TintPoints(BgraImage img, FusedDepthView view, CapturedFrameSet frame, Vector3[] points)
    {
        if (points.Length == 0) return;
        double sx = (double)img.Width / view.Width, sy = (double)img.Height / view.Height;
        int step = Math.Max(1, points.Length / 60_000);
        for (int i = 0; i < points.Length; i += step)
        {
            if (!view.Project(points[i], out float u, out float v, out float z) || !view.IsInsideImage(u, v)) continue;
            // Only tint where this camera actually sees the point (not through the object).
            float d = view.DepthAt((int)(u + 0.5f), (int)(v + 0.5f));
            if (d > 0 && d < z - 0.02f) continue;
            int cx = (int)(u * sx), cy = (int)(v * sy);
            for (int yy = cy - 1; yy <= cy + 1; yy++)
            {
                if (yy < 0 || yy >= img.Height) continue;
                for (int xx = cx - 1; xx <= cx + 1; xx++)
                {
                    if (xx < 0 || xx >= img.Width) continue;
                    int o = ((yy * img.Width) + xx) * 4;
                    img.Pixels[o] = (byte)((img.Pixels[o] * 0.6) + (60 * 0.4));
                    img.Pixels[o + 1] = (byte)((img.Pixels[o + 1] * 0.6) + (230 * 0.4));
                    img.Pixels[o + 2] = (byte)((img.Pixels[o + 2] * 0.6) + (90 * 0.4));
                }
            }
        }
    }
}
