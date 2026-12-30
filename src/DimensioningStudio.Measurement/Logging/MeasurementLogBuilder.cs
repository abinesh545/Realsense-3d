using System.Numerics;
using System.Reflection;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Logging;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement.DepthAnything;
using DimensioningStudio.Measurement.DualCamera;
using DimensioningStudio.Measurement.Silhouette;

namespace DimensioningStudio.Measurement.Logging;

/// <summary>A log entry plus the point clouds to store with it.</summary>
public sealed record MeasurementLogDraft(MeasurementLogEntry Entry, Dictionary<LoggedMethod, LoggedPointCloud> Clouds);

/// <summary>What the page knew about the capture when it measured.</summary>
public sealed record MeasurementLogContext(
    string SourcePage,
    string ObjectCategory,
    MeasurementMode Mode,
    IReadOnlyList<(string Serial, string Label, CalibrationProfile? Profile)> Cameras,
    int CaptureFrames,
    bool ImageSubtractionEnabled,
    MeasurementRegion? Region = null,
    string? FitMode = null,
    string? DepthAnchorMode = null,
    string? DepthAnythingModel = null);

/// <summary>
/// Turns the results of the measurement pages (RealSense, Depth Anything V3, Combined) into
/// <see cref="MeasurementLogEntry"/> records with their point clouds and the full ArUco calibration of every camera.
/// </summary>
public static class MeasurementLogBuilder
{
    public const string RealSenseName = "RealSense";
    public const string DepthAnythingName = "Depth Anything V3";
    public const string CombinedName = "Combined (DA V3 + RealSense pixel fusion)";
    public const string CombinedFinalName = "Combined final (best of each)";
    public const string SilhouetteName = "Silhouette (visual hull)";

    // ------------------------------------------------------------------ pages

    /// <summary>Measurement Studio, dual-camera RealSense fused point cloud.</summary>
    public static MeasurementLogDraft FromRealSenseDual(MeasurementLogContext ctx, FusedMeasurementOutcome outcome)
    {
        var d = Start(ctx);
        Add(d, LoggedMethod.RealSense, RealSenseName, outcome, primary: true);
        return d;
    }

    /// <summary>Measurement Studio, single camera. The object cloud is the camera's points inside the measured box.</summary>
    public static MeasurementLogDraft FromRealSenseSingle(MeasurementLogContext ctx, MeasurementResult result, CapturedFrameSet? lastFrame, Matrix4x4? cameraToFloor)
    {
        var d = Start(ctx);
        var rec = FromResult(LoggedMethod.RealSense, RealSenseName, result, null, primary: true);
        d.Entry.Methods.Add(rec);
        if (lastFrame is not null && cameraToFloor is { } m && result.BoundingBox is { } box)
        {
            var cloud = PointsInsideBox(lastFrame, m, box);
            if (cloud.Count > 0) d.Clouds[LoggedMethod.RealSense] = cloud;
        }
        return d;
    }

    /// <summary>Depth Anything V3 method: the DA V3 result (plus a RealSense reference from the same capture, when given).</summary>
    public static MeasurementLogDraft FromDepthAnything(MeasurementLogContext ctx, DepthAnythingMeasurementOutcome da, FusedMeasurementOutcome? realSense)
    {
        var d = Start(ctx);
        Add(d, LoggedMethod.DepthAnythingV3, DepthAnythingName, da.Measurement, primary: true);
        // Measurement Studio measures each method on its own; a RealSense reference is logged only when one ran.
        if (realSense is not null) Add(d, LoggedMethod.RealSense, RealSenseName + " (reference)", realSense, primary: false);
        foreach (var c in da.Cameras) d.Entry.DepthAnything.Add(DaCamera(c, DepthAnythingName));
        return d;
    }

    /// <summary>Silhouette method: the hull-based result with per-camera outline diagnostics.</summary>
    public static MeasurementLogDraft FromSilhouette(MeasurementLogContext ctx, SilhouetteMeasurementOutcome o)
    {
        var d = Start(ctx);
        Add(d, LoggedMethod.Silhouette, SilhouetteName, o.Measurement, primary: true);
        foreach (var c in o.Cameras)
        {
            d.Entry.Silhouette.Add(new SilhouetteCameraLog
            {
                Label = c.Label,
                SerialNumber = c.SerialNumber,
                SilhouettePercentage = c.SilhouettePercentage,
                RealSensePixels = c.RealSensePixelsKept,
                HullFilledPixels = c.HolesFilledByHull,
                UsedColor = c.UsedColor,
                TouchesImageBorder = c.TouchesImageBorder,
                VoxelSizeMm = o.VoxelSizeMm,
                HullVoxels = o.HullVoxels,
                HullVolumeLitres = o.HullVolumeLitres
            });
        }
        d.Entry.Findings.AddRange(o.Warnings);
        return d;
    }

    /// <summary>Fusion method: RealSense-only, DA V3-only and pixel fusion of the same capture plus the per-dimension final answer.</summary>
    public static MeasurementLogDraft FromCombined(MeasurementLogContext ctx, CollaborativeMeasurementOutcome o)
    {
        var d = Start(ctx);
        if (o.RealSenseOnly is { } rs) Add(d, LoggedMethod.RealSense, RealSenseName, rs, primary: false);
        else d.Entry.Methods.Add(FailedMethod(LoggedMethod.RealSense, RealSenseName));
        if (o.DepthAnythingOnly is { } da) Add(d, LoggedMethod.DepthAnythingV3, DepthAnythingName, da, primary: false);
        else d.Entry.Methods.Add(FailedMethod(LoggedMethod.DepthAnythingV3, DepthAnythingName));
        Add(d, LoggedMethod.Combined, CombinedName, o.Fused, primary: false);

        // Final: dimensions chosen per axis; volumes / main body follow the fused result (the store links its cloud).
        var final = FromResult(LoggedMethod.CombinedFinal, CombinedFinalName, o.Fused.Result, o.Fused.Summary, primary: true);
        final.LengthMm = o.Final[0].ValueMm;
        final.WidthMm = o.Final[1].ValueMm;
        final.HeightMm = o.Final[2].ValueMm;
        final.BoxVolumeLitres = o.FinalBoxVolumeLitres;
        final.IsValid = o.FinalIsValid;
        final.LengthSource = $"{o.Final[0].Source} — {o.Final[0].Reason}";
        final.WidthSource = $"{o.Final[1].Source} — {o.Final[1].Reason}";
        final.HeightSource = $"{o.Final[2].Source} — {o.Final[2].Reason}";
        d.Entry.Methods.Add(final);
        d.Entry.Findings.AddRange(o.Findings);
        foreach (var c in o.Cameras) d.Entry.DepthAnything.Add(DaCamera(c, "DA V3 + RealSense Fusion"));
        return d;
    }

    // ------------------------------------------------------------------ calibration

    /// <summary>ArUco calibration of one camera, with the sheet expressed both in mm and in image pixels.</summary>
    public static CameraCalibrationLog Camera(string serial, string label, CalibrationProfile? p)
    {
        var c = new CameraCalibrationLog { SerialNumber = serial, Label = label };
        if (p is null) return c;
        c.ProfileName = p.Name;
        c.ProfileId = p.Id;
        c.CalibratedUtc = p.WorldPose?.CapturedUtc ?? p.CreatedUtc;
        c.CalibrationStatus = p.Status.ToString();
        if (p.Intrinsics is { } k)
        {
            c.ImageWidthPx = k.Width; c.ImageHeightPx = k.Height;
            c.FocalLengthXPx = k.Fx; c.FocalLengthYPx = k.Fy;
            c.PrincipalPointXPx = k.Ppx; c.PrincipalPointYPx = k.Ppy;
        }
        if (p.FloorPlane is { } fp)
        {
            c.FloorPlaneRmsMm = fp.RmsErrorMeters * 1000.0;
            c.FloorInlierPercentage = fp.InlierRatio * 100.0;
            c.CameraHeightAboveFloorMm = fp.CameraHeightMeters * 1000.0;
        }
        if (p.WorldPose is not { } w) return c;

        c.HasWorldPose = true;
        var b = w.Board;
        c.BoardPreset = ArucoBoardPresets.Match(b)?.DisplayName ?? "Custom board";
        c.Dictionary = b.Dictionary.ToString();
        c.MarkersX = b.MarkersX; c.MarkersY = b.MarkersY;
        c.FirstMarkerId = b.FirstMarkerId; c.LastMarkerId = b.LastMarkerId;
        c.MarkerSizeMm = b.MarkerSizeMeters * 1000.0;
        c.MarkerGapMm = b.MarkerGapMeters * 1000.0;
        c.BoardWidthMm = b.BoardWidthMeters * 1000.0;
        c.BoardHeightMm = b.BoardHeightMeters * 1000.0;
        c.BoardPlacementXMm = w.BoardPlacement.XMeters * 1000.0;
        c.BoardPlacementYMm = w.BoardPlacement.YMeters * 1000.0;
        c.BoardPlacementYawDeg = w.BoardPlacement.YawDeg;

        c.CameraHeightAboveFloorMm = w.CameraHeightAboveFloorMeters * 1000.0;
        c.BoardDistanceMm = w.MedianBoardDistanceMeters * 1000.0;
        c.CameraPositionXMm = w.CameraPositionWorldMeters.X * 1000.0;
        c.CameraPositionYMm = w.CameraPositionWorldMeters.Y * 1000.0;
        c.CameraPositionZMm = w.CameraPositionWorldMeters.Z * 1000.0;
        c.CameraYawDeg = w.CameraYawDeg;
        c.TiltFromNadirDeg = w.CameraTiltFromNadirDeg;
        c.TiltTowardXDeg = w.CameraTiltTowardXDeg;
        c.TiltTowardYDeg = w.CameraTiltTowardYDeg;

        c.ReprojectionErrorPx = w.ReprojectionErrorPx;
        c.MarkersDetected = w.MarkersDetectedInBestFrame;
        c.MarkersTotal = w.MarkersTotal;
        c.DetectedMarkerIds = string.Join(" ", w.DetectedMarkerIds);
        c.FramesCaptured = w.FramesCaptured;
        c.FramesUsed = w.FramesUsed;
        c.TranslationSpreadMm = w.TranslationSpreadMm;
        c.RotationSpreadDeg = w.RotationSpreadDeg;
        c.Warnings.AddRange(w.Warnings);

        // Image scale at the board: f·size / distance pixels; one pixel = distance / f mm.
        double f = double.IsNaN(c.FocalLengthXPx) ? double.NaN : (c.FocalLengthXPx + c.FocalLengthYPx) / 2.0;
        double dist = c.BoardDistanceMm;
        if (f > 0 && dist > 0)
        {
            c.MmPerPixelAtBoard = dist / f;
            c.PixelsPerMmAtBoard = f / dist;
            c.MarkerSizePx = c.MarkerSizeMm * c.PixelsPerMmAtBoard;
            c.BoardWidthPx = c.BoardWidthMm * c.PixelsPerMmAtBoard;
            c.BoardHeightPx = c.BoardHeightMm * c.PixelsPerMmAtBoard;
            c.ReprojectionErrorMm = c.ReprojectionErrorPx * c.MmPerPixelAtBoard;
        }
        return c;
    }

    /// <summary>Distance and angle between every pair of world-calibrated cameras.</summary>
    public static List<CameraPairLog> Pairs(IReadOnlyList<(string Serial, string Label, CalibrationProfile? Profile)> cams, IReadOnlyList<CameraCalibrationLog> logs)
    {
        var pairs = new List<CameraPairLog>();
        for (int i = 0; i < cams.Count; i++)
        {
            for (int j = i + 1; j < cams.Count; j++)
            {
                if (cams[i].Profile is not { WorldPose: not null } a || cams[j].Profile is not { WorldPose: not null } b) continue;
                var ma = FloorCalibrator.ArrayToMatrix(a.CameraToFloorTransform4x4);
                var mb = FloorCalibrator.ArrayToMatrix(b.CameraToFloorTransform4x4);
                var pa = Vector3.Transform(Vector3.Zero, ma);
                var pb = Vector3.Transform(Vector3.Zero, mb);
                var za = Vector3.Normalize(Vector3.TransformNormal(Vector3.UnitZ, ma));
                var zb = Vector3.Normalize(Vector3.TransformNormal(Vector3.UnitZ, mb));
                var delta = pb - pa;
                double baseline = delta.Length() * 1000.0;
                var la = logs.FirstOrDefault(l => l.SerialNumber == cams[i].Serial);
                var lb = logs.FirstOrDefault(l => l.SerialNumber == cams[j].Serial);
                pairs.Add(new CameraPairLog
                {
                    CameraA = cams[i].Label,
                    CameraB = cams[j].Label,
                    BaselineMm = baseline,
                    HorizontalDistanceMm = new Vector2(delta.X, delta.Y).Length() * 1000.0,
                    HeightDifferenceMm = delta.Z * 1000.0,
                    OpticalAxisAngleDeg = Math.Acos(Math.Clamp(Vector3.Dot(za, zb), -1f, 1f)) * 180.0 / Math.PI,
                    BaselinePxAtBoardA = la is { MmPerPixelAtBoard: > 0 } ? baseline / la.MmPerPixelAtBoard : double.NaN,
                    BaselinePxAtBoardB = lb is { MmPerPixelAtBoard: > 0 } ? baseline / lb.MmPerPixelAtBoard : double.NaN
                });
            }
        }
        return pairs;
    }

    // ------------------------------------------------------------------ helpers

    private static MeasurementLogDraft Start(MeasurementLogContext ctx)
    {
        var e = new MeasurementLogEntry
        {
            SourcePage = ctx.SourcePage,
            ObjectCategory = ctx.ObjectCategory,
            MeasurementMode = ctx.Mode == MeasurementMode.MainBodyDimensions ? "Main body (internal)" : "External",
            FitMode = ctx.FitMode,
            DepthAnchorMode = ctx.DepthAnchorMode,
            CaptureFrames = ctx.CaptureFrames,
            ImageSubtractionEnabled = ctx.ImageSubtractionEnabled,
            CropBoxApplied = ctx.Region is { Enabled: true },
            CropBoxDescription = ctx.Region is { Enabled: true } r ? r.Describe() : null,
            DepthAnythingModel = ctx.DepthAnythingModel,
            AppVersion = Assembly.GetEntryAssembly()?.GetName().Version?.ToString() ?? typeof(MeasurementLogBuilder).Assembly.GetName().Version?.ToString() ?? string.Empty,
            MachineName = Environment.MachineName
        };
        foreach (var (serial, label, profile) in ctx.Cameras) e.Cameras.Add(Camera(serial, label, profile));
        e.CameraPairs.AddRange(Pairs(ctx.Cameras, e.Cameras));
        return new MeasurementLogDraft(e, []);
    }

    private static void Add(MeasurementLogDraft d, LoggedMethod method, string name, FusedMeasurementOutcome o, bool primary)
    {
        d.Entry.Methods.Add(FromResult(method, name, o.Result, o.Summary, primary));
        if (o.ObjectPointsWorld.Length > 0)
        {
            var mm = new Vector3[o.ObjectPointsWorld.Length];
            for (int i = 0; i < mm.Length; i++) mm[i] = o.ObjectPointsWorld[i] * 1000f;
            d.Clouds[method] = new LoggedPointCloud(mm, o.ObjectColorsRgb.Length >= mm.Length * 3 ? o.ObjectColorsRgb : null);
        }
    }

    public static MethodLogRecord FromResult(LoggedMethod method, string name, MeasurementResult r, FusedVolumeSummary? f, bool primary)
    {
        var rec = new MethodLogRecord
        {
            Method = method,
            MethodName = name,
            IsPrimary = primary,
            IsValid = r.IsValid,
            LengthMm = r.LengthMm,
            WidthMm = r.WidthMm,
            HeightMm = r.HeightMm,
            BoxVolumeLitres = f?.BoxVolumeLitres ?? r.BoundingBoxVolumeLitres,
            ObjectPointCount = r.ObjectPointCount,
            ValidDepthPercentage = r.ValidDepthPercentage,
            Notes = r.ValidationNotes
        };
        if (r.MainBody is { } mb)
        {
            rec.HasMainBody = true;
            rec.MainBodyLengthMm = mb.LengthMm;
            rec.MainBodyWidthMm = mb.WidthMm;
            rec.MainBodyHeightMm = mb.HeightMm;
            rec.MainBodyBaseHeightMm = mb.BaseHeightMm;
            rec.MainBodyVolumeLitres = mb.VolumeLitres;
        }
        if (r.Quality is { } q)
        {
            rec.EstimatedUncertaintyMm = q.EstimatedUncertaintyMm;
            rec.MedianObjectDistanceMm = q.MedianObjectDistanceMeters * 1000.0;
            rec.Warnings.AddRange(q.Warnings);
        }
        if (f is not null)
        {
            rec.EnvelopeVolumeLitres = f.EnvelopeVolumeLitres;
            rec.OccupiedVolumeLitres = f.OccupiedVolumeLitres;
            rec.FootprintAreaM2 = f.FootprintAreaM2;
            rec.CrossViewResidualMm = f.CrossViewResidualMm;
            rec.BothCamerasPercentage = f.BothCamerasPercentage;
            rec.ObjectModel = f.ModelName;
            rec.ModelFitScore = f.ModelFitScore;
            rec.BackgroundApplied = f.BackgroundApplied;
            rec.BackgroundPointsRemoved = f.BackgroundPointsRemoved;
            rec.NoisePointsRemoved = f.NoisePointsRemoved;
            if (f.Features is { } feats) rec.ObjectFeatures.AddRange(feats.Select(x => x.ToString()));
        }
        else if (r.Quality?.Warnings.Any(w => w.StartsWith("Image subtraction applied", StringComparison.Ordinal)) == true)
        {
            rec.BackgroundApplied = true;
        }
        return rec;
    }

    private static MethodLogRecord FailedMethod(LoggedMethod method, string name) =>
        new() { Method = method, MethodName = name, Succeeded = false, FailureReason = "This method did not produce a result for this capture." };

    private static DepthAnythingCameraLog DaCamera(DepthAnythingCameraReport c, string context)
    {
        var a = c.Alignment;
        var log = new DepthAnythingCameraLog
        {
            Label = c.Label,
            SerialNumber = c.SerialNumber,
            Context = context,
            InferenceMs = c.InferenceMs,
            InputWidthPx = c.InputWidth,
            InputHeightPx = c.InputHeight,
            ScaleOk = a.Ok,
            ScaleDescription = a.Description,
            ScaleFailure = a.Failure,
            ScaleA = a.A,
            ScaleB = a.B,
            FitErrorMm = a.MedianAbsErrorMm,
            FitErrorPercent = a.MedianRelErrorPct,
            InlierPercentage = a.InlierPercentage
        };
        if (c.Fusion is { } s)
        {
            log.AgreementPercentage = s.AgreementPercentage;
            log.EdgePixelsReplaced = s.EdgePixelsReplaced;
            log.HolesFilled = s.HolesFilled;
            log.DepthAnythingEdgePixels = s.DepthAnythingEdgePixels;
        }
        return log;
    }

    /// <summary>Object height above the floor below which a point is floor, as in the measurement engine (12 mm).</summary>
    public const float MinObjectHeightMeters = 0.012f;

    /// <summary>
    /// The single-camera object cloud: depth pixels inside the measured footprint and at least
    /// <see cref="MinObjectHeightMeters"/> above the floor (the floor under the object is not part of it), in mm, coloured.
    /// </summary>
    public static LoggedPointCloud PointsInsideBox(CapturedFrameSet f, Matrix4x4 cameraToFloor, OrientedBoundingBox3D box, float marginMeters = 0.003f)
    {
        var intr = f.DepthIntrinsics;
        int w = f.DepthWidth, h = f.DepthHeight;
        float sx = intr.Width > 0 ? (float)intr.Width / w : 1f, sy = intr.Height > 0 ? (float)intr.Height / h : 1f;
        var ax = Vector3.Normalize(box.AxisLengthFloor);
        var ay = Vector3.Normalize(box.AxisWidthFloor);
        float hl = (float)(box.LengthMeters / 2) + marginMeters, hw = (float)(box.WidthMeters / 2) + marginMeters;
        float top = (float)box.HeightMeters + marginMeters;
        bool color = f.IsDepthAlignedToColor && f.ColorWidth == w && f.ColorHeight == h && f.ColorData.Length >= f.ColorStride * h;
        bool bgr = f.ColorFormat == CameraPixelFormat.Bgr24;
        var pts = new List<Vector3>();
        var cols = color ? new List<byte>() : null;
        for (int y = 0; y < h; y++)
        {
            for (int x = 0; x < w; x++)
            {
                ushort raw = f.DepthData[(y * w) + x];
                if (raw == 0) continue;
                float z = raw * f.DepthScaleMeters;
                var pc = new Vector3(((x * sx) - intr.Ppx) / intr.Fx * z, ((y * sy) - intr.Ppy) / intr.Fy * z, z);
                var pf = Vector3.Transform(pc, cameraToFloor);
                if (pf.Z < MinObjectHeightMeters || pf.Z > top) continue;
                var rel = new Vector3(pf.X - box.CenterFloorMeters.X, pf.Y - box.CenterFloorMeters.Y, 0);
                if (MathF.Abs(Vector3.Dot(rel, ax)) > hl || MathF.Abs(Vector3.Dot(rel, ay)) > hw) continue;
                pts.Add(pf * 1000f);
                if (cols is not null)
                {
                    int p = (y * f.ColorStride) + (x * 3);
                    if (bgr) { cols.Add(f.ColorData[p + 2]); cols.Add(f.ColorData[p + 1]); cols.Add(f.ColorData[p]); }
                    else { cols.Add(f.ColorData[p]); cols.Add(f.ColorData[p + 1]); cols.Add(f.ColorData[p + 2]); }
                }
            }
        }
        return new LoggedPointCloud(pts.ToArray(), cols?.ToArray());
    }
}

/// <summary>Applies a reference-box correction to the logged record of one method.</summary>
public static class MeasurementLogCorrection
{
    public static MeasurementLogDraft Apply(MeasurementLogDraft draft, LoggedMethod method, ReferenceCorrection? correction)
    {
        if (correction is null) return draft;
        foreach (var rec in draft.Entry.Methods.Where(m => m.Method == method))
        {
            bool lengthIsLonger = rec.LengthMm >= rec.WidthMm;
            double sl = lengthIsLonger ? correction.ScaleLength : correction.ScaleWidth;
            double sw = lengthIsLonger ? correction.ScaleWidth : correction.ScaleLength;
            double sh = correction.ScaleHeight, sv = sl * sw * sh;
            string raw = $"Uncorrected {rec.LengthMm:F1} × {rec.WidthMm:F1} × {rec.HeightMm:F1} mm; reference-box correction " +
                         $"×{sl:F4} / ×{sw:F4} / ×{sh:F4} (box {correction.ReferenceLengthMm:F0} × {correction.ReferenceWidthMm:F0} × {correction.ReferenceHeightMm:F0} mm, {correction.CreatedUtc:yyyy-MM-dd HH:mm} UTC).";
            rec.LengthMm *= sl;
            rec.WidthMm *= sw;
            rec.HeightMm *= sh;
            rec.BoxVolumeLitres *= sv;
            rec.EnvelopeVolumeLitres *= sv;
            rec.OccupiedVolumeLitres *= sv;
            rec.FootprintAreaM2 *= sl * sw;
            rec.MainBodyLengthMm *= sl;
            rec.MainBodyWidthMm *= sw;
            rec.MainBodyHeightMm *= sh;
            rec.MainBodyBaseHeightMm *= sh;
            rec.MainBodyVolumeLitres *= sv;
            rec.Notes = string.IsNullOrEmpty(rec.Notes) ? raw : $"{rec.Notes} {raw}";
        }
        return draft;
    }
}
