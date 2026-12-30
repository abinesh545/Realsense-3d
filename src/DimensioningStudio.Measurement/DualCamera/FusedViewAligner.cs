using System.Numerics;

namespace DimensioningStudio.Measurement.DualCamera;

/// <summary>
/// Measure-time correction of small calibration drift (a camera bumped, a stand settling):
/// <list type="number">
/// <item><b>Floor re-levelling</b> (every camera): the floor plane is fitted in that camera's own depth near world Z 0
/// and the camera pose is tilted / shifted so the floor lies exactly on Z = 0 again.</item>
/// <item><b>Planar registration</b> (every secondary camera onto the primary): yaw and X/Y shift found by point-to-plane
/// ICP on vertical surfaces both cameras see (object sides). Flat tops and the floor carry no X/Y information and are
/// ignored, so they cannot pull the solution.</item>
/// </list>
/// Corrections are bounded; anything larger is refused with a warning to recalibrate.
/// </summary>
public static class FusedViewAligner
{
    public const double MaxFloorShiftMeters = 0.04;
    public const double MaxFloorTiltDeg = 3.0;
    /// <summary>Wider second pass: a strongly supported floor plane may be corrected up to this far (camera bumped).</summary>
    public const double WideFloorShiftMeters = 0.12;
    public const double WideFloorTiltDeg = 10.0;
    public const int WideFloorMinInliers = 4000;
    public const double MaxRegistrationShiftMeters = 0.08;
    public const double MaxRegistrationYawDeg = 5.0;

    public sealed record AlignmentReport(
        IReadOnlyList<FusedDepthView> Views,
        IReadOnlyList<string> Notes,
        IReadOnlyList<string> Warnings,
        double[] FloorShiftMm,
        double[] FloorTiltDeg,
        double[] RegistrationShiftMm,
        double[] RegistrationYawDeg);

    public static AlignmentReport Align(IReadOnlyList<FusedDepthView> input, bool levelFloor, bool register)
    {
        var views = input.ToList();
        var notes = new List<string>();
        var warnings = new List<string>();
        var floorShift = new double[views.Count];
        var floorTilt = new double[views.Count];
        var regShift = new double[views.Count];
        var regYaw = new double[views.Count];

        if (levelFloor)
        {
            for (int i = 0; i < views.Count; i++)
            {
                var (corrected, shift, tilt, msg) = LevelFloor(views[i]);
                floorShift[i] = shift * 1000.0;
                floorTilt[i] = tilt;
                if (corrected is not null)
                {
                    views[i] = corrected;
                    if (Math.Abs(shift) >= 0.003 || tilt >= 0.3)
                        notes.Add($"{views[i].Label}: floor re-levelled ({shift * 1000:+0.0;-0.0} mm, {tilt:F1}° tilt)");
                    if (Math.Abs(shift) >= 0.008 || tilt >= 1.0)
                        warnings.Add($"{views[i].Label} has drifted {Math.Abs(shift) * 1000:F0} mm / {tilt:F1}° from its calibration (corrected automatically). Re-run Master Calibration when convenient.");
                }
                else if (msg is not null)
                {
                    warnings.Add($"{views[i].Label}: {msg}");
                }
            }
        }

        if (register && views.Count >= 2)
        {
            var pivot3 = FusedMeasurementEngine.SharedViewCenter(views);
            var pivot = new Vector3(pivot3.X, pivot3.Y, 0);
            for (int i = 1; i < views.Count; i++)
            {
                var (corrected, shift, yawDeg, pairs, msg) = RegisterPlanar(views[0], views[i], pivot);
                if (corrected is not null)
                {
                    views[i] = corrected;
                    regShift[i] = shift * 1000.0;
                    regYaw[i] = yawDeg;
                    if (shift >= 0.002 || Math.Abs(yawDeg) >= 0.2)
                        notes.Add($"{views[i].Label}: registered to {views[0].Label} ({shift * 1000:F0} mm, {yawDeg:+0.0;-0.0}° yaw, {pairs} wall pairs)");
                    if (shift >= 0.015 || Math.Abs(yawDeg) >= 1.5)
                        warnings.Add($"{views[i].Label} was offset {shift * 1000:F0} mm / {yawDeg:F1}° from {views[0].Label} (corrected automatically from the object's sides). Re-run Master Calibration when convenient.");
                }
                else if (msg is not null)
                {
                    notes.Add($"{views[i].Label}: {msg}");
                }
            }
        }

        return new AlignmentReport(views, notes, warnings, floorShift, floorTilt, regShift, regYaw);
    }

    // ------------------------------------------------------------------ floor

    private static (FusedDepthView? View, double ShiftMeters, double TiltDeg, string? Message) LevelFloor(FusedDepthView view)
    {
        var intr = view.Intrinsics;
        var all = new List<Vector3>();
        int stride = Math.Max(2, (int)Math.Sqrt(view.Width * view.Height / 40_000.0));
        for (int y = 0; y < view.Height; y += stride)
        {
            for (int x = 0; x < view.Width; x += stride)
            {
                float dep = view.DepthAt(x, y);
                if (dep <= 0) continue;
                var pw = Vector3.Transform(new Vector3((x - intr.Ppx) / intr.Fx * dep, (y - intr.Ppy) / intr.Fy * dep, dep), view.CameraToWorld);
                all.Add(pw);
            }
        }

        // Pass 1: small drift, tight search around Z = 0.
        var fit = FitFloor(all, MaxFloorShiftMeters + 0.01, MaxFloorTiltDeg * 1.5, 1000);
        bool ok = fit is { } f1 && Math.Abs(f1.D) <= MaxFloorShiftMeters && f1.Tilt <= MaxFloorTiltDeg;
        if (!ok)
        {
            // Pass 2: a bumped camera. Accept only a floor plane with strong support (it dominates the view).
            var wide = FitFloor(all, WideFloorShiftMeters + 0.08, WideFloorTiltDeg * 1.3, WideFloorMinInliers);
            if (wide is { } w && Math.Abs(w.D) <= WideFloorShiftMeters && w.Tilt <= WideFloorTiltDeg)
            {
                fit = wide;
                ok = true;
            }
        }
        if (fit is null) return (null, 0, 0, null);
        var (n, d, tilt, pivot) = fit.Value;
        if (!ok)
            return (null, d, tilt, $"floor is {d * 1000:F0} mm / {tilt:F1}° off its calibration — too far to correct automatically; re-run Master Calibration.");

        // Rotate the fitted normal onto +Z about the middle of the seen floor (keeps X / Y where the camera looks),
        // then drop the plane onto Z = 0.
        var correction = Matrix4x4.CreateTranslation(-pivot);
        var axis = Vector3.Cross(n, Vector3.UnitZ);
        if (axis.LengthSquared() > 1e-12f)
            correction *= Matrix4x4.CreateFromAxisAngle(Vector3.Normalize(axis), (float)(tilt * Math.PI / 180.0));
        correction *= Matrix4x4.CreateTranslation(pivot.X, pivot.Y, 0);

        // Report the height change at the middle of what the camera sees (the shift felt by the object).
        return (Rebuild(view, view.CameraToWorld * correction), -pivot.Z, tilt, null);
    }

    /// <summary>Floor plane fit in world points (public for diagnostics).</summary>
    public static (Vector3 N, double D, double Tilt, Vector3 Pivot)? FitFloor(List<Vector3> all, double band, double maxTiltDeg, int minInliers)
    {
        var near = all.Where(p => MathF.Abs(p.Z) < (float)band).ToList();
        if (near.Count < Math.Max(1500, minInliers)) return null;
        var (n0, d0) = LuggageGeometry.RansacPlane(near, 0.006, 400, Math.Cos(maxTiltDeg * Math.PI / 180.0), 7);
        if (n0 == Vector3.Zero) return null;
        var inliers = near.Where(p => Math.Abs(Vector3.Dot(n0, p) - d0) < 0.006).ToList();
        if (inliers.Count < minInliers) return null;
        var (n, d) = LuggageGeometry.FitPlaneLeastSquares(inliers);
        // Second refinement on the refined plane (wider tilts bias the first inlier set).
        inliers = near.Where(p => Math.Abs(Vector3.Dot(n, p) - d) < 0.006).ToList();
        if (inliers.Count >= minInliers) (n, d) = LuggageGeometry.FitPlaneLeastSquares(inliers);
        if (n.Z < 0) { n = -n; d = -d; }
        double tilt = Math.Acos(Math.Clamp(n.Z, -1f, 1f)) * 180.0 / Math.PI;
        var c = Vector3.Zero;
        foreach (var p in inliers) c += p;
        c /= inliers.Count;
        c -= n * (float)(Vector3.Dot(n, c) - d); // exactly on the plane
        return (n, d, tilt, c);
    }

    // ------------------------------------------------------------------ planar ICP (walls seen by both cameras)

    private static (FusedDepthView? View, double ShiftMeters, double YawDeg, int Pairs, string? Message) RegisterPlanar(
        FusedDepthView target, FusedDepthView source, Vector3 pivot)
    {
        var intr = source.Intrinsics;
        int stride = Math.Max(2, (int)Math.Sqrt(source.Width * source.Height / 60_000.0));
        var src = new List<Vector3>();
        for (int y = 0; y < source.Height; y += stride)
        {
            for (int x = 0; x < source.Width; x += stride)
            {
                float d = source.DepthAt(x, y);
                if (d <= 0) continue;
                var pw = Vector3.Transform(new Vector3((x - intr.Ppx) / intr.Fx * d, (y - intr.Ppy) / intr.Fy * d, d), source.CameraToWorld);
                if (pw.Z > 0.03f && pw.Z < 2.0f) src.Add(pw);
            }
        }
        if (src.Count < 300) return (null, 0, 0, 0, "too little above-floor surface for camera-to-camera registration");

        double theta = 0, tx = 0, ty = 0;
        int usedPairs = 0;
        double startMedian = double.NaN, endMedian = double.NaN;
        double[] thresholds = [0.05, 0.04, 0.03, 0.025, 0.02, 0.015, 0.015, 0.012, 0.012, 0.01];

        for (int iter = 0; iter < thresholds.Length; iter++)
        {
            double thr = thresholds[iter];
            float c = (float)Math.Cos(theta), s = (float)Math.Sin(theta);
            double a00 = 0, a01 = 0, a02 = 0, a11 = 0, a12 = 0, a22 = 0, b0 = 0, b1 = 0, b2 = 0;
            var res = new List<double>();
            int pairs = 0;

            foreach (var p0 in src)
            {
                var rel = p0 - pivot;
                var p = new Vector3((c * rel.X) - (s * rel.Y) + pivot.X + (float)tx, (s * rel.X) + (c * rel.Y) + pivot.Y + (float)ty, p0.Z);
                if (!TargetPointAndNormal(target, p, out var q, out var nrm)) continue;
                double nxy = Math.Sqrt((nrm.X * nrm.X) + (nrm.Y * nrm.Y));
                if (nxy < 0.5 || q.Z < 0.03f) continue; // only walls constrain X / Y / yaw
                double r = Vector3.Dot(nrm, p - q);
                if (Math.Abs(r) > thr || Vector3.Distance(p, q) > thr * 3) continue;

                double jx = nrm.X, jy = nrm.Y;
                double jt = (nrm.X * -(p.Y - pivot.Y)) + (nrm.Y * (p.X - pivot.X));
                a00 += jt * jt; a01 += jt * jx; a02 += jt * jy;
                a11 += jx * jx; a12 += jx * jy; a22 += jy * jy;
                b0 -= jt * r; b1 -= jx * r; b2 -= jy * r;
                res.Add(Math.Abs(r));
                pairs++;
            }

            if (pairs < 200)
            {
                // Typical when the cameras face opposite sides of the object: nothing to register on, keep calibration.
                if (iter == 0) return (null, 0, 0, pairs, null);
                break;
            }
            res.Sort();
            double med = res[res.Count / 2];
            if (iter == 0) startMedian = med;
            endMedian = med;
            usedPairs = pairs;

            // Tikhonov damping keeps an unconstrained direction (only one wall orientation visible) at zero.
            double lam = 1e-3 * pairs;
            if (!Solve3(a00 + (lam * 0.25), a01, a02, a11 + lam, a12, a22 + lam, b0, b1, b2, out double dt, out double dx, out double dy))
                break;
            theta += dt;
            tx += dx;
            ty += dy;
            if (Math.Abs(dt) < 1e-5 && Math.Abs(dx) < 1e-4 && Math.Abs(dy) < 1e-4 && iter >= 5) break;
        }

        double shift = Math.Sqrt((tx * tx) + (ty * ty));
        double yawDeg = theta * 180.0 / Math.PI;
        if (shift > MaxRegistrationShiftMeters || Math.Abs(yawDeg) > MaxRegistrationYawDeg)
            return (null, shift, yawDeg, usedPairs, $"registration wanted {shift * 1000:F0} mm / {yawDeg:F1}° — too large, not applied; re-run Master Calibration.");
        if (!(endMedian <= startMedian + 1e-4))
            return (null, shift, yawDeg, usedPairs, "registration did not improve agreement; calibration kept as is");

        var correction = Matrix4x4.CreateTranslation(-pivot)
                         * Matrix4x4.CreateRotationZ((float)theta)
                         * Matrix4x4.CreateTranslation(pivot + new Vector3((float)tx, (float)ty, 0));
        return (Rebuild(source, source.CameraToWorld * correction), shift, yawDeg, usedPairs, null);
    }

    /// <summary>Projective association: the target camera's surface point at the pixel the query projects to, with its normal.</summary>
    private static bool TargetPointAndNormal(FusedDepthView t, Vector3 world, out Vector3 q, out Vector3 normal)
    {
        q = normal = Vector3.Zero;
        if (!t.Project(world, out float u, out float v, out _)) return false;
        int x = (int)(u + 0.5f), y = (int)(v + 0.5f);
        if (x < 2 || y < 2 || x >= t.Width - 2 || y >= t.Height - 2) return false;
        if (!Point(t, x, y, out q) || !Point(t, x + 2, y, out var qx) || !Point(t, x, y + 2, out var qy)) return false;
        if (!Point(t, x - 2, y, out var qx2) || !Point(t, x, y - 2, out var qy2)) return false;
        var n = Vector3.Cross(qx - qx2, qy - qy2);
        float len = n.Length();
        if (len < 1e-9f) return false;
        // Reject normals across depth discontinuities.
        if (Vector3.Distance(qx, qx2) > 0.03f || Vector3.Distance(qy, qy2) > 0.03f) return false;
        normal = n / len;
        return true;
    }

    private static bool Point(FusedDepthView t, int x, int y, out Vector3 p)
    {
        float d = t.DepthAt(x, y);
        if (d <= 0) { p = default; return false; }
        var intr = t.Intrinsics;
        p = Vector3.Transform(new Vector3((x - intr.Ppx) / intr.Fx * d, (y - intr.Ppy) / intr.Fy * d, d), t.CameraToWorld);
        return true;
    }

    private static bool Solve3(double a00, double a01, double a02, double a11, double a12, double a22,
                               double b0, double b1, double b2, out double x0, out double x1, out double x2)
    {
        double det = (a00 * ((a11 * a22) - (a12 * a12))) - (a01 * ((a01 * a22) - (a12 * a02))) + (a02 * ((a01 * a12) - (a11 * a02)));
        x0 = x1 = x2 = 0;
        if (Math.Abs(det) < 1e-18) return false;
        double i00 = ((a11 * a22) - (a12 * a12)) / det;
        double i01 = ((a02 * a12) - (a01 * a22)) / det;
        double i02 = ((a01 * a12) - (a02 * a11)) / det;
        double i11 = ((a00 * a22) - (a02 * a02)) / det;
        double i12 = ((a02 * a01) - (a00 * a12)) / det;
        double i22 = ((a00 * a11) - (a01 * a01)) / det;
        x0 = (i00 * b0) + (i01 * b1) + (i02 * b2);
        x1 = (i01 * b0) + (i11 * b1) + (i12 * b2);
        x2 = (i02 * b0) + (i12 * b1) + (i22 * b2);
        return true;
    }

    private static FusedDepthView Rebuild(FusedDepthView v, Matrix4x4 camToWorld) =>
        new(v.SerialNumber, v.Label, v.Intrinsics, v.DepthMeters, camToWorld, v.WorldPose, v.ReferenceFrame, v.FramesUsed, v.UnstablePixels) { BackgroundMask = v.BackgroundMask };
}
