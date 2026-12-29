using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Separate validation operation comparing a known reference object's physical L/W/H
/// against its floor-aligned oriented bounding box.
/// Strictly diagnostic — never applies global depth scaling to fudge errors.
/// </summary>
public sealed class ReferenceObjectValidator
{
    public ReferenceValidationResult Validate(
        PointCloudData cloud,
        Matrix4x4 cameraToFloor,
        ReferenceObjectDimensions actualMm,
        double minHeightAboveFloorMeters = 0.012,
        double maxAllowedErrorPercent = 5.0)
    {
        var objectPoints = new List<Vector3>();
        for (int i = 0; i < cloud.Points.Length; i++)
        {
            var pf = Vector3.Transform(cloud.Points[i], cameraToFloor);
            if (pf.Z >= minHeightAboveFloorMeters && pf.Z <= 1.5f)
            {
                objectPoints.Add(pf);
            }
        }

        if (objectPoints.Count < 30)
        {
            return new ReferenceValidationResult(
                TimestampUtc: DateTimeOffset.UtcNow,
                ActualMm: actualMm,
                MeasuredLengthMm: 0,
                MeasuredWidthMm: 0,
                MeasuredHeightMm: 0,
                LengthErrorMm: -actualMm.LengthMm,
                WidthErrorMm: -actualMm.WidthMm,
                HeightErrorMm: -actualMm.HeightMm,
                LengthErrorPercent: 100,
                WidthErrorPercent: 100,
                HeightErrorPercent: 100,
                ObjectPointCount: objectPoints.Count,
                Passed: false,
                Summary: $"Insufficient points above floor ({objectPoints.Count} found). Place the reference object inside the camera FOV.");
        }

        // 2D PCA in floor XY plane for rotation-invariant L x W.
        double mx = 0, my = 0;
        for (int i = 0; i < objectPoints.Count; i++)
        {
            mx += objectPoints[i].X;
            my += objectPoints[i].Y;
        }
        mx /= objectPoints.Count;
        my /= objectPoints.Count;

        double cxx = 0, cxy = 0, cyy = 0;
        var heights = new double[objectPoints.Count];
        for (int i = 0; i < objectPoints.Count; i++)
        {
            double dx = objectPoints[i].X - mx;
            double dy = objectPoints[i].Y - my;
            cxx += dx * dx;
            cxy += dx * dy;
            cyy += dy * dy;
            heights[i] = objectPoints[i].Z;
        }

        // Principal angle of 2x2 symmetric covariance matrix.
        double theta = 0.5 * Math.Atan2(2.0 * cxy, cxx - cyy);
        double cosT = Math.Cos(theta);
        double sinT = Math.Sin(theta);

        double minU = double.MaxValue, maxU = double.MinValue;
        double minV = double.MaxValue, maxV = double.MinValue;
        for (int i = 0; i < objectPoints.Count; i++)
        {
            double dx = objectPoints[i].X - mx;
            double dy = objectPoints[i].Y - my;
            double u = (dx * cosT) + (dy * sinT);
            double v = (-dx * sinT) + (dy * cosT);
            if (u < minU) minU = u;
            if (u > maxU) maxU = u;
            if (v < minV) minV = v;
            if (v > maxV) maxV = v;
        }

        Array.Sort(heights);
        // Robust height (99th percentile avoids single-pixel spikes).
        double heightM = heights[Math.Min(heights.Length - 1, (int)(heights.Length * 0.99))];

        double ext1Mm = (maxU - minU) * 1000.0;
        double ext2Mm = (maxV - minV) * 1000.0;
        double measL = Math.Max(ext1Mm, ext2Mm);
        double measW = Math.Min(ext1Mm, ext2Mm);
        double measH = heightM * 1000.0;

        double actL = Math.Max(actualMm.LengthMm, actualMm.WidthMm);
        double actW = Math.Min(actualMm.LengthMm, actualMm.WidthMm);
        double actH = actualMm.HeightMm;

        double errL = measL - actL;
        double errW = measW - actW;
        double errH = measH - actH;

        double pctL = actL > 0 ? Math.Abs(errL) / actL * 100.0 : 0;
        double pctW = actW > 0 ? Math.Abs(errW) / actW * 100.0 : 0;
        double pctH = actH > 0 ? Math.Abs(errH) / actH * 100.0 : 0;

        bool passed = pctL <= maxAllowedErrorPercent &&
                      pctW <= maxAllowedErrorPercent &&
                      pctH <= maxAllowedErrorPercent;

        string summary = passed
            ? $"PASSED (max error {Math.Max(pctL, Math.Max(pctW, pctH)):F2}% ≤ {maxAllowedErrorPercent:F1}% threshold)."
            : $"OUT OF TOLERANCE (L:{pctL:F1}%, W:{pctW:F1}%, H:{pctH:F1}% vs {maxAllowedErrorPercent:F1}% threshold). Check lighting, distance, or occlusion.";

        return new ReferenceValidationResult(
            TimestampUtc: DateTimeOffset.UtcNow,
            ActualMm: new ReferenceObjectDimensions(actL, actW, actH, actualMm.Description),
            MeasuredLengthMm: Math.Round(measL, 1),
            MeasuredWidthMm: Math.Round(measW, 1),
            MeasuredHeightMm: Math.Round(measH, 1),
            LengthErrorMm: Math.Round(errL, 1),
            WidthErrorMm: Math.Round(errW, 1),
            HeightErrorMm: Math.Round(errH, 1),
            LengthErrorPercent: Math.Round(pctL, 2),
            WidthErrorPercent: Math.Round(pctW, 2),
            HeightErrorPercent: Math.Round(pctH, 2),
            ObjectPointCount: objectPoints.Count,
            Passed: passed,
            Summary: summary);
    }
}
