using System.Numerics;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Computes a floor-aligned 3D Oriented Bounding Box using 2D PCA in the horizontal XY plane
/// and robust height relative to the floor (Z=0).
/// Transforms all 8 corners back into camera space for direct 3D viewer rendering.
/// </summary>
public static class OrientedBoundingBoxCalculator
{
    public static OrientedBoundingBox3D Compute(
        Vector3[] floorPoints,
        Matrix4x4 cameraToFloor,
        double heightPercentile = 0.99)
    {
        if (floorPoints.Length == 0)
            throw new ArgumentException("Cannot compute oriented bounding box from an empty point array.", nameof(floorPoints));

        // 1. Compute XY centroid.
        double mx = 0, my = 0;
        for (int i = 0; i < floorPoints.Length; i++)
        {
            mx += floorPoints[i].X;
            my += floorPoints[i].Y;
        }
        mx /= floorPoints.Length;
        my /= floorPoints.Length;

        // 2. Compute 2x2 horizontal covariance matrix and collect heights.
        double cxx = 0, cxy = 0, cyy = 0;
        var heights = new double[floorPoints.Length];
        for (int i = 0; i < floorPoints.Length; i++)
        {
            double dx = floorPoints[i].X - mx;
            double dy = floorPoints[i].Y - my;
            cxx += dx * dx;
            cxy += dx * dy;
            cyy += dy * dy;
            heights[i] = floorPoints[i].Z;
        }

        // Principal orientation angle.
        double theta = 0.5 * Math.Atan2(2.0 * cxy, cxx - cyy);
        double cosT = Math.Cos(theta);
        double sinT = Math.Sin(theta);

        var axisU = new Vector3((float)cosT, (float)sinT, 0f);
        var axisV = new Vector3((float)-sinT, (float)cosT, 0f);

        // 3. Project onto principal axes to extract exact horizontal extents.
        double minU = double.MaxValue, maxU = double.MinValue;
        double minV = double.MaxValue, maxV = double.MinValue;
        for (int i = 0; i < floorPoints.Length; i++)
        {
            double dx = floorPoints[i].X - mx;
            double dy = floorPoints[i].Y - my;
            double u = (dx * cosT) + (dy * sinT);
            double v = (-dx * sinT) + (dy * cosT);
            if (u < minU) minU = u;
            if (u > maxU) maxU = u;
            if (v < minV) minV = v;
            if (v > maxV) maxV = v;
        }

        Array.Sort(heights);
        double pct = Math.Clamp(heightPercentile, 0.50, 1.0);
        int hIdx = Math.Clamp((int)(heights.Length * pct), 0, heights.Length - 1);
        double heightM = Math.Max(0.0, heights[hIdx]);

        double extU = Math.Max(0.0, maxU - minU);
        double extV = Math.Max(0.0, maxV - minV);

        // Ensure Length >= Width convention.
        Vector3 axisL, axisW;
        double lenM, widM;
        double minL, maxL, minW, maxW;
        double yaw;

        if (extU >= extV)
        {
            axisL = axisU;
            axisW = axisV;
            lenM = extU;
            widM = extV;
            minL = minU; maxL = maxU;
            minW = minV; maxW = maxV;
            yaw = theta;
        }
        else
        {
            axisL = axisV;
            axisW = -axisU;
            lenM = extV;
            widM = extU;
            minL = minV; maxL = maxV;
            minW = -maxU; maxW = -minU;
            yaw = theta + (Math.PI / 2.0);
        }

        double midL = 0.5 * (minL + maxL);
        double midW = 0.5 * (minW + maxW);

        var centerBase = new Vector3((float)mx, (float)my, 0f) + (axisL * (float)midL) + (axisW * (float)midW);
        var centerFloor = new Vector3(centerBase.X, centerBase.Y, (float)(heightM * 0.5));

        float halfL = (float)(lenM * 0.5);
        float halfW = (float)(widM * 0.5);
        var hVec = new Vector3(0, 0, (float)heightM);

        // 8 corners: 0..3 bottom (floor Z=0), 4..7 top (Z=heightM), ordered CCW around base.
        var c0 = centerBase - axisL * halfL - axisW * halfW;
        var c1 = centerBase + axisL * halfL - axisW * halfW;
        var c2 = centerBase + axisL * halfL + axisW * halfW;
        var c3 = centerBase - axisL * halfL + axisW * halfW;

        Vector3[] cornersFloor =
        [
            c0, c1, c2, c3,
            c0 + hVec, c1 + hVec, c2 + hVec, c3 + hVec
        ];

        Vector3[] cornersCamera = new Vector3[8];
        if (Matrix4x4.Invert(cameraToFloor, out var floorToCamera))
        {
            for (int i = 0; i < 8; i++)
            {
                cornersCamera[i] = Vector3.Transform(cornersFloor[i], floorToCamera);
            }
        }
        else
        {
            Array.Copy(cornersFloor, cornersCamera, 8);
        }

        return new OrientedBoundingBox3D(
            CenterFloorMeters: centerFloor,
            AxisLengthFloor: axisL,
            AxisWidthFloor: axisW,
            LengthMeters: lenM,
            WidthMeters: widM,
            HeightMeters: heightM,
            YawRadians: yaw,
            CornersFloorMeters: cornersFloor,
            CornersCameraMeters: cornersCamera);
    }
}
