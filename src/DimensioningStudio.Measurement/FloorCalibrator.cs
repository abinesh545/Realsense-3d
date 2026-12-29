using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Estimates the dominant floor plane using RANSAC followed by 3D covariance-PCA refinement
/// (exact Jacobi eigensolver on inliers). Constructs a rigid 4x4 camera-to-floor transform
/// placing the floor on Z=0 with +Z pointing upward toward the camera.
/// </summary>
public sealed class FloorCalibrator : IFloorCalibrator
{
    public FloorPlaneParameters EstimateFloorPlane(PointCloudData cloud, RansacPlaneOptions? options = null)
    {
        var opts = options ?? new RansacPlaneOptions();
        var pts = cloud.Points;

        if (pts.Length < opts.MinPointsRequired)
        {
            throw new InvalidOperationException(
                $"Insufficient points for floor plane detection ({pts.Length} available, {opts.MinPointsRequired} required).");
        }

        var rng = opts.RandomSeed.HasValue ? new Random(opts.RandomSeed.Value) : new Random();
        double thresh = Math.Max(0.001, opts.DistanceThresholdMeters);

        // Subsample for ultra-fast RANSAC hypothesis scoring when cloud is very dense.
        int evalStep = Math.Max(1, pts.Length / 4000);

        int bestInliers = 0;
        Vector3 bestNormal = Vector3.UnitZ;
        double bestD = 0;

        for (int iter = 0; iter < opts.MaxIterations; iter++)
        {
            int i1 = rng.Next(pts.Length);
            int i2 = rng.Next(pts.Length);
            int i3 = rng.Next(pts.Length);
            if (i1 == i2 || i2 == i3 || i1 == i3) continue;

            Vector3 v1 = pts[i2] - pts[i1];
            Vector3 v2 = pts[i3] - pts[i1];
            Vector3 n = Vector3.Cross(v1, v2);
            float nLen = n.Length();
            if (nLen < 1e-6f) continue;

            n /= nLen;
            double d = -Vector3.Dot(n, pts[i1]);

            int inliers = 0;
            for (int k = 0; k < pts.Length; k += evalStep)
            {
                double dist = Math.Abs((n.X * pts[k].X) + (n.Y * pts[k].Y) + (n.Z * pts[k].Z) + d);
                if (dist <= thresh) inliers++;
            }

            if (inliers > bestInliers)
            {
                bestInliers = inliers;
                bestNormal = n;
                bestD = d;
            }
        }

        if (bestInliers < 3)
        {
            throw new InvalidOperationException("Failed to detect a valid planar surface in the point cloud.");
        }

        // Collect all inliers against the full cloud.
        var inlierPoints = new List<Vector3>(pts.Length / 2);
        for (int i = 0; i < pts.Length; i++)
        {
            double dist = Math.Abs((bestNormal.X * pts[i].X) + (bestNormal.Y * pts[i].Y) + (bestNormal.Z * pts[i].Z) + bestD);
            if (dist <= thresh)
            {
                inlierPoints.Add(pts[i]);
            }
        }

        // Refine plane normal & offset via PCA smallest eigenvector on all inliers.
        var (refinedNormal, refinedCentroid) = FitPlaneLeastSquares(inlierPoints);
        double refinedD = -Vector3.Dot(refinedNormal, refinedCentroid);

        // Orient normal toward the camera optical origin (0,0,0): signed distance of origin = D > 0.
        if (refinedD < 0)
        {
            refinedNormal = -refinedNormal;
            refinedD = -refinedD;
        }

        // Recompute final inlier ratio & RMS residual error against the refined plane.
        int finalInliers = 0;
        double sumSq = 0;
        for (int i = 0; i < pts.Length; i++)
        {
            double sd = (refinedNormal.X * pts[i].X) + (refinedNormal.Y * pts[i].Y) + (refinedNormal.Z * pts[i].Z) + refinedD;
            double ad = Math.Abs(sd);
            if (ad <= thresh)
            {
                finalInliers++;
                sumSq += sd * sd;
            }
        }

        double ratio = (double)finalInliers / pts.Length;
        double rms = finalInliers > 0 ? Math.Sqrt(sumSq / finalInliers) : 0;

        if (ratio < opts.MinInlierRatio)
        {
            throw new InvalidOperationException(
                $"Dominant plane covers only {ratio * 100:F1}% of points (minimum {opts.MinInlierRatio * 100:F0}%). Ensure the floor is clear and well-lit.");
        }

        return new FloorPlaneParameters(
            A: refinedNormal.X,
            B: refinedNormal.Y,
            C: refinedNormal.Z,
            D: refinedD,
            InlierRatio: Math.Round(ratio, 4),
            RmsErrorMeters: Math.Round(rms, 6),
            InlierCount: finalInliers,
            TotalPoints: pts.Length);
    }

    /// <summary>
    /// Builds a right-handed rigid 4x4 transformation mapping camera-space points
    /// into a floor-aligned coordinate system where Z=0 is the floor and +Z points upward.
    /// Row-vector System.Numerics convention: p_floor = Vector3.Transform(p_cam, matrix).
    /// </summary>
    public Matrix4x4 BuildCameraToFloorTransform(FloorPlaneParameters plane)
    {
        Vector3 n = Vector3.Normalize(plane.Normal);

        // Guarantee normal points toward camera origin so objects above floor have +Z.
        double d = plane.D;
        if (d < 0)
        {
            n = -n;
            d = -d;
        }

        // Floor origin = orthogonal projection of camera origin (0,0,0) onto the plane.
        Vector3 originOnFloor = n * (float)(-d);

        // Construct stable horizontal basis vectors (X_floor, Y_floor) lying on the floor plane.
        Vector3 refAxis = MathF.Abs(Vector3.Dot(n, Vector3.UnitX)) < 0.9f ? Vector3.UnitX : Vector3.UnitY;
        Vector3 xAxis = Vector3.Normalize(Vector3.Cross(refAxis, n));
        Vector3 yAxis = Vector3.Normalize(Vector3.Cross(n, xAxis));
        Vector3 zAxis = n;

        // Rigid rotation rows = target basis expressed in camera space; row-vector layout puts basis in columns.
        float tx = -Vector3.Dot(originOnFloor, xAxis);
        float ty = -Vector3.Dot(originOnFloor, yAxis);
        float tz = -Vector3.Dot(originOnFloor, zAxis);

        return new Matrix4x4(
            xAxis.X, yAxis.X, zAxis.X, 0f,
            xAxis.Y, yAxis.Y, zAxis.Y, 0f,
            xAxis.Z, yAxis.Z, zAxis.Z, 0f,
            tx,      ty,      tz,      1f);
    }

    public Vector3 TransformToFloor(Vector3 cameraPoint, Matrix4x4 cameraToFloor) =>
        Vector3.Transform(cameraPoint, cameraToFloor);

    public static double[] MatrixToArray(Matrix4x4 m) =>
    [
        m.M11, m.M12, m.M13, m.M14,
        m.M21, m.M22, m.M23, m.M24,
        m.M31, m.M32, m.M33, m.M34,
        m.M41, m.M42, m.M43, m.M44
    ];

    public static Matrix4x4 ArrayToMatrix(double[] a)
    {
        if (a.Length != 16) return Matrix4x4.Identity;
        return new Matrix4x4(
            (float)a[0],  (float)a[1],  (float)a[2],  (float)a[3],
            (float)a[4],  (float)a[5],  (float)a[6],  (float)a[7],
            (float)a[8],  (float)a[9],  (float)a[10], (float)a[11],
            (float)a[12], (float)a[13], (float)a[14], (float)a[15]);
    }

    private static (Vector3 Normal, Vector3 Centroid) FitPlaneLeastSquares(List<Vector3> pts)
    {
        int n = pts.Count;
        double cx = 0, cy = 0, cz = 0;
        for (int i = 0; i < n; i++)
        {
            cx += pts[i].X;
            cy += pts[i].Y;
            cz += pts[i].Z;
        }
        cx /= n; cy /= n; cz /= n;

        double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
        for (int i = 0; i < n; i++)
        {
            double dx = pts[i].X - cx;
            double dy = pts[i].Y - cy;
            double dz = pts[i].Z - cz;
            xx += dx * dx; xy += dx * dy; xz += dx * dz;
            yy += dy * dy; yz += dy * dz; zz += dz * dz;
        }

        double[,] cov =
        {
            { xx / n, xy / n, xz / n },
            { xy / n, yy / n, yz / n },
            { xz / n, yz / n, zz / n }
        };

        var (eigenValues, eigenVectors) = SymmetricJacobi3x3(cov);

        int minIdx = 0;
        if (eigenValues[1] < eigenValues[minIdx]) minIdx = 1;
        if (eigenValues[2] < eigenValues[minIdx]) minIdx = 2;

        var normal = Vector3.Normalize(new Vector3(
            (float)eigenVectors[0, minIdx],
            (float)eigenVectors[1, minIdx],
            (float)eigenVectors[2, minIdx]));

        return (normal, new Vector3((float)cx, (float)cy, (float)cz));
    }

    /// <summary>
    /// Exact Jacobi eigendecomposition for a 3x3 real symmetric covariance matrix.
    /// </summary>
    private static (double[] Values, double[,] Vectors) SymmetricJacobi3x3(double[,] a)
    {
        double[,] v =
        {
            { 1, 0, 0 },
            { 0, 1, 0 },
            { 0, 0, 1 }
        };

        double[,] m = (double[,])a.Clone();

        for (int sweep = 0; sweep < 32; sweep++)
        {
            // Find largest off-diagonal element.
            int p = 0, q = 1;
            double maxOff = Math.Abs(m[0, 1]);
            if (Math.Abs(m[0, 2]) > maxOff) { p = 0; q = 2; maxOff = Math.Abs(m[0, 2]); }
            if (Math.Abs(m[1, 2]) > maxOff) { p = 1; q = 2; maxOff = Math.Abs(m[1, 2]); }

            if (maxOff < 1e-12) break;

            double diff = m[q, q] - m[p, p];
            double t;
            if (Math.Abs(m[p, q]) < Math.Abs(diff) * 1e-36)
            {
                t = m[p, q] / diff;
            }
            else
            {
                double phi = diff / (2.0 * m[p, q]);
                t = 1.0 / (Math.Abs(phi) + Math.Sqrt((phi * phi) + 1.0));
                if (phi < 0) t = -t;
            }

            double c = 1.0 / Math.Sqrt(1.0 + (t * t));
            double s = t * c;
            double tau = s / (1.0 + c);
            double h = t * m[p, q];

            m[p, p] -= h;
            m[q, q] += h;
            m[p, q] = 0;
            m[q, p] = 0;

            for (int r = 0; r < 3; r++)
            {
                if (r == p || r == q) continue;
                double mrp = m[r, p];
                double mrq = m[r, q];
                m[r, p] = mrp - s * (mrq + tau * mrp);
                m[p, r] = m[r, p];
                m[r, q] = mrq + s * (mrp - tau * mrq);
                m[q, r] = m[r, q];
            }

            for (int r = 0; r < 3; r++)
            {
                double vrp = v[r, p];
                double vrq = v[r, q];
                v[r, p] = vrp - s * (vrq + tau * vrp);
                v[r, q] = vrq + s * (vrp - tau * vrq);
            }
        }

        return ([m[0, 0], m[1, 1], m[2, 2]], v);
    }
}
