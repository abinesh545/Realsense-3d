using System.Numerics;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Extracts "main body" dimensions of an irregular object (suitcase, bag) from its floor-aligned points:
/// 1. The object is sliced horizontally. The densest slice (the dominant top surface of the shell/bag)
///    defines the main-body footprint after small-gap closing and largest-component isolation. Because
///    it is a horizontal cross-section, side handles and floor-level straps are not part of it.
/// 2. For every slice, the coverage of that footprint's columns and rows is measured. Slices belonging
///    to the main body (shell walls) span the footprint; wheels below and handles above only cover a
///    small fraction of it.
/// 3. Starting from the anchor slice, the band is extended up and down while coverage stays above the
///    threshold. That contiguous band is the main body.
/// 4. Robust percentiles of band points inside the footprint give L, W and H (and the base height).
/// </summary>
public static class MainBodyExtractor
{
    public static MainBodyDimensions? Extract(
        Vector3[] floorPoints,
        OrientedBoundingBox3D externalObb,
        IrregularMeasurementOptions? options = null)
    {
        var opts = options ?? new IrregularMeasurementOptions();
        if (floorPoints.Length < Math.Min(opts.MinObjectPoints, 12))
            return null;

        double slice = Math.Max(0.002, opts.MainBodySliceMeters);
        double cell = Math.Max(0.002, opts.MainBodyCellMeters);

        // Horizontal OBB axes (unit) and origin.
        double lenL = Math.Sqrt((externalObb.AxisLengthFloor.X * externalObb.AxisLengthFloor.X) + (externalObb.AxisLengthFloor.Y * externalObb.AxisLengthFloor.Y));
        double lenW = Math.Sqrt((externalObb.AxisWidthFloor.X * externalObb.AxisWidthFloor.X) + (externalObb.AxisWidthFloor.Y * externalObb.AxisWidthFloor.Y));
        if (lenL < 1e-6 || lenW < 1e-6) return null;

        float ax = (float)(externalObb.AxisLengthFloor.X / lenL);
        float ay = (float)(externalObb.AxisLengthFloor.Y / lenL);
        float bx = (float)(externalObb.AxisWidthFloor.X / lenW);
        float by = (float)(externalObb.AxisWidthFloor.Y / lenW);
        float ox = externalObb.CenterFloorMeters.X;
        float oy = externalObb.CenterFloorMeters.Y;

        int n = floorPoints.Length;
        var u = new float[n];
        var v = new float[n];
        float uMin = float.MaxValue, uMax = float.MinValue, vMin = float.MaxValue, vMax = float.MinValue, zMax = 0f;

        for (int i = 0; i < n; i++)
        {
            var p = floorPoints[i];
            float dx = p.X - ox;
            float dy = p.Y - oy;
            float ui = (dx * ax) + (dy * ay);
            float vi = (dx * bx) + (dy * by);
            u[i] = ui;
            v[i] = vi;
            if (ui < uMin) uMin = ui;
            if (ui > uMax) uMax = ui;
            if (vi < vMin) vMin = vi;
            if (vi > vMax) vMax = vi;
            if (p.Z > zMax) zMax = p.Z;
        }
        if (zMax <= 0f) return null;

        int cols = (int)Math.Floor((uMax - uMin) / cell) + 1;
        int rows = (int)Math.Floor((vMax - vMin) / cell) + 1;
        if (cols <= 0 || rows <= 0 || (long)cols * rows > 400_000) return null;

        var cellU = new int[n];
        var cellV = new int[n];
        for (int i = 0; i < n; i++)
        {
            cellU[i] = Math.Clamp((int)((u[i] - uMin) / cell), 0, cols - 1);
            cellV[i] = Math.Clamp((int)((v[i] - vMin) / cell), 0, rows - 1);
        }

        // ---------- 1. Slice buckets + occupied cell count per slice ----------
        int sliceCount = Math.Clamp((int)Math.Ceiling(zMax / slice), 1, 2000);
        var buckets = new List<int>[sliceCount];
        for (int s = 0; s < sliceCount; s++) buckets[s] = [];
        for (int i = 0; i < n; i++)
        {
            int s = Math.Clamp((int)(floorPoints[i].Z / slice), 0, sliceCount - 1);
            buckets[s].Add(i);
        }

        var cellStamp = new int[rows * cols];
        int stamp = 0;
        var cellCount = new int[sliceCount];
        int anchor = -1;
        int bestCells = 0;

        for (int s = 0; s < sliceCount; s++)
        {
            var bucket = buckets[s];
            if (bucket.Count == 0) continue;

            stamp++;
            int distinct = 0;
            foreach (int i in bucket)
            {
                int idx = (cellV[i] * cols) + cellU[i];
                if (cellStamp[idx] != stamp) { cellStamp[idx] = stamp; distinct++; }
            }
            cellCount[s] = distinct;
            if (distinct > bestCells) { bestCells = distinct; anchor = s; }
        }

        if (anchor < 0 || bestCells <= 0) return null;

        // ---------- 2. Main-body footprint = largest closed component of the anchor slice ----------
        var anchorOccupied = new bool[rows * cols];
        foreach (int i in buckets[anchor]) anchorOccupied[(cellV[i] * cols) + cellU[i]] = true;

        int closeRadius = Math.Max(0, opts.MainBodyFootprintCloseRadiusCells);
        var closed = closeRadius > 0 ? Close2D(anchorOccupied, rows, cols, closeRadius) : anchorOccupied;
        bool[]? footprint = LargestComponent(closed, rows, cols);
        if (footprint is null) return null;

        var usedCols = new List<int>();
        var usedRows = new List<int>();
        var colUsed = new bool[cols];
        var rowUsed = new bool[rows];
        for (int idx = 0; idx < footprint.Length; idx++)
        {
            if (!footprint[idx]) continue;
            int r = idx / cols;
            int c = idx % cols;
            if (!colUsed[c]) { colUsed[c] = true; usedCols.Add(c); }
            if (!rowUsed[r]) { rowUsed[r] = true; usedRows.Add(r); }
        }
        if (usedCols.Count == 0 || usedRows.Count == 0) return null;

        // ---------- 3. Footprint coverage per slice ----------
        var colStamp = new int[cols];
        var rowStamp = new int[rows];
        var coverage = new double[sliceCount];

        for (int s = 0; s < sliceCount; s++)
        {
            var bucket = buckets[s];
            if (bucket.Count == 0) continue;

            stamp++;
            foreach (int i in bucket)
            {
                colStamp[cellU[i]] = stamp;
                rowStamp[cellV[i]] = stamp;
            }

            int coveredCols = 0;
            foreach (int c in usedCols) if (colStamp[c] == stamp) coveredCols++;
            int coveredRows = 0;
            foreach (int r in usedRows) if (rowStamp[r] == stamp) coveredRows++;

            double colCoverage = (double)coveredCols / usedCols.Count;
            double rowCoverage = (double)coveredRows / usedRows.Count;
            coverage[s] = Math.Max(colCoverage, rowCoverage);
        }

        // ---------- 4. Extend the band from the anchor while coverage holds ----------
        double threshold = Math.Clamp(opts.MainBodyMinSliceCoverage, 0.05, 0.99);
        int first = anchor;
        while (first - 1 >= 0 && coverage[first - 1] >= threshold) first--;
        int last = anchor;
        while (last + 1 < sliceCount && coverage[last + 1] >= threshold) last++;

        double zLo = first * slice;
        double zHi = Math.Min(zMax, (last + 1) * slice);

        // ---------- 5. Robust extents of band points inside the main-body footprint ----------
        var keptU = new List<float>(n / 2);
        var keptV = new List<float>(n / 2);
        var keptZ = new List<float>(n / 2);
        for (int i = 0; i < n; i++)
        {
            float z = floorPoints[i].Z;
            if (z < zLo - 1e-4 || z > zHi + 1e-4) continue;
            if (!footprint[(cellV[i] * cols) + cellU[i]]) continue;
            keptU.Add(u[i]);
            keptV.Add(v[i]);
            keptZ.Add(z);
        }

        if (keptU.Count < Math.Min(opts.MinObjectPoints, 10)) return null;

        keptU.Sort();
        keptV.Sort();
        keptZ.Sort();

        double l = PercentileSorted(keptU, 0.995) - PercentileSorted(keptU, 0.005);
        double w = PercentileSorted(keptV, 0.995) - PercentileSorted(keptV, 0.005);
        double baseZ = PercentileSorted(keptZ, 0.005);
        double topZ = PercentileSorted(keptZ, Math.Clamp(opts.MainBodyHeightPercentile, 0.5, 1.0));
        double h = Math.Max(0.0, topZ - baseZ);

        if (l <= 1e-4 || w <= 1e-4 || h <= 1e-4) return null;
        if (w > l) (l, w) = (w, l);

        return new MainBodyDimensions(
            LengthMm: Math.Round(l * 1000.0, 1),
            WidthMm: Math.Round(w * 1000.0, 1),
            HeightMm: Math.Round(h * 1000.0, 1),
            BaseHeightMm: Math.Round(Math.Max(0.0, baseZ) * 1000.0, 1),
            PointCount: keptU.Count);
    }

    private static double PercentileSorted(List<float> sorted, double p)
    {
        if (sorted.Count == 0) return 0;
        int idx = Math.Clamp((int)((sorted.Count - 1) * p), 0, sorted.Count - 1);
        return sorted[idx];
    }

    /// <summary>2D closing (dilate then erode) with a square structuring element, padded so grid borders do not shrink.</summary>
    private static bool[] Close2D(bool[] grid, int rows, int cols, int radius)
    {
        int paddedRows = rows + (2 * radius);
        int paddedCols = cols + (2 * radius);
        var src = new bool[paddedRows * paddedCols];
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                src[((r + radius) * paddedCols) + c + radius] = grid[(r * cols) + c];
            }
        }

        var dilated = new bool[paddedRows * paddedCols];
        for (int r = 0; r < paddedRows; r++)
        {
            for (int c = 0; c < paddedCols; c++)
            {
                bool any = false;
                int r0 = Math.Max(0, r - radius), r1 = Math.Min(paddedRows - 1, r + radius);
                int c0 = Math.Max(0, c - radius), c1 = Math.Min(paddedCols - 1, c + radius);
                for (int rr = r0; rr <= r1 && !any; rr++)
                {
                    int rowOffset = rr * paddedCols;
                    for (int cc = c0; cc <= c1; cc++)
                    {
                        if (src[rowOffset + cc]) { any = true; break; }
                    }
                }
                dilated[(r * paddedCols) + c] = any;
            }
        }

        // Erosion treats anything outside the padded grid as background.
        var eroded = new bool[paddedRows * paddedCols];
        for (int r = 0; r < paddedRows; r++)
        {
            for (int c = 0; c < paddedCols; c++)
            {
                bool all = true;
                for (int dr = -radius; dr <= radius && all; dr++)
                {
                    int rr = r + dr;
                    if (rr < 0 || rr >= paddedRows) { all = false; break; }
                    int rowOffset = rr * paddedCols;
                    for (int dc = -radius; dc <= radius; dc++)
                    {
                        int cc = c + dc;
                        if (cc < 0 || cc >= paddedCols || !dilated[rowOffset + cc]) { all = false; break; }
                    }
                }
                eroded[(r * paddedCols) + c] = all;
            }
        }

        var result = new bool[rows * cols];
        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < cols; c++)
            {
                result[(r * cols) + c] = eroded[((r + radius) * paddedCols) + c + radius];
            }
        }
        return result;
    }

    private static bool[]? LargestComponent(bool[] grid, int rows, int cols)
    {
        var visited = new bool[grid.Length];
        var queue = new Queue<int>();
        var current = new List<int>();
        List<int>? best = null;

        for (int start = 0; start < grid.Length; start++)
        {
            if (!grid[start] || visited[start]) continue;

            current.Clear();
            queue.Enqueue(start);
            visited[start] = true;

            while (queue.Count > 0)
            {
                int idx = queue.Dequeue();
                current.Add(idx);
                int r = idx / cols;
                int c = idx % cols;

                for (int dr = -1; dr <= 1; dr++)
                {
                    int nr = r + dr;
                    if (nr < 0 || nr >= rows) continue;
                    for (int dc = -1; dc <= 1; dc++)
                    {
                        if (dr == 0 && dc == 0) continue;
                        int nc = c + dc;
                        if (nc < 0 || nc >= cols) continue;
                        int nIdx = (nr * cols) + nc;
                        if (grid[nIdx] && !visited[nIdx])
                        {
                            visited[nIdx] = true;
                            queue.Enqueue(nIdx);
                        }
                    }
                }
            }

            if (best is null || current.Count > best.Count)
            {
                best = [.. current];
            }
        }

        if (best is null || best.Count == 0) return null;

        var result = new bool[grid.Length];
        foreach (int idx in best) result[idx] = true;
        return result;
    }
}
