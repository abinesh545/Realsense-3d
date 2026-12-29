using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Binary mask helpers (morphology, connected components, operator ROI correction) shared by segmentation backends.
/// </summary>
public static class SegmentationMaskOps
{
    public static int Count(bool[] mask)
    {
        int n = 0;
        for (int i = 0; i < mask.Length; i++)
        {
            if (mask[i]) n++;
        }
        return n;
    }

    public static bool[] Clone(bool[] mask) => (bool[])mask.Clone();

    /// <summary>Dilate with a square structuring element of the given radius (Chebyshev distance).</summary>
    public static bool[] Dilate(bool[] mask, int width, int height, int radius)
    {
        if (radius <= 0) return Clone(mask);
        var horiz = new bool[mask.Length];
        for (int y = 0; y < height; y++)
        {
            int row = y * width;
            for (int x = 0; x < width; x++)
            {
                bool any = false;
                int x0 = Math.Max(0, x - radius);
                int x1 = Math.Min(width - 1, x + radius);
                for (int xx = x0; xx <= x1; xx++)
                {
                    if (mask[row + xx]) { any = true; break; }
                }
                horiz[row + x] = any;
            }
        }

        var result = new bool[mask.Length];
        for (int y = 0; y < height; y++)
        {
            int y0 = Math.Max(0, y - radius);
            int y1 = Math.Min(height - 1, y + radius);
            for (int x = 0; x < width; x++)
            {
                bool any = false;
                for (int yy = y0; yy <= y1; yy++)
                {
                    if (horiz[(yy * width) + x]) { any = true; break; }
                }
                result[(y * width) + x] = any;
            }
        }

        return result;
    }

    /// <summary>Erode with a square structuring element; pixels outside the image count as background.</summary>
    public static bool[] Erode(bool[] mask, int width, int height, int radius)
    {
        if (radius <= 0) return Clone(mask);
        var horiz = new bool[mask.Length];
        for (int y = 0; y < height; y++)
        {
            int row = y * width;
            for (int x = 0; x < width; x++)
            {
                if (!mask[row + x]) continue;
                bool all = true;
                if (x - radius < 0 || x + radius >= width)
                {
                    all = false;
                }
                else
                {
                    for (int xx = x - radius; xx <= x + radius; xx++)
                    {
                        if (!mask[row + xx]) { all = false; break; }
                    }
                }
                horiz[row + x] = all;
            }
        }

        var result = new bool[mask.Length];
        for (int y = 0; y < height; y++)
        {
            if (y - radius < 0 || y + radius >= height) continue;
            for (int x = 0; x < width; x++)
            {
                if (!horiz[(y * width) + x]) continue;
                bool all = true;
                for (int yy = y - radius; yy <= y + radius; yy++)
                {
                    if (!horiz[(yy * width) + x]) { all = false; break; }
                }
                result[(y * width) + x] = all;
            }
        }

        return result;
    }

    public static bool[] Open(bool[] mask, int width, int height, int radius)
        => radius <= 0 ? Clone(mask) : Dilate(Erode(mask, width, height, radius), width, height, radius);

    public static bool[] Close(bool[] mask, int width, int height, int radius)
        => radius <= 0 ? Clone(mask) : Erode(Dilate(mask, width, height, radius), width, height, radius);

    /// <summary>Keeps only the largest 8-connected foreground component.</summary>
    public static bool[] KeepLargestComponent(bool[] mask, int width, int height)
    {
        int n = width * height;
        if (n == 0 || mask.Length < n) return mask;

        var visited = new bool[n];
        var queue = new Queue<int>();
        var current = new List<int>();
        var best = new List<int>();

        for (int start = 0; start < n; start++)
        {
            if (!mask[start] || visited[start]) continue;

            current.Clear();
            queue.Enqueue(start);
            visited[start] = true;

            while (queue.Count > 0)
            {
                int idx = queue.Dequeue();
                current.Add(idx);
                int cx = idx % width;
                int cy = idx / width;

                for (int dy = -1; dy <= 1; dy++)
                {
                    int ny = cy + dy;
                    if (ny < 0 || ny >= height) continue;
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        if (dx == 0 && dy == 0) continue;
                        int nx = cx + dx;
                        if (nx < 0 || nx >= width) continue;
                        int nIdx = (ny * width) + nx;
                        if (mask[nIdx] && !visited[nIdx])
                        {
                            visited[nIdx] = true;
                            queue.Enqueue(nIdx);
                        }
                    }
                }
            }

            if (current.Count > best.Count)
            {
                best = [.. current];
            }
        }

        var result = new bool[n];
        foreach (int idx in best) result[idx] = true;
        return result;
    }

    /// <summary>
    /// Applies the operator's boundary correction rectangle to a mask, returning a new mask.
    /// </summary>
    public static bool[] ApplyCorrection(bool[] mask, int width, int height, OperatorBoundaryCorrection? correction)
    {
        var result = Clone(mask);
        if (correction is not { IsActive: true } || correction.Region is null)
            return result;

        var region = correction.Region.Clamp(width, height);
        if (region.IsEmpty) return result;

        bool includeOnly = correction.Mode == BoundaryCorrectionMode.IncludeOnly;
        for (int y = 0; y < height; y++)
        {
            int row = y * width;
            for (int x = 0; x < width; x++)
            {
                int idx = row + x;
                if (!result[idx]) continue;
                bool inside = region.Contains(x, y);
                if (includeOnly ? !inside : inside)
                {
                    result[idx] = false;
                }
            }
        }

        return result;
    }
}
