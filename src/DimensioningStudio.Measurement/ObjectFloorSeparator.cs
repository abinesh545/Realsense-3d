using System.Numerics;
using DimensioningStudio.Core.Vision;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Separates foreground object points above the calibrated floor plane,
/// removes isolated depth outliers, and isolates the primary (largest) spatial cluster.
/// </summary>
public static class ObjectFloorSeparator
{
    public sealed record SeparationResult(
        Vector3[] ObjectPointsFloor,
        Vector3[] ObjectPointsCamera,
        int PointsAboveFloor,
        int PointsAfterOutlierFilter,
        int ClusterCount);

    public static SeparationResult IsolatePrimaryObject(
        PointCloudData cloud,
        Matrix4x4 cameraToFloor,
        double minHeightMeters = 0.012,
        double maxHeightMeters = 1.50,
        double outlierRadiusMeters = 0.025,
        int outlierMinNeighbors = 4,
        double clusterVoxelMeters = 0.025)
    {
        var aboveFloor = new List<(Vector3 Floor, Vector3 Cam)>();
        for (int i = 0; i < cloud.Points.Length; i++)
        {
            var pCam = cloud.Points[i];
            var pFloor = Vector3.Transform(pCam, cameraToFloor);
            if (pFloor.Z >= minHeightMeters && pFloor.Z <= maxHeightMeters)
            {
                aboveFloor.Add((pFloor, pCam));
            }
        }

        if (aboveFloor.Count == 0)
        {
            return new SeparationResult([], [], 0, 0, 0);
        }

        // Spatial-hash radius outlier filter to reject floating depth specks.
        var filtered = RemoveRadiusOutliers(aboveFloor, outlierRadiusMeters, outlierMinNeighbors);
        if (filtered.Count == 0)
        {
            return new SeparationResult([], [], aboveFloor.Count, 0, 0);
        }

        // Connected-component voxel clustering to keep the single dominant object.
        var (largestCluster, clusterCount) = KeepLargestCluster(filtered, clusterVoxelMeters);

        var floorArr = new Vector3[largestCluster.Count];
        var camArr = new Vector3[largestCluster.Count];
        for (int i = 0; i < largestCluster.Count; i++)
        {
            floorArr[i] = largestCluster[i].Floor;
            camArr[i] = largestCluster[i].Cam;
        }

        return new SeparationResult(floorArr, camArr, aboveFloor.Count, filtered.Count, clusterCount);
    }

    private static List<(Vector3 Floor, Vector3 Cam)> RemoveRadiusOutliers(
        List<(Vector3 Floor, Vector3 Cam)> points,
        double radiusMeters,
        int minNeighbors)
    {
        if (points.Count < 8 || minNeighbors <= 0 || radiusMeters <= 0)
            return points;

        float cellSize = (float)radiusMeters;
        float radiusSq = cellSize * cellSize;
        var grid = new Dictionary<(int, int, int), List<int>>(points.Count);

        for (int i = 0; i < points.Count; i++)
        {
            var key = ToCell(points[i].Floor, cellSize);
            if (!grid.TryGetValue(key, out var list))
            {
                list = new List<int>(4);
                grid[key] = list;
            }
            list.Add(i);
        }

        var kept = new List<(Vector3 Floor, Vector3 Cam)>(points.Count);
        for (int i = 0; i < points.Count; i++)
        {
            var p = points[i].Floor;
            var (cx, cy, cz) = ToCell(p, cellSize);
            int neighbors = 0;

            for (int dz = -1; dz <= 1 && neighbors < minNeighbors; dz++)
            {
                for (int dy = -1; dy <= 1 && neighbors < minNeighbors; dy++)
                {
                    for (int dx = -1; dx <= 1 && neighbors < minNeighbors; dx++)
                    {
                        if (!grid.TryGetValue((cx + dx, cy + dy, cz + dz), out var bucket))
                            continue;

                        for (int b = 0; b < bucket.Count; b++)
                        {
                            int j = bucket[b];
                            if (j == i) continue;
                            if (Vector3.DistanceSquared(p, points[j].Floor) <= radiusSq)
                            {
                                neighbors++;
                                if (neighbors >= minNeighbors) break;
                            }
                        }
                    }
                }
            }

            if (neighbors >= minNeighbors)
            {
                kept.Add(points[i]);
            }
        }

        return kept;
    }

    private static (List<(Vector3 Floor, Vector3 Cam)> Largest, int ClusterCount) KeepLargestCluster(
        List<(Vector3 Floor, Vector3 Cam)> points,
        double voxelSizeMeters)
    {
        if (points.Count == 0 || voxelSizeMeters <= 0)
            return (points, 0);

        float cellSize = (float)voxelSizeMeters;
        var voxelMap = new Dictionary<(int, int, int), List<int>>(points.Count);

        for (int i = 0; i < points.Count; i++)
        {
            var key = ToCell(points[i].Floor, cellSize);
            if (!voxelMap.TryGetValue(key, out var list))
            {
                list = new List<int>(4);
                voxelMap[key] = list;
            }
            list.Add(i);
        }

        var visitedVoxels = new HashSet<(int, int, int)>(voxelMap.Count);
        var queue = new Queue<(int, int, int)>();
        List<int> bestIndices = [];
        int clusterCount = 0;

        foreach (var startKey in voxelMap.Keys)
        {
            if (!visitedVoxels.Add(startKey)) continue;
            clusterCount++;

            var clusterIndices = new List<int>();
            queue.Enqueue(startKey);

            while (queue.Count > 0)
            {
                var cur = queue.Dequeue();
                if (voxelMap.TryGetValue(cur, out var idxs))
                {
                    clusterIndices.AddRange(idxs);
                }

                for (int dz = -1; dz <= 1; dz++)
                {
                    for (int dy = -1; dy <= 1; dy++)
                    {
                        for (int dx = -1; dx <= 1; dx++)
                        {
                            if (dx == 0 && dy == 0 && dz == 0) continue;
                            var next = (cur.Item1 + dx, cur.Item2 + dy, cur.Item3 + dz);
                            if (voxelMap.ContainsKey(next) && visitedVoxels.Add(next))
                            {
                                queue.Enqueue(next);
                            }
                        }
                    }
                }
            }

            if (clusterIndices.Count > bestIndices.Count)
            {
                bestIndices = clusterIndices;
            }
        }

        var largest = new List<(Vector3 Floor, Vector3 Cam)>(bestIndices.Count);
        for (int i = 0; i < bestIndices.Count; i++)
        {
            largest.Add(points[bestIndices[i]]);
        }

        return (largest, clusterCount);
    }

    private static (int X, int Y, int Z) ToCell(Vector3 p, float cellSize) => (
        (int)MathF.Floor(p.X / cellSize),
        (int)MathF.Floor(p.Y / cellSize),
        (int)MathF.Floor(p.Z / cellSize));
}
