using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;

namespace DimensioningStudio.Camera;

/// <summary>
/// Evaluates raw Z16 depth buffers against the D405's physical working range
/// and flags unreliable, sparse, or out-of-range depth data.
/// </summary>
public sealed class DepthQualityAnalyzer
{
    private readonly AppSettings _settings;

    public DepthQualityAnalyzer(AppSettings? settings = null)
    {
        _settings = settings ?? new AppSettings();
    }

    public DepthQualityMetrics Analyze(
        ushort[] depthData,
        int width,
        int height,
        float depthScaleMeters,
        int sampleStride = 4)
    {
        if (depthData.Length == 0 || width <= 0 || height <= 0 || depthScaleMeters <= 0f)
        {
            return DepthQualityMetrics.Empty;
        }

        int stride = Math.Max(1, sampleStride);
        int totalSampled = 0;
        int validCount = 0;
        int inIdealCount = 0;
        double sumMeters = 0;
        double minMeters = double.MaxValue;
        double maxMeters = 0;

        // Collect sampled valid depths for median computation.
        var samples = new List<double>((depthData.Length / (stride * stride)) + 16);

        double idealMin = _settings.IdealMinRangeMeters;
        double idealMax = _settings.IdealMaxRangeMeters;
        double extMax = _settings.ExtendedMaxRangeMeters;

        for (int y = 0; y < height; y += stride)
        {
            int rowOffset = y * width;
            for (int x = 0; x < width; x += stride)
            {
                int idx = rowOffset + x;
                if (idx >= depthData.Length)
                {
                    break;
                }

                totalSampled++;
                ushort raw = depthData[idx];
                if (raw == 0)
                {
                    continue;
                }

                double dist = raw * depthScaleMeters;
                if (double.IsNaN(dist) || double.IsInfinity(dist) || dist <= 0.01 || dist > 10.0)
                {
                    continue;
                }

                validCount++;
                sumMeters += dist;
                samples.Add(dist);

                if (dist < minMeters) minMeters = dist;
                if (dist > maxMeters) maxMeters = dist;
                if (dist >= idealMin && dist <= idealMax) inIdealCount++;
            }
        }

        if (totalSampled == 0 || validCount == 0)
        {
            return new DepthQualityMetrics(
                totalSampled, 0, 0, 0, 0, 0, 0, 0, 0,
                DepthQualityStatus.NoData,
                "No valid depth pixels detected. Check lighting, surface reflectivity, or lens obstruction.");
        }

        double validPct = (validCount * 100.0) / totalSampled;
        double idealPct = (inIdealCount * 100.0) / validCount;
        double meanMeters = sumMeters / validCount;

        samples.Sort();
        double medianMeters = samples[samples.Count / 2];

        // Center region average (5x5 window) for quick working-distance readout.
        double centerDist = ComputeCenterDistance(depthData, width, height, depthScaleMeters);

        var (status, message) = ClassifyQuality(validPct, medianMeters, idealMin, idealMax, extMax, idealPct);

        return new DepthQualityMetrics(
            TotalPixels: totalSampled,
            ValidPixels: validCount,
            ValidPercentage: Math.Round(validPct, 1),
            MinDistanceMeters: Math.Round(minMeters, 4),
            MaxDistanceMeters: Math.Round(maxMeters, 4),
            MeanDistanceMeters: Math.Round(meanMeters, 4),
            MedianDistanceMeters: Math.Round(medianMeters, 4),
            InIdealRangePercentage: Math.Round(idealPct, 1),
            CenterDistanceMeters: Math.Round(centerDist, 4),
            Status: status,
            StatusMessage: message);
    }

    private static double ComputeCenterDistance(ushort[] depthData, int width, int height, float depthScaleMeters)
    {
        int cx = width / 2;
        int cy = height / 2;
        double sum = 0;
        int count = 0;

        for (int dy = -2; dy <= 2; dy++)
        {
            int y = cy + dy;
            if (y < 0 || y >= height) continue;
            for (int dx = -2; dx <= 2; dx++)
            {
                int x = cx + dx;
                if (x < 0 || x >= width) continue;
                ushort raw = depthData[(y * width) + x];
                if (raw > 0)
                {
                    sum += raw * depthScaleMeters;
                    count++;
                }
            }
        }

        return count > 0 ? sum / count : 0.0;
    }

    private (DepthQualityStatus Status, string Message) ClassifyQuality(
        double validPct,
        double medianMeters,
        double idealMin,
        double idealMax,
        double extMax,
        double idealPct)
    {
        if (validPct < _settings.MinValidDepthPercentage)
        {
            return (DepthQualityStatus.Poor,
                $"Only {validPct:F1}% valid depth pixels (below {_settings.MinValidDepthPercentage:F0}% minimum).");
        }

        if (medianMeters < idealMin)
        {
            return (DepthQualityStatus.OutOfRange,
                $"Scene too close ({medianMeters * 100:F1} cm). D405 minimum range is {idealMin * 100:F0} cm.");
        }

        if (medianMeters > extMax)
        {
            return (DepthQualityStatus.OutOfRange,
                $"Scene beyond extended range ({medianMeters * 100:F1} cm > {extMax * 100:F0} cm). Accuracy degrades sharply.");
        }

        if (medianMeters > idealMax || idealPct < 50.0)
        {
            return (DepthQualityStatus.Marginal,
                $"Median distance {medianMeters * 100:F1} cm exceeds ideal D405 range ({idealMin * 100:F0}–{idealMax * 100:F0} cm). Validate experimentally.");
        }

        if (validPct >= 75.0)
        {
            return (DepthQualityStatus.Good,
                $"Strong depth coverage ({validPct:F1}% valid) inside ideal D405 range.");
        }

        return (DepthQualityStatus.Marginal,
            $"Moderate depth coverage ({validPct:F1}% valid). Improve lighting or matte surface texture.");
    }
}
