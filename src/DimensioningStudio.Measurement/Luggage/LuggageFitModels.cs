using System.Numerics;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Robust envelope fitting modes ported from LuggageBound3D.
/// </summary>
public enum LuggageFitMode
{
    /// <summary>Run both fits and keep the box fit only when its flat top explains the object.</summary>
    Auto,
    /// <summary>Hard luggage / boxes: RANSAC top plane + top-face rectangle + vertical-wall peaks.</summary>
    Box,
    /// <summary>Soft bags: XY occupancy opening removes straps, height-map opening removes handles.</summary>
    Soft
}

/// <summary>
/// Thresholds for the LuggageBound3D fitting algorithms. Defaults match the Python tool's
/// <c>FitConfig</c> (metres, floor frame Z=0, +Z up).
/// </summary>
public sealed record LuggageFitConfig(
    double FloorMarginMeters = 0.010,
    int MinComponentPixels = 120,
    int MinObjectPoints = 300,
    double CloudCellMeters = 0.006,
    double TopPlaneThresholdMeters = 0.004,
    double TopTiltDegrees = 24.0,
    int RansacIterations = 450,
    double FootprintTrim = 0.0015,
    double SideBandLow = 0.12,
    double SideBandHigh = 0.80,
    double SideHistogramBinMeters = 0.002,
    double SidePeakMinCountFraction = 0.015,
    double SidePeakMaxOffsetMeters = 0.08,
    double SideNearToleranceMeters = 0.02,
    double GridCellMeters = 0.004,
    double XyOpenMeters = 0.028,
    double HandleOpenMeters = 0.036,
    int SparseFillCells = 2,
    double HeightPercentile = 99.5,
    double MinHeightMeters = 0.03,
    double HardMinTopFraction = 0.10,
    double HardMinAreaRatio = 0.72,
    double HardMaxTopRmsMeters = 0.004);

/// <summary>
/// Result of a LuggageBound3D-style fit, in the floor frame (metres, Z=0, +Z up).
/// </summary>
public sealed record LuggageObjectFit(
    bool Ok,
    string Reason,
    string Mode,
    string ModeRequested,
    double L,
    double B,
    double H,
    double Volume,
    double YawRadians,
    double CenterX,
    double CenterY,
    IReadOnlyList<Vector2> CornersXy,
    IReadOnlyList<Vector3> CornersFloor,
    int PointCount,
    double TopInlierFraction,
    double TopPlaneRmsMeters,
    double TopTiltDegrees,
    IReadOnlyDictionary<string, object?> Diagnostics,
    IReadOnlyList<string> Warnings)
{
    public double LinearSizeMeters => L + B + H;
    public double VolumeLitres => Volume * 1000.0;

    public static LuggageObjectFit Failed(
        string mode,
        string reason,
        string modeRequested,
        int pointCount,
        IReadOnlyDictionary<string, object?>? diagnostics = null,
        IReadOnlyList<string>? warnings = null) =>
        new(
            Ok: false,
            Reason: reason,
            Mode: mode,
            ModeRequested: modeRequested,
            L: 0, B: 0, H: 0, Volume: 0, YawRadians: 0,
            CenterX: 0, CenterY: 0,
            CornersXy: Array.Empty<Vector2>(),
            CornersFloor: Array.Empty<Vector3>(),
            PointCount: pointCount,
            TopInlierFraction: 0,
            TopPlaneRmsMeters: 0,
            TopTiltDegrees: 0,
            Diagnostics: diagnostics ?? new Dictionary<string, object?>(),
            Warnings: warnings ?? Array.Empty<string>());
}
