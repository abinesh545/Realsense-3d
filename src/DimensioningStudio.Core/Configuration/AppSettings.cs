using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Core.Configuration;

/// <summary>
/// Persisted application settings stored outside code so hardware parameters remain configurable.
/// </summary>
public sealed class AppSettings
{
    public int MaxSupportedCameras { get; set; } = 2;
    public int DefaultColorWidth { get; set; } = 848;
    public int DefaultColorHeight { get; set; } = 480;
    public int DefaultDepthWidth { get; set; } = 848;
    public int DefaultDepthHeight { get; set; } = 480;
    public int DefaultFps { get; set; } = 30;
    public bool AlignDepthToColor { get; set; } = true;
    public bool EnablePostProcessingFilters { get; set; } = true;

    /// <summary>
    /// Intel RealSense D405 ideal operating range defaults (0.07 m to 0.50 m).
    /// Must be validated experimentally for the user's specific floor/mounting setup.
    /// </summary>
    public double IdealMinRangeMeters { get; set; } = 0.07;
    public double IdealMaxRangeMeters { get; set; } = 0.50;
    public double ExtendedMaxRangeMeters { get; set; } = 1.00;
    public double MinValidDepthPercentage { get; set; } = 40.0;

    /// <summary>
    /// When enabled, exposes a clearly labeled [SIMULATED] D405 camera entry
    /// so UI pipelines can be inspected when no physical RealSense camera is connected.
    /// </summary>
    public bool EnableSimulatedCamera { get; set; } = false;

    public DimensionUnit PreferredUnit { get; set; } = DimensionUnit.Millimeters;
    public MeasurementMode DefaultMeasurementMode { get; set; } = MeasurementMode.ExternalDimensions;
    public string LogDirectory { get; set; } = "logs";
    public string DatabasePath { get; set; } = "data/dimensioning_studio.db";

    /// <summary>
    /// When true and the ONNX model file exists, irregular objects use the AI saliency model
    /// intersected with depth gating; otherwise the deterministic geometric segmenter is used.
    /// </summary>
    public bool UseAiSegmentation { get; set; } = true;

    /// <summary>
    /// Path to the ONNX salient-object segmentation model (absolute, or relative to the
    /// application directory / %LocalAppData%\DimensioningStudio).
    /// </summary>
    public string SegmentationModelPath { get; set; } = "models/u2netp.onnx";

    /// <summary>
    /// Depth Anything 3 ONNX model used by the "Depth Anything" and "Depth Anything + RealSense" sections
    /// (absolute, or relative to the application directory / %LocalAppData%\DimensioningStudio). The DA3 export keeps
    /// its weights in <c>.onnx_data*</c> files that must sit next to the .onnx file.
    /// </summary>
    public string DepthAnythingModelPath { get; set; } = DefaultDepthAnythingModelPath;

    public const string DefaultDepthAnythingModelPath = "models/depth_anything_v3_small.onnx";
    public const string LegacyDepthAnythingV2ModelPath = "models/depth_anything_v2_small.onnx";

    /// <summary>
    /// The model path to use for a saved setting: empty settings and any Depth Anything V2 file (relative or full
    /// path, any size variant) become the bundled Depth Anything V3 model; every other path is kept.
    /// </summary>
    public static string MigrateDepthAnythingModelPath(string? saved)
    {
        if (string.IsNullOrWhiteSpace(saved)) return DefaultDepthAnythingModelPath;
        string name = System.IO.Path.GetFileName(saved.Replace('\\', '/'));
        return name.StartsWith("depth_anything_v2", StringComparison.OrdinalIgnoreCase) ? DefaultDepthAnythingModelPath : saved;
    }

    /// <summary>
    /// Per-camera identity and settings, keyed by RealSense serial. List order is the camera's slot number
    /// (CAM 1, CAM 2, …) and its colour everywhere in the UI. <see cref="CameraPreference.InUse"/> cameras are
    /// reconnected at start-up.
    /// </summary>
    public List<CameraPreference> CameraPreferences { get; set; } = [];

    /// <summary>Key of the ArUco board preset last used for world calibration (see ArucoBoardPresets).</summary>
    public string? CalibrationBoardPresetKey { get; set; }

    /// <summary>Measurement Studio method: false = single camera (primary), true = dual-camera fused point cloud.</summary>
    public bool DualCameraMeasurement { get; set; }

    /// <summary>Operator crop box of the dual-camera measurement (edited in the 3D viewer).</summary>
    public Measurement.MeasurementRegion? MeasurementRegion { get; set; }

    /// <summary>Image subtraction: ignore everything that is already visible in the captured empty scene.</summary>
    public bool BackgroundSubtraction { get; set; }

    /// <summary>Measurement log: every measurement (RealSense, Depth Anything V3, Combined) is recorded automatically.</summary>
    public bool MeasurementLogEnabled { get; set; } = true;

    /// <summary>Measurement log: also store the object point cloud of every method (PLY, a few MB per measurement).</summary>
    public bool MeasurementLogPointClouds { get; set; } = true;

    /// <summary>Measurement log folder; empty = %LocalAppData%\DimensioningStudio\MeasurementLog.</summary>
    public string MeasurementLogFolder { get; set; } = string.Empty;

    /// <summary>Lock the camera exposure when the empty scene is captured (recommended for image subtraction).</summary>
    public bool LockExposureWithEmptyScene { get; set; } = true;

    /// <summary>Reference-box corrections learned per measurement method (Measurement Studio).</summary>
    public List<Measurement.ReferenceCorrection> ReferenceCorrections { get; set; } = [];

    /// <summary>Apply the learned reference-box corrections to new results.</summary>
    public bool ApplyReferenceCorrections { get; set; } = true;

    public StreamProfileConfig ToStreamProfileConfig() => new(
        ColorWidth: DefaultColorWidth,
        ColorHeight: DefaultColorHeight,
        DepthWidth: DefaultDepthWidth,
        DepthHeight: DefaultDepthHeight,
        FramesPerSecond: DefaultFps,
        AlignDepthToColor: AlignDepthToColor,
        EnablePostProcessingFilters: EnablePostProcessingFilters);
}

/// <summary>Remembered settings for one physical camera.</summary>
public sealed class CameraPreference
{
    public string SerialNumber { get; set; } = string.Empty;
    public string Label { get; set; } = string.Empty;
    public bool InUse { get; set; }
    public int ColorWidth { get; set; } = 848;
    public int ColorHeight { get; set; } = 480;
    public int DepthWidth { get; set; } = 848;
    public int DepthHeight { get; set; } = 480;
    public int Fps { get; set; } = 30;
    public bool AlignDepthToColor { get; set; } = true;
    public bool EnablePostProcessingFilters { get; set; } = true;
    public bool AutoExposure { get; set; } = true;
    public double ManualExposureUs { get; set; } = 10000;
    public double ManualGain { get; set; } = 16;

    /// <summary>
    /// True while the exposure was fixed by "Capture Empty Scene" (so the later captures see the same brightness as the
    /// empty scene); "Clear" then switches auto exposure back on.
    /// </summary>
    public bool ExposureLockedByEmptyScene { get; set; }

    public StreamProfileConfig ToStreamProfileConfig() => new(
        ColorWidth: ColorWidth,
        ColorHeight: ColorHeight,
        DepthWidth: DepthWidth,
        DepthHeight: DepthHeight,
        FramesPerSecond: Fps,
        AlignDepthToColor: AlignDepthToColor,
        AutoExposureEnabled: AutoExposure,
        ManualExposureMicroseconds: ManualExposureUs,
        ManualGain: ManualGain,
        EnablePostProcessingFilters: EnablePostProcessingFilters);

    public static CameraPreference CreateDefault(string serial, int index, AppSettings s) => new()
    {
        SerialNumber = serial,
        Label = $"CAM {index + 1}",
        ColorWidth = s.DefaultColorWidth,
        ColorHeight = s.DefaultColorHeight,
        DepthWidth = s.DefaultDepthWidth,
        DepthHeight = s.DefaultDepthHeight,
        Fps = s.DefaultFps,
        AlignDepthToColor = s.AlignDepthToColor,
        EnablePostProcessingFilters = s.EnablePostProcessingFilters
    };
}

public static class CameraPreferenceExtensions
{
    /// <summary>Returns the preference for a serial, creating (and appending) a default one if it is new.</summary>
    public static CameraPreference GetOrAddCamera(this AppSettings s, string serial)
    {
        var existing = s.CameraPreferences.FirstOrDefault(p => string.Equals(p.SerialNumber, serial, StringComparison.OrdinalIgnoreCase));
        if (existing is not null) return existing;
        var created = CameraPreference.CreateDefault(serial, s.CameraPreferences.Count, s);
        s.CameraPreferences.Add(created);
        return created;
    }

    /// <summary>Slot index (0 = CAM 1) of a known camera, or -1.</summary>
    public static int CameraIndexOf(this AppSettings s, string? serial) =>
        serial is null ? -1 : s.CameraPreferences.FindIndex(p => string.Equals(p.SerialNumber, serial, StringComparison.OrdinalIgnoreCase));

    public static string CameraLabelOf(this AppSettings s, string? serial)
    {
        int i = s.CameraIndexOf(serial);
        return i >= 0 && !string.IsNullOrWhiteSpace(s.CameraPreferences[i].Label) ? s.CameraPreferences[i].Label : (serial ?? "—");
    }
}

public interface ISettingsService
{
    AppSettings Current { get; }
    event EventHandler<AppSettings>? SettingsChanged;
    Task LoadAsync(CancellationToken cancellationToken = default);
    Task SaveAsync(AppSettings settings, CancellationToken cancellationToken = default);
}
