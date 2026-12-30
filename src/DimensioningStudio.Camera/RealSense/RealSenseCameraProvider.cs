using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using Intel.RealSense;
using Microsoft.Extensions.Logging;

namespace DimensioningStudio.Camera.RealSense;

/// <summary>
/// Discovers physical Intel RealSense cameras via librealsense Context.
/// Never hardcodes serial numbers or assumes a specific device index.
/// </summary>
public sealed class RealSenseCameraProvider : ICameraProvider
{
    private readonly AppSettings _settings;
    private readonly ILogger<RealSenseCameraProvider> _logger;
    private readonly ILoggerFactory _loggerFactory;

    public RealSenseCameraProvider(
        AppSettings settings,
        ILogger<RealSenseCameraProvider> logger,
        ILoggerFactory loggerFactory)
    {
        _settings = settings;
        _logger = logger;
        _loggerFactory = loggerFactory;

        var check = RealSenseDiagnostics.Probe();
        IsBackendAvailable = check.IsAvailable;
        NativeLibraryVersion = check.SdkVersion;
        BackendStatusMessage = check.Message;

        if (!check.IsAvailable)
        {
            _logger.LogWarning(check.Exception, "RealSense backend unavailable: {Message}", check.Message);
        }
        else
        {
            _logger.LogInformation("RealSense backend ready: {Message}", check.Message);
        }
    }

    public CameraSourceKind SourceKind => CameraSourceKind.RealSenseHardware;
    public bool IsBackendAvailable { get; private set; }
    public string BackendStatusMessage { get; private set; }
    public string? NativeLibraryVersion { get; private set; }

    public IReadOnlyList<CameraDeviceInfo> EnumerateDevices()
    {
        var list = new List<CameraDeviceInfo>();

        try
        {
            using var context = new Context();
            using var devices = context.QueryDevices();

            IsBackendAvailable = true;
            NativeLibraryVersion ??= "2.58.3";

            int slot = 0;
            foreach (var device in devices)
            {
                using (device)
                {
                    string name = SafeGetInfo(device, CameraInfo.Name, "Intel RealSense Device");
                    string serial = SafeGetInfo(device, CameraInfo.SerialNumber, $"UNKNOWN-{slot}");
                    string firmware = SafeGetInfo(device, CameraInfo.FirmwareVersion, "Unknown");
                    string usbType = SafeGetInfo(device, CameraInfo.UsbTypeDescriptor, "Unknown");

                    list.Add(new CameraDeviceInfo(
                        DeviceId: $"rs:{serial}",
                        SerialNumber: serial,
                        ModelName: name,
                        FirmwareVersion: firmware,
                        UsbTypeDescriptor: usbType,
                        SourceKind: CameraSourceKind.RealSenseHardware,
                        SlotIndex: slot++));
                }
            }

            BackendStatusMessage = list.Count == 0
                ? "RealSense SDK ready. No D405/RealSense camera detected on USB."
                : $"RealSense SDK ready. {list.Count} camera(s) detected.";
        }
        catch (Exception ex)
        {
            IsBackendAvailable = false;
            BackendStatusMessage = $"RealSense enumeration failed: {ex.Message}";
            _logger.LogError(ex, "Failed to enumerate RealSense devices.");
        }

        return list;
    }

    public ICameraDevice CreateDevice(CameraDeviceInfo info)
    {
        if (info.SourceKind != CameraSourceKind.RealSenseHardware)
        {
            throw new ArgumentException($"Expected RealSenseHardware device, got {info.SourceKind}.", nameof(info));
        }

        var analyzer = new DepthQualityAnalyzer(_settings);
        var deviceLogger = _loggerFactory.CreateLogger<RealSenseCameraDevice>();
        return new RealSenseCameraDevice(info, analyzer, deviceLogger);
    }

    private static string SafeGetInfo(Device device, CameraInfo key, string fallback)
    {
        try
        {
            return device.Info.Supports(key) ? device.Info[key] : fallback;
        }
        catch
        {
            return fallback;
        }
    }
}
