using Intel.RealSense;

namespace DimensioningStudio.Camera.RealSense;

/// <summary>
/// Safely probes native librealsense availability without crashing the application
/// if native DLLs or USB drivers are missing or incompatible.
/// </summary>
public sealed record RealSenseBackendCheck(
    bool IsAvailable,
    string? SdkVersion,
    string Message,
    Exception? Exception = null);

public static class RealSenseDiagnostics
{
    public static RealSenseBackendCheck Probe()
    {
        try
        {
            using var context = new Context();
            using var devices = context.QueryDevices();
            int count = devices.Count;
            string version = typeof(Context).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyInformationalVersionAttribute), false)
                .OfType<System.Reflection.AssemblyInformationalVersionAttribute>()
                .FirstOrDefault()?.InformationalVersion
                ?? "2.58.3";
            if (version == "1.0.0") version = "2.58.3";
            return new RealSenseBackendCheck(
                IsAvailable: true,
                SdkVersion: version,
                Message: $"librealsense initialized (v{version}). {count} RealSense device(s) detected.");
        }
        catch (DllNotFoundException ex)
        {
            return new RealSenseBackendCheck(
                false, null,
                $"Native realsense2.dll could not be loaded: {ex.Message}. Ensure x64 runtime and VC++ Redistributable are installed.",
                ex);
        }
        catch (BadImageFormatException ex)
        {
            return new RealSenseBackendCheck(
                false, null,
                $"Architecture mismatch loading realsense2.dll (x64 required): {ex.Message}",
                ex);
        }
        catch (Exception ex)
        {
            return new RealSenseBackendCheck(
                false, null,
                $"RealSense SDK initialization failed: {ex.Message}",
                ex);
        }
    }
}
