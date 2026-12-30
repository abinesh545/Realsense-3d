using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Data;
using DimensioningStudio.Measurement;
using Serilog;

namespace DimensioningStudio.App.Services;

/// <summary>
/// Brings back the latest saved calibration for cameras in use that have none in this session, so measuring works
/// straight after a restart.
/// </summary>
public sealed class SavedCalibrationLoader(
    ICameraManager cameraManager,
    ICalibrationRepository repository,
    IActiveCalibrationService activeCalibration)
{
    private readonly SemaphoreSlim _gate = new(1, 1);

    public async Task LoadMissingAsync()
    {
        // Runs on camera connect and before every measurement: one at a time, so a camera is never loaded twice.
        await _gate.WaitAsync();
        try
        {
            string? primary = cameraManager.ActiveCameraSerialNumber;
            var connected = cameraManager.ConnectedDevices.Keys
                .OrderBy(s => string.Equals(s, primary, StringComparison.OrdinalIgnoreCase) ? 0 : 1)
                .ToList();
            if (connected.All(s => activeCalibration.GetProfile(s)?.WorldPose is not null)) return;

            var saved = await repository.GetAllAsync();
            foreach (var profile in SavedCalibrationSelector.Select(connected, activeCalibration.GetProfile, saved))
            {
                activeCalibration.SetProfile(profile.CameraSerialNumber, profile);
                Log.Information("Loaded saved calibration '{Name}' ({When}) for camera {Serial}.",
                    profile.Name, profile.CreatedUtc.ToLocalTime(), profile.CameraSerialNumber);
            }
        }
        catch (Exception ex)
        {
            Log.Warning(ex, "Could not load the saved calibration; load it in Master Calibration.");
        }
        finally
        {
            _gate.Release();
        }
    }
}
