using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Data;
using Serilog;

namespace DimensioningStudio.App.Services;

/// <summary>
/// Fixed camera rig: whenever a camera is connected and has no calibration loaded in this session, its latest saved
/// ArUco world calibration is loaded from the database. Without this every page that needs a world calibration
/// (dual-camera Measurement Studio, Depth Anything, DA + RealSense) stayed disabled after a restart until the
/// operator re-ran or re-loaded Master Calibration. A calibration captured or loaded in this session always wins:
/// cameras that already have a profile are never touched.
/// </summary>
public sealed class SavedCalibrationAutoLoader
{
    private readonly ICameraManager _cameras;
    private readonly ICalibrationRepository _repository;
    private readonly IActiveCalibrationService _calibration;
    private readonly SemaphoreSlim _gate = new(1, 1);

    public SavedCalibrationAutoLoader(ICameraManager cameras, ICalibrationRepository repository, IActiveCalibrationService calibration)
    {
        _cameras = cameras;
        _repository = repository;
        _calibration = calibration;
        _cameras.DevicesChanged += (_, _) => _ = LoadMissingAsync();
        _cameras.ActiveCameraChanged += (_, _) => _ = LoadMissingAsync();
    }

    /// <summary>Loads the latest saved world calibration for every connected camera that has none. Returns how many were loaded.</summary>
    public async Task<int> LoadMissingAsync()
    {
        await _gate.WaitAsync().ConfigureAwait(false);
        try
        {
            var missing = _cameras.ConnectedDevices.Keys.Where(s => !HasWorld(_calibration.GetProfile(s))).ToList();
            if (missing.Count == 0) return 0;

            var all = await _repository.GetAllAsync().ConfigureAwait(false);
            int loaded = 0;
            foreach (var serial in missing)
            {
                var latest = all
                    .Where(p => string.Equals(p.CameraSerialNumber, serial, StringComparison.OrdinalIgnoreCase) && HasWorld(p))
                    .OrderByDescending(p => p.CreatedUtc)
                    .FirstOrDefault();
                if (latest is null)
                {
                    Log.Information("Calibration auto-load: no saved ArUco world calibration for camera {Serial}.", serial);
                    continue;
                }

                // Re-check: the operator may have calibrated meanwhile.
                if (HasWorld(_calibration.GetProfile(serial))) continue;
                // SetProfile makes it the active profile too when this camera is the selected one.
                RunOnUi(() =>
                {
                    if (!HasWorld(_calibration.GetProfile(serial))) _calibration.SetProfile(serial, latest);
                });
                loaded++;
                Log.Information("Calibration auto-load: camera {Serial} uses saved '{Name}' from {When}.", serial, latest.Name, latest.CreatedUtc.ToLocalTime());
            }
            return loaded;
        }
        catch (Exception ex)
        {
            Log.Warning(ex, "Calibration auto-load failed.");
            return 0;
        }
        finally
        {
            _gate.Release();
        }
    }

    private static bool HasWorld(CalibrationProfile? p) =>
        p is { WorldPose: not null } && p.CameraToFloorTransform4x4 is { Length: 16 };

    private static void RunOnUi(Action a)
    {
        var d = System.Windows.Application.Current?.Dispatcher;
        if (d is null || d.CheckAccess()) a();
        else d.Invoke(a);
    }
}
