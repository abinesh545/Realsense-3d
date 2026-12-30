using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Measurement.DualCamera;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Chooses which saved calibrations to bring back for cameras that have none in this session.
/// Cameras only share a world frame when they were calibrated in the same run, so profiles from different runs
/// are never combined.
/// </summary>
public static class SavedCalibrationSelector
{
    /// <summary>Profiles of one "Calibrate All" run are saved within moments of each other.</summary>
    public static readonly TimeSpan SameRunWindow = TimeSpan.FromMinutes(1);

    /// <param name="connected">Serials of the cameras in use, primary camera first.</param>
    /// <param name="loaded">Profile already active for a camera in this session, or null.</param>
    /// <param name="saved">Every saved profile.</param>
    /// <returns>Profiles to load, only for cameras that have none.</returns>
    public static IReadOnlyList<CalibrationProfile> Select(
        IReadOnlyList<string> connected,
        Func<string, CalibrationProfile?> loaded,
        IReadOnlyList<CalibrationProfile> saved)
    {
        var missing = connected.Where(s => !DualCameraMeasurementService.HasWorldCalibration(loaded(s))).ToList();
        if (missing.Count == 0) return [];

        List<CalibrationProfile> For(string serial) => saved
            .Where(p => string.Equals(p.CameraSerialNumber, serial, StringComparison.OrdinalIgnoreCase)
                        && p.FloorPlane is not null && DualCameraMeasurementService.HasWorldCalibration(p))
            .OrderByDescending(p => p.CreatedUtc)
            .ToList();

        // The run to match: a calibration already active in this session, else the primary camera's latest one
        // (or the first camera that has any).
        var result = new List<CalibrationProfile>();
        var anchor = connected.Select(loaded).FirstOrDefault(DualCameraMeasurementService.HasWorldCalibration);
        bool anchorIsLatest = anchor is null;
        if (anchor is null)
        {
            anchor = missing.Select(s => For(s).FirstOrDefault()).FirstOrDefault(p => p is not null);
            if (anchor is null) return [];
            result.Add(anchor);
        }

        foreach (var serial in missing)
        {
            if (string.Equals(serial, anchor.CameraSerialNumber, StringComparison.OrdinalIgnoreCase)) continue;
            var candidates = For(serial);
            // When starting from the latest calibration, a camera that was recalibrated later on its own has moved
            // since: its older profile must not be used.
            if (anchorIsLatest) candidates = candidates.Take(1).ToList();
            var match = candidates
                .Where(p => (p.CreatedUtc - anchor.CreatedUtc).Duration() <= SameRunWindow)
                .MinBy(p => (p.CreatedUtc - anchor.CreatedUtc).Duration());
            if (match is not null) result.Add(match);
        }
        return result;
    }
}
