using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Core.Data;

/// <summary>
/// Repository contract for Phase 7 SQLite persistence of calibration profiles.
/// </summary>
public interface ICalibrationRepository
{
    Task<IReadOnlyList<CalibrationProfile>> GetAllAsync(CancellationToken cancellationToken = default);
    Task<CalibrationProfile?> GetLatestForCameraAsync(string serialNumber, CancellationToken cancellationToken = default);
    Task SaveAsync(CalibrationProfile profile, CancellationToken cancellationToken = default);
}

/// <summary>
/// Repository contract for Phase 7 SQLite persistence of measurement records.
/// </summary>
public interface IMeasurementRepository
{
    Task<IReadOnlyList<MeasurementResult>> GetRecentAsync(int limit = 100, CancellationToken cancellationToken = default);
    Task SaveAsync(MeasurementResult result, CancellationToken cancellationToken = default);
    Task DeleteAsync(Guid measurementId, CancellationToken cancellationToken = default);
}
