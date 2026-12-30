using System.Text.Json;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Data;

public sealed record LegacyMigrationResult(
    int MeasurementsMigrated,
    int CalibrationsMigrated,
    int FilesSkipped,
    IReadOnlyList<string> Warnings);

/// <summary>
/// One-time, idempotent migration of Phase 3–5 JSON files
/// (%LocalAppData%\DimensioningStudio\measurements\*.json and calibrations\*.json)
/// into the Phase 7 SQLite database. Existing rows are never overwritten.
/// </summary>
public static class LegacyJsonDataMigrator
{
    public static LegacyMigrationResult MigrateFromBaseDirectory(string baseDirectory, SqliteDatabase database)
        => Migrate(Path.Combine(baseDirectory, "measurements"), Path.Combine(baseDirectory, "calibrations"), database);

    public static LegacyMigrationResult Migrate(string measurementsDirectory, string calibrationsDirectory, SqliteDatabase database)
    {
        var measurementRepo = new SqliteMeasurementRepository(database);
        var calibrationRepo = new SqliteCalibrationRepository(database);
        int measurements = 0, calibrations = 0, skipped = 0;
        var warnings = new List<string>();

        if (Directory.Exists(measurementsDirectory))
        {
            foreach (string file in Directory.EnumerateFiles(measurementsDirectory, "*.json"))
            {
                try
                {
                    string json = File.ReadAllText(file);
                    var record = JsonSerializer.Deserialize<MeasurementResult>(json, DataJson.Indented);
                    if (record is null) { skipped++; continue; }
                    if (measurementRepo.InsertIfMissing(record)) measurements++;
                }
                catch (Exception ex)
                {
                    skipped++;
                    warnings.Add($"Skipped measurement file '{Path.GetFileName(file)}': {ex.Message}");
                }
            }
        }

        if (Directory.Exists(calibrationsDirectory))
        {
            foreach (string file in Directory.EnumerateFiles(calibrationsDirectory, "*.json"))
            {
                try
                {
                    string json = File.ReadAllText(file);
                    var profile = JsonSerializer.Deserialize<CalibrationProfile>(json, DataJson.Indented);
                    if (profile is null) { skipped++; continue; }
                    if (calibrationRepo.InsertIfMissing(profile)) calibrations++;
                }
                catch (Exception ex)
                {
                    skipped++;
                    warnings.Add($"Skipped calibration file '{Path.GetFileName(file)}': {ex.Message}");
                }
            }
        }

        return new LegacyMigrationResult(measurements, calibrations, skipped, warnings);
    }
}
