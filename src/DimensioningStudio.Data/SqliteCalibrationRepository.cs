using System.Globalization;
using System.Text.Json;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Data;
using Microsoft.Data.Sqlite;

namespace DimensioningStudio.Data;

/// <summary>
/// SQLite implementation of <see cref="ICalibrationRepository"/>.
/// Indexed scalar columns (camera serial, creation time, status) with the full profile stored as JSON payload.
/// </summary>
public sealed class SqliteCalibrationRepository : ICalibrationRepository
{
    private readonly SqliteDatabase _db;

    public SqliteCalibrationRepository(SqliteDatabase database) => _db = database;

    public SqliteCalibrationRepository(string databasePath) : this(new SqliteDatabase(databasePath)) { }

    public Task<IReadOnlyList<CalibrationProfile>> GetAllAsync(CancellationToken cancellationToken = default)
    {
        var results = new List<CalibrationProfile>();
        using var connection = _db.OpenConnection();
        using var cmd = connection.CreateCommand();
        cmd.CommandText = "SELECT payload_json FROM calibrations ORDER BY created_utc DESC, id DESC;";
        using var reader = cmd.ExecuteReader();
        while (reader.Read())
        {
            var profile = TryDeserialize(reader.GetString(0));
            if (profile is not null) results.Add(profile);
        }
        return Task.FromResult<IReadOnlyList<CalibrationProfile>>(results);
    }

    public Task<CalibrationProfile?> GetLatestForCameraAsync(string serialNumber, CancellationToken cancellationToken = default)
    {
        using var connection = _db.OpenConnection();
        using var cmd = connection.CreateCommand();
        cmd.CommandText = """
            SELECT payload_json FROM calibrations
            WHERE camera_serial = $serial COLLATE NOCASE
            ORDER BY created_utc DESC, id DESC
            LIMIT 1;
            """;
        cmd.Parameters.AddWithValue("$serial", serialNumber ?? string.Empty);
        object? payload = cmd.ExecuteScalar();
        return Task.FromResult(payload is string json ? TryDeserialize(json) : null);
    }

    public Task SaveAsync(CalibrationProfile profile, CancellationToken cancellationToken = default)
    {
        SaveCore(profile, ignoreIfExists: false);
        return Task.CompletedTask;
    }

    /// <summary>Inserts the profile only when its id is not present yet (used by legacy migration).</summary>
    public bool InsertIfMissing(CalibrationProfile profile) => SaveCore(profile, ignoreIfExists: true);

    private bool SaveCore(CalibrationProfile profile, bool ignoreIfExists)
    {
        using var connection = _db.OpenConnection();
        using var cmd = connection.CreateCommand();
        string verb = ignoreIfExists ? "INSERT OR IGNORE INTO" : "INSERT INTO";
        string conflict = ignoreIfExists
            ? string.Empty
            : """
              ON CONFLICT(id) DO UPDATE SET
                  name = excluded.name,
                  camera_serial = excluded.camera_serial,
                  created_utc = excluded.created_utc,
                  status = excluded.status,
                  payload_json = excluded.payload_json
              """;
        cmd.CommandText = $"""
            {verb} calibrations (id, name, camera_serial, created_utc, status, payload_json)
            VALUES ($id, $name, $serial, $created, $status, $payload)
            {conflict};
            """;
        cmd.Parameters.AddWithValue("$id", profile.Id.ToString("N"));
        cmd.Parameters.AddWithValue("$name", profile.Name ?? string.Empty);
        cmd.Parameters.AddWithValue("$serial", profile.CameraSerialNumber ?? string.Empty);
        cmd.Parameters.AddWithValue("$created", profile.CreatedUtc.ToUniversalTime().ToString("O", CultureInfo.InvariantCulture));
        cmd.Parameters.AddWithValue("$status", profile.Status.ToString());
        cmd.Parameters.AddWithValue("$payload", JsonSerializer.Serialize(profile, DataJson.Compact));
        return cmd.ExecuteNonQuery() > 0;
    }

    private static CalibrationProfile? TryDeserialize(string json)
    {
        try
        {
            return JsonSerializer.Deserialize<CalibrationProfile>(json, DataJson.Compact);
        }
        catch
        {
            return null;
        }
    }
}
