using System.Globalization;
using System.Text.Json;
using DimensioningStudio.Core.Data;
using DimensioningStudio.Core.Measurement;
using Microsoft.Data.Sqlite;

namespace DimensioningStudio.Data;

/// <summary>
/// SQLite implementation of <see cref="IMeasurementRepository"/>.
/// Key scalar fields are stored in indexed columns for ordering/filtering while the complete
/// <see cref="MeasurementResult"/> (bounding box corners, quality report, notes) is stored as JSON payload.
/// </summary>
public sealed class SqliteMeasurementRepository : IMeasurementRepository
{
    private const string SelectColumns =
        "id, timestamp_utc, category, mode, length_mm, width_mm, height_mm, volume_litres, " +
        "main_body_length_mm, main_body_width_mm, main_body_height_mm, camera_serial, calibration_profile_id, " +
        "valid_depth_pct, is_valid, is_ai_segmented, operator_corrected, segmentation_backend, object_point_count, " +
        "rgb_snapshot_path, depth_snapshot_path, point_cloud_path, payload_json";

    private readonly SqliteDatabase _db;

    public SqliteMeasurementRepository(SqliteDatabase database) => _db = database;

    public SqliteMeasurementRepository(string databasePath) : this(new SqliteDatabase(databasePath)) { }

    public SqliteDatabase Database => _db;

    public Task SaveAsync(MeasurementResult result, CancellationToken cancellationToken = default)
    {
        SaveCore(result, ignoreIfExists: false);
        return Task.CompletedTask;
    }

    /// <summary>Inserts the record only when its id is not present yet (used by legacy migration).</summary>
    public bool InsertIfMissing(MeasurementResult result) => SaveCore(result, ignoreIfExists: true);

    private bool SaveCore(MeasurementResult result, bool ignoreIfExists)
    {
        using var connection = _db.OpenConnection();
        using var cmd = connection.CreateCommand();
        string conflictClause = ignoreIfExists
            ? string.Empty
            : """
              ON CONFLICT(id) DO UPDATE SET
                  timestamp_utc = excluded.timestamp_utc,
                  category = excluded.category,
                  mode = excluded.mode,
                  length_mm = excluded.length_mm,
                  width_mm = excluded.width_mm,
                  height_mm = excluded.height_mm,
                  volume_litres = excluded.volume_litres,
                  main_body_length_mm = excluded.main_body_length_mm,
                  main_body_width_mm = excluded.main_body_width_mm,
                  main_body_height_mm = excluded.main_body_height_mm,
                  camera_serial = excluded.camera_serial,
                  calibration_profile_id = excluded.calibration_profile_id,
                  valid_depth_pct = excluded.valid_depth_pct,
                  is_valid = excluded.is_valid,
                  is_ai_segmented = excluded.is_ai_segmented,
                  operator_corrected = excluded.operator_corrected,
                  segmentation_backend = excluded.segmentation_backend,
                  object_point_count = excluded.object_point_count,
                  rgb_snapshot_path = excluded.rgb_snapshot_path,
                  depth_snapshot_path = excluded.depth_snapshot_path,
                  point_cloud_path = excluded.point_cloud_path,
                  payload_json = excluded.payload_json
              """;
        string verb = ignoreIfExists ? "INSERT OR IGNORE INTO" : "INSERT INTO";
        cmd.CommandText = $"""
            {verb} measurements (
                id, timestamp_utc, category, mode, length_mm, width_mm, height_mm, volume_litres,
                main_body_length_mm, main_body_width_mm, main_body_height_mm, camera_serial, calibration_profile_id,
                valid_depth_pct, is_valid, is_ai_segmented, operator_corrected, segmentation_backend, object_point_count,
                rgb_snapshot_path, depth_snapshot_path, point_cloud_path, payload_json)
            VALUES (
                $id, $timestamp, $category, $mode, $length, $width, $height, $volume,
                $mbLength, $mbWidth, $mbHeight, $serial, $calId,
                $validPct, $isValid, $isAi, $corrected, $backend, $points,
                $rgb, $depth, $cloud, $payload)
            {conflictClause};
            """;

        cmd.Parameters.AddWithValue("$id", result.MeasurementId.ToString("N"));
        cmd.Parameters.AddWithValue("$timestamp", result.TimestampUtc.ToUniversalTime().ToString("O", CultureInfo.InvariantCulture));
        cmd.Parameters.AddWithValue("$category", result.ObjectCategory);
        cmd.Parameters.AddWithValue("$mode", result.Mode.ToString());
        cmd.Parameters.AddWithValue("$length", result.LengthMm);
        cmd.Parameters.AddWithValue("$width", result.WidthMm);
        cmd.Parameters.AddWithValue("$height", result.HeightMm);
        cmd.Parameters.AddWithValue("$volume", result.BoundingBoxVolumeLitres);
        cmd.Parameters.AddWithValue("$mbLength", (object?)result.MainBody?.LengthMm ?? DBNull.Value);
        cmd.Parameters.AddWithValue("$mbWidth", (object?)result.MainBody?.WidthMm ?? DBNull.Value);
        cmd.Parameters.AddWithValue("$mbHeight", (object?)result.MainBody?.HeightMm ?? DBNull.Value);
        cmd.Parameters.AddWithValue("$serial", result.CameraSerialNumber ?? string.Empty);
        cmd.Parameters.AddWithValue("$calId", (object?)result.CalibrationProfileId?.ToString("N") ?? DBNull.Value);
        cmd.Parameters.AddWithValue("$validPct", result.ValidDepthPercentage);
        cmd.Parameters.AddWithValue("$isValid", result.IsValid ? 1 : 0);
        cmd.Parameters.AddWithValue("$isAi", result.IsAiSegmented ? 1 : 0);
        cmd.Parameters.AddWithValue("$corrected", result.OperatorCorrected ? 1 : 0);
        cmd.Parameters.AddWithValue("$backend", (object?)result.SegmentationBackend ?? DBNull.Value);
        cmd.Parameters.AddWithValue("$points", result.ObjectPointCount);
        cmd.Parameters.AddWithValue("$rgb", (object?)result.RgbSnapshotPath ?? DBNull.Value);
        cmd.Parameters.AddWithValue("$depth", (object?)result.DepthSnapshotPath ?? DBNull.Value);
        cmd.Parameters.AddWithValue("$cloud", (object?)result.PointCloudPath ?? DBNull.Value);
        cmd.Parameters.AddWithValue("$payload", JsonSerializer.Serialize(result, DataJson.Compact));

        int affected = cmd.ExecuteNonQuery();
        return affected > 0;
    }

    public Task<IReadOnlyList<MeasurementResult>> GetRecentAsync(int limit = 100, CancellationToken cancellationToken = default)
    {
        var results = new List<MeasurementResult>();
        using var connection = _db.OpenConnection();
        using var cmd = connection.CreateCommand();
        cmd.CommandText = $"""
            SELECT {SelectColumns}
            FROM measurements
            ORDER BY timestamp_utc DESC, id DESC
            LIMIT $limit;
            """;
        cmd.Parameters.AddWithValue("$limit", Math.Max(1, limit));

        using var reader = cmd.ExecuteReader();
        while (reader.Read())
        {
            var record = ReadRecord(reader);
            if (record is not null) results.Add(record);
        }

        return Task.FromResult<IReadOnlyList<MeasurementResult>>(results);
    }

    public Task DeleteAsync(Guid measurementId, CancellationToken cancellationToken = default)
    {
        using var connection = _db.OpenConnection();
        using var cmd = connection.CreateCommand();
        cmd.CommandText = "DELETE FROM measurements WHERE id = $id;";
        cmd.Parameters.AddWithValue("$id", measurementId.ToString("N"));
        cmd.ExecuteNonQuery();
        return Task.CompletedTask;
    }

    private static MeasurementResult? ReadRecord(SqliteDataReader reader)
    {
        try
        {
            string payload = reader.GetString(22);
            var record = JsonSerializer.Deserialize<MeasurementResult>(payload, DataJson.Compact);
            if (record is not null) return record;
        }
        catch
        {
            // Payload is unreadable — fall through to scalar column reconstruction below.
        }

        try
        {
            Guid id = Guid.ParseExact(reader.GetString(0), "N");
            var timestamp = DateTimeOffset.Parse(reader.GetString(1), CultureInfo.InvariantCulture, DateTimeStyles.RoundtripKind);
            string category = reader.GetString(2);
            var mode = Enum.TryParse<MeasurementMode>(reader.GetString(3), out var m) ? m : MeasurementMode.ExternalDimensions;
            double length = reader.GetDouble(4);
            double width = reader.GetDouble(5);
            double height = reader.GetDouble(6);
            string serial = reader.GetString(11);
            Guid? calId = reader.IsDBNull(12) ? null : Guid.ParseExact(reader.GetString(12), "N");
            double validPct = reader.GetDouble(13);
            bool isValid = reader.GetInt64(14) != 0;
            bool isAi = reader.GetInt64(15) != 0;
            bool corrected = reader.GetInt64(16) != 0;
            string? backend = reader.IsDBNull(17) ? null : reader.GetString(17);
            int points = (int)reader.GetInt64(18);
            string? rgb = reader.IsDBNull(19) ? null : reader.GetString(19);
            string? depth = reader.IsDBNull(20) ? null : reader.GetString(20);
            string? cloud = reader.IsDBNull(21) ? null : reader.GetString(21);

            MainBodyDimensions? mainBody = null;
            if (!reader.IsDBNull(8) && !reader.IsDBNull(9) && !reader.IsDBNull(10))
            {
                mainBody = new MainBodyDimensions(reader.GetDouble(8), reader.GetDouble(9), reader.GetDouble(10), 0, 0);
            }

            return new MeasurementResult(
                id, timestamp, category, mode, length, width, height, serial, calId, validPct, isValid,
                "Recovered from SQLite scalar columns (JSON payload was unreadable).",
                BoundingBox: null, Quality: null, ObjectPointCount: points,
                RgbSnapshotPath: rgb, DepthSnapshotPath: depth, PointCloudPath: cloud,
                MainBody: mainBody, SegmentationBackend: backend, IsAiSegmented: isAi, OperatorCorrected: corrected);
        }
        catch
        {
            return null;
        }
    }
}
