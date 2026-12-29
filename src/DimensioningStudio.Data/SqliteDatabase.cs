using System.Text.Json;
using System.Text.Json.Serialization;
using Microsoft.Data.Sqlite;

namespace DimensioningStudio.Data;

/// <summary>
/// Shared JSON options for SQLite payload columns and legacy JSON migration.
/// </summary>
internal static class DataJson
{
    public static readonly JsonSerializerOptions Compact = new()
    {
        WriteIndented = false,
        IncludeFields = true,
        Converters = { new JsonStringEnumConverter() }
    };

    public static readonly JsonSerializerOptions Indented = new()
    {
        WriteIndented = true,
        IncludeFields = true,
        Converters = { new JsonStringEnumConverter() }
    };
}

/// <summary>
/// Owns the SQLite database file, schema creation/migration and connection creation.
/// All repositories share one instance so the schema is initialized exactly once.
/// </summary>
public sealed class SqliteDatabase
{
    public const int SchemaVersion = 1;

    public string DatabasePath { get; }
    public string ConnectionString { get; }

    public SqliteDatabase(string databasePath)
    {
        if (string.IsNullOrWhiteSpace(databasePath))
            throw new ArgumentException("Database path must not be empty.", nameof(databasePath));

        DatabasePath = Path.GetFullPath(databasePath);
        string? dir = Path.GetDirectoryName(DatabasePath);
        if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);

        ConnectionString = new SqliteConnectionStringBuilder
        {
            DataSource = DatabasePath,
            Mode = SqliteOpenMode.ReadWriteCreate,
            Cache = SqliteCacheMode.Shared
        }.ToString();

        Initialize();
    }

    public SqliteConnection OpenConnection()
    {
        var connection = new SqliteConnection(ConnectionString);
        connection.Open();
        using var pragma = connection.CreateCommand();
        pragma.CommandText = "PRAGMA busy_timeout = 5000;";
        pragma.ExecuteNonQuery();
        return connection;
    }

    public void Initialize()
    {
        using var connection = OpenConnection();

        using (var wal = connection.CreateCommand())
        {
            wal.CommandText = "PRAGMA journal_mode = WAL;";
            wal.ExecuteNonQuery();
        }

        using var cmd = connection.CreateCommand();
        cmd.CommandText = """
            CREATE TABLE IF NOT EXISTS schema_info (
                key   TEXT PRIMARY KEY,
                value TEXT NOT NULL
            );

            CREATE TABLE IF NOT EXISTS measurements (
                id                    TEXT PRIMARY KEY,
                timestamp_utc         TEXT NOT NULL,
                category              TEXT NOT NULL,
                mode                  TEXT NOT NULL,
                length_mm             REAL NOT NULL,
                width_mm              REAL NOT NULL,
                height_mm             REAL NOT NULL,
                volume_litres         REAL NOT NULL,
                main_body_length_mm   REAL NULL,
                main_body_width_mm    REAL NULL,
                main_body_height_mm   REAL NULL,
                camera_serial         TEXT NOT NULL,
                calibration_profile_id TEXT NULL,
                valid_depth_pct       REAL NOT NULL,
                is_valid              INTEGER NOT NULL,
                is_ai_segmented       INTEGER NOT NULL DEFAULT 0,
                operator_corrected    INTEGER NOT NULL DEFAULT 0,
                segmentation_backend  TEXT NULL,
                object_point_count    INTEGER NOT NULL DEFAULT 0,
                rgb_snapshot_path     TEXT NULL,
                depth_snapshot_path   TEXT NULL,
                point_cloud_path      TEXT NULL,
                payload_json          TEXT NOT NULL
            );

            CREATE INDEX IF NOT EXISTS ix_measurements_timestamp ON measurements (timestamp_utc DESC);
            CREATE INDEX IF NOT EXISTS ix_measurements_category  ON measurements (category);

            CREATE TABLE IF NOT EXISTS calibrations (
                id            TEXT PRIMARY KEY,
                name          TEXT NOT NULL,
                camera_serial TEXT NOT NULL,
                created_utc   TEXT NOT NULL,
                status        TEXT NOT NULL,
                payload_json  TEXT NOT NULL
            );

            CREATE INDEX IF NOT EXISTS ix_calibrations_camera ON calibrations (camera_serial, created_utc DESC);
            """;
        cmd.ExecuteNonQuery();

        using var version = connection.CreateCommand();
        version.CommandText = """
            INSERT INTO schema_info (key, value) VALUES ('schema_version', $v)
            ON CONFLICT(key) DO UPDATE SET value = excluded.value;
            """;
        version.Parameters.AddWithValue("$v", SchemaVersion.ToString());
        version.ExecuteNonQuery();
    }
}
