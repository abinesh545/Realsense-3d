using System.Text.Json;
using System.Text.Json.Serialization;
using DimensioningStudio.Core.Data;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Data;

/// <summary>
/// File-backed JSON implementation of IMeasurementRepository for Phase 5 saves.
/// Phase 7 replaces/migrates this cleanly to SQLite EF Core behind the exact same IMeasurementRepository contract.
/// </summary>
public sealed class JsonMeasurementRepository : IMeasurementRepository
{
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        WriteIndented = true,
        IncludeFields = true,
        Converters = { new JsonStringEnumConverter() }
    };

    private readonly string _directory;

    public JsonMeasurementRepository(string? directory = null)
    {
        _directory = directory ?? Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "DimensioningStudio",
            "measurements");
        Directory.CreateDirectory(_directory);
    }

    public async Task<IReadOnlyList<MeasurementResult>> GetRecentAsync(int limit = 100, CancellationToken cancellationToken = default)
    {
        var results = new List<MeasurementResult>();
        if (!Directory.Exists(_directory)) return results;

        foreach (var file in Directory.EnumerateFiles(_directory, "*.json"))
        {
            try
            {
                string json = await File.ReadAllTextAsync(file, cancellationToken).ConfigureAwait(false);
                var record = JsonSerializer.Deserialize<MeasurementResult>(json, JsonOptions);
                if (record is not null) results.Add(record);
            }
            catch
            {
                // Skip unreadable records safely.
            }
        }

        return results
            .OrderByDescending(r => r.TimestampUtc)
            .Take(Math.Max(1, limit))
            .ToList();
    }

    public async Task SaveAsync(MeasurementResult result, CancellationToken cancellationToken = default)
    {
        Directory.CreateDirectory(_directory);
        string path = Path.Combine(_directory, $"{result.MeasurementId:N}.json");
        string json = JsonSerializer.Serialize(result, JsonOptions);
        await File.WriteAllTextAsync(path, json, cancellationToken).ConfigureAwait(false);
    }

    public Task DeleteAsync(Guid measurementId, CancellationToken cancellationToken = default)
    {
        string path = Path.Combine(_directory, $"{measurementId:N}.json");
        if (File.Exists(path)) File.Delete(path);
        return Task.CompletedTask;
    }
}
