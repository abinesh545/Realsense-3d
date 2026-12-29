using System.Text.Json;
using System.Text.Json.Serialization;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Data;

namespace DimensioningStudio.Data;

/// <summary>
/// File-backed JSON implementation of ICalibrationRepository for Phase 3.
/// Will be supplemented/replaced by SQLite EF Core in Phase 7 without changing UI or Measurement code.
/// </summary>
public sealed class JsonCalibrationRepository : ICalibrationRepository
{
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() }
    };

    private readonly string _directory;

    public JsonCalibrationRepository(string? directory = null)
    {
        _directory = directory ?? Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "DimensioningStudio",
            "calibrations");
        Directory.CreateDirectory(_directory);
    }

    public async Task<IReadOnlyList<CalibrationProfile>> GetAllAsync(CancellationToken cancellationToken = default)
    {
        var results = new List<CalibrationProfile>();
        if (!Directory.Exists(_directory)) return results;

        foreach (var file in Directory.EnumerateFiles(_directory, "*.json"))
        {
            try
            {
                string json = await File.ReadAllTextAsync(file, cancellationToken).ConfigureAwait(false);
                var profile = JsonSerializer.Deserialize<CalibrationProfile>(json, JsonOptions);
                if (profile is not null) results.Add(profile);
            }
            catch
            {
                // Skip unreadable/corrupt profile files safely.
            }
        }

        return results.OrderByDescending(p => p.CreatedUtc).ToList();
    }

    public async Task<CalibrationProfile?> GetLatestForCameraAsync(string serialNumber, CancellationToken cancellationToken = default)
    {
        var all = await GetAllAsync(cancellationToken).ConfigureAwait(false);
        return all.FirstOrDefault(p =>
            string.Equals(p.CameraSerialNumber, serialNumber, StringComparison.OrdinalIgnoreCase));
    }

    public async Task SaveAsync(CalibrationProfile profile, CancellationToken cancellationToken = default)
    {
        Directory.CreateDirectory(_directory);
        string path = Path.Combine(_directory, $"{profile.Id:N}.json");
        string json = JsonSerializer.Serialize(profile, JsonOptions);
        await File.WriteAllTextAsync(path, json, cancellationToken).ConfigureAwait(false);
    }
}
