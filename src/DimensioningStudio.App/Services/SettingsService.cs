using System.IO;
using System.Text.Json;
using System.Text.Json.Serialization;
using DimensioningStudio.Core.Configuration;

namespace DimensioningStudio.App.Services;

/// <summary>
/// Persists AppSettings as readable JSON under %LocalAppData%\DimensioningStudio\settings.json
/// (falls back cleanly to defaults if corrupt or missing).
/// </summary>
public sealed class SettingsService : ISettingsService
{
    private static readonly JsonSerializerOptions JsonOptions = new()
    {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() }
    };

    private readonly string _settingsPath;

    public SettingsService()
    {
        string baseDir = Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "DimensioningStudio");
        Directory.CreateDirectory(baseDir);
        _settingsPath = Path.Combine(baseDir, "settings.json");
        Current = LoadSync();
    }

    public AppSettings Current { get; private set; }
    public event EventHandler<AppSettings>? SettingsChanged;

    public Task LoadAsync(CancellationToken cancellationToken = default)
    {
        Current = LoadSync();
        SettingsChanged?.Invoke(this, Current);
        return Task.CompletedTask;
    }

    public async Task SaveAsync(AppSettings settings, CancellationToken cancellationToken = default)
    {
        string json = JsonSerializer.Serialize(settings, JsonOptions);
        await File.WriteAllTextAsync(_settingsPath, json, cancellationToken).ConfigureAwait(false);
        Current = settings;
        SettingsChanged?.Invoke(this, settings);
    }

    private AppSettings LoadSync()
    {
        try
        {
            if (File.Exists(_settingsPath))
            {
                string json = File.ReadAllText(_settingsPath);
                var loaded = JsonSerializer.Deserialize<AppSettings>(json, JsonOptions) ?? new AppSettings();
                // Settings saved before the Depth Anything 3 upgrade still point at the bundled V2 model: move them
                // to the bundled DA3 model. A custom (non-default) path is left alone.
                if (string.Equals(loaded.DepthAnythingModelPath?.Replace('\\', '/'), AppSettings.LegacyDepthAnythingV2ModelPath, StringComparison.OrdinalIgnoreCase))
                    loaded.DepthAnythingModelPath = AppSettings.DefaultDepthAnythingModelPath;
                return loaded;
            }
        }
        catch
        {
            // Fall back to safe defaults.
        }
        return new AppSettings();
    }
}
