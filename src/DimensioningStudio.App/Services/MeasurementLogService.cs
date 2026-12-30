using System.IO;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Logging;
using DimensioningStudio.Measurement.Logging;

namespace DimensioningStudio.App.Services;

/// <summary>
/// Records every measurement of every page into the measurement log (in the background, so measuring never waits
/// for the disk). Shared by Measurement Studio, the Depth Anything V3 page, the DA V3 + RealSense Fusion page and the
/// Measurement Log page.
/// </summary>
public interface IMeasurementLogService
{
    MeasurementLogStore Store { get; }
    bool Enabled { get; }
    bool SavePointClouds { get; }
    string? LastError { get; }

    /// <summary>Raised (on a worker thread) after an entry was written.</summary>
    event EventHandler<MeasurementLogEntry>? EntryLogged;

    /// <summary>Raised when a switch or the last error changed.</summary>
    event EventHandler? StateChanged;

    void SetEnabled(bool enabled);
    void SetSavePointClouds(bool save);

    /// <summary>Builds and stores an entry in the background when logging is on. Never throws.</summary>
    void Log(Func<MeasurementLogDraft> build);
}

public sealed class MeasurementLogService : IMeasurementLogService
{
    private readonly ISettingsService _settings;

    public MeasurementLogService(ISettingsService settings)
    {
        _settings = settings;
        Store = new MeasurementLogStore(ResolveFolder(settings.Current.MeasurementLogFolder));
    }

    public static string DefaultFolder =>
        Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "DimensioningStudio", "MeasurementLog");

    public static string ResolveFolder(string? configured) =>
        string.IsNullOrWhiteSpace(configured) ? DefaultFolder : Path.GetFullPath(Environment.ExpandEnvironmentVariables(configured));

    public MeasurementLogStore Store { get; }
    public bool Enabled => _settings.Current.MeasurementLogEnabled;
    public bool SavePointClouds => _settings.Current.MeasurementLogPointClouds;
    public string? LastError { get; private set; }

    public event EventHandler<MeasurementLogEntry>? EntryLogged;
    public event EventHandler? StateChanged;

    public void SetEnabled(bool enabled)
    {
        if (_settings.Current.MeasurementLogEnabled == enabled) return;
        _settings.Current.MeasurementLogEnabled = enabled;
        Persist();
    }

    public void SetSavePointClouds(bool save)
    {
        if (_settings.Current.MeasurementLogPointClouds == save) return;
        _settings.Current.MeasurementLogPointClouds = save;
        Persist();
    }

    public void Log(Func<MeasurementLogDraft> build)
    {
        if (!Enabled) return;
        bool clouds = SavePointClouds;
        _ = Task.Run(() =>
        {
            try
            {
                var draft = build();
                string folder = Store.Add(draft.Entry, clouds ? draft.Clouds : null);
                LastError = null;
                Serilog.Log.Information("Measurement logged: {Page} {Category} ({Methods}) → {Folder}",
                    draft.Entry.SourcePage, draft.Entry.ObjectCategory, string.Join(", ", draft.Entry.Methods.Select(m => m.MethodName)), folder);
                EntryLogged?.Invoke(this, draft.Entry);
            }
            catch (Exception ex)
            {
                LastError = $"Could not write the measurement log: {ex.Message}";
                Serilog.Log.Warning(ex, "Measurement log write failed.");
            }
            StateChanged?.Invoke(this, EventArgs.Empty);
        });
    }

    private void Persist()
    {
        StateChanged?.Invoke(this, EventArgs.Empty);
        _ = Task.Run(async () =>
        {
            try { await _settings.SaveAsync(_settings.Current); } catch { /* best effort */ }
        });
    }
}
