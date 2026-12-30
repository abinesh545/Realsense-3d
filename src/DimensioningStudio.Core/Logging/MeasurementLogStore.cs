using System.Text.Json;
using System.Text.Json.Serialization;

namespace DimensioningStudio.Core.Logging;

/// <summary>
/// File-based measurement log. Every measurement gets its own folder
/// <c>&lt;root&gt;/yyyy-MM/yyyyMMdd_HHmmss_&lt;id&gt;/</c> holding <c>entry.json</c> and one PLY point cloud per method,
/// so a log folder can be copied, zipped or opened by hand. Thread-safe.
/// </summary>
public sealed class MeasurementLogStore
{
    public const string EntryFileName = "entry.json";

    public static readonly JsonSerializerOptions JsonOptions = new()
    {
        WriteIndented = true,
        NumberHandling = JsonNumberHandling.AllowNamedFloatingPointLiterals,
        Converters = { new JsonStringEnumConverter() }
    };

    private readonly object _lock = new();
    private readonly Dictionary<Guid, (MeasurementLogEntry Entry, string Folder)> _entries = [];
    private bool _loaded;

    public MeasurementLogStore(string rootFolder) => RootFolder = Path.GetFullPath(rootFolder);

    public string RootFolder { get; }

    public event EventHandler? Changed;

    /// <summary>All entries, newest first.</summary>
    public IReadOnlyList<MeasurementLogEntry> Entries
    {
        get
        {
            EnsureLoaded();
            lock (_lock) return _entries.Values.Select(e => e.Entry).OrderByDescending(e => e.TimestampUtc).ToList();
        }
    }

    public string? FolderOf(Guid id)
    {
        EnsureLoaded();
        lock (_lock) return _entries.TryGetValue(id, out var e) ? e.Folder : null;
    }

    /// <summary>Absolute path of a method's point cloud, or null when none was saved / the file is gone.</summary>
    public string? PointCloudPath(MeasurementLogEntry entry, MethodLogRecord method)
    {
        if (method.PointCloudFile is null || FolderOf(entry.Id) is not { } folder) return null;
        string p = Path.Combine(folder, method.PointCloudFile);
        return File.Exists(p) ? p : null;
    }

    /// <summary>
    /// Stores a new entry. <paramref name="clouds"/> maps a method to its object point cloud; each is written as
    /// <c>&lt;method&gt;.ply</c> and linked from the method record.
    /// </summary>
    public string Add(MeasurementLogEntry entry, IReadOnlyDictionary<LoggedMethod, LoggedPointCloud>? clouds = null)
    {
        EnsureLoaded();
        var local = entry.TimestampUtc.ToLocalTime();
        string folder = Path.Combine(RootFolder, local.ToString("yyyy-MM"), $"{local:yyyyMMdd_HHmmss}_{entry.Id.ToString("N")[..8]}");
        Directory.CreateDirectory(folder);
        if (clouds is not null)
        {
            foreach (var (method, cloud) in clouds)
            {
                if (entry.Method(method) is not { } rec || cloud.Count == 0) continue;
                string file = $"{method.ToString().ToLowerInvariant()}.ply";
                PointCloudFile.WritePly(Path.Combine(folder, file), cloud, $"{entry.ObjectCategory} | {rec.MethodName} | {entry.TimestampUtc:O}");
                rec.PointCloudFile = file;
                rec.PointCloudPoints = cloud.Count;
            }
        }
        // The combined final answer is built from the fused cloud: link it instead of storing it twice.
        if (entry.Method(LoggedMethod.CombinedFinal) is { PointCloudFile: null } final &&
            entry.Method(LoggedMethod.Combined) is { PointCloudFile: { } fusedFile } fused)
        {
            final.PointCloudFile = fusedFile;
            final.PointCloudPoints = fused.PointCloudPoints;
        }
        WriteEntry(folder, entry);
        lock (_lock) _entries[entry.Id] = (entry, folder);
        Changed?.Invoke(this, EventArgs.Empty);
        return folder;
    }

    /// <summary>Saves edited annotations (note, tags, known dimensions) of an existing entry.</summary>
    public void Update(MeasurementLogEntry entry)
    {
        string? folder = FolderOf(entry.Id) ?? throw new InvalidOperationException("The log entry no longer exists.");
        WriteEntry(folder, entry);
        lock (_lock) _entries[entry.Id] = (entry, folder);
        Changed?.Invoke(this, EventArgs.Empty);
    }

    /// <summary>Deletes entries and their point clouds.</summary>
    public void Delete(IEnumerable<Guid> ids)
    {
        EnsureLoaded();
        foreach (var id in ids.ToList())
        {
            string? folder;
            lock (_lock)
            {
                if (!_entries.Remove(id, out var e)) continue;
                folder = e.Folder;
            }
            if (Directory.Exists(folder)) Directory.Delete(folder, recursive: true);
        }
        Changed?.Invoke(this, EventArgs.Empty);
    }

    /// <summary>Re-reads the folder (e.g. after copying logs from another PC into it).</summary>
    public void Reload()
    {
        lock (_lock)
        {
            _entries.Clear();
            _loaded = false;
        }
        EnsureLoaded();
        Changed?.Invoke(this, EventArgs.Empty);
    }

    private void EnsureLoaded()
    {
        lock (_lock)
        {
            if (_loaded) return;
            _loaded = true;
            if (!Directory.Exists(RootFolder)) return;
            foreach (var file in Directory.EnumerateFiles(RootFolder, EntryFileName, SearchOption.AllDirectories))
            {
                try
                {
                    var e = JsonSerializer.Deserialize<MeasurementLogEntry>(File.ReadAllText(file), JsonOptions);
                    if (e is not null) _entries[e.Id] = (e, Path.GetDirectoryName(file)!);
                }
                catch (Exception ex) when (ex is JsonException or IOException or UnauthorizedAccessException)
                {
                    // A damaged entry must not hide the rest of the log.
                }
            }
        }
    }

    private static void WriteEntry(string folder, MeasurementLogEntry entry)
    {
        string path = Path.Combine(folder, EntryFileName);
        string temp = path + ".tmp";
        File.WriteAllText(temp, JsonSerializer.Serialize(entry, JsonOptions));
        File.Move(temp, path, overwrite: true);
    }
}
