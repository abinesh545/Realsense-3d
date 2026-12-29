using System.Diagnostics;

namespace DimensioningStudio.App.Services;

/// <summary>Implemented by page view-models that should only do live-frame work while their page is visible.</summary>
public interface IPageLifecycle
{
    void OnNavigatedTo();
    void OnNavigatedFrom();
}

/// <summary>
/// Gate for live-frame rendering: lets a frame through only while the page is visible, no faster than
/// <see cref="MinIntervalMs"/>, and never while a previous render is still pending on the UI thread.
/// This keeps the dispatcher free: previously every page rendered every 30 fps frame (and the hidden 3D
/// viewer generated point clouds), which starved the UI thread and froze the app.
/// </summary>
public sealed class LiveFrameGate
{
    private readonly Stopwatch _clock = Stopwatch.StartNew();
    private long _lastTicks = long.MinValue / 2;
    private int _pending;
    private volatile bool _active;

    public LiveFrameGate(int minIntervalMs) => MinIntervalMs = minIntervalMs;

    public int MinIntervalMs { get; }
    public bool IsActive => _active;

    public void SetActive(bool active)
    {
        _active = active;
        if (!active) Interlocked.Exchange(ref _pending, 0);
        else _lastTicks = long.MinValue / 2;
    }

    /// <summary>Returns true when the caller should render this frame; it must then call <see cref="Complete"/>.</summary>
    public bool TryEnter()
    {
        if (!_active) return false;
        long now = _clock.ElapsedMilliseconds;
        if (now - Interlocked.Read(ref _lastTicks) < MinIntervalMs) return false;
        if (Interlocked.Exchange(ref _pending, 1) == 1) return false;
        Interlocked.Exchange(ref _lastTicks, now);
        return true;
    }

    public void Complete() => Interlocked.Exchange(ref _pending, 0);
}
