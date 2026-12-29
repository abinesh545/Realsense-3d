using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.App.Services;

/// <summary>Collects a burst of consecutive frames from the active camera.</summary>
public static class FrameCapture
{
    /// <summary>
    /// Captures <paramref name="count"/> frames after discarding <paramref name="skipFrames"/> frames. Skipping lets
    /// the D405 temporal filter settle, so a just-placed or just-moved object is not blended with the previous scene.
    /// </summary>
    public static Task<List<CapturedFrameSet>> CaptureAsync(
        ICameraManager cameraManager, int count, int skipFrames, TimeSpan timeout, CancellationToken cancellationToken = default) =>
        CaptureCoreAsync(cameraManager, serialNumber: null, count, skipFrames, timeout, cancellationToken);

    /// <summary>Same as <see cref="CaptureAsync"/> but from one specific connected camera (active or not).</summary>
    public static Task<List<CapturedFrameSet>> CaptureFromCameraAsync(
        ICameraManager cameraManager, string serialNumber, int count, int skipFrames, TimeSpan timeout, CancellationToken cancellationToken = default) =>
        CaptureCoreAsync(cameraManager, serialNumber, count, skipFrames, timeout, cancellationToken);

    private static async Task<List<CapturedFrameSet>> CaptureCoreAsync(
        ICameraManager cameraManager, string? serialNumber, int count, int skipFrames, TimeSpan timeout, CancellationToken cancellationToken)
    {
        var collected = new List<CapturedFrameSet>(count);
        var tcs = new TaskCompletionSource<bool>(TaskCreationOptions.RunContinuationsAsynchronously);
        int skipped = 0;

        void Handler(object? s, CapturedFrameSet f)
        {
            if (serialNumber is not null && !string.Equals(f.SerialNumber, serialNumber, StringComparison.OrdinalIgnoreCase))
                return;
            lock (collected)
            {
                if (skipped < skipFrames) { skipped++; return; }
                if (collected.Count >= count) return;
                collected.Add(f);
                if (collected.Count >= count) tcs.TrySetResult(true);
            }
        }

        if (serialNumber is null) cameraManager.ActiveFrameReceived += Handler;
        else cameraManager.FrameReceived += Handler;
        try
        {
            await Task.WhenAny(tcs.Task, Task.Delay(timeout, cancellationToken)).ConfigureAwait(false);
        }
        finally
        {
            if (serialNumber is null) cameraManager.ActiveFrameReceived -= Handler;
            else cameraManager.FrameReceived -= Handler;
        }

        lock (collected) return collected.ToList();
    }
}
