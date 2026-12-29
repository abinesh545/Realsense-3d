using DimensioningStudio.Core.Calibration;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Holds one world calibration per camera serial and exposes the active (primary) camera's profile.
/// With a single camera it behaves exactly like the former single-profile holder.
/// </summary>
public sealed class ActiveCalibrationService : IActiveCalibrationService
{
    private readonly object _sync = new();
    private readonly Dictionary<string, CalibrationProfile> _profiles = new(StringComparer.OrdinalIgnoreCase);
    private string? _selectedSerial;

    public CalibrationProfile? ActiveProfile { get; private set; }
    public event EventHandler<CalibrationProfile?>? ActiveProfileChanged;
    public event EventHandler? ProfilesChanged;

    public IReadOnlyDictionary<string, CalibrationProfile> ProfilesByCamera
    {
        get { lock (_sync) return new Dictionary<string, CalibrationProfile>(_profiles, StringComparer.OrdinalIgnoreCase); }
    }

    public CalibrationProfile? GetProfile(string? serialNumber)
    {
        if (string.IsNullOrEmpty(serialNumber)) return null;
        lock (_sync) return _profiles.TryGetValue(serialNumber, out var p) ? p : null;
    }

    public void SetActiveProfile(CalibrationProfile? profile)
    {
        lock (_sync)
        {
            if (profile is not null && !string.IsNullOrEmpty(profile.CameraSerialNumber))
            {
                _profiles[profile.CameraSerialNumber] = profile;
            }
            else if (profile is null && ActiveProfile is not null && !string.IsNullOrEmpty(ActiveProfile.CameraSerialNumber))
            {
                _profiles.Remove(ActiveProfile.CameraSerialNumber);
            }
            ActiveProfile = profile;
        }
        ActiveProfileChanged?.Invoke(this, profile);
        ProfilesChanged?.Invoke(this, EventArgs.Empty);
    }

    public void SetProfile(string serialNumber, CalibrationProfile? profile)
    {
        bool activeChanged;
        lock (_sync)
        {
            if (profile is null) _profiles.Remove(serialNumber);
            else _profiles[serialNumber] = profile;

            activeChanged = _selectedSerial is null
                ? ActiveProfile is null && profile is not null
                : string.Equals(_selectedSerial, serialNumber, StringComparison.OrdinalIgnoreCase);
            if (activeChanged) ActiveProfile = profile;
        }
        if (activeChanged) ActiveProfileChanged?.Invoke(this, profile);
        ProfilesChanged?.Invoke(this, EventArgs.Empty);
    }

    public void SelectCamera(string? serialNumber)
    {
        CalibrationProfile? next;
        lock (_sync)
        {
            _selectedSerial = serialNumber;
            if (serialNumber is null) return;
            if (_profiles.TryGetValue(serialNumber, out var p)) next = p;
            else if (ActiveProfile is not null &&
                     !string.IsNullOrEmpty(ActiveProfile.CameraSerialNumber) &&
                     !string.Equals(ActiveProfile.CameraSerialNumber, serialNumber, StringComparison.OrdinalIgnoreCase))
                next = null; // another camera's pose is not valid for this one
            else return;

            if (ReferenceEquals(next, ActiveProfile)) return;
            ActiveProfile = next;
        }
        ActiveProfileChanged?.Invoke(this, next);
    }
}
