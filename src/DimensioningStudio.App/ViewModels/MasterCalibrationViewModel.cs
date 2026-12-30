using System.Collections.ObjectModel;
using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Data;
using DimensioningStudio.Measurement;
using DimensioningStudio.Vision.Aruco;

namespace DimensioningStudio.App.ViewModels;

/// <summary>Board choice in the drop-down: one of the printed presets, or "Custom" (edit the fields).</summary>
public sealed record BoardPresetOption(string Key, string DisplayName, string Description, ArucoBoardPreset? Preset)
{
    public const string CustomKey = "custom";
    public override string ToString() => DisplayName;
}

/// <summary>Live board detection and world-calibration result of one camera in use.</summary>
public sealed partial class CalibrationCameraTileViewModel : ObservableObject
{
    private readonly MasterCalibrationViewModel _owner;
    internal readonly LiveFrameGate Gate = new(minIntervalMs: 220);

    public CalibrationCameraTileViewModel(MasterCalibrationViewModel owner, string serial, string label, int index)
    {
        _owner = owner;
        SerialNumber = serial;
        _label = label;
        _index = index;
    }

    public string SerialNumber { get; }
    public SolidColorBrush AccentBrush => CameraIdentity.BrushFor(Index);

    [ObservableProperty] [NotifyPropertyChangedFor(nameof(AccentBrush))] private int _index;
    [ObservableProperty] private string _label;
    [ObservableProperty] private bool _isPrimary;
    [ObservableProperty] private bool _isBusy;
    [ObservableProperty] private WriteableBitmap? _liveOverlayImage;
    [ObservableProperty] private string _liveDetectionText = "Waiting for camera frames…";
    [ObservableProperty] private bool _liveBoardSolved;

    [ObservableProperty] private bool _hasPose;
    [ObservableProperty] private string _statusText = "Not calibrated yet.";
    [ObservableProperty] private string _positionText = "—";
    [ObservableProperty] private string _rotationText = "—";
    [ObservableProperty] private string _heightText = "—";
    [ObservableProperty] private string _tiltText = "—";
    [ObservableProperty] private string _depthFloorText = "—";
    [ObservableProperty] private string _detectionText = "—";
    [ObservableProperty] private string _warningsText = string.Empty;
    [ObservableProperty] private bool _hasWarnings;

    internal WorldPoseCalibration? Pose { get; set; }
    internal volatile CapturedFrameSet? LatestFrame;

    [RelayCommand] private Task CalibrateAsync() => _owner.CalibrateCamerasAsync([this]);
    [RelayCommand] private void MakePrimary() => _owner.MakePrimary(this);
}

/// <summary>
/// Master Calibration = Step 1 only: ArUco board world calibration. The board fixes the world origin, X/Y and
/// yaw; the floor (Z = 0) is then snapped to where the depth sensor actually sees the floor, so object heights
/// measured from depth are consistent with the calibration. Every camera in use is calibrated against the same
/// board, so all of them share one world frame; the primary camera's profile is what Measurement Studio uses.
/// </summary>
public sealed partial class MasterCalibrationViewModel : ObservableObject, IPageLifecycle
{
    private readonly ICameraManager _cameraManager;
    private readonly ICalibrationRepository _repository;
    private readonly IActiveCalibrationService _activeCalibration;
    private readonly ArucoBoardPoseEstimator _arucoEstimator;
    private readonly WorldCalibrationService _worldCalibration;
    private readonly ISettingsService _settings;
    private readonly Action<string> _navigate;

    private CalibrationProfile? _workingProfile;
    private bool _pageActive;
    private bool _syncingBoard;

    [ObservableProperty] private string _profileName = $"D405-ArUco-{DateTime.Now:yyyyMMdd-HHmm}";
    [ObservableProperty] private int _framesToCapture = 10;
    [ObservableProperty] private string _mountingNotes = string.Empty;

    [ObservableProperty] private bool _isBusy;
    [ObservableProperty] private bool _isLivePreviewEnabled = true;
    [ObservableProperty] private string _cameraBanner = "Switch a camera on in Camera Management to calibrate.";
    [ObservableProperty] private string _statusMessage = "Place the printed ArUco board flat on the floor where every camera can see it, then click Calibrate.";
    [ObservableProperty] private CalibrationStatus _currentStatus = CalibrationStatus.NotCalibrated;
    [ObservableProperty] private CalibrationProfile? _selectedSavedProfile;

    // ---- Board selection + definition.
    [ObservableProperty] private BoardPresetOption? _selectedBoardPreset;
    [ObservableProperty] private string _boardDescriptionText = string.Empty;
    [ObservableProperty] private bool _isCustomBoard;
    [ObservableProperty] private ArucoDictionaryKind _arucoDictionary = ArucoDictionaryKind.Dict5X5_50;
    [ObservableProperty] private int _boardMarkersX = 3;
    [ObservableProperty] private int _boardMarkersY = 4;
    [ObservableProperty] private double _boardMarkerSizeMm = 55.0;
    [ObservableProperty] private double _boardMarkerGapMm = 5.5;
    [ObservableProperty] private int _boardMinMarkers = 4;
    [ObservableProperty] private int _boardFirstMarkerId;

    // ---- Primary camera summary (kept for the single-camera flow and automated checks).
    [ObservableProperty] private WriteableBitmap? _liveOverlayImage;
    [ObservableProperty] private string _liveDetectionText = "Waiting for camera frames…";
    [ObservableProperty] private bool _liveBoardSolved;
    [ObservableProperty] private bool _hasArucoPose;
    [ObservableProperty] private string _arucoStatusText = "No world calibration yet.";
    [ObservableProperty] private string _arucoDetectionText = "—";
    [ObservableProperty] private string _arucoCameraPositionText = "—";
    [ObservableProperty] private string _arucoCameraOrientationText = "—";
    [ObservableProperty] private string _arucoCameraHeightText = "—";
    [ObservableProperty] private string _depthFloorText = "—";
    [ObservableProperty] private string _arucoBoardText = "—";
    [ObservableProperty] private string _arucoWarningsText = string.Empty;
    [ObservableProperty] private bool _hasArucoWarnings;
    [ObservableProperty] private WriteableBitmap? _arucoWorldMapImage;

    // ---- Multi-camera.
    [ObservableProperty] private int _tileColumns = 1;
    [ObservableProperty] private bool _hasTiles;
    [ObservableProperty] private bool _hasRelativePose;
    [ObservableProperty] private string _relativePoseText = string.Empty;
    [ObservableProperty] private string _calibrateButtonText = "Calibrate Camera";

    public ObservableCollection<CalibrationCameraTileViewModel> Tiles { get; } = [];
    public ObservableCollection<BoardPresetOption> BoardPresetOptions { get; } = [];

    public ObservableCollection<ArucoDictionaryKind> ArucoDictionaryOptions { get; } =
    [
        ArucoDictionaryKind.Dict5X5_50,
        ArucoDictionaryKind.Dict5X5_100,
        ArucoDictionaryKind.Dict5X5_250,
        ArucoDictionaryKind.Dict4X4_50,
        ArucoDictionaryKind.Dict4X4_100,
        ArucoDictionaryKind.Dict6X6_50,
        ArucoDictionaryKind.Dict6X6_100
    ];

    public ObservableCollection<CalibrationProfile> SavedProfiles { get; } = [];

    public MasterCalibrationViewModel(
        ICameraManager cameraManager,
        ICalibrationRepository repository,
        IActiveCalibrationService activeCalibration,
        ArucoBoardPoseEstimator arucoEstimator,
        WorldCalibrationService worldCalibration,
        ISettingsService settings,
        Action<string> navigate)
    {
        _cameraManager = cameraManager;
        _repository = repository;
        _activeCalibration = activeCalibration;
        _arucoEstimator = arucoEstimator;
        _worldCalibration = worldCalibration;
        _settings = settings;
        _navigate = navigate;

        foreach (var p in ArucoBoardPresets.All)
            BoardPresetOptions.Add(new BoardPresetOption(p.Key, p.DisplayName, p.Description, p));
        BoardPresetOptions.Add(new BoardPresetOption(BoardPresetOption.CustomKey, "Custom board…", "Enter the printed board geometry below.", null));
        var initial = BoardPresetOptions.FirstOrDefault(o => o.Key == settings.Current.CalibrationBoardPresetKey && o.Preset is not null)
                      ?? BoardPresetOptions[0];
        SelectedBoardPreset = initial;

        _cameraManager.DevicesChanged += (_, _) => RunOnUi(SyncTiles);
        _cameraManager.ActiveCameraChanged += (_, _) => RunOnUi(SyncTiles);
        _cameraManager.FrameReceived += OnFrameReceived;
        _activeCalibration.ProfilesChanged += (_, _) => RunOnUi(ShowLoadedProfiles);

        SyncTiles();
        _ = LoadSavedProfilesAsync();
    }

    public void OnNavigatedTo()
    {
        _pageActive = true;
        foreach (var t in Tiles) t.Gate.SetActive(true);
        SyncTiles();
    }

    public void OnNavigatedFrom()
    {
        _pageActive = false;
        foreach (var t in Tiles) t.Gate.SetActive(false);
    }

    // ------------------------------------------------------------------ board selection

    partial void OnSelectedBoardPresetChanged(BoardPresetOption? value)
    {
        if (value is null) return;
        IsCustomBoard = value.Preset is null;
        BoardDescriptionText = value.Description;
        if (value.Preset is { } preset)
        {
            _syncingBoard = true;
            try
            {
                var b = preset.Board;
                ArucoDictionary = b.Dictionary;
                BoardMarkersX = b.MarkersX;
                BoardMarkersY = b.MarkersY;
                BoardMarkerSizeMm = Math.Round(b.MarkerSizeMeters * 1000, 3);
                BoardMarkerGapMm = Math.Round(b.MarkerGapMeters * 1000, 3);
                BoardMinMarkers = b.MinMarkers;
                BoardFirstMarkerId = b.FirstMarkerId;
            }
            finally { _syncingBoard = false; }

            _settings.Current.CalibrationBoardPresetKey = preset.Key;
            _ = SaveSettingsQuietlyAsync();
        }
        OnBoardFieldChanged();
    }

    partial void OnArucoDictionaryChanged(ArucoDictionaryKind value) => OnBoardFieldChanged();
    partial void OnBoardMarkersXChanged(int value) => OnBoardFieldChanged();
    partial void OnBoardMarkersYChanged(int value) => OnBoardFieldChanged();
    partial void OnBoardMarkerSizeMmChanged(double value) => OnBoardFieldChanged();
    partial void OnBoardMarkerGapMmChanged(double value) => OnBoardFieldChanged();
    partial void OnBoardMinMarkersChanged(int value) => OnBoardFieldChanged();
    partial void OnBoardFirstMarkerIdChanged(int value) => OnBoardFieldChanged();

    private void OnBoardFieldChanged()
    {
        if (_syncingBoard) return;
        try
        {
            var board = BuildArucoBoard();
            ArucoBoardText = $"{board.Describe()} | origin = top-left corner of marker {board.FirstMarkerId}, +X along the top row, +Y up the board, +Z up";
            // Typing a preset's exact geometry selects it; anything else is a custom board.
            var match = ArucoBoardPresets.Match(board);
            var target = match is null
                ? BoardPresetOptions.First(o => o.Preset is null)
                : BoardPresetOptions.First(o => o.Preset == match);
            if (!ReferenceEquals(target, SelectedBoardPreset))
            {
                _syncingBoard = true;
                try { SelectedBoardPreset = target; IsCustomBoard = target.Preset is null; BoardDescriptionText = target.Description; }
                finally { _syncingBoard = false; }
            }
        }
        catch (Exception ex)
        {
            ArucoBoardText = $"Invalid board: {ex.Message}";
        }
    }

    /// <summary>
    /// Tries every printed-board preset on the latest frame of each camera in use and selects the one that fits
    /// best: solved in the most cameras, with the fewest unexplained markers in view and the most board markers.
    /// </summary>
    [RelayCommand]
    private async Task AutoDetectBoardAsync()
    {
        var frames = Tiles.Select(t => t.LatestFrame).Where(f => f is not null).Cast<CapturedFrameSet>().ToList();
        if (frames.Count == 0)
        {
            StatusMessage = "No live frames yet — switch a camera on and point it at the board, then retry.";
            return;
        }

        var scored = await Task.Run(() => ArucoBoardPresets.All.Select(preset =>
        {
            double score = 0;
            var parts = new List<string>();
            foreach (var f in frames)
            {
                var det = _arucoEstimator.Detect(f, preset.Board);
                int foreign = det.Markers.Count(m => !preset.Board.IsBoardMarker(m.Id));
                if (det.PoseSolved) score += 1000 + (det.BoardMarkersDetected * 10) - (foreign * 25) - det.ReprojectionErrorPx;
                parts.Add(det.PoseSolved ? $"{det.BoardMarkersDetected}/{det.BoardMarkersTotal}" : "—");
            }
            return (preset, score, detail: string.Join(" / ", parts));
        }).OrderByDescending(x => x.score).ToList());

        var best = scored[0];
        if (best.score <= 0)
        {
            StatusMessage = "No known board found in view. Check lighting and that the whole board is visible, or enter a custom board.";
            return;
        }
        SelectedBoardPreset = BoardPresetOptions.First(o => o.Preset == best.preset);
        StatusMessage = $"Detected board: {best.preset.DisplayName} (markers per camera {best.detail}).";
    }

    private async Task SaveSettingsQuietlyAsync()
    {
        try { await _settings.SaveAsync(_settings.Current); } catch { /* best effort */ }
    }

    // ------------------------------------------------------------------ tiles (one per camera in use)

    private void SyncTiles()
    {
        var connected = _cameraManager.ConnectedDevices;
        string? primary = _cameraManager.ActiveCameraSerialNumber;
        var settings = _settings.Current;

        foreach (var tile in Tiles.Where(t => !connected.ContainsKey(t.SerialNumber)).ToList())
            Tiles.Remove(tile);

        foreach (var serial in connected.Keys)
        {
            var tile = Tiles.FirstOrDefault(t => string.Equals(t.SerialNumber, serial, StringComparison.OrdinalIgnoreCase));
            settings.GetOrAddCamera(serial);
            int index = settings.CameraIndexOf(serial);
            string label = settings.CameraLabelOf(serial);
            if (tile is null)
            {
                tile = new CalibrationCameraTileViewModel(this, serial, label, index);
                tile.Gate.SetActive(_pageActive);
                if (_activeCalibration.GetProfile(serial)?.WorldPose is { } existing)
                    ApplyTilePose(tile, existing, refinement: null, "Using this session's calibration.");
                int at = 0;
                while (at < Tiles.Count && Tiles[at].Index < index) at++;
                Tiles.Insert(at, tile);
            }
            tile.Index = index;
            tile.Label = label;
            tile.IsPrimary = string.Equals(serial, primary, StringComparison.OrdinalIgnoreCase);
        }

        HasTiles = Tiles.Count > 0;
        TileColumns = Math.Max(1, Math.Min(2, Tiles.Count));
        CalibrateButtonText = Tiles.Count > 1 ? $"Calibrate All {Tiles.Count} Cameras" : "Capture ArUco World Pose";

        var primaryTile = Tiles.FirstOrDefault(t => t.IsPrimary);
        CameraBanner = Tiles.Count switch
        {
            0 => "No camera in use — switch one on in Camera Management.",
            1 => $"Camera: {primaryTile?.Label ?? Tiles[0].Label} ({Tiles[0].SerialNumber})",
            _ => $"{Tiles.Count} cameras in use: {string.Join(", ", Tiles.Select(t => t.Label))} • primary {primaryTile?.Label ?? "—"}"
        };
        if (Tiles.Count == 0)
        {
            LiveOverlayImage = null;
            LiveDetectionText = "No camera connected.";
        }
        RefreshMapAndRelative();
    }

    internal void MakePrimary(CalibrationCameraTileViewModel tile)
    {
        _cameraManager.SetActiveCamera(tile.SerialNumber);
        StatusMessage = $"{tile.Label} is now the primary camera (used by Measurement Studio).";
    }

    // ------------------------------------------------------------------ live board detection (visible page only, ~4 Hz per camera)

    private void OnFrameReceived(object? sender, CapturedFrameSet frame)
    {
        if (!_pageActive || !IsLivePreviewEnabled || IsBusy) return;
        CalibrationCameraTileViewModel? tile = null;
        foreach (var t in Tiles.ToArray())
        {
            if (string.Equals(t.SerialNumber, frame.SerialNumber, StringComparison.OrdinalIgnoreCase)) { tile = t; break; }
        }
        if (tile is null) return;
        tile.LatestFrame = frame;
        if (tile.IsBusy || !tile.Gate.TryEnter()) return;

        ArucoBoardDefinition board;
        try { board = BuildArucoBoard(); }
        catch { tile.Gate.Complete(); return; }

        Task.Run(() =>
        {
            try
            {
                var det = _arucoEstimator.Detect(frame, board);
                var overlay = ArucoOverlayRenderer.Render(frame, det, board);
                RunOnUi(() =>
                {
                    tile.LiveOverlayImage = ToBitmap(overlay);
                    tile.LiveBoardSolved = det.PoseSolved;
                    tile.LiveDetectionText = det.PoseSolved
                        ? $"Board found: {det.BoardMarkersDetected}/{det.BoardMarkersTotal} markers, {det.BoardDistanceMeters * 100:F1} cm away, RMS {det.ReprojectionErrorPx:F2} px — ready."
                        : det.Message;
                    if (tile.IsPrimary)
                    {
                        LiveOverlayImage = tile.LiveOverlayImage;
                        LiveBoardSolved = tile.LiveBoardSolved;
                        LiveDetectionText = tile.LiveDetectionText;
                    }
                });
            }
            catch (Exception ex)
            {
                RunOnUi(() => tile.LiveDetectionText = $"Live detection error: {ex.Message}");
            }
            finally
            {
                tile.Gate.Complete();
            }
        });
    }

    // ------------------------------------------------------------------ Step 1: capture world pose

    [RelayCommand]
    private Task CaptureArucoWorldPoseAsync() => CalibrateCamerasAsync(Tiles.ToList());

    /// <summary>
    /// Captures a burst from every given camera at the same time (they stream independently), then solves each
    /// camera's board pose + depth floor. Each camera gets its own profile in the shared board world frame.
    /// </summary>
    internal async Task CalibrateCamerasAsync(IReadOnlyList<CalibrationCameraTileViewModel> tiles)
    {
        if (tiles.Count == 0)
        {
            ArucoStatusText = "No camera connected. Open Camera Management and switch a D405 on first.";
            return;
        }
        if (IsBusy) return;

        ArucoBoardDefinition board;
        try { board = BuildArucoBoard(); }
        catch (Exception ex)
        {
            ArucoStatusText = $"Invalid ArUco board parameters: {ex.Message}";
            return;
        }

        IsBusy = true;
        int n = Math.Clamp(FramesToCapture, 3, 30);
        string who = tiles.Count == 1 ? tiles[0].Label : $"{tiles.Count} cameras";
        ArucoStatusText = $"Capturing {n} frame(s) from {who}, solving the board pose and fitting the depth floor… keep the cameras still.";
        foreach (var t in tiles) { t.IsBusy = true; t.StatusText = "Capturing…"; }

        try
        {
            var captures = await Task.WhenAll(tiles.Select(t =>
                FrameCapture.CaptureFromCameraAsync(_cameraManager, t.SerialNumber, n, skipFrames: 2, TimeSpan.FromSeconds(10))));

            string name = string.IsNullOrWhiteSpace(ProfileName) ? $"D405-ArUco-{DateTime.Now:HHmm}" : ProfileName.Trim();
            var lines = new List<string>();
            for (int i = 0; i < tiles.Count; i++)
            {
                var tile = tiles[i];
                var frames = captures[i];
                try
                {
                    if (frames.Count == 0)
                        throw new InvalidOperationException("Timed out waiting for frames from this camera.");

                    tile.StatusText = "Solving…";
                    var outcome = await Task.Run(() => _worldCalibration.Calibrate(frames, board));
                    int bestIdx = 0;
                    for (int k = 0; k < outcome.Aruco.FrameDetections.Count; k++)
                    {
                        if (outcome.Aruco.FrameDetections[k].PoseSolved) { bestIdx = k; break; }
                    }
                    var overlay = await Task.Run(() => ArucoOverlayRenderer.Render(frames[bestIdx], outcome.Aruco.FrameDetections[bestIdx], board));
                    tile.LiveOverlayImage = ToBitmap(overlay);

                    _cameraManager.ConnectedDevices.TryGetValue(tile.SerialNumber, out var device);
                    string profileName = Tiles.Count > 1 ? $"{name}-{tile.Label.Replace(' ', '_')}" : name;
                    var profile = outcome.ToProfile(profileName, frames[0], device?.ActiveConfig, MountingNotes);

                    var p = outcome.Pose;
                    string summary = outcome.Refinement.Applied
                        ? $"Calibrated from {p.FramesUsed}/{p.FramesCaptured} frames ({p.MarkersDetectedInBestFrame}/{p.MarkersTotal} markers, RMS {p.ReprojectionErrorPx:F2} px). Floor snapped to depth."
                        : $"Calibrated from the board only ({p.FramesUsed}/{p.FramesCaptured} frames). {outcome.Refinement.Message}";
                    ApplyTilePose(tile, p, outcome.Refinement, summary);

                    if (tile.IsPrimary || Tiles.Count == 1)
                    {
                        _workingProfile = profile;
                        _activeCalibration.SetActiveProfile(profile);
                        CurrentStatus = profile.Status;
                        LiveOverlayImage = tile.LiveOverlayImage;
                        ApplyPrimaryPoseUi(p, outcome.Refinement);
                        ArucoStatusText = Tiles.Count > 1 ? $"{tile.Label}: {summary}" : $"Calibrated. {summary}";
                    }
                    else
                    {
                        _activeCalibration.SetProfile(tile.SerialNumber, profile);
                    }

                    await _repository.SaveAsync(profile);
                    lines.Add($"{tile.Label}: OK ({p.MarkersDetectedInBestFrame}/{p.MarkersTotal} markers, H {p.CameraHeightAboveFloorMeters * 100:F1} cm)");
                }
                catch (Exception ex)
                {
                    tile.StatusText = $"Calibration failed: {ex.Message}";
                    lines.Add($"{tile.Label}: FAILED — {ex.Message}");
                    if (tile.IsPrimary || Tiles.Count == 1) ArucoStatusText = $"World calibration failed: {ex.Message}";
                }
                finally
                {
                    tile.IsBusy = false;
                }
            }

            if (tiles.Count > 1) ArucoStatusText = string.Join("   •   ", lines);
            bool anyOk = tiles.Any(t => t.HasPose);
            StatusMessage = anyOk
                ? (Tiles.Count > 1
                    ? "Cameras share the board's world frame. Inspect both poses in the 3D Viewer; Measurement Studio uses the primary camera."
                    : "Calibration is active. Go to Measurement Studio to measure objects (the board may stay in view).")
                : "Calibration failed — check that the selected board matches the printed one and is fully in view.";
            RefreshMapAndRelative();
            await LoadSavedProfilesAsync();
        }
        catch (Exception ex)
        {
            ArucoStatusText = $"World calibration failed: {ex.Message}";
        }
        finally
        {
            foreach (var t in tiles) t.IsBusy = false;
            IsBusy = false;
        }
    }

    [RelayCommand]
    private void GoToMeasurement() => _navigate("MeasurementStudio");

    [RelayCommand]
    private void OpenIn3DViewer() => _navigate("Viewer3D");

    [RelayCommand]
    private async Task SaveProfileAsync()
    {
        if (_workingProfile is null)
        {
            StatusMessage = "No calibration to save yet. Capture the ArUco world pose first.";
            return;
        }

        var updated = _workingProfile with
        {
            Name = string.IsNullOrWhiteSpace(ProfileName) ? _workingProfile.Name : ProfileName.Trim(),
            MountingNotes = MountingNotes
        };

        await _repository.SaveAsync(updated);
        _workingProfile = updated;
        _activeCalibration.SetActiveProfile(updated);
        await LoadSavedProfilesAsync();
        StatusMessage = $"Saved calibration profile '{updated.Name}'.";
    }

    [RelayCommand]
    private void LoadSelectedProfile()
    {
        if (SelectedSavedProfile is not { } profile) return;
        ProfileName = profile.Name;
        MountingNotes = profile.MountingNotes ?? string.Empty;

        var tile = Tiles.FirstOrDefault(t => string.Equals(t.SerialNumber, profile.CameraSerialNumber, StringComparison.OrdinalIgnoreCase));
        bool forPrimary = tile is null || tile.IsPrimary;

        if (profile.WorldPose is { } pose)
        {
            string msg = $"Loaded '{profile.Name}' (captured {pose.CapturedUtc.ToLocalTime():yyyy-MM-dd HH:mm}). Only valid if the camera has not moved since — recapture if unsure.";
            if (tile is not null) ApplyTilePose(tile, pose, refinement: null, msg);
            if (forPrimary)
            {
                ApplyPrimaryPoseUi(pose, refinement: null);
                ArucoStatusText = msg;
            }
        }
        else if (forPrimary)
        {
            ResetPoseUi();
            ArucoStatusText = $"Loaded '{profile.Name}' (legacy floor-only profile, no ArUco world pose). Recapture with the board for best results.";
        }

        if (forPrimary)
        {
            _workingProfile = profile;
            CurrentStatus = profile.Status;
            _activeCalibration.SetActiveProfile(profile);
        }
        else
        {
            _activeCalibration.SetProfile(profile.CameraSerialNumber, profile);
        }
        RefreshMapAndRelative();
        StatusMessage = $"Activated profile '{profile.Name}' for {(tile?.Label ?? profile.CameraSerialNumber)}.";
    }

    [RelayCommand]
    private async Task LoadSavedProfilesAsync()
    {
        var profiles = await _repository.GetAllAsync();
        RunOnUi(() =>
        {
            SavedProfiles.Clear();
            foreach (var p in profiles) SavedProfiles.Add(p);
        });
    }

    // ------------------------------------------------------------------ helpers

    private void ResetPoseUi()
    {
        HasArucoPose = false;
        ArucoDetectionText = "—";
        ArucoCameraPositionText = "—";
        ArucoCameraOrientationText = "—";
        ArucoCameraHeightText = "—";
        DepthFloorText = "—";
        ArucoWarningsText = string.Empty;
        HasArucoWarnings = false;
    }

    private static string FormatRefinement(DepthFloorRefinement? refinement) => refinement is null
        ? "Stored in profile."
        : refinement.Applied
            ? $"Offset {PoseFormat.Signed(refinement.OffsetAtBoardMm)} mm, tilt corr. {refinement.TiltCorrectionDeg:F2}°, floor RMS {refinement.FloorRmsMm:F1} mm"
            : refinement.Message;

    private static void ApplyTilePose(CalibrationCameraTileViewModel tile, WorldPoseCalibration pose, DepthFloorRefinement? refinement, string status)
    {
        var m = ArucoPoseMath.ArrayToMatrix(pose.CameraToWorldTransform4x4);
        var (roll, pitch, yaw) = ArucoPoseMath.EulerZyxDeg(m);
        var pos = pose.CameraPositionWorldMeters;
        tile.Pose = pose;
        tile.HasPose = true;
        tile.StatusText = status;
        tile.PositionText = $"X {PoseFormat.Signed(pos.X * 100)}   Y {PoseFormat.Signed(pos.Y * 100)}   Z {PoseFormat.Signed(pos.Z * 100)} cm";
        tile.RotationText = $"Roll {PoseFormat.Signed(roll)}°   Pitch {PoseFormat.Signed(pitch)}°   Yaw {PoseFormat.Signed(yaw)}°";
        tile.HeightText = $"{pose.CameraHeightAboveFloorMeters * 100:F2} cm above floor";
        tile.TiltText = $"Tilt from straight-down {pose.CameraTiltFromNadirDeg:F2}° (toward X {PoseFormat.Signed(pose.CameraTiltTowardXDeg)}°, toward Y {PoseFormat.Signed(pose.CameraTiltTowardYDeg)}°), heading {PoseFormat.Signed(pose.CameraYawDeg)}°";
        tile.DepthFloorText = FormatRefinement(refinement);
        tile.DetectionText =
            $"{pose.MarkersDetectedInBestFrame}/{pose.MarkersTotal} markers | {pose.FramesUsed}/{pose.FramesCaptured} frames | RMS {pose.ReprojectionErrorPx:F2} px | board {pose.MedianBoardDistanceMeters * 100:F1} cm";
        tile.WarningsText = pose.Warnings.Length == 0 ? string.Empty : string.Join(Environment.NewLine, pose.Warnings.Select(w => "• " + w));
        tile.HasWarnings = pose.Warnings.Length > 0;
    }

    private void ApplyPrimaryPoseUi(WorldPoseCalibration pose, DepthFloorRefinement? refinement)
    {
        HasArucoPose = true;
        var pos = pose.CameraPositionWorldMeters;
        ArucoDetectionText =
            $"{pose.MarkersDetectedInBestFrame}/{pose.MarkersTotal} markers | {pose.FramesUsed}/{pose.FramesCaptured} frames | " +
            $"RMS {pose.ReprojectionErrorPx:F2} px | board {pose.MedianBoardDistanceMeters * 100:F1} cm | " +
            $"spread {pose.TranslationSpreadMm:F2} mm / {pose.RotationSpreadDeg:F2}°";
        ArucoCameraPositionText = $"X {PoseFormat.Signed(pos.X * 100)} cm   Y {PoseFormat.Signed(pos.Y * 100)} cm   Z {PoseFormat.Signed(pos.Z * 100)} cm";
        ArucoCameraHeightText = $"{pose.CameraHeightAboveFloorMeters * 100:F2} cm above floor";
        ArucoCameraOrientationText =
            $"Yaw {PoseFormat.Signed(pose.CameraYawDeg)}° | tilt from straight-down {pose.CameraTiltFromNadirDeg:F2}° " +
            $"(toward X {PoseFormat.Signed(pose.CameraTiltTowardXDeg)}°, toward Y {PoseFormat.Signed(pose.CameraTiltTowardYDeg)}°)";
        DepthFloorText = FormatRefinement(refinement);
        ArucoWarningsText = pose.Warnings.Length == 0 ? string.Empty : string.Join(Environment.NewLine, pose.Warnings.Select(w => "• " + w));
        HasArucoWarnings = pose.Warnings.Length > 0;
    }

    /// <summary>Shows calibrations that were activated outside this page (loaded automatically at startup).</summary>
    private void ShowLoadedProfiles()
    {
        foreach (var tile in Tiles.Where(t => !t.HasPose && !t.IsBusy))
        {
            if (_activeCalibration.GetProfile(tile.SerialNumber) is not { WorldPose: { } pose } profile) continue;
            ApplyTilePose(tile, pose, refinement: null, $"Using saved calibration '{profile.Name}'. Recalibrate if a camera has moved.");
            if (tile.IsPrimary)
            {
                CurrentStatus = profile.Status;
                ApplyPrimaryPoseUi(pose, refinement: null);
            }
        }
        RefreshMapAndRelative();
    }

    /// <summary>World map with every calibrated camera in use, and the camera-to-camera relative pose.</summary>
    private void RefreshMapAndRelative()
    {
        var settings = _settings.Current;
        var posed = Tiles.Where(t => t.Pose is not null).ToList();
        if (posed.Count == 0)
        {
            // Single camera with a loaded profile but no tile yet: fall back to the active profile.
            if (_activeCalibration.ActiveProfile?.WorldPose is { } ap)
                ArucoWorldMapImage = ToBitmap(ArucoWorldMapRenderer.Render(ap));
            else
                ArucoWorldMapImage = null;
            HasRelativePose = false;
            RelativePoseText = string.Empty;
            return;
        }

        var cams = posed.Select(t =>
        {
            var (b, g, r) = CameraIdentity.BgrFor(settings, t.SerialNumber);
            return new ArucoWorldMapRenderer.MapCamera(t.Label, t.Pose!, b, g, r);
        }).ToList();
        ArucoWorldMapImage = ToBitmap(ArucoWorldMapRenderer.Render(cams));

        if (posed.Count >= 2)
        {
            var a = posed[0];
            var b2 = posed[1];
            var ma = ArucoPoseMath.ArrayToMatrix(a.Pose!.CameraToWorldTransform4x4);
            var mb = ArucoPoseMath.ArrayToMatrix(b2.Pose!.CameraToWorldTransform4x4);
            var (t, baseline, rot) = ArucoPoseMath.RelativePose(ma, mb);
            var dWorld = b2.Pose.CameraPositionWorldMeters - a.Pose.CameraPositionWorldMeters;
            RelativePoseText =
                $"{b2.Label} relative to {a.Label}: baseline {baseline * 100:F1} cm, relative rotation {rot:F1}°\n" +
                $"Offset in world  ΔX {PoseFormat.Signed(dWorld.X * 100)}  ΔY {PoseFormat.Signed(dWorld.Y * 100)}  ΔZ {PoseFormat.Signed(dWorld.Z * 100)} cm\n" +
                $"Offset in {a.Label} frame  x {PoseFormat.Signed(t.X * 100)}  y {PoseFormat.Signed(t.Y * 100)}  z {PoseFormat.Signed(t.Z * 100)} cm";
            HasRelativePose = true;
        }
        else
        {
            HasRelativePose = false;
            RelativePoseText = string.Empty;
        }
    }

    private ArucoBoardDefinition BuildArucoBoard()
    {
        if (BoardMarkersX is < 1 or > 10) throw new ArgumentOutOfRangeException(nameof(BoardMarkersX), "Board columns must be between 1 and 10.");
        if (BoardMarkersY is < 1 or > 10) throw new ArgumentOutOfRangeException(nameof(BoardMarkersY), "Board rows must be between 1 and 10.");
        if (!double.IsFinite(BoardMarkerSizeMm) || BoardMarkerSizeMm is < 5 or > 500)
            throw new ArgumentOutOfRangeException(nameof(BoardMarkerSizeMm), "Marker size must be between 5 and 500 mm.");
        if (!double.IsFinite(BoardMarkerGapMm) || BoardMarkerGapMm is < 0 or > 500)
            throw new ArgumentOutOfRangeException(nameof(BoardMarkerGapMm), "Marker gap must be between 0 and 500 mm.");
        if (BoardFirstMarkerId < 0) throw new ArgumentOutOfRangeException(nameof(BoardFirstMarkerId), "First marker ID must be 0 or greater.");

        int total = BoardMarkersX * BoardMarkersY;
        return new ArucoBoardDefinition(
            Dictionary: ArucoDictionary,
            MarkersX: BoardMarkersX,
            MarkersY: BoardMarkersY,
            MarkerSizeMeters: BoardMarkerSizeMm / 1000.0,
            MarkerGapMeters: BoardMarkerGapMm / 1000.0,
            MinMarkers: Math.Clamp(BoardMinMarkers, 1, total),
            FirstMarkerId: BoardFirstMarkerId);
    }

    private static WriteableBitmap ToBitmap(BgraImage image)
    {
        var bmp = new WriteableBitmap(image.Width, image.Height, 96, 96, PixelFormats.Bgra32, null);
        bmp.WritePixels(new Int32Rect(0, 0, image.Width, image.Height), image.Pixels, image.Width * 4, 0);
        bmp.Freeze();
        return bmp;
    }

    private static void RunOnUi(Action action)
    {
        var disp = Application.Current?.Dispatcher;
        if (disp is null || disp.CheckAccess()) action();
        else disp.BeginInvoke(action);
    }
}
