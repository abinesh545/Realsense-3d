using System.Collections.Concurrent;
using System.Collections.ObjectModel;
using System.Numerics;
using System.Windows;
using System.Windows.Media;
using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Measurement;

namespace DimensioningStudio.App.ViewModels;

/// <summary>A camera with a world calibration, as drawn in the 3D viewer.</summary>
public sealed record WorldCameraInfo(
    string SerialNumber,
    string Label,
    Color Color,
    bool IsPrimary,
    bool IsStreaming,
    WorldPoseCalibration Pose,
    Matrix4x4 CameraToWorld);

/// <summary>One camera's latest point cloud and the transform that places it in the viewer scene.</summary>
public sealed record CloudLayer(string SerialNumber, PointCloudData Cloud, Matrix4x4? CameraToWorld);

/// <summary>Per-camera 6-DoF readout row in the side panel.</summary>
public sealed record WorldCameraRow(string Label, SolidColorBrush Brush, string Line1, string Line2, string Line3);

/// <summary>
/// 3D viewer. With no world calibration it shows the primary camera's cloud in that camera's frame (as before).
/// As soon as any camera is calibrated it switches to the shared ArUco world frame (Z up, floor Z = 0): the board,
/// world axes and every calibrated camera's 6-DoF pose are drawn there, and the clouds of all calibrated cameras
/// in use are placed into that one frame.
/// </summary>
public sealed partial class Viewer3DViewModel : ObservableObject, IPageLifecycle
{
    private readonly ICameraManager _cameraManager;
    private readonly IPointCloudGenerator _generator;
    private readonly ISettingsService _settingsService;
    private readonly IActiveCalibrationService _activeCalibration;
    private readonly IActiveMeasurementService _activeMeasurement;
    private readonly IMeasurementRegionService? _regionService;
    private readonly IBackgroundService? _backgroundService;

    /// <summary>Image subtraction controls (shared with Measurement Studio).</summary>
    public BackgroundSubtractionViewModel? Background { get; }
    private bool _syncingRegion;
    private CancellationTokenSource? _regionPersistCts;

    private readonly ConcurrentDictionary<string, LiveFrameGate> _gates = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, int> _processing = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, PointCloudData> _clouds = new(StringComparer.OrdinalIgnoreCase);
    private readonly ConcurrentDictionary<string, CapturedFrameSet> _lastFrames = new(StringComparer.OrdinalIgnoreCase);
    private volatile bool _pageActive;
    private IReadOnlyList<WorldCameraInfo> _worldCameras = [];

    [ObservableProperty] private bool _isLiveUpdatesEnabled = true;
    [ObservableProperty] private bool _hasCloudData;
    [ObservableProperty] private bool _isSimulated;
    [ObservableProperty] private string _cameraLabel = "No active camera";

    [ObservableProperty] private PointCloudColorMode _colorMode = PointCloudColorMode.Role;
    [ObservableProperty] private bool _showMeasurementCloud = true;
    [ObservableProperty] private bool _hasMeasurementCloud;
    [ObservableProperty] private string _measurementCloudText = "No dual-camera measurement yet.";

    // Crop box (world frame, shown in cm / degrees). Edited here or by dragging its handles in the 3D view.
    [ObservableProperty] private bool _regionEnabled;
    [ObservableProperty] private double _regionCenterXCm;
    [ObservableProperty] private double _regionCenterYCm;
    [ObservableProperty] private double _regionYawDeg;
    [ObservableProperty] private double _regionLengthCm;
    [ObservableProperty] private double _regionWidthCm;
    [ObservableProperty] private double _regionZMinCm;
    [ObservableProperty] private double _regionZMaxCm;
    [ObservableProperty] private string _regionSummary = string.Empty;
    [ObservableProperty] private int _pixelStride = 6;
    [ObservableProperty] private double _minDistanceCm = 7.0;
    [ObservableProperty] private double _maxDistanceCm = 120.0;
    [ObservableProperty] private double _pointSizeMm = 3.5;
    [ObservableProperty] private bool _enableOutlierFilter = true;

    [ObservableProperty] private bool _showPointCloud = true;
    [ObservableProperty] private bool _showAxes = true;
    [ObservableProperty] private bool _showGrid = true;
    [ObservableProperty] private bool _showFloorPlane = true;
    [ObservableProperty] private bool _showBoundingBox = true;
    [ObservableProperty] private bool _showWorldReference = true;
    [ObservableProperty] private bool _showAllCameraClouds = true;

    [ObservableProperty] private int _pointCount;
    [ObservableProperty] private int _sampledCount;
    [ObservableProperty] private int _filteredCount;
    [ObservableProperty] private double _generationMs;
    [ObservableProperty] private double _meanDepthCm;
    [ObservableProperty] private string _boundsText = "—";
    [ObservableProperty] private string _statusMessage = "Connect a camera in Camera Management to view live 3D point clouds.";

    public ObservableCollection<PointCloudColorMode> ColorModes { get; } =
    [
        PointCloudColorMode.Role,
        PointCloudColorMode.PerCamera,
        PointCloudColorMode.ElevationZ,
        PointCloudColorMode.RgbColor,
        PointCloudColorMode.DepthColormap
    ];

    /// <summary>Legend of the Role colour mode (name, colour).</summary>
    public IReadOnlyList<RoleLegendItem> RoleLegend { get; } = RoleColors.Legend();

    public MeasurementRegion Region => _regionService?.Region ?? new MeasurementRegion();
    public event EventHandler? RegionUpdated;
    public event EventHandler? MeasurementCloudUpdated;

    /// <summary>World-frame labelled cloud of the latest dual-camera measurement, if shown.</summary>
    public LabeledPointCloud? MeasurementCloud => ShowMeasurementCloud ? _activeMeasurement.ActiveLabeledCloud : null;

    public ObservableCollection<int> StrideOptions { get; } = [3, 4, 6, 8, 12];
    public ObservableCollection<WorldCameraRow> WorldCameraRows { get; } = [];

    [ObservableProperty] private bool _hasFloorPlane;
    [ObservableProperty] private bool _hasBoundingBox;
    [ObservableProperty] private bool _hasWorldPose;
    [ObservableProperty] private bool _isMultiCamera;
    [ObservableProperty] private string _worldPoseText = "No ArUco world frame active. Calibrate in Master Calibration to display the floor, the board and every camera's pose here.";
    [ObservableProperty] private string _relativePoseText = string.Empty;
    [ObservableProperty] private bool _hasRelativePose;

    public FloorPlaneParameters? ActiveFloorPlane => _activeCalibration.ActiveProfile?.FloorPlane;
    public OrientedBoundingBox3D? ActiveBoundingBox => _activeMeasurement.ActiveResult?.BoundingBox;
    public WorldPoseCalibration? ActiveWorldPose => _worldCameras.FirstOrDefault(c => c.IsPrimary)?.Pose ?? _worldCameras.FirstOrDefault()?.Pose;

    /// <summary>Calibrated cameras to draw. Non-empty = the scene is in world coordinates (Z up).</summary>
    public IReadOnlyList<WorldCameraInfo> WorldCameras => _worldCameras;
    public bool IsWorldMode => _worldCameras.Count > 0;

    /// <summary>Camera-to-world of the primary camera (used to place its measurement bounding box), if calibrated.</summary>
    public Matrix4x4? PrimaryCameraToWorld =>
        _worldCameras.FirstOrDefault(c => string.Equals(c.SerialNumber, _cameraManager.ActiveCameraSerialNumber, StringComparison.OrdinalIgnoreCase))?.CameraToWorld;

    public event EventHandler<PointCloudData>? CloudUpdated;
    public event EventHandler<FloorPlaneParameters?>? FloorPlaneUpdated;
    public event EventHandler<OrientedBoundingBox3D?>? BoundingBoxUpdated;
    public event EventHandler<WorldPoseCalibration?>? WorldPoseUpdated;
    public event EventHandler? ResetCameraRequested;
    public event EventHandler? VisualOptionsChanged;

    /// <summary>The primary camera's latest cloud.</summary>
    public PointCloudData LatestCloud =>
        _cameraManager.ActiveCameraSerialNumber is { } s && _clouds.TryGetValue(s, out var c) ? c : PointCloudData.Empty;

    /// <summary>Clouds to render: the primary camera only (camera mode) or every calibrated camera in use (world mode).</summary>
    public IReadOnlyList<CloudLayer> GetCloudLayers()
    {
        var layers = new List<CloudLayer>();
        string? primary = _cameraManager.ActiveCameraSerialNumber;
        if (!IsWorldMode)
        {
            if (primary is not null && _clouds.TryGetValue(primary, out var pc) && pc.PointCount > 0)
                layers.Add(new CloudLayer(primary, pc, null));
            return layers;
        }

        foreach (var cam in _worldCameras)
        {
            if (!cam.IsStreaming) continue;
            if (!ShowAllCameraClouds && !cam.IsPrimary) continue;
            if (_clouds.TryGetValue(cam.SerialNumber, out var cloud) && cloud.PointCount > 0)
                layers.Add(new CloudLayer(cam.SerialNumber, cloud, cam.CameraToWorld));
        }
        return layers;
    }

    public Viewer3DViewModel(
        ICameraManager cameraManager,
        IPointCloudGenerator generator,
        ISettingsService settingsService,
        IActiveCalibrationService activeCalibration,
        IActiveMeasurementService activeMeasurement,
        IMeasurementRegionService? regionService = null,
        IBackgroundService? backgroundService = null,
        BackgroundSubtractionViewModel? background = null)
    {
        _backgroundService = backgroundService;
        Background = background;
        if (backgroundService is not null) backgroundService.Changed += (_, _) => RunOnUi(RegenerateFromLastFrame);
        _regionService = regionService;
        _cameraManager = cameraManager;
        _generator = generator;
        _settingsService = settingsService;
        _activeCalibration = activeCalibration;
        _activeMeasurement = activeMeasurement;

        _hasFloorPlane = activeCalibration.ActiveProfile?.FloorPlane is not null;
        RebuildWorldCameras(raise: false);

        _activeCalibration.ActiveProfileChanged += (_, profile) => RunOnUi(() =>
        {
            HasFloorPlane = profile?.FloorPlane is not null;
            RebuildWorldCameras(raise: true);
            FloorPlaneUpdated?.Invoke(this, profile?.FloorPlane);
        });
        _activeCalibration.ProfilesChanged += (_, _) => RunOnUi(() => RebuildWorldCameras(raise: true));

        _hasBoundingBox = activeMeasurement.ActiveResult?.BoundingBox is not null;
        _activeMeasurement.ActiveResultChanged += (_, res) => RunOnUi(() =>
        {
            HasBoundingBox = res?.BoundingBox is not null;
            BoundingBoxUpdated?.Invoke(this, res?.BoundingBox);
            UpdateMeasurementCloudText();
            MeasurementCloudUpdated?.Invoke(this, EventArgs.Empty);
        });
        UpdateMeasurementCloudText();

        if (_regionService is not null)
        {
            SyncRegionProperties(_regionService.Region);
            _regionService.RegionChanged += (_, r) => RunOnUi(() =>
            {
                SyncRegionProperties(r);
                RegionUpdated?.Invoke(this, EventArgs.Empty);
            });
        }

        var s = settingsService.Current;
        _minDistanceCm = Math.Round(s.IdealMinRangeMeters * 100.0, 1);
        _maxDistanceCm = Math.Round(Math.Max(1.0, s.ExtendedMaxRangeMeters * 1.2) * 100.0, 1);

        _cameraManager.ActiveCameraChanged += (_, dev) => RunOnUi(() =>
        {
            CameraLabel = dev?.Info.DisplayName ?? "No active camera";
            IsSimulated = dev?.Info.IsSimulated ?? false;
            RebuildWorldCameras(raise: true);
            if (dev is null && _cameraManager.ConnectedDevices.Count == 0)
            {
                _clouds.Clear();
                HasCloudData = false;
                PointCount = 0;
                StatusMessage = "Connect a camera in Camera Management to view live 3D point clouds.";
                CloudUpdated?.Invoke(this, PointCloudData.Empty);
            }
            else if (dev is not null)
            {
                StatusMessage = $"Receiving frames from {dev.Info.DisplayName}...";
            }
        });
        _cameraManager.DevicesChanged += (_, _) => RunOnUi(() =>
        {
            foreach (var serial in _clouds.Keys.Where(k => !_cameraManager.ConnectedDevices.ContainsKey(k)).ToList())
            {
                _clouds.TryRemove(serial, out _);
                _lastFrames.TryRemove(serial, out _);
            }
            RebuildWorldCameras(raise: true);
            CloudUpdated?.Invoke(this, LatestCloud);
        });

        _cameraManager.FrameReceived += OnFrameReceived;
    }

    public void OnNavigatedTo()
    {
        _pageActive = true;
        foreach (var g in _gates.Values) g.SetActive(true);
        RebuildWorldCameras(raise: true);
        RegenerateFromLastFrame();
    }

    public void OnNavigatedFrom()
    {
        _pageActive = false;
        foreach (var g in _gates.Values) g.SetActive(false);
    }

    partial void OnColorModeChanged(PointCloudColorMode value) => RegenerateOrRecolor();
    partial void OnPixelStrideChanged(int value) => RegenerateFromLastFrame();
    partial void OnMinDistanceCmChanged(double value) => RegenerateFromLastFrame();
    partial void OnMaxDistanceCmChanged(double value) => RegenerateFromLastFrame();
    partial void OnEnableOutlierFilterChanged(bool value) => RegenerateFromLastFrame();
    partial void OnPointSizeMmChanged(double value) => CloudUpdated?.Invoke(this, LatestCloud);
    partial void OnShowPointCloudChanged(bool value) => VisualOptionsChanged?.Invoke(this, EventArgs.Empty);
    partial void OnShowAxesChanged(bool value) => VisualOptionsChanged?.Invoke(this, EventArgs.Empty);
    partial void OnShowGridChanged(bool value) => VisualOptionsChanged?.Invoke(this, EventArgs.Empty);
    partial void OnShowFloorPlaneChanged(bool value) => VisualOptionsChanged?.Invoke(this, EventArgs.Empty);
    partial void OnShowBoundingBoxChanged(bool value) => VisualOptionsChanged?.Invoke(this, EventArgs.Empty);
    partial void OnShowWorldReferenceChanged(bool value) => VisualOptionsChanged?.Invoke(this, EventArgs.Empty);
    partial void OnShowAllCameraCloudsChanged(bool value) => CloudUpdated?.Invoke(this, LatestCloud);

    /// <summary>Collects every connected camera that has a world pose (or the active profile when offline).</summary>
    private void RebuildWorldCameras(bool raise)
    {
        var settings = _settingsService.Current;
        string? primary = _cameraManager.ActiveCameraSerialNumber;
        var connected = _cameraManager.ConnectedDevices;
        var list = new List<WorldCameraInfo>();

        foreach (var (serial, profile) in _activeCalibration.ProfilesByCamera)
        {
            if (profile.WorldPose is not { } pose) continue;
            bool streaming = connected.ContainsKey(serial);
            if (!streaming) continue;
            list.Add(new WorldCameraInfo(
                serial,
                settings.CameraLabelOf(serial),
                CameraIdentity.ColorFor(settings, serial),
                string.Equals(serial, primary, StringComparison.OrdinalIgnoreCase),
                streaming,
                pose,
                ArucoPoseMath.ArrayToMatrix(pose.CameraToWorldTransform4x4)));
        }

        // A loaded profile for a camera that is not streaming (or with an unknown serial) is still shown.
        if (list.Count == 0 && _activeCalibration.ActiveProfile?.WorldPose is { } activePose)
        {
            string serial = _activeCalibration.ActiveProfile.CameraSerialNumber ?? string.Empty;
            list.Add(new WorldCameraInfo(
                serial,
                settings.CameraLabelOf(serial),
                CameraIdentity.ColorFor(settings, serial),
                true,
                connected.ContainsKey(serial),
                activePose,
                ArucoPoseMath.ArrayToMatrix(activePose.CameraToWorldTransform4x4)));
        }

        list.Sort((a, b) => settings.CameraIndexOf(a.SerialNumber).CompareTo(settings.CameraIndexOf(b.SerialNumber)));
        _worldCameras = list;
        HasWorldPose = list.Count > 0;
        IsMultiCamera = list.Count > 1;
        UpdateWorldPoseText();
        OnPropertyChanged(nameof(IsWorldMode));
        if (raise) WorldPoseUpdated?.Invoke(this, ActiveWorldPose);
    }

    private void UpdateWorldPoseText()
    {
        WorldCameraRows.Clear();
        if (_worldCameras.Count == 0)
        {
            WorldPoseText = "No ArUco world frame active. Calibrate in Master Calibration to display the floor, the board and every camera's pose here.";
            RelativePoseText = string.Empty;
            HasRelativePose = false;
            return;
        }

        var pose0 = _worldCameras[0].Pose;
        WorldPoseText = $"Board: {pose0.Board.Describe()}\nWorld: origin = board top-left corner, +X along the top row, +Y up the board, +Z up from the floor (Z = 0).";
        foreach (var cam in _worldCameras)
        {
            var p = cam.Pose.CameraPositionWorldMeters;
            var (roll, pitch, yaw) = ArucoPoseMath.EulerZyxDeg(cam.CameraToWorld);
            var brush = new SolidColorBrush(cam.Color);
            brush.Freeze();
            WorldCameraRows.Add(new WorldCameraRow(
                cam.Label + (cam.IsPrimary ? "  (primary)" : string.Empty) + (cam.IsStreaming ? string.Empty : "  (not streaming)"),
                brush,
                $"X {PoseFormat.Signed(p.X * 100)}  Y {PoseFormat.Signed(p.Y * 100)}  Z {PoseFormat.Signed(p.Z * 100)} cm",
                $"Roll {PoseFormat.Signed(roll)}°  Pitch {PoseFormat.Signed(pitch)}°  Yaw {PoseFormat.Signed(yaw)}°",
                $"H {cam.Pose.CameraHeightAboveFloorMeters * 100:F1} cm • tilt {cam.Pose.CameraTiltFromNadirDeg:F1}° • {cam.Pose.MarkersDetectedInBestFrame}/{cam.Pose.MarkersTotal} mk, RMS {cam.Pose.ReprojectionErrorPx:F2} px"));
        }

        if (_worldCameras.Count >= 2)
        {
            var a = _worldCameras[0];
            var b = _worldCameras[1];
            var (t, baseline, rot) = ArucoPoseMath.RelativePose(a.CameraToWorld, b.CameraToWorld);
            RelativePoseText = $"{b.Label} from {a.Label}: baseline {baseline * 100:F1} cm, rotation {rot:F1}°\n" +
                               $"in {a.Label} frame x {PoseFormat.Signed(t.X * 100)}  y {PoseFormat.Signed(t.Y * 100)}  z {PoseFormat.Signed(t.Z * 100)} cm";
            HasRelativePose = true;
        }
        else
        {
            RelativePoseText = string.Empty;
            HasRelativePose = false;
        }
    }

    // ------------------------------------------------------------------ measurement cloud

    partial void OnShowMeasurementCloudChanged(bool value) => MeasurementCloudUpdated?.Invoke(this, EventArgs.Empty);

    private void UpdateMeasurementCloudText()
    {
        var cloud = _activeMeasurement.ActiveLabeledCloud;
        HasMeasurementCloud = cloud is { Count: > 0 };
        if (cloud is not { Count: > 0 })
        {
            MeasurementCloudText = "No dual-camera measurement yet. Measure in DUAL CAMERA mode to see the object's parts here.";
            return;
        }
        int obj = cloud.Roles.Count(r => (byte)r < 10);
        int noise = cloud.Roles.Count(r => r == PointRole.Noise);
        var res = _activeMeasurement.ActiveResult;
        string model = res?.Fused?.ModelName is { } m ? $"{m} model" : "measurement";
        MeasurementCloudText = $"Last {model}: {obj:N0} object points coloured by part, {noise:N0} noise points (red) removed by the filters.";
    }

    // ------------------------------------------------------------------ crop box

    private void SyncRegionProperties(MeasurementRegion r)
    {
        _syncingRegion = true;
        try
        {
            RegionEnabled = r.Enabled;
            RegionCenterXCm = Math.Round(r.CenterX * 100, 1);
            RegionCenterYCm = Math.Round(r.CenterY * 100, 1);
            RegionYawDeg = Math.Round(r.YawDegrees, 1);
            RegionLengthCm = Math.Round(r.LengthX * 100, 1);
            RegionWidthCm = Math.Round(r.WidthY * 100, 1);
            RegionZMinCm = Math.Round(r.ZMin * 100, 1);
            RegionZMaxCm = Math.Round(r.ZMax * 100, 1);
            RegionSummary = r.Describe();
        }
        finally
        {
            _syncingRegion = false;
        }
    }

    private void PushRegionFromProperties()
    {
        if (_syncingRegion || _regionService is null) return;
        var r = new MeasurementRegion(RegionEnabled, RegionCenterXCm / 100, RegionCenterYCm / 100, RegionYawDeg,
            RegionLengthCm / 100, RegionWidthCm / 100, RegionZMinCm / 100, RegionZMaxCm / 100);
        SetRegion(r, persist: false);
        PersistRegionSoon();
    }

    partial void OnRegionEnabledChanged(bool value) => PushRegionFromProperties();
    partial void OnRegionCenterXCmChanged(double value) => PushRegionFromProperties();
    partial void OnRegionCenterYCmChanged(double value) => PushRegionFromProperties();
    partial void OnRegionYawDegChanged(double value) => PushRegionFromProperties();
    partial void OnRegionLengthCmChanged(double value) => PushRegionFromProperties();
    partial void OnRegionWidthCmChanged(double value) => PushRegionFromProperties();
    partial void OnRegionZMinCmChanged(double value) => PushRegionFromProperties();
    partial void OnRegionZMaxCmChanged(double value) => PushRegionFromProperties();

    /// <summary>Called by the 3D view while dragging a handle (persist = false) and on release (persist = true).</summary>
    public void SetRegion(MeasurementRegion region, bool persist)
    {
        if (_regionService is null) return;
        _regionService.SetRegion(region, persist);
    }

    private void PersistRegionSoon()
    {
        _regionPersistCts?.Cancel();
        var cts = new CancellationTokenSource();
        _regionPersistCts = cts;
        _ = Task.Delay(600, cts.Token).ContinueWith(t =>
        {
            if (!t.IsCanceled) RunOnUi(() => _regionService?.SetRegion(_regionService.Region, persist: true));
        }, TaskScheduler.Default);
    }

    /// <summary>Fits the crop box around the last measured object with a margin (enables it).</summary>
    [RelayCommand]
    private void FitRegionToResult()
    {
        if (_activeMeasurement.ActiveResult?.BoundingBox is not { CornersFloorMeters.Length: 8 } box) return;
        double yaw = Math.Atan2(box.AxisLengthFloor.Y, box.AxisLengthFloor.X) * 180.0 / Math.PI;
        const double margin = 0.08;
        SetRegion(new MeasurementRegion(true, box.CenterFloorMeters.X, box.CenterFloorMeters.Y, yaw,
            box.LengthMeters + (2 * margin), box.WidthMeters + (2 * margin), 0, box.HeightMeters + margin), persist: true);
    }

    /// <summary>Centres the crop box where the cameras' optical axes meet the floor.</summary>
    [RelayCommand]
    private void CenterRegionOnCameras()
    {
        var c = System.Numerics.Vector2.Zero;
        int n = 0;
        foreach (var cam in _worldCameras)
        {
            var pos = cam.Pose.CameraPositionWorldMeters;
            var dir = System.Numerics.Vector3.TransformNormal(System.Numerics.Vector3.UnitZ, cam.CameraToWorld);
            if (dir.Z < -0.05f && pos.Z > 0)
            {
                float t = -pos.Z / dir.Z;
                c += new System.Numerics.Vector2(pos.X + (dir.X * t), pos.Y + (dir.Y * t));
                n++;
            }
        }
        if (n == 0) return;
        c /= n;
        SetRegion(Region with { Enabled = true, CenterX = c.X, CenterY = c.Y }, persist: true);
    }

    [RelayCommand]
    private void ResetRegion()
    {
        var d = new MeasurementRegion();
        SetRegion(d with { Enabled = Region.Enabled, CenterX = Region.CenterX, CenterY = Region.CenterY }, persist: true);
    }

    [RelayCommand]
    private void ToggleLive()
    {
        IsLiveUpdatesEnabled = !IsLiveUpdatesEnabled;
        StatusMessage = IsLiveUpdatesEnabled
            ? "Live 3D streaming resumed."
            : "3D cloud frozen — orbit and inspect freely. Click Resume Live to continue.";
    }

    [RelayCommand]
    private void ResetCamera() => ResetCameraRequested?.Invoke(this, EventArgs.Empty);

    [RelayCommand]
    private void RefreshFromLastFrame() => RegenerateFromLastFrame();

    private bool WantsCloudFrom(string serial)
    {
        if (string.Equals(serial, _cameraManager.ActiveCameraSerialNumber, StringComparison.OrdinalIgnoreCase)) return true;
        // Other cameras only contribute once they are placed in the world frame.
        foreach (var cam in _worldCameras)
            if (string.Equals(cam.SerialNumber, serial, StringComparison.OrdinalIgnoreCase)) return true;
        return false;
    }

    private void OnFrameReceived(object? sender, CapturedFrameSet frame)
    {
        if (!WantsCloudFrom(frame.SerialNumber)) return;
        _lastFrames[frame.SerialNumber] = frame;
        if (!IsLiveUpdatesEnabled) return;
        var gate = _gates.GetOrAdd(frame.SerialNumber, _ =>
        {
            var g = new LiveFrameGate(minIntervalMs: 150);
            g.SetActive(_pageActive);
            return g;
        });
        if (!gate.TryEnter()) return;
        gate.Complete(); // ProcessFrame has its own in-flight guard; the gate only rate-limits.
        ProcessFrame(frame);
    }

    private void RegenerateFromLastFrame()
    {
        foreach (var frame in _lastFrames.Values.ToList())
        {
            if (WantsCloudFrom(frame.SerialNumber)) ProcessFrame(frame);
        }
    }

    private void RegenerateOrRecolor() => CloudUpdated?.Invoke(this, LatestCloud);

    private void ProcessFrame(CapturedFrameSet frame)
    {
        string serial = frame.SerialNumber;
        if (!_processing.TryAdd(serial, 1))
            return; // already in flight for this camera

        int cameras = Math.Max(1, _worldCameras.Count(c => c.IsStreaming));
        var opts = new PointCloudGenerationOptions(
            PixelStride: Math.Max(2, PixelStride),
            MinDistanceMeters: Math.Max(0.03, MinDistanceCm / 100.0),
            MaxDistanceMeters: Math.Max(0.15, MaxDistanceCm / 100.0),
            MaxPointCount: cameras > 1 ? 11_000 : 16_000, // keep the merged scene smooth on Intel UHD Graphics 770
            EnableOutlierFilter: EnableOutlierFilter,
            DepthJumpThresholdMeters: 0.04);

        Task.Run(() =>
        {
            try
            {
                var cloud = _generator.Generate(BackgroundPreview.Subtract(_backgroundService, frame, dimColor: false), opts);
                _clouds[serial] = cloud;
                bool isPrimary = string.Equals(serial, _cameraManager.ActiveCameraSerialNumber, StringComparison.OrdinalIgnoreCase);

                RunOnUi(() =>
                {
                    if (isPrimary)
                    {
                        HasCloudData = cloud.PointCount > 0;
                        IsSimulated = cloud.IsSimulated;
                        SampledCount = cloud.SampledPixelCount;
                        FilteredCount = cloud.FilteredOutCount;
                        GenerationMs = cloud.GenerationMilliseconds;
                        MeanDepthCm = Math.Round(cloud.MeanDepthMeters * 100.0, 1);
                        BoundsText = cloud.PointCount > 0
                            ? $"X:{cloud.SizeMeters.X * 100:F0}  Y:{cloud.SizeMeters.Y * 100:F0}  Z:{cloud.SizeMeters.Z * 100:F0} cm"
                            : "—";
                    }

                    var layers = GetCloudLayers();
                    PointCount = layers.Sum(l => l.Cloud.PointCount);
                    StatusMessage = PointCount > 0
                        ? (layers.Count > 1
                            ? $"Showing {PointCount:N0} points from {layers.Count} cameras in the world frame."
                            : $"Showing {PointCount:N0} metric points (stride {cloud.PixelStride}, {cloud.GenerationMilliseconds:F1} ms){(IsWorldMode ? " in the world frame" : string.Empty)}.")
                        : "No valid points within selected min/max range.";

                    CloudUpdated?.Invoke(this, cloud);
                });
            }
            finally
            {
                _processing.TryRemove(serial, out _);
            }
        });
    }

    private static void RunOnUi(Action action)
    {
        var disp = Application.Current?.Dispatcher;
        if (disp is null || disp.CheckAccess()) action();
        else disp.BeginInvoke(action);
    }
}
