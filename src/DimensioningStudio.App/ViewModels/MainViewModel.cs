using CommunityToolkit.Mvvm.ComponentModel;
using CommunityToolkit.Mvvm.Input;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.App.ViewModels;

public sealed partial class MainViewModel : ObservableObject
{
    private readonly ICameraManager _cameraManager;

    public CameraManagementViewModel CameraManagementVm { get; }
    public LiveVisionViewModel LiveVisionVm { get; }
    public MasterCalibrationViewModel CalibrationVm { get; }
    public MeasurementStudioViewModel MeasurementStudioVm { get; }
    public Viewer3DViewModel Viewer3DVm { get; }
    public MeasurementHistoryViewModel HistoryVm { get; }
    public SettingsViewModel SettingsVm { get; }
    public DepthAnythingSectionViewModel DepthAnythingVm { get; }
    public CollaborativeSectionViewModel CollaborativeVm { get; }
    public MeasurementLogViewModel MeasurementLogVm { get; }

    [ObservableProperty] private object _currentView;
    [ObservableProperty] private string _selectedPage = "CameraManagement";
    [ObservableProperty] private string _globalCameraStatus = "No Camera";
    [ObservableProperty] private bool _isCameraStreaming;
    [ObservableProperty] private bool _isSimulatedActive;

    public MainViewModel(
        ICameraManager cameraManager,
        CameraManagementViewModel cameraManagementVm,
        LiveVisionViewModel liveVisionVm,
        MasterCalibrationViewModel calibrationVm,
        MeasurementStudioViewModel measurementStudioVm,
        Viewer3DViewModel viewer3DVm,
        MeasurementHistoryViewModel historyVm,
        SettingsViewModel settingsVm,
        DepthAnythingSectionViewModel depthAnythingVm,
        CollaborativeSectionViewModel collaborativeVm,
        MeasurementLogViewModel measurementLogVm)
    {
        MeasurementLogVm = measurementLogVm;
        DepthAnythingVm = depthAnythingVm;
        CollaborativeVm = collaborativeVm;
        _cameraManager = cameraManager;
        CameraManagementVm = cameraManagementVm;
        LiveVisionVm = liveVisionVm;
        CalibrationVm = calibrationVm;
        MeasurementStudioVm = measurementStudioVm;
        Viewer3DVm = viewer3DVm;
        HistoryVm = historyVm;
        SettingsVm = settingsVm;

        _currentView = CameraManagementVm;
        CameraManagementVm.OnNavigatedTo();

        _cameraManager.DevicesChanged += (_, _) => RunOnUi(UpdateHeaderStatus);
        _cameraManager.ActiveCameraChanged += (_, _) => RunOnUi(UpdateHeaderStatus);
        UpdateHeaderStatus();
    }

    [RelayCommand]
    public void Navigate(string page)
    {
        object next = page switch
        {
            "CameraManagement" => CameraManagementVm,
            "LiveVision" => LiveVisionVm,
            "Calibration" => CalibrationVm,
            "MeasurementStudio" => MeasurementStudioVm,
            "DepthAnything" => DepthAnythingVm,
            "Collaborative" => CollaborativeVm,
            "Viewer3D" => Viewer3DVm,
            "History" => HistoryVm,
            "MeasurementLog" => MeasurementLogVm,
            "Settings" => SettingsVm,
            _ => CameraManagementVm
        };

        if (!ReferenceEquals(next, CurrentView) && CurrentView is IPageLifecycle leaving)
        {
            leaving.OnNavigatedFrom();
        }

        SelectedPage = page;
        CurrentView = next;

        if (next is IPageLifecycle entering)
        {
            entering.OnNavigatedTo();
        }

        if (page == "History")
        {
            HistoryVm.OnNavigatedTo();
        }
    }

    private void UpdateHeaderStatus()
    {
        var active = _cameraManager.ActiveCamera;
        if (active is null)
        {
            GlobalCameraStatus = "No Camera Connected";
            IsCameraStreaming = false;
            IsSimulatedActive = false;
        }
        else
        {
            IsSimulatedActive = active.Info.IsSimulated;
            IsCameraStreaming = active.State == CameraConnectionState.Streaming;
            int count = _cameraManager.ConnectedDevices.Count;
            GlobalCameraStatus = (active.Info.IsSimulated
                ? $"[SIM] {active.Info.SerialNumber}"
                : $"{active.Info.ModelName} • {active.Info.SerialNumber}") +
                (count > 1 ? $"  (+{count - 1} more, primary shown)" : string.Empty);
        }
    }

    private static void RunOnUi(Action action)
    {
        var disp = System.Windows.Application.Current?.Dispatcher;
        if (disp is null || disp.CheckAccess()) action();
        else disp.BeginInvoke(action);
    }
}
