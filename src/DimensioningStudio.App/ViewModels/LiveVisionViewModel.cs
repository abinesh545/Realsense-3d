using System.Windows;
using System.Windows.Media.Imaging;
using CommunityToolkit.Mvvm.ComponentModel;
using DimensioningStudio.App.Services;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;

namespace DimensioningStudio.App.ViewModels;

public sealed partial class LiveVisionViewModel : ObservableObject, IPageLifecycle
{
    private readonly ICameraManager _cameraManager;
    private readonly ISettingsService _settingsService;

    private WriteableBitmap? _colorBitmap;
    private WriteableBitmap? _depthBitmap;
    private WriteableBitmap? _overlayBitmap;
    private byte[]? _depthScratch;
    private byte[]? _overlayScratch;
    private readonly LiveFrameGate _liveGate = new(minIntervalMs: 50);

    [ObservableProperty] private VisionFeedMode _feedMode = VisionFeedMode.SideBySide;
    [ObservableProperty] private WriteableBitmap? _colorImage;
    [ObservableProperty] private WriteableBitmap? _depthImage;
    [ObservableProperty] private WriteableBitmap? _overlayImage;
    [ObservableProperty] private bool _hasActiveStream;
    [ObservableProperty] private bool _isSimulated;
    [ObservableProperty] private string _cameraLabel = "No active camera";
    [ObservableProperty] private double _measuredFps;
    [ObservableProperty] private long _frameNumber;
    [ObservableProperty] private double _validPercent;
    [ObservableProperty] private double _centerDistanceCm;
    [ObservableProperty] private double _medianDistanceCm;
    [ObservableProperty] private double _minDistanceCm;
    [ObservableProperty] private double _maxDistanceCm;
    [ObservableProperty] private DepthQualityStatus _qualityStatus = DepthQualityStatus.Unknown;
    [ObservableProperty] private string _qualityMessage = "Connect a D405 camera in Camera Management to start streaming.";
    [ObservableProperty] private string _alignmentLabel = "—";
    [ObservableProperty] private string _resolutionLabel = "—";

    public LiveVisionViewModel(ICameraManager cameraManager, ISettingsService settingsService)
    {
        _cameraManager = cameraManager;
        _settingsService = settingsService;
        _cameraManager.ActiveCameraChanged += (_, dev) =>
        {
            Application.Current?.Dispatcher.BeginInvoke(() =>
            {
                HasActiveStream = dev is not null;
                IsSimulated = dev?.Info.IsSimulated ?? false;
                CameraLabel = dev?.Info.DisplayName ?? "No active camera";
                if (dev is null)
                {
                    ColorImage = null;
                    DepthImage = null;
                    OverlayImage = null;
                    QualityStatus = DepthQualityStatus.Unknown;
                    QualityMessage = "Connect a D405 camera in Camera Management to start streaming.";
                }
            });
        };
        _cameraManager.ActiveFrameReceived += OnActiveFrameReceived;
    }

    public void OnNavigatedTo() => _liveGate.SetActive(true);

    public void OnNavigatedFrom() => _liveGate.SetActive(false);

    private void OnActiveFrameReceived(object? sender, CapturedFrameSet frame)
    {
        if (!_liveGate.TryEnter())
            return;

        double minM = _settingsService.Current.IdealMinRangeMeters;
        double maxM = _settingsService.Current.ExtendedMaxRangeMeters;

        Application.Current?.Dispatcher.BeginInvoke(() =>
        {
            try
            {
                if (FeedMode is VisionFeedMode.Color or VisionFeedMode.SideBySide)
                {
                    FrameToBitmapConverter.UpdateColorBitmap(ref _colorBitmap, frame);
                    ColorImage = _colorBitmap;
                }
                if (FeedMode is VisionFeedMode.Depth or VisionFeedMode.SideBySide)
                {
                    FrameToBitmapConverter.UpdateDepthBitmap(ref _depthBitmap, ref _depthScratch, frame, minM, maxM);
                    DepthImage = _depthBitmap;
                }
                if (FeedMode == VisionFeedMode.AlignedOverlay)
                {
                    FrameToBitmapConverter.UpdateOverlayBitmap(ref _overlayBitmap, ref _overlayScratch, frame, minM, maxM);
                    OverlayImage = _overlayBitmap;
                }

                HasActiveStream = true;
                IsSimulated = frame.SourceKind == CameraSourceKind.Simulated;
                MeasuredFps = frame.MeasuredFps;
                FrameNumber = frame.FrameNumber;
                ValidPercent = frame.Quality.ValidPercentage;
                CenterDistanceCm = frame.Quality.CenterDistanceMeters * 100.0;
                MedianDistanceCm = frame.Quality.MedianDistanceMeters * 100.0;
                MinDistanceCm = frame.Quality.MinDistanceMeters * 100.0;
                MaxDistanceCm = frame.Quality.MaxDistanceMeters * 100.0;
                QualityStatus = frame.Quality.Status;
                QualityMessage = frame.Quality.StatusMessage;
                AlignmentLabel = frame.IsDepthAlignedToColor ? "Depth → Color Aligned" : "Unaligned Raw Streams";
                ResolutionLabel = $"{frame.ColorWidth} × {frame.ColorHeight} / {frame.DepthWidth} × {frame.DepthHeight}";
            }
            finally
            {
                _liveGate.Complete();
            }
        });
    }
}
