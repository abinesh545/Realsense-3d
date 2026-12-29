using System.ComponentModel;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using DimensioningStudio.App.ViewModels;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.App.Views;

/// <summary>
/// Measurement Studio. The code-behind only handles the operator ROI rectangle on the LIVE RGB view:
/// mouse positions are taken in <see cref="RoiHost"/> coordinates (which are also the coordinates of
/// <see cref="RoiCanvas"/>), clamped onto the letterboxed image and converted to colour-image pixels.
/// </summary>
public partial class MeasurementStudioView : UserControl
{
    private const int MinRoiPixels = 6;

    private MeasurementStudioViewModel? _vm;
    private bool _dragging;
    private Point _dragStart;

    public MeasurementStudioView()
    {
        InitializeComponent();
        DataContextChanged += OnDataContextChanged;
        RoiHost.SizeChanged += (_, _) => RedrawRoi();
        ColorImage.SizeChanged += (_, _) => RedrawRoi();
        Unloaded += OnUnloaded;
    }

    private void OnDataContextChanged(object sender, DependencyPropertyChangedEventArgs e)
    {
        if (_vm is not null) _vm.PropertyChanged -= OnVmPropertyChanged;
        _vm = e.NewValue as MeasurementStudioViewModel;
        if (_vm is not null) _vm.PropertyChanged += OnVmPropertyChanged;
        RedrawRoi();
    }

    private void OnUnloaded(object sender, RoutedEventArgs e)
    {
        CancelDrag();
        if (_vm is not null) _vm.PropertyChanged -= OnVmPropertyChanged;
    }

    private void OnVmPropertyChanged(object? sender, PropertyChangedEventArgs e)
    {
        if (e.PropertyName is nameof(MeasurementStudioViewModel.LiveColorImage) or nameof(MeasurementStudioViewModel.HasRoi))
        {
            RedrawRoi();
        }
    }

    // ------------------------------------------------------------------ layout: host coords <-> image pixels

    /// <summary>Where the image is drawn inside <see cref="RoiHost"/> and how many host units one pixel spans.</summary>
    private readonly record struct ImageLayout(Rect Bounds, double Scale, int PixelWidth, int PixelHeight)
    {
        public bool IsValid => Scale > 0;
    }

    private ImageLayout GetImageLayout()
    {
        if (ColorImage.Source is not System.Windows.Media.Imaging.BitmapSource bmp) return default;
        int pixelW = bmp.PixelWidth;
        int pixelH = bmp.PixelHeight;
        double ctrlW = ColorImage.ActualWidth;
        double ctrlH = ColorImage.ActualHeight;
        if (ctrlW <= 0 || ctrlH <= 0 || pixelW <= 0 || pixelH <= 0) return default;

        // Uniform stretch inside the Image element (normally the element is already the fitted size).
        double scale = Math.Min(ctrlW / pixelW, ctrlH / pixelH);
        double innerX = (ctrlW - (pixelW * scale)) / 2.0;
        double innerY = (ctrlH - (pixelH * scale)) / 2.0;

        // The Image is centred in RoiHost, so translate its origin into host/canvas coordinates.
        Point origin = ColorImage.TranslatePoint(new Point(innerX, innerY), RoiHost);
        return new ImageLayout(new Rect(origin, new Size(pixelW * scale, pixelH * scale)), scale, pixelW, pixelH);
    }

    private static Point Clamp(Point p, Rect r) =>
        new(Math.Clamp(p.X, r.Left, r.Right), Math.Clamp(p.Y, r.Top, r.Bottom));

    // ------------------------------------------------------------------ mouse

    private void OnColorMouseDown(object sender, MouseButtonEventArgs e)
    {
        var layout = GetImageLayout();
        if (_vm is null || !layout.IsValid) return;

        _dragStart = Clamp(e.GetPosition(RoiHost), layout.Bounds);
        _dragging = true;
        RoiHost.CaptureMouse();
        DrawRectangle(_dragStart, _dragStart);
        e.Handled = true;
    }

    private void OnColorMouseMove(object sender, MouseEventArgs e)
    {
        if (!_dragging) return;
        if (e.LeftButton != MouseButtonState.Pressed)
        {
            // Button released outside the window without a MouseUp: finish where we are.
            FinishDrag(e.GetPosition(RoiHost));
            return;
        }

        var layout = GetImageLayout();
        if (!layout.IsValid) return;
        DrawRectangle(_dragStart, Clamp(e.GetPosition(RoiHost), layout.Bounds));
    }

    private void OnColorMouseUp(object sender, MouseButtonEventArgs e)
    {
        if (!_dragging) return;
        FinishDrag(e.GetPosition(RoiHost));
        e.Handled = true;
    }

    private void OnRoiRightClick(object sender, MouseButtonEventArgs e)
    {
        if (_dragging)
        {
            CancelDrag();
            e.Handled = true;
        }
    }

    private void OnRoiLostCapture(object sender, MouseEventArgs e)
    {
        // Focus loss, Alt+Tab, a dialog, etc. Drop the half-drawn rectangle and show the committed ROI again.
        if (_dragging) CancelDrag();
    }

    protected override void OnPreviewKeyDown(KeyEventArgs e)
    {
        if (_dragging && e.Key == Key.Escape)
        {
            CancelDrag();
            e.Handled = true;
        }
        base.OnPreviewKeyDown(e);
    }

    private void FinishDrag(Point endPosition)
    {
        _dragging = false;
        if (RoiHost.IsMouseCaptured) RoiHost.ReleaseMouseCapture();

        var layout = GetImageLayout();
        if (_vm is not null && layout.IsValid)
        {
            Point end = Clamp(endPosition, layout.Bounds);
            var b = layout.Bounds;
            int x0 = (int)Math.Floor((Math.Min(_dragStart.X, end.X) - b.Left) / layout.Scale);
            int y0 = (int)Math.Floor((Math.Min(_dragStart.Y, end.Y) - b.Top) / layout.Scale);
            int x1 = (int)Math.Ceiling((Math.Max(_dragStart.X, end.X) - b.Left) / layout.Scale);
            int y1 = (int)Math.Ceiling((Math.Max(_dragStart.Y, end.Y) - b.Top) / layout.Scale);

            x0 = Math.Clamp(x0, 0, layout.PixelWidth);
            y0 = Math.Clamp(y0, 0, layout.PixelHeight);
            x1 = Math.Clamp(x1, 0, layout.PixelWidth);
            y1 = Math.Clamp(y1, 0, layout.PixelHeight);

            // A click (tiny drag) keeps the existing ROI instead of replacing it.
            if (x1 - x0 >= MinRoiPixels && y1 - y0 >= MinRoiPixels)
            {
                _vm.SetOperatorRegion(new ImageRegion(x0, y0, x1 - x0, y1 - y0), layout.PixelWidth, layout.PixelHeight);
            }
        }

        RedrawRoi();
    }

    private void CancelDrag()
    {
        _dragging = false;
        if (RoiHost.IsMouseCaptured) RoiHost.ReleaseMouseCapture();
        RedrawRoi();
    }

    // ------------------------------------------------------------------ drawing (host == canvas coordinates)

    private void DrawRectangle(Point a, Point b)
    {
        Canvas.SetLeft(RoiRectangle, Math.Min(a.X, b.X));
        Canvas.SetTop(RoiRectangle, Math.Min(a.Y, b.Y));
        RoiRectangle.Width = Math.Abs(a.X - b.X);
        RoiRectangle.Height = Math.Abs(a.Y - b.Y);
        RoiRectangle.Visibility = Visibility.Visible;
    }

    private void RedrawRoi()
    {
        if (_dragging) return;

        var region = _vm?.RoiRegion;
        var layout = GetImageLayout();
        if (region is null || region.IsEmpty || !layout.IsValid)
        {
            RoiRectangle.Visibility = Visibility.Collapsed;
            return;
        }

        var b = layout.Bounds;
        DrawRectangle(
            new Point(b.Left + (region.X * layout.Scale), b.Top + (region.Y * layout.Scale)),
            new Point(b.Left + ((region.X + region.Width) * layout.Scale), b.Top + ((region.Y + region.Height) * layout.Scale)));
    }
}
