using System.Globalization;
using System.Windows;
using System.Windows.Data;
using System.Windows.Media;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.App.Converters;

public sealed class InvertBoolConverter : IValueConverter
{
    public object Convert(object value, Type targetType, object parameter, CultureInfo culture)
        => value is bool b ? !b : true;

    public object ConvertBack(object value, Type targetType, object parameter, CultureInfo culture)
        => value is bool b ? !b : false;
}

public sealed class BoolToVisibilityConverter : IValueConverter
{
    public bool Invert { get; set; }

    public object Convert(object value, Type targetType, object parameter, CultureInfo culture)
    {
        bool flag = value is bool b && b;
        if (Invert) flag = !flag;
        return flag ? Visibility.Visible : Visibility.Collapsed;
    }

    public object ConvertBack(object value, Type targetType, object parameter, CultureInfo culture)
        => value is Visibility v && v == Visibility.Visible;
}

public sealed class DepthQualityToBrushConverter : IValueConverter
{
    private static readonly SolidColorBrush Good = new(Color.FromRgb(0x22, 0xC5, 0x5E));
    private static readonly SolidColorBrush Marginal = new(Color.FromRgb(0xF5, 0x9E, 0x0B));
    private static readonly SolidColorBrush Poor = new(Color.FromRgb(0xEF, 0x44, 0x44));
    private static readonly SolidColorBrush Muted = new(Color.FromRgb(0x6B, 0x7A, 0x90));

    public object Convert(object value, Type targetType, object parameter, CultureInfo culture)
    {
        if (value is not DepthQualityStatus status) return Muted;
        return status switch
        {
            DepthQualityStatus.Good => Good,
            DepthQualityStatus.Marginal => Marginal,
            DepthQualityStatus.OutOfRange => Poor,
            DepthQualityStatus.Poor => Poor,
            DepthQualityStatus.NoData => Poor,
            _ => Muted
        };
    }

    public object ConvertBack(object value, Type targetType, object parameter, CultureInfo culture)
        => throw new NotSupportedException();
}

public sealed class ConnectionStateToBrushConverter : IValueConverter
{
    private static readonly SolidColorBrush Streaming = new(Color.FromRgb(0x22, 0xC5, 0x5E));
    private static readonly SolidColorBrush Connecting = new(Color.FromRgb(0xF5, 0x9E, 0x0B));
    private static readonly SolidColorBrush Faulted = new(Color.FromRgb(0xEF, 0x44, 0x44));
    private static readonly SolidColorBrush Disconnected = new(Color.FromRgb(0x6B, 0x7A, 0x90));

    public object Convert(object value, Type targetType, object parameter, CultureInfo culture)
    {
        if (value is not CameraConnectionState state) return Disconnected;
        return state switch
        {
            CameraConnectionState.Streaming or CameraConnectionState.Connected => Streaming,
            CameraConnectionState.Connecting => Connecting,
            CameraConnectionState.Faulted => Faulted,
            _ => Disconnected
        };
    }

    public object ConvertBack(object value, Type targetType, object parameter, CultureInfo culture)
        => throw new NotSupportedException();
}

public sealed class EnumEqualsConverter : IValueConverter
{
    public object Convert(object value, Type targetType, object parameter, CultureInfo culture)
        => value is not null && parameter is not null && value.ToString() == parameter.ToString();

    public object ConvertBack(object value, Type targetType, object parameter, CultureInfo culture)
    {
        if (value is true && parameter is not null)
            return Enum.Parse(targetType, parameter.ToString()!);
        return Binding.DoNothing;
    }
}
