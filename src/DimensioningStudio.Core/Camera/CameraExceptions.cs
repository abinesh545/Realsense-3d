namespace DimensioningStudio.Core.Camera;

/// <summary>
/// Exception raised when a camera operation fails in a recoverable way.
/// </summary>
public class CameraOperationException : Exception
{
    public string? SerialNumber { get; }

    public CameraOperationException(string message, string? serialNumber = null, Exception? innerException = null)
        : base(message, innerException)
    {
        SerialNumber = serialNumber;
    }
}

/// <summary>
/// Exception raised when a requested camera device is not connected or was disconnected.
/// </summary>
public sealed class CameraNotConnectedException : CameraOperationException
{
    public CameraNotConnectedException(string serialNumber, string message = "Camera is not connected.")
        : base(message, serialNumber)
    {
    }
}
