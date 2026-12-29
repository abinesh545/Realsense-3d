using System.Numerics;
using DimensioningStudio.Core.Measurement;

namespace DimensioningStudio.Measurement;

/// <summary>
/// Maps a LuggageBound3D floor-frame fit onto the application's oriented bounding-box model.
/// </summary>
internal static class LuggageFitMapper
{
    public static LuggageFitMode ToLuggageMode(this MeasurementFitMode mode) => mode switch
    {
        MeasurementFitMode.Box => LuggageFitMode.Box,
        MeasurementFitMode.Soft => LuggageFitMode.Soft,
        _ => LuggageFitMode.Auto
    };

    public static string Describe(this LuggageObjectFit fit)
    {
        string method = fit.Mode switch
        {
            "box" => "box surface fit",
            "soft" => "soft-bag fit",
            _ => "auto surface fit"
        };
        string decision = fit.Diagnostics.TryGetValue("auto_decision", out var value)
            ? $" — {value}"
            : string.Empty;
        return $"{method}{decision}";
    }

    public static OrientedBoundingBox3D ToOrientedBoundingBox(LuggageObjectFit fit, Matrix4x4 cameraToFloor)
    {
        double yaw = fit.YawRadians;
        var axisLength = new Vector3((float)Math.Cos(yaw), (float)Math.Sin(yaw), 0f);
        var axisWidth = new Vector3((float)-Math.Sin(yaw), (float)Math.Cos(yaw), 0f);

        var cornersFloor = fit.CornersFloor.Count == 8
            ? fit.CornersFloor.ToArray()
            : BuildCorners(fit);

        var cornersCamera = new Vector3[8];
        if (Matrix4x4.Invert(cameraToFloor, out var floorToCamera))
        {
            for (int i = 0; i < 8; i++)
            {
                cornersCamera[i] = Vector3.Transform(cornersFloor[i], floorToCamera);
            }
        }
        else
        {
            Array.Copy(cornersFloor, cornersCamera, 8);
        }

        return new OrientedBoundingBox3D(
            CenterFloorMeters: new Vector3((float)fit.CenterX, (float)fit.CenterY, (float)(fit.H * 0.5)),
            AxisLengthFloor: axisLength,
            AxisWidthFloor: axisWidth,
            LengthMeters: fit.L,
            WidthMeters: fit.B,
            HeightMeters: fit.H,
            YawRadians: fit.YawRadians,
            CornersFloorMeters: cornersFloor,
            CornersCameraMeters: cornersCamera);
    }

    private static Vector3[] BuildCorners(LuggageObjectFit fit)
    {
        var corners = new Vector3[8];
        for (int i = 0; i < 4 && i < fit.CornersXy.Count; i++)
        {
            var p = fit.CornersXy[i];
            corners[i] = new Vector3(p.X, p.Y, 0f);
            corners[i + 4] = new Vector3(p.X, p.Y, (float)fit.H);
        }
        return corners;
    }
}
