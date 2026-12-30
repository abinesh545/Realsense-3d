using System.Numerics;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;

namespace DimensioningStudio.Measurement.DualCamera;

/// <summary>
/// One calibrated camera's contribution to a fused measurement: a temporally median-filtered depth image
/// (metres, 0 = no data), its intrinsics and its pose in the shared ArUco world frame.
/// The same depth image is used to create points and, for the other cameras, to test free space.
/// </summary>
public sealed class FusedDepthView
{
    public FusedDepthView(
        string serialNumber,
        string label,
        CameraIntrinsics intrinsics,
        float[] depthMeters,
        Matrix4x4 cameraToWorld,
        WorldPoseCalibration? worldPose = null,
        CapturedFrameSet? referenceFrame = null,
        int framesUsed = 1,
        int unstablePixels = 0)
    {
        UnstablePixels = unstablePixels;
        if (intrinsics.Width <= 0 || intrinsics.Height <= 0 || depthMeters.Length < intrinsics.Width * intrinsics.Height)
            throw new ArgumentException("Depth image does not match the intrinsics size.", nameof(depthMeters));
        if (!Matrix4x4.Invert(cameraToWorld, out var worldToCamera))
            throw new ArgumentException("Camera-to-world transform is not invertible.", nameof(cameraToWorld));

        SerialNumber = serialNumber;
        Label = label;
        Intrinsics = intrinsics;
        DepthMeters = depthMeters;
        CameraToWorld = cameraToWorld;
        WorldToCamera = worldToCamera;
        WorldPose = worldPose;
        ReferenceFrame = referenceFrame;
        FramesUsed = framesUsed;

        int valid = 0;
        for (int i = 0; i < Width * Height; i++) if (depthMeters[i] > 0) valid++;
        ValidDepthPercentage = valid * 100.0 / (Width * Height);
        CameraPositionWorld = Vector3.Transform(Vector3.Zero, cameraToWorld);
    }

    public string SerialNumber { get; }
    public string Label { get; }
    public CameraIntrinsics Intrinsics { get; }
    public int Width => Intrinsics.Width;
    public int Height => Intrinsics.Height;
    public float[] DepthMeters { get; }
    public Matrix4x4 CameraToWorld { get; }
    public Matrix4x4 WorldToCamera { get; }
    public Vector3 CameraPositionWorld { get; }
    public WorldPoseCalibration? WorldPose { get; }

    /// <summary>Last captured frame (colour for point colours and the result overlay). Null for synthetic views.</summary>
    public CapturedFrameSet? ReferenceFrame { get; }

    public int FramesUsed { get; }
    public double ValidDepthPercentage { get; }

    /// <summary>Pixels dropped by the temporal stability filter (depth jumped between frames).</summary>
    public int UnstablePixels { get; }

    /// <summary>
    /// Image subtraction: true where the pixel shows the empty scene. Those pixels never become object points, but
    /// their depth stays available for floor levelling and for the other cameras' free-space test.
    /// </summary>
    public bool[]? BackgroundMask { get; init; }

    /// <summary>Same view with a background mask attached.</summary>
    public FusedDepthView WithBackground(bool[] mask) =>
        new(SerialNumber, Label, Intrinsics, DepthMeters, CameraToWorld, WorldPose, ReferenceFrame, FramesUsed, UnstablePixels) { BackgroundMask = mask };

    public float DepthAt(int x, int y) => DepthMeters[(y * Width) + x];

    /// <summary>Projects a world point into this camera. Returns false when it is behind the camera.</summary>
    public bool Project(Vector3 world, out float u, out float v, out float zCam)
    {
        var pc = Vector3.Transform(world, WorldToCamera);
        zCam = pc.Z;
        if (pc.Z <= 0.02f)
        {
            u = v = float.NaN;
            return false;
        }
        u = (pc.X / pc.Z * Intrinsics.Fx) + Intrinsics.Ppx;
        v = (pc.Y / pc.Z * Intrinsics.Fy) + Intrinsics.Ppy;
        return true;
    }

    public bool IsInsideImage(float u, float v, float marginPx = 0) =>
        u >= marginPx && v >= marginPx && u <= Width - 1 - marginPx && v <= Height - 1 - marginPx;

    /// <summary>Temporal filter tuning: a pixel's median absolute deviation may be at most Base + PerM2 · z² (≈ 3σ of D405 stereo noise).</summary>
    // Plain white cartons (no texture; the D405 has no projector) are noisy frame to frame. The earlier
    // 4 mm + 1.6 cm·z² rejected ~40% of a hardware view, including a carton's whole top face.
    public const double StableSpreadBaseMeters = 0.008;
    public const double StableSpreadPerMeter2 = 0.03;
    /// <summary>A sample this far from the median (at least) counts as "a different surface".</summary>
    public const double StableJumpMinMeters = 0.03;
    public const double StableJumpFactor = 2.5;

    /// <summary>
    /// Builds a view from a burst of frames. Per pixel:
    /// <list type="bullet">
    /// <item>it needs a valid sample in at least 60% of the frames (half for bursts of 1–2 frames);</item>
    /// <item>its samples must agree: the median absolute deviation may not exceed 4 mm + 1.6 cm · z² (≈ 3σ of D405
    /// stereo noise, which grows with z²). Pixels that flicker between object and background, multipath and speckle
    /// fail this test;</item>
    /// <item>the depth is the median of the samples.</item>
    /// </list>
    /// </summary>
    public static FusedDepthView FromFrames(
        string serialNumber,
        string label,
        IReadOnlyList<CapturedFrameSet> frames,
        Matrix4x4 cameraToWorld,
        WorldPoseCalibration? worldPose,
        bool temporalFilter = true)
    {
        if (frames.Count == 0) throw new ArgumentException("At least one frame is required.", nameof(frames));
        var last = frames[^1];
        int w = last.DepthWidth, h = last.DepthHeight;
        var intr = last.DepthIntrinsics;
        if (intr.Width != w || intr.Height != h)
            intr = intr with { Width = w, Height = h };

        var usable = frames.Where(f => f.DepthWidth == w && f.DepthHeight == h && f.DepthData.Length >= w * h).ToList();
        int n = usable.Count;
        int minValid = Math.Max(1, (n + 1) / 2);
        var depth = new float[w * h];
        var samples = new float[n];
        var deviations = new float[n];
        int unstable = 0;

        for (int i = 0; i < w * h; i++)
        {
            int k = 0;
            for (int f = 0; f < n; f++)
            {
                ushort raw = usable[f].DepthData[i];
                if (raw != 0) samples[k++] = raw * usable[f].DepthScaleMeters;
            }
            if (k < minValid)
            {
                if (k > 0 && temporalFilter) unstable++;
                continue;
            }
            if (k == 1) { depth[i] = samples[0]; continue; }
            Array.Sort(samples, 0, k);
            float med = (k & 1) == 1 ? samples[k / 2] : 0.5f * (samples[(k / 2) - 1] + samples[k / 2]);
            if (temporalFilter && k >= 3)
            {
                // Median absolute deviation: robust to a minority of outlier frames, large when the pixel
                // alternates between two surfaces (object edge vs. background) or is pure noise.
                for (int j = 0; j < k; j++) deviations[j] = MathF.Abs(samples[j] - med);
                Array.Sort(deviations, 0, k);
                float mad = deviations[k / 2];
                double tol = StableSpreadBaseMeters + (StableSpreadPerMeter2 * med * med);
                int disagree = 0;
                double jump = Math.Max(StableJumpMinMeters, StableJumpFactor * tol);
                for (int j = 0; j < k; j++) if (deviations[j] > jump) disagree++;
                // Unstable: noisy beyond the D405's own noise on plain surfaces, or more than a third of the frames
                // saw a clearly different surface (edge flicker, multipath). Ordinary stereo noise on textureless
                // surfaces (white cartons) is averaged by the median and must not be rejected.
                if (mad > tol || disagree * 3 > k)
                {
                    unstable++;
                    continue;
                }
            }
            depth[i] = med;
        }

        return new FusedDepthView(serialNumber, label, intr, depth, cameraToWorld, worldPose, last, n, unstable);
    }
}
