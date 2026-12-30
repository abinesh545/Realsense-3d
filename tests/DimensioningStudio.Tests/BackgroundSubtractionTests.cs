using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Measurement;
using Xunit;

namespace DimensioningStudio.Tests;

public class BackgroundSubtractionTests
{
    private const int W = 80, H = 60;

    private static CapturedFrameSet Frame(Func<int, int, int> depthMm, int w = W, int h = H)
    {
        var intr = new CameraIntrinsics(w, h, 60f, 60f, w / 2f, h / 2f, "none", []);
        var depth = new ushort[w * h];
        for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) depth[(y * w) + x] = (ushort)depthMm(x, y);
        return new CapturedFrameSet
        {
            SerialNumber = "S1", SourceKind = CameraSourceKind.Simulated, FrameNumber = 1, TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = [], ColorWidth = 0, ColorHeight = 0, ColorStride = 0, ColorFormat = CameraPixelFormat.Bgr24,
            DepthData = depth, DepthWidth = w, DepthHeight = h, DepthScaleMeters = 0.001f, IsDepthAlignedToColor = true,
            ColorIntrinsics = intr, DepthIntrinsics = intr, Quality = DepthQualityMetrics.Empty, MeasuredFps = 30
        };
    }

    private static BackgroundModel Flat(int mm = 1000) =>
        BackgroundModel.Build(Enumerable.Range(0, 10).Select(_ => Frame((_, _) => mm)).ToList());

    private static bool InObject(int x, int y) => x is >= 30 and < 50 && y is >= 20 and < 40;

    [Fact]
    public void Static_scene_is_removed_and_a_new_object_is_kept()
    {
        var rng = new Random(3);
        var match = BackgroundSubtractor.Match(Flat(), Frame((x, y) => InObject(x, y) ? 800 : 1000 + rng.Next(-12, 13)));

        Assert.True(match.IsUsable);
        for (int y = 0; y < H; y++)
            for (int x = 0; x < W; x++)
                Assert.Equal(!InObject(x, y), match.Mask[(y * W) + x]);
    }

    [Fact]
    public void Single_noisy_pixels_are_removed_with_the_background()
    {
        var match = BackgroundSubtractor.Match(Flat(), Frame((x, y) => (x, y) is (10, 10) or (60, 50) ? 700 : 1000));
        Assert.Equal(0, match.ForegroundPixels);
    }

    [Fact]
    public void Background_that_flickers_between_two_depths_stays_background_on_both()
    {
        var frames = Enumerable.Range(0, 20).Select(i => Frame((x, _) => x < 40 && i % 3 == 0 ? 930 : 1000)).ToList();
        var model = BackgroundModel.Build(frames);
        Assert.Equal(0, BackgroundSubtractor.Match(model, Frame((x, _) => x < 40 ? 930 : 1000)).ForegroundPixels);
    }

    [Fact]
    public void Object_over_a_large_hole_in_the_background_is_kept()
    {
        var model = BackgroundModel.Build(Enumerable.Range(0, 10).Select(_ => Frame((x, y) => InObject(x, y) ? 0 : 1000)).ToList());
        var match = BackgroundSubtractor.Match(model, Frame((x, y) => InObject(x, y) ? 800 : 1000));
        Assert.Equal(400, match.ForegroundPixels);
    }

    [Fact]
    public void A_moved_camera_is_reported_instead_of_hiding_the_object()
    {
        var match = BackgroundSubtractor.Match(Flat(), Frame((x, _) => x < 40 ? 1200 : 1000));
        Assert.False(match.IsUsable);
        Assert.Contains("moved", match.Problem);
    }

    [Fact]
    public void A_different_resolution_is_reported()
    {
        Assert.False(BackgroundSubtractor.Match(Flat(), Frame((_, _) => 1000, 40, 30)).IsUsable);
    }

    [Fact]
    public void Single_camera_path_keeps_the_floor_and_the_object_and_clears_the_furniture()
    {
        // Camera 1 m above the floor looking straight down: world Z = 1 − depth.
        var camToFloor = new Matrix4x4(1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 1, 1);
        int Scene(int x) => x < 20 ? 700 : 1000; // furniture 30 cm high on the left
        var model = BackgroundModel.Build(Enumerable.Range(0, 10).Select(_ => Frame((x, _) => Scene(x))).ToList());
        var live = Frame((x, y) => InObject(x, y) ? 800 : Scene(x));

        var output = BackgroundSubtractor.Apply([live], model, camToFloor, out var problem);

        Assert.Null(problem);
        var d = output[0].DepthData;
        Assert.Equal(0, d[(30 * W) + 5]);
        Assert.Equal(800, d[(30 * W) + 40]);
        Assert.Equal(1000, d[(5 * W) + 70]);
        Assert.Equal(700, live.DepthData[(30 * W) + 5]); // input untouched
    }

    [Fact]
    public void Service_saves_reloads_switches_and_clears()
    {
        string dir = Path.Combine(Path.GetTempPath(), "ds-bg-" + Guid.NewGuid().ToString("N"));
        try
        {
            bool? persisted = null;
            var service = new BackgroundService(dir, false, v => persisted = v);
            service.SetModels([Flat()]);
            Assert.Null(service.ActiveFor("S1"));
            service.SetEnabled(true);
            Assert.True(persisted);
            Assert.NotNull(service.ActiveFor("S1"));

            var reloaded = new BackgroundService(dir, true);
            var m = reloaded.ActiveFor("S1");
            Assert.NotNull(m);
            Assert.Equal(1.0f, m!.MedianDepth[0], 3);
            Assert.Equal(10, m.FramesUsed);

            service.Clear();
            Assert.False(service.Enabled);
            Assert.False(persisted);
            Assert.Empty(new BackgroundService(dir, true).Models);
        }
        finally
        {
            if (Directory.Exists(dir)) Directory.Delete(dir, recursive: true);
        }
    }
}

/// <summary>Colour + depth image subtraction for Depth Anything V3 / Fusion views (pixels RealSense cannot judge).</summary>
public class ColorImageSubtractionTests
{
    private const int W = 80, H = 60;

    /// <summary>Frame with BGR colour aligned to depth.</summary>
    private static CapturedFrameSet Frame(Func<int, int, int> depthMm, Func<int, int, (byte R, byte G, byte B)> rgb)
    {
        var intr = new CameraIntrinsics(W, H, 60f, 60f, W / 2f, H / 2f, "none", []);
        var depth = new ushort[W * H];
        var color = new byte[W * H * 3];
        for (int y = 0; y < H; y++)
        {
            for (int x = 0; x < W; x++)
            {
                int i = (y * W) + x;
                depth[i] = (ushort)depthMm(x, y);
                var (r, g, b) = rgb(x, y);
                color[(i * 3) + 0] = b; color[(i * 3) + 1] = g; color[(i * 3) + 2] = r;
            }
        }
        return new CapturedFrameSet
        {
            SerialNumber = "S1", SourceKind = CameraSourceKind.Simulated, FrameNumber = 1, TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = color, ColorWidth = W, ColorHeight = H, ColorStride = W * 3, ColorFormat = CameraPixelFormat.Bgr24,
            DepthData = depth, DepthWidth = W, DepthHeight = H, DepthScaleMeters = 0.001f, IsDepthAlignedToColor = true,
            ColorIntrinsics = intr, DepthIntrinsics = intr, Quality = DepthQualityMetrics.Empty, MeasuredFps = 30
        };
    }

    // Empty scene: grey floor at 1 m, a dark cable region (x < 20) where RealSense never has depth.
    private static bool Cable(int x, int _) => x < 20;
    private static bool Bag(int x, int y) => x is >= 40 and < 60 && y is >= 20 and < 40;
    private static (byte, byte, byte) SceneColor(int x, int y) => Cable(x, y) ? ((byte)20, (byte)20, (byte)25) : ((byte)150, (byte)150, (byte)140);

    private static BackgroundModel EmptyScene() =>
        BackgroundModel.Build(Enumerable.Range(0, 8).Select(_ => Frame((x, y) => Cable(x, y) ? 0 : 1000, SceneColor)).ToList());

    [Fact]
    public void Empty_scene_stores_its_colour_and_survives_save_and_load()
    {
        var m = EmptyScene();
        Assert.True(m.HasColor);
        Assert.Equal(150, m.MedianColorRgb![(30 * W + 30) * 3]);
        string path = Path.Combine(Path.GetTempPath(), $"bg_{Guid.NewGuid():N}.bg");
        try
        {
            m.Save(path);
            var back = BackgroundModel.Load(path);
            Assert.Equal(m.MedianColorRgb, back.MedianColorRgb);
            Assert.Equal(m.MedianDepth, back.MedianDepth);
        }
        finally { File.Delete(path); }
    }

    [Fact]
    public void Pixels_without_RealSense_depth_are_judged_by_colour()
    {
        var model = EmptyScene();
        // Now: a red bag at 0.8 m; the camera's auto exposure made everything 25 % brighter. RealSense still has no
        // depth on the cable and loses the bag's dark corner; Depth Anything V3 gives depth everywhere.
        bool Corner(int x, int y) => x is >= 40 and < 46 && y is >= 20 and < 26;
        (byte, byte, byte) Bright((byte R, byte G, byte B) c) => ((byte)Math.Min(255, c.R * 1.25), (byte)Math.Min(255, c.G * 1.25), (byte)Math.Min(255, c.B * 1.25));
        var now = Frame((x, y) => Cable(x, y) || Corner(x, y) ? 0 : Bag(x, y) ? 800 : 1000,
                        (x, y) => Bright(Bag(x, y) ? ((byte)170, (byte)30, (byte)30) : SceneColor(x, y)));
        var rs = new float[W * H];
        var da = new float[W * H];
        for (int i = 0; i < rs.Length; i++)
        {
            int x = i % W, y = i / W;
            rs[i] = now.DepthData[i] * 0.001f;
            da[i] = Bag(x, y) ? 0.8f : Cable(x, y) ? 0.97f : 1.0f; // DA depth on the cable is slightly off
        }

        var match = BackgroundSubtractor.MatchWithColor(model, rs, da, now, W, H);
        Assert.True(match.IsUsable);
        for (int y = 0; y < H; y++)
        {
            for (int x = 0; x < W; x++)
            {
                bool background = match.Mask[(y * W) + x];
                Assert.True(Bag(x, y) ? !background : background, $"pixel {x},{y}: background={background}");
            }
        }

        // Depth-only subtraction (what the Depth Anything pages had): the cable survives as foreground.
        var depthOnly = BackgroundSubtractor.Match(model, da, W, H);
        Assert.Contains(Enumerable.Range(0, W * H), i => Cable(i % W, i / W) && !depthOnly.Mask[i]);
    }

    [Fact]
    public void Small_colour_only_changes_are_removed_but_a_large_object_without_depth_is_kept()
    {
        var model = EmptyScene();
        // Now: a 6×6 shadow on the cable (colour changed, no depth anywhere) and a big black bag (20×20) that
        // RealSense cannot see at all — both judged by colour only.
        bool Shadow(int x, int y) => x is >= 5 and < 11 && y is >= 5 and < 11;
        bool BlackBag(int x, int y) => x is >= 40 and < 60 && y is >= 30 and < 50;
        var now = Frame((x, y) => Cable(x, y) || BlackBag(x, y) ? 0 : 1000,
                        (x, y) => Shadow(x, y) ? ((byte)90, (byte)90, (byte)95) : BlackBag(x, y) ? ((byte)5, (byte)5, (byte)5) : SceneColor(x, y));
        var rs = new float[W * H];
        var da = new float[W * H];
        for (int i = 0; i < rs.Length; i++)
        {
            int x = i % W, y = i / W;
            rs[i] = now.DepthData[i] * 0.001f;
            da[i] = BlackBag(x, y) ? 0.75f : 1.0f;
        }
        var match = BackgroundSubtractor.MatchWithColor(model, rs, da, now, W, H);
        Assert.All(Enumerable.Range(0, W * H).Where(i => Shadow(i % W, i / W)), i => Assert.True(match.Mask[i]));
        Assert.All(Enumerable.Range(0, W * H).Where(i => BlackBag(i % W, i / W)), i => Assert.False(match.Mask[i]));
    }
}
