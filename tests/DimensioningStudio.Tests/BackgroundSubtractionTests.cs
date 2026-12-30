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
