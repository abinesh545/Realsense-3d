using System.Numerics;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Measurement.DualCamera;
using Xunit;
using Xunit.Abstractions;

namespace DimensioningStudio.Tests;

/// <summary>
/// Dual-camera fused measurement on ray-cast synthetic scenes. Two cameras are placed like the real rig
/// (≈0.7 m high, ≈1 m apart, both looking at the shared floor area) and render exact depth images.
/// </summary>
public sealed class DualCameraMeasurementTests
{
    private readonly ITestOutputHelper _out;

    public DualCameraMeasurementTests(ITestOutputHelper output) => _out = output;

    // ------------------------------------------------------------------ synthetic scene

    /// <summary>Yawed box resting at height Z0..Z1.</summary>
    private sealed record SceneBox(Vector2 Center, float Length, float Width, float Z0, float Z1, float YawDeg = 0)
    {
        public double Volume => Length * Width * (Z1 - Z0);
    }

    private static readonly Vector3 Cam1 = new(-0.275f, -0.018f, 0.685f);
    private static readonly Vector3 Cam2 = new(0.689f, 0.061f, 0.746f);
    private static readonly Vector3 Target = new(0.21f, -0.10f, 0f);

    private static Matrix4x4 LookAt(Vector3 eye, Vector3 target)
    {
        var z = Vector3.Normalize(target - eye);
        var x = Vector3.Normalize(Vector3.Cross(z, Vector3.UnitZ));
        var y = Vector3.Cross(z, x);
        return new Matrix4x4(
            x.X, x.Y, x.Z, 0,
            y.X, y.Y, y.Z, 0,
            z.X, z.Y, z.Z, 0,
            eye.X, eye.Y, eye.Z, 1);
    }

    private static CameraIntrinsics Intr(int w = 424, int h = 240) => new(w, h, 215f, 215f, w / 2f, h / 2f, "none", []);

    private static FusedDepthView Render(string serial, Vector3 eye, IReadOnlyList<SceneBox> boxes, float noise = 0f, int seed = 1)
    {
        var intr = Intr();
        var camToWorld = LookAt(eye, Target);
        var depth = new float[intr.Width * intr.Height];
        var rng = new Random(seed);
        for (int py = 0; py < intr.Height; py++)
        {
            for (int px = 0; px < intr.Width; px++)
            {
                var dirCam = new Vector3((px - intr.Ppx) / intr.Fx, (py - intr.Ppy) / intr.Fy, 1f);
                var dir = Vector3.TransformNormal(dirCam, camToWorld);
                float best = float.MaxValue;
                if (dir.Z < 0) best = -eye.Z / dir.Z; // floor
                foreach (var b in boxes)
                {
                    float t = IntersectBox(eye, dir, b);
                    if (t > 0 && t < best) best = t;
                }
                if (best < 5f)
                {
                    float n = noise > 0 ? (float)(Gaussian(rng) * noise) : 0f;
                    depth[(py * intr.Width) + px] = best + n; // dirCam.Z = 1 → t is the camera-frame depth
                }
            }
        }
        return new FusedDepthView(serial, serial, intr, depth, camToWorld);
    }

    private static double Gaussian(Random r) =>
        Math.Sqrt(-2.0 * Math.Log(1.0 - r.NextDouble())) * Math.Cos(2.0 * Math.PI * r.NextDouble());

    private static float IntersectBox(Vector3 o, Vector3 d, SceneBox b)
    {
        float yaw = b.YawDeg * MathF.PI / 180f;
        float c = MathF.Cos(-yaw), s = MathF.Sin(-yaw);
        var ro = new Vector2(o.X - b.Center.X, o.Y - b.Center.Y);
        var lo = new Vector3((c * ro.X) - (s * ro.Y), (s * ro.X) + (c * ro.Y), o.Z);
        var ld = new Vector3((c * d.X) - (s * d.Y), (s * d.X) + (c * d.Y), d.Z);
        var min = new Vector3(-b.Length / 2, -b.Width / 2, b.Z0);
        var max = new Vector3(b.Length / 2, b.Width / 2, b.Z1);
        float tmin = float.MinValue, tmax = float.MaxValue;
        for (int a = 0; a < 3; a++)
        {
            float oo = a == 0 ? lo.X : a == 1 ? lo.Y : lo.Z;
            float dd = a == 0 ? ld.X : a == 1 ? ld.Y : ld.Z;
            float mn = a == 0 ? min.X : a == 1 ? min.Y : min.Z;
            float mx = a == 0 ? max.X : a == 1 ? max.Y : max.Z;
            if (MathF.Abs(dd) < 1e-9f)
            {
                if (oo < mn || oo > mx) return -1;
                continue;
            }
            float t1 = (mn - oo) / dd, t2 = (mx - oo) / dd;
            if (t1 > t2) (t1, t2) = (t2, t1);
            tmin = MathF.Max(tmin, t1);
            tmax = MathF.Min(tmax, t2);
            if (tmin > tmax) return -1;
        }
        return tmin > 0 ? tmin : -1;
    }

    private static FusedMeasurementOutcome MeasureScene(IReadOnlyList<SceneBox> boxes, string category = "Box / Package", float noise = 0.001f)
    {
        var v1 = Render("CAM1", Cam1, boxes, noise, 1);
        var v2 = Render("CAM2", Cam2, boxes, noise, 2);
        return FusedMeasurementEngine.Measure(new FusedMeasurementRequest([v1, v2], category));
    }

    private void Log(string name, FusedMeasurementOutcome o)
    {
        var r = o.Result;
        var s = o.Summary;
        _out.WriteLine($"{name}: L {r.LengthMm:F1}  W {r.WidthMm:F1}  H {r.HeightMm:F1} mm  valid={r.IsValid}");
        if (s is not null)
        {
            _out.WriteLine($"  box {s.BoxVolumeLitres:F2} L  envelope {s.EnvelopeVolumeLitres:F2} L  occupied {s.OccupiedVolumeLitres:F2} L  both {s.BothCamerasPercentage:F0}%  residual {s.CrossViewResidualMm:F2} mm");
            foreach (var c in s.Cameras) _out.WriteLine($"  {c.Label}: scene {c.ScenePoints}  object {c.ObjectPoints}  rejected {c.RejectedByOtherViews}");
            _out.WriteLine($"  model {s.ModelName} fit {s.ModelFitScore:F2}: {s.ModelNote}");
            foreach (var f in s.Features ?? []) _out.WriteLine($"    - {f}");
        }
        if (r.MainBody is { } mb) _out.WriteLine($"  main body {mb.LengthMm:F0} x {mb.WidthMm:F0} x {mb.HeightMm:F0} (base {mb.BaseHeightMm:F0})");
        foreach (var w in r.Quality?.Warnings ?? []) _out.WriteLine($"  ! {w}");
    }

    // ------------------------------------------------------------------ tests

    [Fact]
    public void Image_subtraction_ignores_larger_furniture_that_was_there_before()
    {
        // A bench bigger than the parcel stands in the shared view: without subtraction it is what gets measured.
        var bench = new SceneBox(new Vector2(0.21f, 0.22f), 0.50f, 0.30f, 0f, 0.30f);
        var parcel = new SceneBox(new Vector2(0.21f, -0.15f), 0.30f, 0.20f, 0f, 0.15f, YawDeg: 20);

        FusedDepthView View(string name, Vector3 eye, int seed)
        {
            var empty = Render(name, eye, [bench], 0.001f, seed);
            var model = new DimensioningStudio.Measurement.BackgroundModel(name, empty.Width, empty.Height, empty.DepthMeters, empty.DepthMeters, DateTimeOffset.UtcNow, 30);
            var live = Render(name, eye, [bench, parcel], 0.001f, seed + 10);
            var match = DimensioningStudio.Measurement.BackgroundSubtractor.Match(model, live.DepthMeters, live.Width, live.Height);
            Assert.True(match.IsUsable, match.Problem);
            return live.WithBackground(match.Mask);
        }

        var plain = MeasureScene([bench, parcel]);
        Log("without subtraction", plain);
        Assert.True(plain.Result.LengthMm > 450);

        var o = FusedMeasurementEngine.Measure(new FusedMeasurementRequest([View("CAM1", Cam1, 1), View("CAM2", Cam2, 2)]));
        Log("with subtraction", o);
        Assert.True(o.Result.IsValid);
        Assert.InRange(o.Result.LengthMm, 288, 312);
        Assert.InRange(o.Result.WidthMm, 188, 212);
        Assert.InRange(o.Result.HeightMm, 144, 156);
        Assert.True(o.Summary!.BackgroundApplied);
        Assert.True(o.Summary.BackgroundPointsRemoved > 1000);
    }

    [Fact]
    public void Image_subtraction_of_an_unchanged_scene_finds_nothing()
    {
        var bench = new SceneBox(new Vector2(0.21f, 0.10f), 0.50f, 0.30f, 0f, 0.30f);
        FusedDepthView View(string name, Vector3 eye)
        {
            var v = Render(name, eye, [bench], 0.001f, 5);
            var model = new DimensioningStudio.Measurement.BackgroundModel(name, v.Width, v.Height, v.DepthMeters, v.DepthMeters, DateTimeOffset.UtcNow, 30);
            var live = Render(name, eye, [bench], 0.001f, 6);
            return live.WithBackground(DimensioningStudio.Measurement.BackgroundSubtractor.Match(model, live.DepthMeters, live.Width, live.Height).Mask);
        }
        var o = FusedMeasurementEngine.Measure(new FusedMeasurementRequest([View("CAM1", Cam1), View("CAM2", Cam2)]));
        Assert.False(o.Result.IsValid);
        Assert.Contains("Nothing new", o.Result.ValidationNotes);
    }

    [Fact]
    public void Rotated_box_dimensions_and_volumes_match()
    {
        var box = new SceneBox(new Vector2(0.21f, -0.10f), 0.40f, 0.25f, 0f, 0.20f, YawDeg: 30);
        var o = MeasureScene([box]);
        Log("box", o);

        var r = o.Result;
        Assert.True(r.IsValid);
        Assert.True(r.IsDualCamera);
        Assert.InRange(r.LengthMm, 390, 410);
        Assert.InRange(r.WidthMm, 240, 260);
        Assert.InRange(r.HeightMm, 195, 205);
        var s = o.Summary!;
        Assert.InRange(s.EnvelopeVolumeLitres, 20.0 * 0.92, 20.0 * 1.08);
        Assert.InRange(s.OccupiedVolumeLitres, 20.0 * 0.90, 20.0 * 1.08);
        Assert.True(s.BothCamerasPercentage > 20, "both cameras should see the box top");
        Assert.True(s.CrossViewResidualMm < 4.0);
    }

    [Fact]
    public void L_shaped_object_box_volume_exceeds_true_volume_but_envelope_matches()
    {
        // Suitcase lying next to a tall carry-on: L-shaped footprint / profile.
        var a = new SceneBox(new Vector2(0.15f, -0.10f), 0.40f, 0.30f, 0f, 0.12f);
        var b = new SceneBox(new Vector2(0.30f, -0.10f), 0.10f, 0.30f, 0.12f, 0.35f);
        var o = MeasureScene([a, b], "Suitcase / Luggage");
        Log("L-shape", o);

        double trueVol = (a.Volume + b.Volume) * 1000.0;
        var s = o.Summary!;
        Assert.True(o.Result.IsValid);
        Assert.InRange(o.Result.HeightMm, 340, 356);
        Assert.InRange(s.EnvelopeVolumeLitres, trueVol * 0.88, trueVol * 1.12);
        Assert.True(s.BoxVolumeLitres > trueVol * 1.5, "box volume over-states an L shape");
    }

    [Fact]
    public void Trolley_frame_occupied_volume_is_well_below_box_volume()
    {
        // Baggage-trolley-like frame: deck on four legs, two handle posts and a cross bar.
        var c = new Vector2(0.21f, -0.10f);
        const float L = 0.60f, W = 0.40f, leg = 0.03f;
        var boxes = new List<SceneBox>
        {
            new(c, L, W, 0.15f, 0.18f),                                                     // deck
            new(c + new Vector2(-L / 2 + leg, -W / 2 + leg), leg, leg, 0f, 0.15f),          // legs / wheels
            new(c + new Vector2(L / 2 - leg, -W / 2 + leg), leg, leg, 0f, 0.15f),
            new(c + new Vector2(-L / 2 + leg, W / 2 - leg), leg, leg, 0f, 0.15f),
            new(c + new Vector2(L / 2 - leg, W / 2 - leg), leg, leg, 0f, 0.15f),
            new(c + new Vector2(-L / 2 + 0.015f, -W / 2 + 0.03f), 0.03f, 0.03f, 0.18f, 0.55f), // handle posts
            new(c + new Vector2(-L / 2 + 0.015f, W / 2 - 0.03f), 0.03f, 0.03f, 0.18f, 0.55f),
            new(c + new Vector2(-L / 2 + 0.015f, 0f), 0.03f, W - 0.03f, 0.52f, 0.55f),     // cross bar
        };
        var o = MeasureScene(boxes, "Trolley / Cart");
        Log("trolley", o);

        var r = o.Result;
        var s = o.Summary!;
        double trueVol = boxes.Sum(b => b.Volume) * 1000.0;
        _out.WriteLine($"  true solid volume {trueVol:F2} L");
        Assert.True(r.IsValid);
        Assert.InRange(r.LengthMm, 585, 615);
        Assert.InRange(r.WidthMm, 385, 415);
        Assert.InRange(r.HeightMm, 540, 560);
        Assert.True(s.EnvelopeVolumeLitres < s.BoxVolumeLitres * 0.6, "envelope ignores the empty space under the bar");
        // From 0.7 m the deck hides most of its underside; only the visible strips along its edges (and the space
        // under the handle bar) can be carved.
        Assert.True(s.OccupiedVolumeLitres < s.EnvelopeVolumeLitres * 0.95, "carving removes space the cameras see through");
        Assert.True(s.OccupiedVolumeLitres >= trueVol * 0.9, "carving never removes real material");
    }

    [Fact]
    public void Ghost_points_seen_by_one_camera_are_removed_by_the_other()
    {
        var box = new SceneBox(new Vector2(0.21f, -0.10f), 0.30f, 0.20f, 0f, 0.15f);
        var v1 = Render("CAM1", Cam1, [box], 0.001f, 1);
        var v2 = Render("CAM2", Cam2, [box], 0.001f, 2);

        // A blob of bogus depth in CAM1 (reflection / multipath): 20 cm in front of the floor, beside the box.
        var floorSpot = new Vector3(-0.05f, -0.30f, 0f);
        Assert.True(v1.Project(floorSpot, out float gu, out float gv, out float gz));
        for (int y = (int)gv - 12; y <= gv + 12; y++)
            for (int x = (int)gu - 12; x <= gu + 12; x++)
                v1.DepthMeters[(y * v1.Width) + x] = gz - 0.20f;

        var filtered = FusedMeasurementEngine.Measure(new FusedMeasurementRequest([v1, v2]));
        var unfiltered = FusedMeasurementEngine.Measure(new FusedMeasurementRequest([v1, v2], Options: new FusedMeasurementOptions(CrossViewFilter: false)));
        Log("ghost filtered", filtered);
        Log("ghost unfiltered", unfiltered);

        Assert.True(filtered.Summary!.Cameras[0].RejectedByOtherViews > 100);
        Assert.InRange(filtered.Result.LengthMm, 290, 310);
        Assert.InRange(filtered.Result.WidthMm, 190, 210);
    }

    [Fact]
    public void Object_seen_by_one_camera_only_is_flagged()
    {
        var box = new SceneBox(new Vector2(0.21f, -0.10f), 0.30f, 0.20f, 0f, 0.15f);
        var v1 = Render("CAM1", Cam1, [box], 0.001f, 1);
        var v2 = new FusedDepthView("CAM2", "CAM2", Intr(), new float[424 * 240], LookAt(Cam2, Target)); // no depth at all

        var o = FusedMeasurementEngine.Measure(new FusedMeasurementRequest([v1, v2]));
        Log("one view", o);
        Assert.Contains(o.Result.Quality!.Warnings, w => w.Contains("single-camera", StringComparison.OrdinalIgnoreCase));
        Assert.InRange(o.Result.HeightMm, 145, 155);
    }

    [Fact]
    public void Drifted_calibrations_are_corrected_at_measure_time()
    {
        // Suitcase lying flat with a carry handle on one side.
        var body = new SceneBox(new Vector2(0.21f, -0.10f), 0.63f, 0.43f, 0f, 0.27f, YawDeg: 15);
        var v1 = Render("CAM1", Cam1, [body], 0.001f, 1);
        var v2 = Render("CAM2", Cam2, [body], 0.001f, 2);

        // Stale calibrations: CAM1 sits 12 mm low; CAM2 sits 8 mm high and is tilted 1° about the target.
        var pivot = new Vector3(Target.X, Target.Y, 0);
        var drift2 = Matrix4x4.CreateTranslation(-pivot) * Matrix4x4.CreateRotationX(1f * MathF.PI / 180f)
                     * Matrix4x4.CreateTranslation(pivot + new Vector3(0, 0, 0.008f));
        var d1 = new FusedDepthView("CAM1", "CAM1", v1.Intrinsics, v1.DepthMeters, v1.CameraToWorld * Matrix4x4.CreateTranslation(0, 0, -0.012f));
        var d2 = new FusedDepthView("CAM2", "CAM2", v2.Intrinsics, v2.DepthMeters, v2.CameraToWorld * drift2);

        var raw = FusedMeasurementEngine.Measure(new FusedMeasurementRequest([d1, d2],
            Options: new FusedMeasurementOptions(AutoLevelFloor: false, AutoRegister: false)));
        var fixedUp = FusedMeasurementEngine.Measure(new FusedMeasurementRequest([d1, d2]));
        Log("drift raw", raw);
        Log("drift corrected", fixedUp);
        _out.WriteLine($"  alignment: {fixedUp.Summary!.AlignmentNote}");

        var r = fixedUp.Result;
        Assert.InRange(r.LengthMm, 620, 642);
        Assert.InRange(r.WidthMm, 420, 442);
        Assert.InRange(r.HeightMm, 264, 278);
        Assert.True(fixedUp.Summary.CrossViewResidualMm < raw.Summary!.CrossViewResidualMm);
        Assert.Contains(r.Quality!.Warnings, w => w.Contains("drifted", StringComparison.OrdinalIgnoreCase));
    }

    [Fact]
    public void Floating_points_above_the_object_do_not_set_the_height()
    {
        var box = new SceneBox(new Vector2(0.21f, -0.10f), 0.40f, 0.30f, 0f, 0.25f);
        var ghost = new SceneBox(new Vector2(0.40f, -0.10f), 0.02f, 0.02f, 0.42f, 0.50f); // something hanging in the air
        var o = MeasureScene([box, ghost]);
        Log("ghost above", o);
        Assert.InRange(o.Result.HeightMm, 245, 256);
        Assert.True(o.Summary!.DetachedVoxels > 0);
    }

    [Fact]
    public void Cable_on_the_floor_touching_the_object_is_not_measured()
    {
        var box = new SceneBox(new Vector2(0.21f, -0.10f), 0.40f, 0.30f, 0f, 0.27f);
        var cable = new SceneBox(new Vector2(0.21f + 0.20f + 0.15f, -0.05f), 0.30f, 0.025f, 0f, 0.025f); // runs off the +X side
        var o = MeasureScene([box, cable]);
        Log("cable", o);
        Assert.InRange(o.Result.LengthMm, 390, 412);
        Assert.InRange(o.Result.WidthMm, 290, 312);
    }

    [Fact]
    public void Fused_result_round_trips_through_history_json()
    {
        var box = new SceneBox(new Vector2(0.21f, -0.10f), 0.30f, 0.20f, 0f, 0.15f);
        var r = MeasureScene([box]).Result;
        var opts = new System.Text.Json.JsonSerializerOptions
        {
            IncludeFields = true,
            Converters = { new System.Text.Json.Serialization.JsonStringEnumConverter() }
        };
        var back = System.Text.Json.JsonSerializer.Deserialize<MeasurementResult>(System.Text.Json.JsonSerializer.Serialize(r, opts), opts)!;
        Assert.True(back.IsDualCamera);
        Assert.Equal(r.Fused!.OccupiedVolumeLitres, back.Fused!.OccupiedVolumeLitres, 6);
        Assert.Equal(2, back.Fused.Cameras.Count);
        Assert.Equal(r.BoundingBox!.CornersFloorMeters[6], back.BoundingBox!.CornersFloorMeters[6]);
    }

    [Fact]
    public void Empty_scene_returns_invalid_result()
    {
        var o = MeasureScene([]);
        Assert.False(o.Result.IsValid);
        Assert.Null(o.Summary);
    }

    // ------------------------------------------------------------------ category models

    [Fact]
    public void Box_model_measures_a_noisy_carton_to_a_few_millimetres()
    {
        // The real reference box (362 × 80 × 160 mm) and a large carton, both yawed, with 2 mm depth noise.
        foreach (var (len, wid, hgt, yaw) in new[] { (0.362f, 0.08f, 0.16f, 20f), (0.50f, 0.35f, 0.30f, -35f) })
        {
            var box = new SceneBox(new Vector2(0.21f, -0.10f), len, wid, 0f, hgt, yaw);
            var o = MeasureScene([box], "Box / Package", noise: 0.002f);
            Log($"box {len}x{wid}x{hgt}", o);
            var r = o.Result;
            Assert.Equal("Box", o.Summary!.ModelName);
            Assert.InRange(r.LengthMm, (len * 1000) - 5, (len * 1000) + 5);
            Assert.InRange(r.WidthMm, (wid * 1000) - 5, (wid * 1000) + 5);
            Assert.InRange(r.HeightMm, (hgt * 1000) - 3, (hgt * 1000) + 3);
            Assert.True(o.Summary.ModelFitScore > 0.8);
        }
    }

    [Fact]
    public void Trolley_bag_model_includes_wheels_and_handles_and_reports_the_shell()
    {
        // Upright cabin trolley: shell 360 × 220 × 320 mm on 60 mm wheels, retracted telescopic handle housing on top
        // (+30 mm), carry handle on the L+ side (+30 mm, facing CAM2).
        var c = new Vector2(0.21f, -0.10f);
        const float L = 0.36f, W = 0.22f, wheel = 0.06f, shellTop = 0.38f;
        var parts = new List<SceneBox>
        {
            new(c, L, W, wheel, shellTop),
            new(c + new Vector2(-L / 2 + 0.03f, -W / 2 + 0.03f), 0.05f, 0.04f, 0f, wheel),
            new(c + new Vector2(L / 2 - 0.03f, -W / 2 + 0.03f), 0.05f, 0.04f, 0f, wheel),
            new(c + new Vector2(-L / 2 + 0.03f, W / 2 - 0.03f), 0.05f, 0.04f, 0f, wheel),
            new(c + new Vector2(L / 2 - 0.03f, W / 2 - 0.03f), 0.05f, 0.04f, 0f, wheel),
            new(c + new Vector2(-L / 2 + 0.03f, 0f), 0.04f, 0.16f, shellTop, shellTop + 0.03f),   // handle housing
            new(c + new Vector2(L / 2 + 0.015f, 0f), 0.03f, 0.12f, 0.20f, 0.24f),                 // side carry handle
        };
        var o = MeasureScene(parts, "Trolley Bag", noise: 0.0015f);
        Log("trolley bag", o);
        var r = o.Result;
        Assert.Equal("Trolley bag", o.Summary!.ModelName);
        Assert.InRange(r.LengthMm, 380, 400);          // shell 360 + side handle 30
        Assert.InRange(r.WidthMm, 212, 232);
        Assert.InRange(r.HeightMm, 400, 416);          // incl. wheels and handle housing (410)
        Assert.NotNull(r.MainBody);
        Assert.InRange(r.MainBody!.HeightMm, 300, 335); // shell only (320)
        Assert.InRange(r.MainBody.LengthMm, 350, 372);
        Assert.Contains(o.Summary.Features!, f => f.Name.StartsWith("Protrusion on the L") && f.Value is > 15 and < 45);
        Assert.Contains(o.Summary.Features!, f => f.Name.StartsWith("Wheel height") && f.Value is > 40 and < 75);
        Assert.Contains(o.Summary.Features!, f => f.Name.StartsWith("Top handle") && f.Value is > 15 and < 45);
        Assert.Contains(o.Display!.Roles, role => role == PointRole.ObjectWheels);
        Assert.Contains(o.Display.Roles, role => role == PointRole.ObjectHandle);
    }

    [Fact]
    public void Soft_bag_model_separates_body_from_carry_handles()
    {
        // Duffel 500 × 280 × 250 mm with a carry-handle arch on top reaching 330 mm.
        var c = new Vector2(0.21f, -0.10f);
        var parts = new List<SceneBox>
        {
            new(c, 0.50f, 0.28f, 0f, 0.25f),
            new(c + new Vector2(-0.08f, 0f), 0.02f, 0.03f, 0.25f, 0.33f),
            new(c + new Vector2(0.08f, 0f), 0.02f, 0.03f, 0.25f, 0.33f),
            new(c + new Vector2(0f, 0f), 0.18f, 0.03f, 0.31f, 0.33f),
        };
        var o = MeasureScene(parts, "Duffel Bag", noise: 0.0015f);
        Log("duffel", o);
        Assert.Equal("Soft bag", o.Summary!.ModelName);
        Assert.InRange(o.Result.HeightMm, 315, 335);
        Assert.InRange(o.Result.MainBody!.HeightMm, 240, 262);
        Assert.InRange(o.Result.LengthMm, 488, 512);
    }

    [Fact]
    public void Crop_box_limits_the_measurement_to_the_selected_object()
    {
        var a = new SceneBox(new Vector2(0.10f, -0.10f), 0.20f, 0.15f, 0f, 0.12f);
        var b = new SceneBox(new Vector2(0.42f, -0.10f), 0.16f, 0.12f, 0f, 0.20f);
        var v1 = Render("CAM1", Cam1, [a, b], 0.001f, 1);
        var v2 = Render("CAM2", Cam2, [a, b], 0.001f, 2);
        var region = new MeasurementRegion(true, 0.42, -0.10, 0, 0.26, 0.24, 0, 0.5);
        var o = FusedMeasurementEngine.Measure(new FusedMeasurementRequest([v1, v2], Region: region));
        Log("cropped", o);
        Assert.InRange(o.Result.LengthMm, 152, 168);
        Assert.InRange(o.Result.WidthMm, 112, 128);
        Assert.InRange(o.Result.HeightMm, 196, 204);
        Assert.True(o.Summary!.RegionApplied);
        Assert.Contains(o.Display!.Roles, role => role == PointRole.OutsideRegion);
        Assert.Contains(o.Display.Roles, role => role == PointRole.Floor);
    }

    [Fact]
    public void Temporal_filter_drops_pixels_that_jump_between_surfaces()
    {
        var intr = Intr(3, 1);
        CapturedFrameSet Frame(ushort a, ushort b) => new()
        {
            SerialNumber = "S", SourceKind = CameraSourceKind.Simulated, FrameNumber = 1, TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = [], ColorWidth = 0, ColorHeight = 0, ColorStride = 0, ColorFormat = CameraPixelFormat.Bgr24,
            DepthData = [a, b, 600], DepthWidth = 3, DepthHeight = 1, DepthScaleMeters = 0.001f, IsDepthAlignedToColor = true,
            ColorIntrinsics = intr, DepthIntrinsics = intr, Quality = DepthQualityMetrics.Empty, MeasuredFps = 30
        };
        // Pixel 0: steady 700 ± 2 mm. Pixel 1: an edge pixel alternating between the box top (550) and the floor (700).
        var frames = new[] { Frame(700, 550), Frame(702, 700), Frame(699, 550), Frame(701, 700), Frame(700, 700) };
        var view = FusedDepthView.FromFrames("S", "S", frames, Matrix4x4.Identity, null);
        Assert.Equal(0.700f, view.DepthMeters[0], 3);
        Assert.Equal(0f, view.DepthMeters[1]);
        Assert.True(view.UnstablePixels >= 1);
    }

    [Fact]
    public void Median_view_from_frames_rejects_flicker()
    {
        var intr = Intr(4, 1);
        CapturedFrameSet Frame(ushort a) => new()
        {
            SerialNumber = "S", SourceKind = CameraSourceKind.Simulated, FrameNumber = 1, TimestampUtc = DateTimeOffset.UtcNow,
            ColorData = [], ColorWidth = 0, ColorHeight = 0, ColorStride = 0, ColorFormat = CameraPixelFormat.Bgr24,
            DepthData = [a, 1000, 0, 500], DepthWidth = 4, DepthHeight = 1, DepthScaleMeters = 0.001f, IsDepthAlignedToColor = true,
            ColorIntrinsics = intr, DepthIntrinsics = intr, Quality = DepthQualityMetrics.Empty, MeasuredFps = 30
        };
        var view = FusedDepthView.FromFrames("S", "S", [Frame(700), Frame(9000), Frame(710)], Matrix4x4.Identity, null);
        Assert.Equal(0.710f, view.DepthMeters[0], 3);
        Assert.Equal(1.0f, view.DepthMeters[1], 3);
        Assert.Equal(0f, view.DepthMeters[2]);
    }
}
