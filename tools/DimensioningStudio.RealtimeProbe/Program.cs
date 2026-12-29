using System.Diagnostics;
using System.Globalization;
using System.Numerics;
using DimensioningStudio.Camera;
using DimensioningStudio.Camera.RealSense;
using DimensioningStudio.Camera.Simulation;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Measurement;
using DimensioningStudio.Vision;
using DimensioningStudio.Vision.Aruco;
using Microsoft.Extensions.Logging.Abstractions;

namespace DimensioningStudio.RealtimeProbe;

/// <summary>
/// Live validation probe for a connected Intel RealSense D405.
/// Runs the same pipeline as the desktop application: connect → capture RGB-D frames → metric point cloud →
/// RANSAC floor calibration → camera-to-floor transform → floor flatness check → per-frame calibration
/// repeatability → optional AI segmentation + object measurement. Prints a plain-text report.
///
/// Usage: dotnet run --project tools/DimensioningStudio.RealtimeProbe -- [--frames 12] [--no-measure] [--aruco] [--aruco-save <dir>]
/// </summary>
internal static class Program
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    private static async Task<int> Main(string[] args)
    {
        int frameCount = Math.Clamp(GetArgInt(args, "--frames", 12), 3, 60);
        bool runMeasurement = !args.Contains("--no-measure", StringComparer.OrdinalIgnoreCase);
        bool arucoMode = args.Contains("--aruco", StringComparer.OrdinalIgnoreCase);
        string? arucoSaveDir = GetArg(args, "--aruco-save");

        Console.WriteLine("=== 3D Dimensioning Studio - Realtime D405 validation probe ===");
        Console.WriteLine($"Requested frames: {frameCount}; measurement check: {(runMeasurement ? "yes" : "no")}; ArUco world pose: {(arucoMode ? "yes" : "no")}");
        Console.WriteLine();

        var settings = new AppSettings { EnablePostProcessingFilters = !args.Contains("--no-filters", StringComparer.OrdinalIgnoreCase) };
        var realsense = new RealSenseCameraProvider(settings, NullLogger<RealSenseCameraProvider>.Instance, NullLoggerFactory.Instance);
        Console.WriteLine($"[SDK] {realsense.BackendStatusMessage} (librealsense {realsense.NativeLibraryVersion ?? "n/a"})");

        var simulated = new SimulatedCameraProvider(settings);
        await using var manager = new CameraManager(realsense, simulated, settings, NullLogger<CameraManager>.Instance);
        var devices = manager.RefreshDevices();
        foreach (var d in devices)
        {
            Console.WriteLine($"[DEVICE] {d.ModelName} | serial={d.SerialNumber} | fw={d.FirmwareVersion} | usb={d.UsbTypeDescriptor} | kind={d.SourceKind}");
        }

        var target = devices.FirstOrDefault(d => d.SourceKind == CameraSourceKind.RealSenseHardware);
        if (target is null)
        {
            Console.WriteLine("[DEVICE] No physical RealSense camera detected. Connect the D405 over USB 3.x and retry.");
            return 2;
        }

        var captured = new List<CapturedFrameSet>();
        manager.ActiveFrameReceived += (_, f) =>
        {
            lock (captured)
            {
                if (captured.Count < frameCount) captured.Add(f);
            }
        };

        bool connected = false;
        for (int attempt = 1; attempt <= 3 && !connected; attempt++)
        {
            try
            {
                await manager.ConnectCameraAsync(target.SerialNumber, settings.ToStreamProfileConfig());
                connected = true;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[CONNECT] attempt {attempt} failed: {ex.Message}");
                if (attempt < 3)
                {
                    await Task.Delay(1500);
                    manager.RefreshDevices();
                }
            }
        }

        if (!connected)
        {
            Console.WriteLine("[CONNECT] Could not start the camera. If the desktop app (or another program) is currently streaming this D405, close it or disconnect the camera there and retry.");
            return 3;
        }

        var ac = manager.ActiveCamera?.ActiveConfig; Console.WriteLine($"[CONNECT] Streaming {target.DisplayName} at {ac?.ColorWidth}x{ac?.ColorHeight} color / {ac?.DepthWidth}x{ac?.DepthHeight} depth @ {ac?.FramesPerSecond} fps (usb {target.UsbTypeDescriptor}).");

        var sw = Stopwatch.StartNew();
        while (sw.Elapsed < TimeSpan.FromSeconds(15))
        {
            lock (captured)
            {
                if (captured.Count >= frameCount) break;
            }
            await Task.Delay(50);
        }

        List<CapturedFrameSet> frames;
        lock (captured) frames = captured.ToList();

        if (frames.Count == 0)
        {
            Console.WriteLine("[CAPTURE] No frames received within 15 s. Check the USB connection and close other RealSense applications.");
            await manager.DisconnectAllAsync();
            return 4;
        }

        var last = frames[^1];
        Console.WriteLine();
        Console.WriteLine("--- 1. Live stream ---");
        Console.WriteLine($"Captured {frames.Count} frame(s) in {sw.Elapsed.TotalSeconds:F1} s (measured {last.MeasuredFps:F1} fps).");
        Console.WriteLine($"Color: {last.ColorWidth}x{last.ColorHeight} {last.ColorFormat} stride {last.ColorStride}; Depth: {last.DepthWidth}x{last.DepthHeight}, scale {last.DepthScaleMeters * 1000:F3} mm/unit, aligned-to-color={last.IsDepthAlignedToColor}");
        var di = last.DepthIntrinsics;
        Console.WriteLine($"Depth intrinsics: fx={di.Fx:F2} fy={di.Fy:F2} ppx={di.Ppx:F2} ppy={di.Ppy:F2} model={di.DistortionModel}");
        var q = last.Quality;
        Console.WriteLine($"Depth quality: {q.Status} - {q.ValidPercentage:F1}% valid ({q.ValidPixels:N0}/{q.TotalPixels:N0} px), mean {q.MeanDistanceMeters * 100:F1} cm, median {q.MedianDistanceMeters * 100:F1} cm, center {q.CenterDistanceMeters * 100:F1} cm, range {q.MinDistanceMeters * 100:F1}..{q.MaxDistanceMeters * 100:F1} cm, in ideal range {q.InIdealRangePercentage:F1}%");
        Console.WriteLine($"Depth quality message: {q.StatusMessage}");

        // ---------- ArUco world calibration mode ----------
        if (arucoMode)
        {
            Console.WriteLine();
            Console.WriteLine("--- ArUco board world calibration (floor-anchored world frame) ---");
            var board = new ArucoBoardDefinition();
            var placement = BoardWorldPlacement.Origin;
            Console.WriteLine($"Board: {board.Describe()} (origin = marker 0 top-left, +X right along top row, +Y up the board, +Z up out of floor)");
            var estimator = new ArucoBoardPoseEstimator();
            try
            {
                var result = estimator.EstimateWorldPose(frames, board, placement);
                for (int i = 0; i < result.FrameDetections.Count; i++)
                {
                    var d = result.FrameDetections[i];
                    Console.WriteLine($"  frame {i + 1,2}: {d.BoardMarkersDetected}/{d.BoardMarkersTotal} markers [{string.Join(",", d.Markers.Select(m => m.Id).OrderBy(x => x))}] solved={d.PoseSolved} rms={d.ReprojectionErrorPx:F2}px dist={d.BoardDistanceMeters * 100:F1}cm | {d.Message}");
                }

                var pose = result.Pose;
                var pos = pose.CameraPositionWorldMeters;
                Console.WriteLine();
                Console.WriteLine($"Frames used: {pose.FramesUsed}/{pose.FramesCaptured}; markers in best frame: {pose.MarkersDetectedInBestFrame}/{pose.MarkersTotal}");
                Console.WriteLine($"Camera position in world (board frame): X {pos.X * 100:+0.0;-0.0} cm, Y {pos.Y * 100:+0.0;-0.0} cm, Z {pos.Z * 100:+0.0;-0.0} cm (height {pose.CameraHeightAboveFloorMeters * 100:F2} cm above floor)");
                Console.WriteLine($"Camera pointer: yaw {pose.CameraYawDeg:+0.0;-0.0} deg, tilt from nadir {pose.CameraTiltFromNadirDeg:F2} deg (toward X {pose.CameraTiltTowardXDeg:+0.0;-0.0}, toward Y {pose.CameraTiltTowardYDeg:+0.0;-0.0} deg)");
                Console.WriteLine($"Optical frame RPY of R_W_C (sxyz): roll {pose.OpticalFrameRollDeg:+0.00;-0.00}, pitch {pose.OpticalFramePitchDeg:+0.00;-0.00}, yaw {pose.OpticalFrameYawDeg:+0.00;-0.00} deg");
                Console.WriteLine($"Reprojection RMS: {pose.ReprojectionErrorPx:F2} px | median board distance: {pose.MedianBoardDistanceMeters * 100:F1} cm | spread: {pose.TranslationSpreadMm:F2} mm / {pose.RotationSpreadDeg:F2} deg");
                Console.WriteLine($"Floor plane from ArUco (camera frame): {result.FloorPlane.A:F4}x + {result.FloorPlane.B:F4}y + {result.FloorPlane.C:F4}z + {result.FloorPlane.D:F4} = 0, camera height {result.FloorPlane.CameraHeightMeters * 100:F2} cm");
                Console.WriteLine("Camera-to-world 4x4 (row-vector convention, p_world = p_cam * M):");
                var m = result.CameraToWorld;
                Console.WriteLine($"  row1: {m.M11,8:F4} {m.M12,8:F4} {m.M13,8:F4} {m.M14,8:F4}");
                Console.WriteLine($"  row2: {m.M21,8:F4} {m.M22,8:F4} {m.M23,8:F4} {m.M24,8:F4}");
                Console.WriteLine($"  row3: {m.M31,8:F4} {m.M32,8:F4} {m.M33,8:F4} {m.M34,8:F4}");
                Console.WriteLine($"  row4: {m.M41,8:F4} {m.M42,8:F4} {m.M43,8:F4} {m.M44,8:F4}");
                if (pose.Warnings.Length > 0)
                {
                    Console.WriteLine("Warnings:");
                    foreach (string w in pose.Warnings) Console.WriteLine($"  - {w}");
                }
                else
                {
                    Console.WriteLine("Warnings: none");
                }

                if (!string.IsNullOrWhiteSpace(arucoSaveDir))
                {
                    int bestIdx = 0;
                    for (int i = 0; i < result.FrameDetections.Count; i++)
                        if (result.FrameDetections[i].PoseSolved) { bestIdx = i; break; }
                    string overlayPath = Path.Combine(arucoSaveDir, "aruco_overlay.png");
                    string mapPath = Path.Combine(arucoSaveDir, "aruco_world_map.png");
                    ArucoImageIo.SavePng(ArucoOverlayRenderer.Render(frames[bestIdx], result.FrameDetections[bestIdx], board), overlayPath);
                    ArucoImageIo.SavePng(ArucoWorldMapRenderer.Render(pose), mapPath);
                    Console.WriteLine($"Saved overlay: {overlayPath}");
                    Console.WriteLine($"Saved world map: {mapPath}");
                }

                if (runMeasurement)
                {
                    bool refine = !args.Contains("--no-depth-floor", StringComparer.OrdinalIgnoreCase);
                    var outcome = new WorldCalibrationService(estimator, new PointCloudGenerator())
                        .Calibrate(frames, board, placement, refineFloorWithDepth: refine);
                    Console.WriteLine();
                    Console.WriteLine($"[DEPTH FLOOR] {outcome.Refinement.Message}");
                    Console.WriteLine($"[DEPTH FLOOR] camera height {outcome.Pose.CameraHeightAboveFloorMeters * 100:F2} cm, world XY ({outcome.Pose.CameraPositionWorldMeters.X * 100:+0.0;-0.0}, {outcome.Pose.CameraPositionWorldMeters.Y * 100:+0.0;-0.0}) cm, yaw {outcome.Pose.CameraYawDeg:+0.0;-0.0} deg");
                    var arucoProfile = outcome.ToProfile("RealtimeProbe-ArUco", last, null);

                    // Capture a fresh burst, exactly as Measurement Studio does after calibration.
                    var measureFrames = await CaptureBurstAsync(manager, Math.Clamp(GetArgInt(args, "--measure-frames", 5), 1, 15));
                    Console.WriteLine();
                    Console.WriteLine($"--- ArUco world frame -> object measurement ({measureFrames.Count} fresh frame(s), app code path) ---");
                    ProbeDiagnostics.PrintWorldHeightProfile(measureFrames, arucoProfile, settings);
                    using var seg = new ObjectSegmentationService(settings.SegmentationModelPath, preferAi: true);
                    var service = new CaptureMeasurementService(new PointCloudGenerator(), seg, new MeasurementPipeline());
                    string[] categories = (GetArg(args, "--categories") ?? "Box / Package").Split(';', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
                    foreach (string category in categories)
                    {
                        var msw = Stopwatch.StartNew();
                        var mr = service.Measure(new CaptureMeasurementRequest(
                            measureFrames, arucoProfile, category, MeasurementMode.ExternalDimensions,
                            (Enum.TryParse<MeasurementFitMode>(GetArg(args, "--fit"), true, out var fm) ? fm : MeasurementFitMode.Auto), null, settings));
                        Console.WriteLine($"[{category}] processed in {msw.ElapsedMilliseconds} ms");
                        PrintResult(mr);
                        Console.WriteLine($"  notes: {mr.ValidationNotes}");
                        if (!string.IsNullOrWhiteSpace(arucoSaveDir) && mr.BoundingBox is not null)
                        {
                            string boxPath = Path.Combine(arucoSaveDir, $"measure_{category.Split(' ')[0].ToLowerInvariant()}.png");
                            ProbeDiagnostics.SaveMeasurementOverlay(measureFrames[^1], arucoProfile, mr, settings, boxPath);
                            Console.WriteLine($"  overlay: {boxPath}");
                        }
                    }
                }

                await manager.DisconnectAllAsync();
                Console.WriteLine();
                Console.WriteLine("=== ArUco probe finished; camera disconnected ===");
                return 0;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"[ARUCO] World pose failed: {ex.Message}");
                await manager.DisconnectAllAsync();
                return 6;
            }
        }

        // ---------- 2. Point cloud (identical options to Master Calibration) ----------
        var generator = new PointCloudGenerator();
        var calOpts = new PointCloudGenerationOptions(
            PixelStride: 6,
            MinDistanceMeters: 0.07,
            MaxDistanceMeters: 1.50,
            MaxPointCount: 8000,
            EnableOutlierFilter: true);

        var singleClouds = frames.Select(f => generator.Generate(f, calOpts)).ToList();
        var merged = MergeClouds(singleClouds, frames[0]);

        Console.WriteLine();
        Console.WriteLine("--- 2. Metric point cloud ---");
        Console.WriteLine($"Merged cloud: {merged.PointCount:N0} points from {frames.Count} frame(s) (stride {calOpts.PixelStride}, outlier filter on); per-frame mean {singleClouds.Average(c => c.PointCount):N0} pts, {singleClouds.Average(c => c.GenerationMilliseconds):F1} ms.");
        if (merged.PointCount > 0)
        {
            Console.WriteLine($"Cloud bounds (camera frame): X {merged.MinBoundsMeters.X:F3}..{merged.MaxBoundsMeters.X:F3} m, Y {merged.MinBoundsMeters.Y:F3}..{merged.MaxBoundsMeters.Y:F3} m, Z {merged.MinBoundsMeters.Z:F3}..{merged.MaxBoundsMeters.Z:F3} m");
        }

        // ---------- 3. RANSAC floor plane + camera-to-floor transform ----------
        Console.WriteLine();
        Console.WriteLine("--- 3. Floor calibration (RANSAC + least-squares refinement) ---");
        var calibrator = new FloorCalibrator();
        var ransacOptions = new RansacPlaneOptions(MaxIterations: 500, DistanceThresholdMeters: 0.008, MinInlierRatio: 0.30, MinPointsRequired: 100);

        FloorPlaneParameters? plane = null;
        try
        {
            plane = calibrator.EstimateFloorPlane(merged, ransacOptions);
        }
        catch (Exception ex)
        {
            Console.WriteLine($"[FLOOR] RANSAC rejected the scene: {ex.Message}");
            try
            {
                var best = calibrator.EstimateFloorPlane(merged, ransacOptions with { MinInlierRatio = 0.01 });
                Console.WriteLine($"[FLOOR] Best candidate plane covers {best.InlierRatio * 100:F1}% of points ({best.InlierCount:N0}/{best.TotalPoints:N0}), RMS {best.RmsErrorMeters * 1000:F2} mm, camera height {best.CameraHeightMeters * 100:F1} cm.");
                Console.WriteLine("[FLOOR] The dominant surface is not flat/complete enough for calibration. Point the D405 at the empty floor, filling the frame, at 7-50 cm distance, and retry.");
            }
            catch (Exception ex2)
            {
                Console.WriteLine($"[FLOOR] No usable plane found: {ex2.Message}");
            }
        }

        if (plane is null)
        {
            await manager.DisconnectAllAsync();
            return 5;
        }

        var camToFloor = calibrator.BuildCameraToFloorTransform(plane);
        Console.WriteLine($"Plane (camera frame, metres): {plane.A:F4}x + {plane.B:F4}y + {plane.C:F4}z + {plane.D:F4} = 0");
        Console.WriteLine($"Camera height above floor: {plane.CameraHeightMeters * 100:F2} cm | inliers: {plane.InlierRatio * 100:F1}% ({plane.InlierCount:N0}/{plane.TotalPoints:N0}) | RMS residual: {plane.RmsErrorMeters * 1000:F2} mm");
        Console.WriteLine($"Floor normal (camera frame, pointing up toward camera): ({plane.Normal.X:F4}, {plane.Normal.Y:F4}, {plane.Normal.Z:F4})");

        // Camera pose expressed in the floor-aligned frame.
        var camOriginFloor = Vector3.Transform(Vector3.Zero, camToFloor);
        var opticalAxisFloor = Vector3.TransformNormal(Vector3.UnitZ, camToFloor);
        var camRightFloor = Vector3.TransformNormal(Vector3.UnitX, camToFloor);
        var camDownFloor = Vector3.TransformNormal(Vector3.UnitY, camToFloor);
        double tiltFromVerticalDeg = Math.Acos(Math.Clamp(Math.Abs(opticalAxisFloor.Z), -1.0, 1.0)) * 180.0 / Math.PI;

        Console.WriteLine();
        Console.WriteLine("--- 4. Camera pose relative to the floor (floor-aligned coordinates: Z=0 floor, +Z up) ---");
        Console.WriteLine($"Camera origin in floor frame: ({camOriginFloor.X:F4}, {camOriginFloor.Y:F4}, {camOriginFloor.Z:F4}) m  (by construction above the floor origin)");
        Console.WriteLine($"Optical axis in floor frame:  ({opticalAxisFloor.X:F4}, {opticalAxisFloor.Y:F4}, {opticalAxisFloor.Z:F4})  -> tilted {tiltFromVerticalDeg:F2} deg from straight-down");
        Console.WriteLine($"Camera X (right) in floor frame: ({camRightFloor.X:F4}, {camRightFloor.Y:F4}, {camRightFloor.Z:F4})");
        Console.WriteLine($"Camera Y (down)  in floor frame: ({camDownFloor.X:F4}, {camDownFloor.Y:F4}, {camDownFloor.Z:F4})");
        Console.WriteLine("Camera-to-floor 4x4 (row-vector convention, p_floor = p_cam * M):");
        Console.WriteLine($"  row1: {camToFloor.M11,8:F4} {camToFloor.M12,8:F4} {camToFloor.M13,8:F4} {camToFloor.M14,8:F4}");
        Console.WriteLine($"  row2: {camToFloor.M21,8:F4} {camToFloor.M22,8:F4} {camToFloor.M23,8:F4} {camToFloor.M24,8:F4}");
        Console.WriteLine($"  row3: {camToFloor.M31,8:F4} {camToFloor.M32,8:F4} {camToFloor.M33,8:F4} {camToFloor.M34,8:F4}");
        Console.WriteLine($"  row4: {camToFloor.M41,8:F4} {camToFloor.M42,8:F4} {camToFloor.M43,8:F4} {camToFloor.M44,8:F4}");

        // ---------- 5. Validate the floor mapping on the live cloud ----------
        Console.WriteLine();
        Console.WriteLine("--- 5. Floor mapping validation (live cloud transformed to floor coordinates) ---");
        int nFloor = 0, nWithin3 = 0, nWithin8 = 0, nAbove = 0;
        double sumZ = 0, sumZ2 = 0, maxAbsZ = 0, minX = double.MaxValue, maxX = double.MinValue, minY = double.MaxValue, maxY = double.MinValue, maxZAbove = 0;
        foreach (var p in merged.Points)
        {
            var pf = Vector3.Transform(p, camToFloor);
            if (Math.Abs(pf.Z) <= 0.008)
            {
                nFloor++;
                sumZ += pf.Z;
                sumZ2 += pf.Z * pf.Z;
                if (Math.Abs(pf.Z) > maxAbsZ) maxAbsZ = Math.Abs(pf.Z);
                if (pf.X < minX) minX = pf.X;
                if (pf.X > maxX) maxX = pf.X;
                if (pf.Y < minY) minY = pf.Y;
                if (pf.Y > maxY) maxY = pf.Y;
            }
            if (Math.Abs(pf.Z) <= 0.003) nWithin3++;
            if (Math.Abs(pf.Z) <= 0.008) nWithin8++;
            if (pf.Z > 0.012)
            {
                nAbove++;
                if (pf.Z > maxZAbove) maxZAbove = pf.Z;
            }
        }

        if (nFloor > 0)
        {
            double meanZ = sumZ / nFloor;
            double stdZ = Math.Sqrt(Math.Max(0, (sumZ2 / nFloor) - (meanZ * meanZ)));
            Console.WriteLine($"Floor inliers mapped to Z=0: {nFloor:N0} pts, Z mean {meanZ * 1000:+0.00;-0.00;0.00} mm, Z std {stdZ * 1000:F2} mm, max |Z| {maxAbsZ * 1000:F2} mm");
            Console.WriteLine($"  -> within +/-3 mm of Z=0: {nWithin3 * 100.0 / merged.PointCount:F1}% of cloud; within +/-8 mm: {nWithin8 * 100.0 / merged.PointCount:F1}% of cloud");
            Console.WriteLine($"Visible floor patch in floor coordinates: X {minX:F2}..{maxX:F2} m ({maxX - minX:F2} m), Y {minY:F2}..{maxY:F2} m ({maxY - minY:F2} m)");
        }
        else
        {
            Console.WriteLine("No floor inliers within +/-8 mm of Z=0 were found in the merged cloud.");
        }
        Console.WriteLine($"Points above the floor (> 12 mm): {nAbove:N0} ({(nAbove * 100.0 / Math.Max(1, merged.PointCount)):F1}% of cloud), highest point {maxZAbove * 100:F1} cm above the floor");

        // ---------- 6. Per-frame calibration repeatability ----------
        Console.WriteLine();
        Console.WriteLine("--- 6. Per-frame calibration repeatability (independent RANSAC per captured frame) ---");
        var heights = new List<double>();
        var normals = new List<Vector3>();
        int okFrames = 0;
        foreach (var (cloud, index) in singleClouds.Select((c, i) => (c, i)))
        {
            try
            {
                var fp = calibrator.EstimateFloorPlane(cloud, ransacOptions);
                heights.Add(fp.CameraHeightMeters);
                normals.Add(fp.Normal);
                okFrames++;
                double dot = Math.Clamp(Math.Abs(Vector3.Dot(fp.Normal, plane.Normal)), 0.0, 1.0);
                double normalDiffDeg = Math.Acos(dot) * 180.0 / Math.PI;
                Console.WriteLine($"  frame {index + 1,2}: height {fp.CameraHeightMeters * 100:F2} cm (delta {(fp.CameraHeightMeters - plane.CameraHeightMeters) * 1000:+0.0;-0.0;0.0} mm), normal delta {normalDiffDeg:F3} deg, inliers {fp.InlierRatio * 100:F1}%, RMS {fp.RmsErrorMeters * 1000:F2} mm");
            }
            catch (Exception ex)
            {
                Console.WriteLine($"  frame {index + 1,2}: no plane ({ex.Message})");
            }
        }

        if (okFrames >= 2)
        {
            double meanH = heights.Average();
            double stdH = Math.Sqrt(heights.Select(h => (h - meanH) * (h - meanH)).Sum() / heights.Count);
            Console.WriteLine($"Height across {okFrames} frames: mean {meanH * 100:F2} cm, std {stdH * 1000:F2} mm, spread {(heights.Max() - heights.Min()) * 1000:F2} mm");
        }

        // ---------- 7. Segmentation + object measurement on the live capture ----------
        if (runMeasurement)
        {
            Console.WriteLine();
            Console.WriteLine("--- 7. AI segmentation + object measurement on the live capture ---");
            var profile = new CalibrationProfile(
                Id: Guid.NewGuid(),
                Name: "RealtimeProbe",
                CameraSerialNumber: last.SerialNumber,
                CreatedUtc: DateTimeOffset.UtcNow,
                Status: CalibrationStatus.FloorDetectedOnly,
                FloorPlane: plane,
                CameraToFloorTransform4x4: FloorCalibrator.MatrixToArray(camToFloor),
                MountingNotes: null);

            var segOptions = new IrregularMeasurementOptions(
                IdealMinRangeMeters: settings.IdealMinRangeMeters,
                IdealMaxRangeMeters: settings.IdealMaxRangeMeters,
                ExtendedMaxRangeMeters: settings.ExtendedMaxRangeMeters,
                MinValidDepthPercentage: settings.MinValidDepthPercentage);
            var rectOptions = new MeasurementEngineOptions(
                IdealMinRangeMeters: settings.IdealMinRangeMeters,
                IdealMaxRangeMeters: settings.IdealMaxRangeMeters,
                ExtendedMaxRangeMeters: settings.ExtendedMaxRangeMeters,
                MinValidDepthPercentage: settings.MinValidDepthPercentage);

            using var segmentationService = new ObjectSegmentationService(settings.SegmentationModelPath, preferAi: true);
            Console.WriteLine($"Segmentation status: {segmentationService.StatusText}");

            SegmentationResult? segmentation = null;
            try
            {
                var request = new SegmentationRequest(
                    ColorBgr24: last.ColorData,
                    ColorWidth: last.ColorWidth,
                    ColorHeight: last.ColorHeight,
                    ColorStride: last.ColorStride,
                    DepthData: last.DepthData,
                    DepthWidth: last.DepthWidth,
                    DepthHeight: last.DepthHeight,
                    DepthScaleMeters: last.DepthScaleMeters,
                    Intrinsics: last.DepthIntrinsics,
                    CameraToFloor: camToFloor,
                    MinHeightMeters: segOptions.MinObjectHeightAboveFloorMeters,
                    MaxHeightMeters: segOptions.MaxObjectHeightAboveFloorMeters);

                var segSw = Stopwatch.StartNew();
                segmentation = segmentationService.Segment(request);
                segSw.Stop();
                Console.WriteLine($"Segmentation: backend='{segmentation.BackendName}', AI={segmentation.IsAiModel}, fallback={segmentation.UsedFallback}, mask {segmentation.MaskPixelCount:N0}/{last.DepthWidth * last.DepthHeight:N0} px ({segmentation.MaskPixelCount * 100.0 / (last.DepthWidth * last.DepthHeight):F2}%), saliency coverage {segmentation.SaliencyCoveragePercent:F2}%, {segSw.ElapsedMilliseconds} ms");
                if (!string.IsNullOrWhiteSpace(segmentation.Notes)) Console.WriteLine($"  notes: {segmentation.Notes}");
            }
            catch (Exception ex)
            {
                Console.WriteLine($"Segmentation failed: {ex.Message}");
            }

            var pipeline = new MeasurementPipeline();
            Console.WriteLine("Irregular-object pipeline (External + Main Body):");
            var irregular = pipeline.Measure(
                [new FrameMeasurementInput(merged, segmentation)],
                profile, last.DepthIntrinsics, last.Quality,
                "Irregular Object", MeasurementMode.ExternalDimensions,
                rectOptions, segOptions);

            PrintResult(irregular);

            Console.WriteLine("Rectangular OBB pipeline (Box / Package):");
            var rectangular = pipeline.Measure(
                [new FrameMeasurementInput(merged, null)],
                profile, last.DepthIntrinsics, last.Quality,
                "Box / Package", MeasurementMode.ExternalDimensions,
                rectOptions, segOptions);
            PrintResult(rectangular);

            if (!irregular.IsValid && !rectangular.IsValid)
            {
                Console.WriteLine("Note: no measurable object was found above the floor in this view. This is expected for an empty-floor calibration check; place an object on the floor inside the frame and re-run to see dimensions.");
            }
        }

        await manager.DisconnectAllAsync();
        Console.WriteLine();
        Console.WriteLine("=== Probe finished; camera disconnected ===");
        return 0;
    }

    private static void PrintResult(MeasurementResult r)
    {
        if (r.IsValid)
        {
            Console.WriteLine($"  VALID: external {r.LengthMm:F1} x {r.WidthMm:F1} x {r.HeightMm:F1} mm ({r.BoundingBoxVolumeLitres:F2} L), {r.ObjectPointCount:N0} object pts, valid depth {r.ValidDepthPercentage:F1}%, repeatability +/-{r.Quality?.RepeatabilitySpreadMm:F2} mm, est. uncertainty +/-{r.Quality?.EstimatedUncertaintyMm:F1} mm");
            if (r.MainBody is { } mb)
            {
                Console.WriteLine($"  MAIN BODY: {mb.LengthMm:F1} x {mb.WidthMm:F1} x {mb.HeightMm:F1} mm (base {mb.BaseHeightMm:F1} mm above floor, {mb.PointCount:N0} pts, volume {mb.VolumeLitres:F2} L)");
            }
            Console.WriteLine($"  segmentation: {r.SegmentationBackend}");
        }
        else
        {
            Console.WriteLine($"  INVALID / not measured: external {r.LengthMm:F1} x {r.WidthMm:F1} x {r.HeightMm:F1} mm, {r.ObjectPointCount:N0} object pts");
        }

        if (r.Quality is { Warnings.Count: > 0 } q)
        {
            foreach (string w in q.Warnings) Console.WriteLine($"  warning: {w}");
        }
    }

    private static PointCloudData MergeClouds(List<PointCloudData> clouds, CapturedFrameSet first)
    {
        var points = new List<Vector3>();
        var colors = new List<byte>();
        foreach (var c in clouds)
        {
            points.AddRange(c.Points);
            colors.AddRange(c.ColorsRgb);
        }

        return new PointCloudData
        {
            Points = points.ToArray(),
            ColorsRgb = colors.ToArray(),
            SourceWidth = first.DepthWidth,
            SourceHeight = first.DepthHeight,
            SampledPixelCount = clouds.Sum(c => c.SampledPixelCount),
            FilteredOutCount = clouds.Sum(c => c.FilteredOutCount),
            PixelStride = clouds.Count > 0 ? clouds[0].PixelStride : 1,
            MinBoundsMeters = clouds.Count > 0 ? new Vector3(
                clouds.Min(c => c.MinBoundsMeters.X), clouds.Min(c => c.MinBoundsMeters.Y), clouds.Min(c => c.MinBoundsMeters.Z)) : Vector3.Zero,
            MaxBoundsMeters = clouds.Count > 0 ? new Vector3(
                clouds.Max(c => c.MaxBoundsMeters.X), clouds.Max(c => c.MaxBoundsMeters.Y), clouds.Max(c => c.MaxBoundsMeters.Z)) : Vector3.Zero,
            MeanDepthMeters = clouds.Count > 0 ? (float)clouds.Average(c => c.MeanDepthMeters) : 0,
            GenerationMilliseconds = clouds.Sum(c => c.GenerationMilliseconds),
            TimestampUtc = DateTimeOffset.UtcNow,
            CameraSerialNumber = first.SerialNumber,
            IsSimulated = first.SourceKind == CameraSourceKind.Simulated
        };
    }

    private static async Task<List<CapturedFrameSet>> CaptureBurstAsync(CameraManager manager, int count)
    {
        var burst = new List<CapturedFrameSet>(count);
        var done = new TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously);
        void Handler(object? s, CapturedFrameSet f)
        {
            lock (burst)
            {
                if (burst.Count >= count) return;
                burst.Add(f);
                if (burst.Count >= count) done.TrySetResult();
            }
        }

        manager.ActiveFrameReceived += Handler;
        try { await Task.WhenAny(done.Task, Task.Delay(10_000)); }
        finally { manager.ActiveFrameReceived -= Handler; }
        lock (burst) return burst.ToList();
    }

    private static int GetArgInt(string[] args, string name, int fallback)
    {
        string? value = GetArg(args, name);
        return int.TryParse(value, NumberStyles.Integer, Inv, out int parsed) ? parsed : fallback;
    }

    private static string? GetArg(string[] args, string name)
    {
        for (int i = 0; i < args.Length - 1; i++)
        {
            if (string.Equals(args[i], name, StringComparison.OrdinalIgnoreCase)) return args[i + 1];
        }
        return null;
    }
}
