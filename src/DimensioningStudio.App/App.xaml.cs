using System.IO;
using System.Windows;
using System.Windows.Threading;
using DimensioningStudio.App.Services;
using DimensioningStudio.App.ViewModels;
using DimensioningStudio.Camera;
using DimensioningStudio.Camera.RealSense;
using DimensioningStudio.Camera.Simulation;
using DimensioningStudio.Core.Calibration;
using DimensioningStudio.Core.Camera;
using DimensioningStudio.Core.Configuration;
using DimensioningStudio.Core.Data;
using DimensioningStudio.Core.Measurement;
using DimensioningStudio.Core.Vision;
using DimensioningStudio.Data;
using DimensioningStudio.Measurement;
using DimensioningStudio.Measurement.DepthAnything;
using DimensioningStudio.Vision;
using DimensioningStudio.Vision.Aruco;
using Microsoft.Extensions.DependencyInjection;
using Microsoft.Extensions.Logging;
using Serilog;

namespace DimensioningStudio.App;

public partial class App : Application
{
    private ServiceProvider? _serviceProvider;
    private bool _smokeTest;
    private SavedCalibrationAutoLoader? _calibrationAutoLoader;

    protected override void OnStartup(StartupEventArgs e)
    {
        base.OnStartup(e);
        _smokeTest = e.Args.Any(a => string.Equals(a, "--smoke-test", StringComparison.OrdinalIgnoreCase));

        var settingsService = new SettingsService();
        string dataRoot = Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "DimensioningStudio");
        string logDir = Path.Combine(dataRoot, settingsService.Current.LogDirectory);
        Directory.CreateDirectory(logDir);

        Log.Logger = new LoggerConfiguration()
            .MinimumLevel.Information()
            .WriteTo.File(
                Path.Combine(logDir, "studio-.log"),
                rollingInterval: RollingInterval.Day,
                retainedFileCountLimit: 14)
            .CreateLogger();

        DispatcherUnhandledException += (_, args) =>
        {
            Log.Error(args.Exception, "Unhandled UI dispatcher exception.");
            if (_smokeTest)
            {
                args.Handled = true;
                Log.CloseAndFlush();
                Shutdown(1);
                return;
            }
            MessageBox.Show(
                $"An unexpected error occurred:\n{args.Exception.Message}\n\nDetails were written to:\n{logDir}",
                "3D Dimensioning Studio",
                MessageBoxButton.OK,
                MessageBoxImage.Warning);
            args.Handled = true;
        };

        var services = new ServiceCollection();
        ConfigureServices(services, settingsService);
        _serviceProvider = services.BuildServiceProvider();

        // Phase 7: initialize SQLite and idempotently migrate any Phase 3–5 JSON records into it.
        try
        {
            var database = _serviceProvider.GetRequiredService<SqliteDatabase>();
            var migration = LegacyJsonDataMigrator.MigrateFromBaseDirectory(dataRoot, database);
            Log.Information(
                "SQLite ready at {DbPath}. Legacy JSON migration: {Measurements} measurement(s), {Calibrations} calibration(s), {Skipped} skipped.",
                database.DatabasePath, migration.MeasurementsMigrated, migration.CalibrationsMigrated, migration.FilesSkipped);
            foreach (string warning in migration.Warnings) Log.Warning("{Warning}", warning);
        }
        catch (Exception ex)
        {
            Log.Error(ex, "SQLite initialization or legacy migration failed.");
        }

        // Phase 6: configure AI segmentation from settings and keep it in sync with Settings changes.
        var segmentation = _serviceProvider.GetRequiredService<ObjectSegmentationService>();
        var settings = settingsService.Current;
        segmentation.Configure(settings.SegmentationModelPath, settings.UseAiSegmentation);
        settingsService.SettingsChanged += (_, updated) => segmentation.Configure(updated.SegmentationModelPath, updated.UseAiSegmentation);
        Log.Information("Segmentation status: {Status}", segmentation.StatusText);

        // Perform initial device discovery without crashing if hardware/SDK is absent.
        var cameraManager = _serviceProvider.GetRequiredService<ICameraManager>();
        // Measurement follows the primary camera: its world calibration becomes the active profile.
        var activeCalibration = _serviceProvider.GetRequiredService<IActiveCalibrationService>();
        cameraManager.ActiveCameraChanged += (_, cam) => activeCalibration.SelectCamera(cam?.Info.SerialNumber);
        // Fixed rig: connected cameras get their latest saved ArUco calibration unless one is loaded this session.
        _calibrationAutoLoader = new SavedCalibrationAutoLoader(
            cameraManager, _serviceProvider.GetRequiredService<ICalibrationRepository>(), activeCalibration);
        cameraManager.RefreshDevices();

        var mainWindow = _serviceProvider.GetRequiredService<MainWindow>();
        mainWindow.DataContext = _serviceProvider.GetRequiredService<MainViewModel>();
        MainWindow = mainWindow;
        mainWindow.Show();

        Log.Information("3D Dimensioning Studio started (Phase 7 build).");

        if (e.Args.Any(a => string.Equals(a, "--e2e-depth-anything", StringComparison.OrdinalIgnoreCase)))
        {
            _smokeTest = true;
            _ = RunDepthAnythingTestAsync(cameraManager, (MainViewModel)mainWindow.DataContext,
                e.Args.SkipWhile(a => !string.Equals(a, "--category", StringComparison.OrdinalIgnoreCase)).Skip(1).FirstOrDefault());
        }
        else if (e.Args.Any(a => string.Equals(a, "--e2e-dual-measure", StringComparison.OrdinalIgnoreCase)))
        {
            _smokeTest = true;
            _ = RunDualMeasureTestAsync(cameraManager, (MainViewModel)mainWindow.DataContext,
                e.Args.SkipWhile(a => !string.Equals(a, "--category", StringComparison.OrdinalIgnoreCase)).Skip(1).FirstOrDefault());
        }
        else if (e.Args.Any(a => string.Equals(a, "--e2e-dual", StringComparison.OrdinalIgnoreCase)))
        {
            _smokeTest = true;
            _ = RunDualCameraTestAsync(cameraManager, (MainViewModel)mainWindow.DataContext);
        }
        else if (e.Args.Any(a => string.Equals(a, "--e2e-test", StringComparison.OrdinalIgnoreCase)))
        {
            _smokeTest = true; // unattended: errors exit instead of showing dialogs
            _ = RunEndToEndTestAsync(cameraManager, settingsService.Current, (MainViewModel)mainWindow.DataContext);
        }
        else if (_smokeTest)
        {
            Dispatcher.BeginInvoke(new Action(RunSmokeTest), DispatcherPriority.ApplicationIdle);
        }
        else
        {
            _ = AutoConnectAsync(cameraManager, settingsService.Current, (MainViewModel)mainWindow.DataContext);
        }
    }

    /// <summary>
    /// Connects the single attached D405 at startup and opens Master Calibration, so the operator starts with a
    /// live feed instead of an empty Camera Management page.
    /// </summary>
    private async Task AutoConnectAsync(ICameraManager cameraManager, AppSettings settings, MainViewModel mainVm)
    {
        try
        {
            if (cameraManager.ActiveCamera is not null) return;
            var hardware = cameraManager.DiscoveredDevices.Where(d => !d.IsSimulated).ToList();
            for (int attempt = 0; attempt < 5 && hardware.Count == 0; attempt++)
            {
                // The D405 can take a moment to re-enumerate after another program released it.
                await Task.Delay(1000);
                hardware = (await Task.Run(cameraManager.RefreshDevices)).Where(d => !d.IsSimulated).ToList();
            }

            // Cameras the operator switched on last session come back on (one at a time, each independent).
            var cameraVm = _serviceProvider?.GetService<CameraManagementViewModel>();
            bool remembered = settings.CameraPreferences.Any(p => p.InUse &&
                hardware.Any(h => string.Equals(h.SerialNumber, p.SerialNumber, StringComparison.OrdinalIgnoreCase)));
            if (remembered && cameraVm is not null)
            {
                int started = await cameraVm.RestoreInUseCamerasAsync();
                Log.Information("Restored {Count} in-use camera(s) at startup.", started);
                await _serviceProvider!.GetRequiredService<SavedCalibrationLoader>().LoadMissingAsync();
                if (started > 0) Current?.Dispatcher.BeginInvoke(() => mainVm.Navigate("Calibration"));
                return;
            }

            // Fallback (first run): a single attached camera is connected automatically.
            if (hardware.Count != 1) return;
            await Task.Run(() => cameraManager.ConnectCameraAsync(hardware[0].SerialNumber, settings.ToStreamProfileConfig()));
            Log.Information("Auto-connected {Camera} at startup.", hardware[0].DisplayName);
            await _serviceProvider!.GetRequiredService<SavedCalibrationLoader>().LoadMissingAsync();
            Current?.Dispatcher.BeginInvoke(() => mainVm.Navigate("Calibration"));
        }
        catch (Exception ex)
        {
            Log.Warning(ex, "Auto-connect at startup failed; connect manually in Camera Management.");
        }
    }

    /// <summary>
    /// Headless UI self-check (launch with --smoke-test): navigates through every page so each view's
    /// XAML is instantiated and laid out, then exits with code 0 (pass) or 1 (failure).
    /// </summary>
    private void RunSmokeTest()
    {
        try
        {
            var mainVm = (MainViewModel)MainWindow!.DataContext;
            string[] pages = ["CameraManagement", "LiveVision", "Calibration", "MeasurementStudio", "DepthAnything", "Collaborative", "Viewer3D", "History", "Settings", "Calibration", "MeasurementStudio"];
            foreach (string page in pages)
            {
                mainVm.Navigate(page);
                MainWindow.UpdateLayout();
                PumpDispatcher(350);
                Log.Information("Smoke test: navigated to {Page} (view {View}).", page, mainVm.CurrentView?.GetType().Name);
            }

            var history = _serviceProvider?.GetService<MeasurementHistoryViewModel>();
            Log.Information("Smoke test: history summary = {Summary}", history?.SummaryText ?? "n/a");
            Log.Information("SMOKE TEST PASSED");
            Log.CloseAndFlush();
            Shutdown(0);
        }
        catch (Exception ex)
        {
            Log.Error(ex, "SMOKE TEST FAILED");
            Log.CloseAndFlush();
            Shutdown(1);
        }
    }

    /// <summary>
    /// Unattended hardware end-to-end check (launch with --e2e-test, D405 + board + object in view): connects the
    /// camera, runs Master Calibration through the UI view-model, measures through Measurement Studio, cycles all
    /// pages and records the worst UI-thread stall. Results go to the log; exit code 0 = pass.
    /// </summary>
    private async Task RunEndToEndTestAsync(ICameraManager cameraManager, AppSettings settings, MainViewModel mainVm)
    {
        var stall = new System.Diagnostics.Stopwatch();
        double worstStallMs = 0;
        var heartbeat = new DispatcherTimer(DispatcherPriority.Input) { Interval = TimeSpan.FromMilliseconds(25) };
        heartbeat.Tick += (_, _) =>
        {
            if (stall.IsRunning) worstStallMs = Math.Max(worstStallMs, stall.Elapsed.TotalMilliseconds - 25);
            stall.Restart();
        };

        int exitCode = 1;
        try
        {
            Log.Information("E2E: start");
            await AutoConnectAsync(cameraManager, settings, mainVm);
            if (cameraManager.ActiveCamera is null) throw new InvalidOperationException("No D405 connected.");
            await Task.Delay(2500);
            heartbeat.Start();

            mainVm.Navigate("Calibration");
            await Task.Delay(2000);
            var cal = mainVm.CalibrationVm;
            Log.Information("E2E: live detection = {Text}", cal.LiveDetectionText);
            await cal.CaptureArucoWorldPoseCommand.ExecuteAsync(null);
            Log.Information("E2E: calibration = {Status} | {Aruco} | {Floor} | height {Height}", cal.CurrentStatus, cal.ArucoStatusText, cal.DepthFloorText, cal.ArucoCameraHeightText);
            await Task.Delay(800);
            SaveWindowSnapshot("calibration.png");
            if (!cal.HasArucoPose) throw new InvalidOperationException("Calibration failed: " + cal.ArucoStatusText);
            double calStall = worstStallMs;

            var studio = mainVm.MeasurementStudioVm;
            var results = new List<string>();
            for (int round = 1; round <= 2; round++)
            {
                foreach (string page in new[] { "CameraManagement", "LiveVision", "Viewer3D", "Calibration", "History", "Settings", "MeasurementStudio" })
                {
                    mainVm.Navigate(page);
                    await Task.Delay(1200);
                }

                foreach (string category in new[] { "Box / Package", "Irregular Object" })
                {
                    studio.SelectedCategory = category;
                    await studio.MeasureCommand.ExecuteAsync(null);
                    string line = $"round {round} [{category}] fit={studio.SelectedFitMode.Mode} -> {studio.PrimaryLengthText} x {studio.PrimaryWidthText} x {studio.PrimaryHeightText} {studio.UnitSuffix}, valid={studio.IsResultValid}, repeatability {studio.RepeatabilityText}, warnings: {string.Join(" / ", studio.QualityWarnings)}";
                    results.Add(line);
                    Log.Information("E2E: {Line}", line);
                    await Task.Delay(800);
                    if (round == 1) SaveWindowSnapshot($"measure_{category.Split(' ')[0].ToLowerInvariant()}.png");
                }
            }

            // Operator ROI: re-measure the box with an Include-only rectangle around it, then Exclude it.
            studio.SelectedCategory = "Box / Package";
            await studio.MeasureCommand.ExecuteAsync(null);
            string baseline = $"{studio.PrimaryLengthText} x {studio.PrimaryWidthText} x {studio.PrimaryHeightText}";
            bool roiOk = false;
            if (studio.CurrentResultImageRegion(25) is { } roi)
            {
                studio.SetOperatorRegion(roi.Region, roi.Width, roi.Height);
                studio.SelectedCorrectionMode = DimensioningStudio.Core.Measurement.BoundaryCorrectionMode.IncludeOnly;
                await studio.ApplyCorrectionCommand.ExecuteAsync(null);
                string inc = $"{studio.PrimaryLengthText} x {studio.PrimaryWidthText} x {studio.PrimaryHeightText}";
                bool incValid = studio.IsResultValid;
                Log.Information("E2E: ROI {Roi} include-only -> {Dims} mm valid={Valid} ({Seg}) | baseline {Base}",
                    studio.RoiText, inc, incValid, studio.SegmentationResultText, baseline);
                await Task.Delay(800);
                LogRoiLayout();
                SaveWindowSnapshot("roi_include.png");

                studio.SelectedCorrectionMode = DimensioningStudio.Core.Measurement.BoundaryCorrectionMode.ExcludeInside;
                await studio.ApplyCorrectionCommand.ExecuteAsync(null);
                string exc = $"{studio.PrimaryLengthText} x {studio.PrimaryWidthText} x {studio.PrimaryHeightText}";
                Log.Information("E2E: ROI exclude-inside -> {Dims} mm valid={Valid} status: {Status}", exc, studio.IsResultValid, studio.StatusMessage);
                await Task.Delay(800);
                SaveWindowSnapshot("roi_exclude.png");
                roiOk = incValid && (exc != inc || !studio.IsResultValid);
                studio.ClearRoiCommand.Execute(null);
            }
            Log.Information("E2E: ROI check {Result}", roiOk ? "OK" : "FAILED");

            var live = mainVm.LiveVisionVm;
            mainVm.Navigate("LiveVision");
            long f0 = live.FrameNumber;
            await Task.Delay(3000);
            long f1 = live.FrameNumber;
            Log.Information("E2E: live feed advanced {Frames} frames in 3 s on Live Vision (camera {Fps} fps).", f1 - f0, live.MeasuredFps);
            Log.Information("E2E: worst UI-thread stall {Stall:F0} ms (during calibration {CalStall:F0} ms).", worstStallMs, calStall);

            bool feedAlive = f1 > f0;
            exitCode = feedAlive && roiOk ? 0 : 1;
            Log.Information(exitCode == 0 ? "E2E PASSED" : "E2E FAILED");
        }
        catch (Exception ex)
        {
            Log.Error(ex, "E2E FAILED");
        }
        finally
        {
            heartbeat.Stop();
            Log.CloseAndFlush();
            Shutdown(exitCode);
        }
    }

    /// <summary>
    /// Unattended two-camera check (launch with --e2e-dual): switches every detected camera on one at a time from the
    /// Camera Management page, verifies switching one camera off leaves the other streaming, picks the board preset
    /// the cameras actually see, calibrates all cameras, logs each 6-DoF pose and the relative pose, and snapshots the
    /// Camera Management, Calibration and 3D pages (--e2e-shots dir). Exit code 0 = pass.
    /// </summary>
    private async Task RunDualCameraTestAsync(ICameraManager cameraManager, MainViewModel mainVm)
    {
        int exitCode = 1;
        try
        {
            Log.Information("DUAL: start");
            var camVm = _serviceProvider!.GetRequiredService<CameraManagementViewModel>();
            mainVm.Navigate("CameraManagement");
            for (int i = 0; i < 6 && camVm.Slots.Count(s => s.IsPresent && !s.IsSimulated) < 2; i++)
            {
                await Task.Delay(1000);
                await camVm.RefreshDevicesCommand.ExecuteAsync(null);
            }
            var slots = camVm.Slots.Where(s => s.IsPresent && !s.IsSimulated).Take(2).ToList();
            Log.Information("DUAL: {Count} camera(s): {List}", slots.Count, string.Join(", ", slots.Select(s => $"{s.Label}={s.SerialNumber} USB {s.UsbDescriptor}")));
            if (slots.Count == 0) throw new InvalidOperationException("No hardware camera detected.");

            foreach (var slot in slots)
            {
                slot.IsInUse = true; // same path as clicking the switch
                for (int t = 0; t < 40 && (slot.IsBusy || !cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber)); t++) await Task.Delay(250);
                Log.Information("DUAL: {Label} switched on -> connected={Conn} | {Banner}", slot.Label, cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber), camVm.StatusBanner);
            }
            await Task.Delay(2500);
            SaveWindowSnapshot("dual_cameras.png");

            async Task<Dictionary<string, int>> CountFramesAsync(int ms)
            {
                var counts = new System.Collections.Concurrent.ConcurrentDictionary<string, int>();
                void H(object? s, CapturedFrameSet f) => counts.AddOrUpdate(f.SerialNumber, 1, (_, v) => v + 1);
                cameraManager.FrameReceived += H;
                await Task.Delay(ms);
                cameraManager.FrameReceived -= H;
                return new Dictionary<string, int>(counts);
            }

            var both = await CountFramesAsync(2000);
            Log.Information("DUAL: frames in 2 s with all on: {Counts}", string.Join(", ", both.Select(kv => $"{kv.Key}={kv.Value}")));

            bool independentOk = true;
            if (slots.Count == 2 && slots.All(s => cameraManager.ConnectedDevices.ContainsKey(s.SerialNumber)))
            {
                var second = slots[1];
                second.IsInUse = false;
                for (int t = 0; t < 40 && second.IsBusy; t++) await Task.Delay(250);
                await Task.Delay(500);
                var onlyFirst = await CountFramesAsync(2000);
                bool firstStillStreaming = onlyFirst.GetValueOrDefault(slots[0].SerialNumber) > 10;
                bool secondStopped = !onlyFirst.ContainsKey(second.SerialNumber) && !cameraManager.ConnectedDevices.ContainsKey(second.SerialNumber);
                Log.Information("DUAL: {B} off -> {A} frames {F}, {B} stopped={S}", second.Label, slots[0].Label, onlyFirst.GetValueOrDefault(slots[0].SerialNumber), second.Label, secondStopped);
                second.IsInUse = true;
                for (int t = 0; t < 40 && (second.IsBusy || !cameraManager.ConnectedDevices.ContainsKey(second.SerialNumber)); t++) await Task.Delay(250);
                await Task.Delay(2000);
                Log.Information("DUAL: {B} back on -> connected={C} | {Banner}", second.Label, cameraManager.ConnectedDevices.ContainsKey(second.SerialNumber), camVm.StatusBanner);
                independentOk = firstStillStreaming && secondStopped && cameraManager.ConnectedDevices.ContainsKey(second.SerialNumber);
                Log.Information("DUAL: independent switch check {Result}", independentOk ? "OK" : "FAILED");
            }

            // Calibration: find the printed board the cameras see.
            mainVm.Navigate("Calibration");
            var cal = mainVm.CalibrationVm;
            foreach (var option in cal.BoardPresetOptions.Where(o => o.Preset is not null))
            {
                cal.SelectedBoardPreset = option;
                await Task.Delay(2500);
                Log.Information("DUAL: board {Board}: solved in {Solved}/{Tiles} camera(s) | {Texts}", option.DisplayName,
                    cal.Tiles.Count(t => t.LiveBoardSolved), cal.Tiles.Count,
                    string.Join(" || ", cal.Tiles.Select(t => $"{t.Label}: {t.LiveDetectionText}")));
            }
            await cal.AutoDetectBoardCommand.ExecuteAsync(null);
            await Task.Delay(2000);
            Log.Information("DUAL: auto-detect -> {Board} | {Msg}", cal.SelectedBoardPreset?.DisplayName, cal.StatusMessage);

            await cal.CaptureArucoWorldPoseCommand.ExecuteAsync(null);
            Log.Information("DUAL: calibration -> {Status}", cal.ArucoStatusText);
            foreach (var t in cal.Tiles)
            {
                Log.Information("DUAL: {Label} ({Serial}) pose={Has} | {Pos} | {Rot} | {Height} | {Floor} | {Det} | {Status}",
                    t.Label, t.SerialNumber, t.HasPose, t.PositionText, t.RotationText, t.HeightText, t.DepthFloorText, t.DetectionText, t.StatusText);
            }
            if (cal.HasRelativePose) Log.Information("DUAL: relative pose: {Rel}", cal.RelativePoseText.Replace('\n', ' '));
            await Task.Delay(1000);
            SaveWindowSnapshot("dual_calibration.png");

            mainVm.Navigate("Viewer3D");
            await Task.Delay(4000);
            var viewer = _serviceProvider!.GetRequiredService<Viewer3DViewModel>();
            Log.Information("DUAL: 3D viewer world mode={World}, cameras={Cams}, layers={Layers}, points={Pts}, status={Status}",
                viewer.IsWorldMode, viewer.WorldCameras.Count, viewer.GetCloudLayers().Count, viewer.PointCount, viewer.StatusMessage);
            foreach (var row in viewer.WorldCameraRows) Log.Information("DUAL: 3D row {L} | {A} | {B} | {C}", row.Label, row.Line1, row.Line2, row.Line3);
            SaveWindowSnapshot("dual_viewer3d.png");

            mainVm.Navigate("CameraManagement");
            await Task.Delay(1500);
            SaveWindowSnapshot("dual_cameras_after.png");

            int posed = cal.Tiles.Count(t => t.HasPose);
            bool calOk = posed == cal.Tiles.Count && posed > 0;
            exitCode = independentOk && calOk && viewer.IsWorldMode ? 0 : 1;
            Log.Information(exitCode == 0 ? "DUAL PASSED" : "DUAL FAILED (independent={Ind}, calibrated {Posed}/{Tiles}, world={World})",
                independentOk, posed, cal.Tiles.Count, viewer.IsWorldMode);
        }
        catch (Exception ex)
        {
            Log.Error(ex, "DUAL FAILED");
        }
        finally
        {
            Log.CloseAndFlush();
            Shutdown(exitCode);
        }
    }

    /// <summary>
    /// Unattended dual-camera measurement (launch with --e2e-dual-measure [--category "Trolley / Cart"]): switches the
    /// cameras on (no off/on cycling), calibrates them on the board (falls back to each camera's latest saved
    /// profile when the board is hidden), then measures the object in view with the DUAL method and, for comparison,
    /// with the SINGLE method. Logs dimensions and volumes; snapshots with --e2e-shots dir. Exit code 0 = dual valid.
    /// </summary>
    private async Task RunDualMeasureTestAsync(ICameraManager cameraManager, MainViewModel mainVm, string? category)
    {
        int exitCode = 1;
        try
        {
            Log.Information("DUALM: start (category {Cat})", category ?? "Trolley / Cart");
            var camVm = _serviceProvider!.GetRequiredService<CameraManagementViewModel>();
            mainVm.Navigate("CameraManagement");
            for (int i = 0; i < 6 && camVm.Slots.Count(s => s.IsPresent && !s.IsSimulated) < 2; i++)
            {
                await Task.Delay(1000);
                await camVm.RefreshDevicesCommand.ExecuteAsync(null);
            }
            var slots = camVm.Slots.Where(s => s.IsPresent && !s.IsSimulated).Take(2).ToList();
            Log.Information("DUALM: {Count} camera(s): {List}", slots.Count, string.Join(", ", slots.Select(s => $"{s.Label}={s.SerialNumber} USB {s.UsbDescriptor}")));
            foreach (var slot in slots.Where(s => !cameraManager.ConnectedDevices.ContainsKey(s.SerialNumber)))
            {
                slot.IsInUse = true;
                for (int t = 0; t < 40 && (slot.IsBusy || !cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber)); t++) await Task.Delay(250);
            }
            await Task.Delay(2500);
            Log.Information("DUALM: connected {Conn}", string.Join(", ", cameraManager.ConnectedDevices.Keys));
            if (cameraManager.ConnectedDevices.Count < 2)
            {
                Log.Error("DUALM: CAMERA MISSING — only {N} camera(s) connected: {List}. Stopping.", cameraManager.ConnectedDevices.Count, string.Join(", ", cameraManager.ConnectedDevices.Keys));
                exitCode = 2;
                return;
            }

            var activeCal = _serviceProvider!.GetRequiredService<IActiveCalibrationService>();
            var repo = _serviceProvider!.GetRequiredService<ICalibrationRepository>();
            string? calName = Environment.GetCommandLineArgs().SkipWhile(a => !string.Equals(a, "--calibration-name", StringComparison.OrdinalIgnoreCase)).Skip(1).FirstOrDefault();
            if (calName is not null)
            {
                // Use a saved calibration by name (one profile per camera: "<name>-CAM_1", "<name>-CAM_2" or "<name>").
                var all = await repo.GetAllAsync();
                foreach (var serial in cameraManager.ConnectedDevices.Keys)
                {
                    var saved = all.Where(p => string.Equals(p.CameraSerialNumber, serial, StringComparison.OrdinalIgnoreCase)
                                               && p.Name.StartsWith(calName, StringComparison.OrdinalIgnoreCase) && p.WorldPose is not null)
                                   .OrderByDescending(p => p.CreatedUtc).FirstOrDefault();
                    if (saved is null)
                    {
                        Log.Error("DUALM: no saved calibration named '{Name}' for {Serial}", calName, serial);
                        continue;
                    }
                    if (string.Equals(cameraManager.ActiveCamera?.Info.SerialNumber, serial, StringComparison.OrdinalIgnoreCase))
                        activeCal.SetActiveProfile(saved);
                    else
                        activeCal.SetProfile(serial, saved);
                    var pos = saved.WorldPose!.CameraPositionWorldMeters;
                    Log.Information("DUALM: {Serial}: using saved '{Name}' from {When} at X {X:F1} Y {Y:F1} Z {Z:F1} cm", serial, saved.Name, saved.CreatedUtc.ToLocalTime(), pos.X * 100, pos.Y * 100, pos.Z * 100);
                }
            }
            else
            {
                mainVm.Navigate("Calibration");
                var cal = mainVm.CalibrationVm;
                await Task.Delay(2500);
                await cal.AutoDetectBoardCommand.ExecuteAsync(null);
                await Task.Delay(1500);
                Log.Information("DUALM: auto-detect -> {Board} | {Msg}", cal.SelectedBoardPreset?.DisplayName, cal.StatusMessage);
                await cal.CaptureArucoWorldPoseCommand.ExecuteAsync(null);
                foreach (var t in cal.Tiles)
                    Log.Information("DUALM: {Label} pose={Has} | {Pos} | {Floor} | {Status}", t.Label, t.HasPose, t.PositionText, t.DepthFloorText, t.StatusText);
                if (cal.HasRelativePose) Log.Information("DUALM: relative pose: {Rel}", cal.RelativePoseText.Replace('\n', ' '));
            }

            // Board hidden by the object? Use the latest saved world calibration of that camera.
            foreach (var serial in cameraManager.ConnectedDevices.Keys)
            {
                if (activeCal.GetProfile(serial)?.WorldPose is not null) continue;
                var saved = await repo.GetLatestForCameraAsync(serial);
                if (saved?.WorldPose is null) continue;
                if (string.Equals(cameraManager.ActiveCamera?.Info.SerialNumber, serial, StringComparison.OrdinalIgnoreCase))
                    activeCal.SetActiveProfile(saved);
                else
                    activeCal.SetProfile(serial, saved);
                Log.Information("DUALM: {Serial}: board not solved now, using saved profile '{Name}' from {When}", serial, saved.Name, saved.CreatedUtc.ToLocalTime());
            }
            SaveWindowSnapshot("dualm_calibration.png");

            var ms = mainVm.MeasurementStudioVm;
            mainVm.Navigate("MeasurementStudio");
            await Task.Delay(1500);
            ms.SelectedCategory = category ?? "Trolley / Cart";
            ms.IsDualCameraMode = true;
            await Task.Delay(2000);
            Log.Information("DUALM: dual available={Avail} | {Text}", ms.IsDualCameraAvailable, ms.DualCameraStatusText);
            SaveWindowSnapshot("dualm_live.png");

            // --capture-background: take what is in view now as the empty scene, then measure against it.
            var bg = _serviceProvider!.GetRequiredService<IBackgroundService>();
            if (Environment.GetCommandLineArgs().Contains("--capture-background", StringComparer.OrdinalIgnoreCase))
            {
                await ms.MeasureCommand.ExecuteAsync(null);
                LogResult("BEFORE SUBTRACTION", ms.CurrentResult);
                await Task.Delay(500);
                mainVm.Navigate("Viewer3D");
                mainVm.Viewer3DVm.ShowMeasurementCloud = false;
                await Task.Delay(2500);
                SaveWindowSnapshot("bg_viewer_before.png");
                await ms.Background!.CaptureCommand.ExecuteAsync(null);
                Log.Information("DUALM: background: {Text}", ms.Background.StatusText);
                await Task.Delay(2500);
                SaveWindowSnapshot("bg_viewer_after.png");
                mainVm.Viewer3DVm.ShowMeasurementCloud = true;
                mainVm.Navigate("MeasurementStudio");
                ms.ClearMeasurementCommand.Execute(null);
                await Task.Delay(1500);
                SaveWindowSnapshot("bg_studio_live.png");
            }
            Log.Information("DUALM: image subtraction on={On}, cameras={N}", bg.Enabled, bg.Models.Count);

            var sw = System.Diagnostics.Stopwatch.StartNew();
            await ms.MeasureCommand.ExecuteAsync(null);
            Log.Information("DUALM: dual measure took {Ms} ms | {Status}", sw.ElapsedMilliseconds, ms.StatusMessage);
            var dual = ms.CurrentResult;
            LogResult("DUAL", dual);
            foreach (var w in ms.QualityWarnings) Log.Information("DUALM: page warning: {W}", w);
            LogFusedDiagnostics(ms);
            await Task.Delay(1500);
            SaveWindowSnapshot("dualm_result.png");
            SaveBitmapForE2E(ms.ResultOverlayImage, "dualm_overlay.png");

            mainVm.Navigate("Viewer3D");
            await Task.Delay(4000);
            SaveWindowSnapshot("dualm_viewer3d.png");

            mainVm.Navigate("MeasurementStudio");
            await Task.Delay(800);
            ms.IsDualCameraMode = false;
            await Task.Delay(1500);
            await ms.MeasureCommand.ExecuteAsync(null);
            LogResult("SINGLE", ms.CurrentResult);
            await Task.Delay(1000);
            SaveWindowSnapshot("dualm_single_result.png");

            // Leave the user's choice as dual for the next interactive session.
            ms.IsDualCameraMode = true;
            await Task.Delay(500);

            exitCode = dual is { IsValid: true, IsDualCamera: true } ? 0 : 1;
            Log.Information(exitCode == 0 ? "DUALM PASSED" : "DUALM FAILED");
        }
        catch (Exception ex)
        {
            Log.Error(ex, "DUALM FAILED");
        }
        finally
        {
            Log.CloseAndFlush();
            Shutdown(exitCode);
        }

        void LogFusedDiagnostics(MeasurementStudioViewModel ms)
        {
            // Per camera: where does its floor land in world Z (all valid pixels, world Z histogram)?
            foreach (var c in ms.LastDualCaptures)
            {
                var view = DimensioningStudio.Measurement.DualCamera.FusedDepthView.FromFrames(
                    c.SerialNumber, c.Label, c.Frames, FloorCalibrator.ArrayToMatrix(c.Calibration.CameraToFloorTransform4x4), c.Calibration.WorldPose);
                var zs = new List<float>();
                var intr = view.Intrinsics;
                for (int y = 0; y < view.Height; y += 4)
                    for (int x = 0; x < view.Width; x += 4)
                    {
                        float d = view.DepthAt(x, y);
                        if (d <= 0) continue;
                        var pc = new System.Numerics.Vector3((x - intr.Ppx) / intr.Fx * d, (y - intr.Ppy) / intr.Fy * d, d);
                        zs.Add(System.Numerics.Vector3.Transform(pc, view.CameraToWorld).Z);
                    }
                zs.Sort();
                string P(double q) => zs.Count == 0 ? "-" : $"{zs[(int)(q * (zs.Count - 1))] * 1000:F0}";
                int nearFloor = zs.Count(z => MathF.Abs(z) < 0.015f);
                var hist = string.Join(" ", Enumerable.Range(-4, 40).Select(b => zs.Count(z => z >= b * 0.01f && z < (b + 1) * 0.01f)).Select(n => n.ToString()));
                Log.Information("DUALM: {L} world Z of all pixels (mm): p5 {A} p25 {B} p50 {C} p75 {D} p95 {E}; |Z|<15mm {F:P0}; 1 cm bins from -4 cm: {H}",
                    c.Label, P(0.05), P(0.25), P(0.5), P(0.75), P(0.95), nearFloor / (double)Math.Max(1, zs.Count), hist);
            }

            if (ms.LastFused is not { ObjectPointsWorld.Length: > 0 } f) return;
            var pts = f.ObjectPointsWorld;
            var zz = pts.Select(p => p.Z).OrderBy(z => z).ToArray();
            string Q(double q) => $"{zz[(int)(q * (zz.Length - 1))] * 1000:F0}";
            Log.Information("DUALM: object Z (mm): p1 {A} p10 {B} p50 {C} p90 {D} p99 {E} max {F}", Q(0.01), Q(0.1), Q(0.5), Q(0.9), Q(0.99), Q(1));

            // Top-down map, 5 cm cells, max height in cm (digits /3: 0-9 => 0..27+ cm), '.' empty.
            float minX = pts.Min(p => p.X), maxX = pts.Max(p => p.X), minY = pts.Min(p => p.Y), maxY = pts.Max(p => p.Y);
            int cols = (int)((maxX - minX) / 0.05f) + 1, rows = (int)((maxY - minY) / 0.05f) + 1;
            var top = new float[cols * rows];
            var cnt = new int[cols * rows];
            foreach (var p in pts)
            {
                int i = ((int)((p.Y - minY) / 0.05f) * cols) + (int)((p.X - minX) / 0.05f);
                cnt[i]++;
                top[i] = MathF.Max(top[i], p.Z);
            }
            Log.Information("DUALM: object map X {X0:F2}..{X1:F2} m, Y {Y0:F2}..{Y1:F2} m (rows = +Y down, digit = max height / 3 cm)", minX, maxX, minY, maxY);
            for (int r = rows - 1; r >= 0; r--)
            {
                var sb = new System.Text.StringBuilder();
                for (int cIdx = 0; cIdx < cols; cIdx++)
                {
                    int i = (r * cols) + cIdx;
                    sb.Append(cnt[i] == 0 ? '.' : (char)('0' + Math.Min(9, (int)(top[i] * 100 / 3))));
                }
                Log.Information("DUALM: map {Row}", sb.ToString());
            }
        }

        static void LogResult(string tag, MeasurementResult? r)
        {
            if (r is null)
            {
                Log.Information("DUALM: {Tag}: no result", tag);
                return;
            }
            Log.Information("DUALM: {Tag}: valid={Valid} L {L:F1} W {W:F1} H {H:F1} mm | box {Box:F2} L | pts {Pts} | cams {Cams} | {Notes}",
                tag, r.IsValid, r.LengthMm, r.WidthMm, r.HeightMm, r.BoundingBoxVolumeLitres, r.ObjectPointCount, r.CameraSerialNumber, r.ValidationNotes);
            if (r.MainBody is { } mb)
                Log.Information("DUALM: {Tag}: main body {L:F0} x {W:F0} x {H:F0} mm (base {B:F0} mm)", tag, mb.LengthMm, mb.WidthMm, mb.HeightMm, mb.BaseHeightMm);
            if (r.Fused is { } f)
            {
                Log.Information("DUALM: {Tag}: envelope {E:F2} L, occupied {O:F2} L, fill {F:P0}, footprint {A:F0} cm2, both {B:F0}%, agreement {R:F1} mm, baseline {BL:F0} mm",
                    tag, f.EnvelopeVolumeLitres, f.OccupiedVolumeLitres, f.FillRatio, f.FootprintAreaM2 * 10000, f.BothCamerasPercentage, f.CrossViewResidualMm, f.CameraBaselineMm);
                Log.Information("DUALM: {Tag}: alignment: {A} | detached voxels {D}", tag, f.AlignmentNote ?? "none", f.DetachedVoxels);
                Log.Information("DUALM: {Tag}: model {M} fit {F:F2} | noise removed {N} | crop box {R} | {Note}", tag, f.ModelName, f.ModelFitScore, f.NoisePointsRemoved, f.RegionApplied, f.ModelNote);
                foreach (var feat in f.Features ?? [])
                    Log.Information("DUALM: {Tag}:   feature {F}", tag, feat);
                foreach (var c in f.Cameras)
                    Log.Information("DUALM: {Tag}:   {Label} frames {Fr} valid {V:F0}% scene {S} object {O} rejected {Rj}", tag, c.Label, c.FramesUsed, c.ValidDepthPercentage, c.ScenePoints, c.ObjectPoints, c.RejectedByOtherViews);
            }
            foreach (var w in r.Quality?.Warnings ?? [])
                Log.Information("DUALM: {Tag}: warning: {W}", tag, w);
        }
    }

    /// <summary>
    /// Live check of the Depth Anything sections (--e2e-depth-anything [--category X] [--e2e-shots dir]): turns both
    /// cameras on, uses each camera's latest saved ArUco world calibration, measures the object in view with
    /// Section 2 (Depth Anything only, Auto anchor) and Section 3 (Depth Anything + RealSense), logs everything with
    /// the "DAE2E" tag. Exit code 0 = both sections produced a result.
    /// </summary>
    private async Task RunDepthAnythingTestAsync(ICameraManager cameraManager, MainViewModel mainVm, string? category)
    {
        int exitCode = 1;
        try
        {
            Log.Information("DAE2E: start (category {Cat})", category ?? "Box / Package");
            var camVm = _serviceProvider!.GetRequiredService<CameraManagementViewModel>();
            mainVm.Navigate("CameraManagement");
            for (int i = 0; i < 6 && camVm.Slots.Count(s => s.IsPresent && !s.IsSimulated) < 2; i++)
            {
                await Task.Delay(1000);
                camVm.RefreshDevicesCommand.Execute(null);
            }
            foreach (var slot in camVm.Slots.Where(s => s.IsPresent && !s.IsSimulated).Take(2).Where(s => !cameraManager.ConnectedDevices.ContainsKey(s.SerialNumber)))
            {
                slot.IsInUse = true;
                for (int t = 0; t < 40 && (slot.IsBusy || !cameraManager.ConnectedDevices.ContainsKey(slot.SerialNumber)); t++) await Task.Delay(250);
            }
            await Task.Delay(2500);
            Log.Information("DAE2E: connected {Conn}", string.Join(", ", cameraManager.ConnectedDevices.Keys));
            if (cameraManager.ConnectedDevices.Count == 0) { exitCode = 2; Log.Error("DAE2E: no camera connected."); return; }

            var activeCal = _serviceProvider!.GetRequiredService<IActiveCalibrationService>();
            var repo = _serviceProvider!.GetRequiredService<ICalibrationRepository>();
            foreach (var serial in cameraManager.ConnectedDevices.Keys)
                Log.Information("DAE2E: {Serial}: auto-loaded calibration = {Name}", serial, activeCal.GetProfile(serial)?.Name ?? "(none)");
            // --calibration-name <prefix>: use that saved profile per camera (fixed rig), else the latest saved one.
            string? calName = Environment.GetCommandLineArgs().SkipWhile(a => !string.Equals(a, "--calibration-name", StringComparison.OrdinalIgnoreCase)).Skip(1).FirstOrDefault();
            var allProfiles = calName is null ? [] : (await repo.GetAllAsync()).ToList();
            foreach (var serial in cameraManager.ConnectedDevices.Keys)
            {
                if (calName is null && activeCal.GetProfile(serial)?.WorldPose is not null) continue;
                var saved = calName is null
                    ? await repo.GetLatestForCameraAsync(serial)
                    : allProfiles.Where(p => string.Equals(p.CameraSerialNumber, serial, StringComparison.OrdinalIgnoreCase)
                                             && p.Name.StartsWith(calName, StringComparison.OrdinalIgnoreCase) && p.WorldPose is not null)
                                 .OrderByDescending(p => p.CreatedUtc).FirstOrDefault();
                if (saved?.WorldPose is null) { Log.Warning("DAE2E: {Serial} has no saved world calibration.", serial); continue; }
                if (string.Equals(cameraManager.ActiveCamera?.Info.SerialNumber, serial, StringComparison.OrdinalIgnoreCase)) activeCal.SetActiveProfile(saved);
                else activeCal.SetProfile(serial, saved);
                Log.Information("DAE2E: {Serial}: using saved '{Name}' from {When}", serial, saved.Name, saved.CreatedUtc.ToLocalTime());
            }

            bool ok = true;
            foreach (var (page, vm) in new (string, DepthAnythingSectionViewModelBase)[] { ("DepthAnything", mainVm.DepthAnythingVm), ("Collaborative", mainVm.CollaborativeVm) })
            {
                mainVm.Navigate(page);
                await Task.Delay(2500);
                vm.SelectedCategory = category ?? "Box / Package";
                Log.Information("DAE2E: {Page}: ready={Ready} model={Model} | {Cams} | {Status}", page, vm.IsReady, vm.IsModelAvailable, vm.CameraSetText, vm.ModelStatusText);
                SaveWindowSnapshot($"dae2e_{page}_live.png");
                var sw = System.Diagnostics.Stopwatch.StartNew();
                await vm.MeasureCommand.ExecuteAsync(null);
                Log.Information("DAE2E: {Page}: took {Ms} ms | state {State} | {Status}", page, sw.ElapsedMilliseconds, vm.State, vm.StatusMessage);
                Log.Information("DAE2E: {Page}: L {L} W {W} H {H} {U} | box {Box} | envelope {Env} | occupied {Occ} | valid {V}",
                    page, vm.LengthText, vm.WidthText, vm.HeightText, vm.UnitSuffix, vm.BoxVolumeText, vm.EnvelopeVolumeText, vm.OccupiedVolumeText, vm.IsResultValid);
                foreach (var row in vm.Comparison)
                    Log.Information("DAE2E: {Page}: row {M}: {L} x {W} x {H} | {Vol} | {S}", page, row.Method, row.Length, row.Width, row.Height, row.Volume, row.Status);
                foreach (var c in vm.CameraReports) Log.Information("DAE2E: {Page}: camera {C}", page, c);
                foreach (var f in vm.Findings) Log.Information("DAE2E: {Page}: finding {F}", page, f);
                foreach (var w in vm.Warnings) Log.Information("DAE2E: {Page}: warning {W}", page, w);
                if (vm.IsCollaborative) Log.Information("DAE2E: sources L [{L}] W [{W}] H [{H}]", vm.LengthSource, vm.WidthSource, vm.HeightSource);
                ok &= vm.HasResult;
                await Task.Delay(1200);
                SaveWindowSnapshot($"dae2e_{page}_result.png");
                SaveBitmapForE2E(vm.ResultOverlayImage, $"dae2e_{page}_overlay.png");
                SaveBitmapForE2E(vm.DepthImage, $"dae2e_{page}_depth.png");
            }
            exitCode = ok ? 0 : 1;
            Log.Information(ok ? "DAE2E PASSED" : "DAE2E FAILED");
        }
        catch (Exception ex)
        {
            Log.Error(ex, "DAE2E FAILED");
        }
        finally
        {
            Log.CloseAndFlush();
            Shutdown(exitCode);
        }
    }

    /// <summary>E2E only: logs where the ROI rectangle is drawn relative to the live colour image.</summary>
    private void LogRoiLayout()
    {
        var view = FindVisual<DimensioningStudio.App.Views.MeasurementStudioView>(MainWindow);
        if (view is null) { Log.Warning("E2E: Measurement Studio view not found."); return; }
        var img = (System.Windows.Controls.Image)view.FindName("ColorImage");
        var host = (System.Windows.FrameworkElement)view.FindName("RoiHost");
        var rect = (System.Windows.Shapes.Rectangle)view.FindName("RoiRectangle");
        var bmp = img.Source as System.Windows.Media.Imaging.BitmapSource;
        var o = img.TranslatePoint(new System.Windows.Point(0, 0), host);
        Log.Information(
            "E2E: ROI layout host {HW:F1}x{HH:F1}, image {IW:F1}x{IH:F1} at ({OX:F1},{OY:F1}), bitmap {PW}x{PH}, rect ({RL:F1},{RT:F1}) {RW:F1}x{RH:F1} visible={Vis}",
            host.ActualWidth, host.ActualHeight, img.ActualWidth, img.ActualHeight, o.X, o.Y,
            bmp?.PixelWidth, bmp?.PixelHeight,
            System.Windows.Controls.Canvas.GetLeft(rect), System.Windows.Controls.Canvas.GetTop(rect),
            rect.ActualWidth, rect.ActualHeight, rect.Visibility);
    }

    private static T? FindVisual<T>(System.Windows.DependencyObject? root) where T : System.Windows.DependencyObject
    {
        if (root is null) return null;
        if (root is T t) return t;
        int n = System.Windows.Media.VisualTreeHelper.GetChildrenCount(root);
        for (int i = 0; i < n; i++)
        {
            if (FindVisual<T>(System.Windows.Media.VisualTreeHelper.GetChild(root, i)) is { } found) return found;
        }
        return null;
    }

    /// <summary>E2E only: writes a bitmap to the --e2e-shots folder (if any).</summary>
    private static void SaveBitmapForE2E(System.Windows.Media.Imaging.BitmapSource? bmp, string fileName)
    {
        try
        {
            string[] args = Environment.GetCommandLineArgs();
            int i = Array.FindIndex(args, a => string.Equals(a, "--e2e-shots", StringComparison.OrdinalIgnoreCase));
            if (bmp is null || i < 0 || i + 1 >= args.Length) return;
            Directory.CreateDirectory(args[i + 1]);
            var enc = new System.Windows.Media.Imaging.PngBitmapEncoder();
            enc.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(bmp));
            using var fs = File.Create(Path.Combine(args[i + 1], fileName));
            enc.Save(fs);
        }
        catch (Exception ex)
        {
            Log.Warning(ex, "E2E bitmap save failed.");
        }
    }

    /// <summary>E2E only: renders the main window to a PNG in the folder given by --e2e-shots (if any).</summary>
    private void SaveWindowSnapshot(string fileName)
    {
        try
        {
            string[] args = Environment.GetCommandLineArgs();
            int i = Array.FindIndex(args, a => string.Equals(a, "--e2e-shots", StringComparison.OrdinalIgnoreCase));
            if (i < 0 || i + 1 >= args.Length || MainWindow?.Content is not System.Windows.FrameworkElement root) return;
            Directory.CreateDirectory(args[i + 1]);
            var rtb = new System.Windows.Media.Imaging.RenderTargetBitmap(
                (int)root.ActualWidth, (int)root.ActualHeight, 96, 96, System.Windows.Media.PixelFormats.Pbgra32);
            rtb.Render(root);
            var enc = new System.Windows.Media.Imaging.PngBitmapEncoder();
            enc.Frames.Add(System.Windows.Media.Imaging.BitmapFrame.Create(rtb));
            using var fs = File.Create(Path.Combine(args[i + 1], fileName));
            enc.Save(fs);
        }
        catch (Exception ex)
        {
            Log.Warning(ex, "E2E snapshot failed.");
        }
    }

    private static void PumpDispatcher(int milliseconds)
    {
        var frame = new DispatcherFrame();
        var timer = new DispatcherTimer { Interval = TimeSpan.FromMilliseconds(milliseconds) };
        timer.Tick += (_, _) =>
        {
            timer.Stop();
            frame.Continue = false;
        };
        timer.Start();
        Dispatcher.PushFrame(frame);
    }

    protected override async void OnExit(ExitEventArgs e)
    {
        try
        {
            if (_serviceProvider is not null)
            {
                var manager = _serviceProvider.GetService<ICameraManager>();
                if (manager is not null)
                {
                    await manager.DisconnectAllAsync().ConfigureAwait(false);
                }
                await _serviceProvider.DisposeAsync().ConfigureAwait(false);
            }
        }
        catch (Exception ex)
        {
            Log.Error(ex, "Error during shutdown cleanup.");
        }
        finally
        {
            Log.CloseAndFlush();
            base.OnExit(e);
        }
    }

    private static void ConfigureServices(IServiceCollection services, SettingsService settingsService)
    {
        services.AddLogging(builder =>
        {
            builder.ClearProviders();
            builder.AddSerilog(dispose: false);
        });

        services.AddSingleton<ISettingsService>(settingsService);
        services.AddSingleton(settingsService.Current);

        services.AddSingleton<RealSenseCameraProvider>();
        services.AddSingleton<SimulatedCameraProvider>();
        services.AddSingleton<ICameraManager, CameraManager>();

        services.AddSingleton<IPointCloudGenerator, PointCloudGenerator>();
        services.AddSingleton<IFloorCalibrator, FloorCalibrator>();
        services.AddSingleton<ReferenceObjectValidator>();
        services.AddSingleton<ArucoBoardPoseEstimator>();
        services.AddSingleton<IDimensionMeasurementEngine, DimensionMeasurementEngine>();
        services.AddSingleton<IIrregularObjectMeasurementEngine, IrregularObjectMeasurementEngine>();
        services.AddSingleton<MeasurementPipeline>();
        services.AddSingleton<IActiveMeasurementService, ActiveMeasurementService>();
        services.AddSingleton<IMeasurementRegionService>(sp => new MeasurementRegionService(
            settingsService.Current.MeasurementRegion,
            region =>
            {
                settingsService.Current.MeasurementRegion = region;
                _ = Task.Run(async () =>
                {
                    try { await settingsService.SaveAsync(settingsService.Current); } catch { /* best effort */ }
                });
            }));
        services.AddSingleton<IBackgroundService>(sp => new BackgroundService(
            Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "DimensioningStudio", "backgrounds"),
            settingsService.Current.BackgroundSubtraction,
            enabled =>
            {
                settingsService.Current.BackgroundSubtraction = enabled;
                _ = Task.Run(async () =>
                {
                    try { await settingsService.SaveAsync(settingsService.Current); } catch { /* best effort */ }
                });
            }));
        services.AddSingleton<BackgroundSubtractionViewModel>();
        services.AddSingleton(sp => new WorldCalibrationService(
            sp.GetRequiredService<ArucoBoardPoseEstimator>(),
            sp.GetRequiredService<IPointCloudGenerator>()));
        services.AddSingleton(sp => new CaptureMeasurementService(
            sp.GetRequiredService<IPointCloudGenerator>(),
            sp.GetRequiredService<ObjectSegmentationService>(),
            sp.GetRequiredService<MeasurementPipeline>()));

        // Phase 6: AI ONNX saliency segmentation with deterministic geometric fallback.
        services.AddSingleton(_ => new ObjectSegmentationService(
            settingsService.Current.SegmentationModelPath,
            settingsService.Current.UseAiSegmentation));

        // Phase 7: SQLite persistence (replaces the Phase 3–5 JSON repositories behind the same contracts).
        string dataRoot = Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "DimensioningStudio");
        string dbSetting = settingsService.Current.DatabasePath;
        string dbPath = Path.IsPathRooted(dbSetting) ? dbSetting : Path.Combine(dataRoot, dbSetting);
        services.AddSingleton(_ => new SqliteDatabase(dbPath));
        services.AddSingleton<IMeasurementRepository>(sp =>
            new SqliteMeasurementRepository(sp.GetRequiredService<SqliteDatabase>()));
        services.AddSingleton<ICalibrationRepository>(sp =>
            new SqliteCalibrationRepository(sp.GetRequiredService<SqliteDatabase>()));
        services.AddSingleton<IActiveCalibrationService, ActiveCalibrationService>();
        services.AddSingleton<SavedCalibrationLoader>();
        // Measurement log (RealSense / Depth Anything V3 / Combined, point clouds, ArUco calibration; Excel / CSV export).
        services.AddSingleton<IMeasurementLogService, MeasurementLogService>();
        services.AddSingleton<MeasurementLogViewModel>();

        services.AddSingleton<CameraManagementViewModel>();
        services.AddSingleton<LiveVisionViewModel>();
        services.AddSingleton<Viewer3DViewModel>();
        services.AddSingleton(sp => new MasterCalibrationViewModel(
            sp.GetRequiredService<ICameraManager>(),
            sp.GetRequiredService<ICalibrationRepository>(),
            sp.GetRequiredService<IActiveCalibrationService>(),
            sp.GetRequiredService<ArucoBoardPoseEstimator>(),
            sp.GetRequiredService<WorldCalibrationService>(),
            sp.GetRequiredService<ISettingsService>(),
            page => sp.GetRequiredService<MainViewModel>().Navigate(page)));
        services.AddSingleton(sp => new MeasurementStudioViewModel(
            sp.GetRequiredService<ICameraManager>(),
            sp.GetRequiredService<IPointCloudGenerator>(),
            sp.GetRequiredService<IActiveCalibrationService>(),
            sp.GetRequiredService<IActiveMeasurementService>(),
            sp.GetRequiredService<IMeasurementRepository>(),
            sp.GetRequiredService<ISettingsService>(),
            sp.GetRequiredService<ObjectSegmentationService>(),
            sp.GetRequiredService<CaptureMeasurementService>(),
            page => sp.GetRequiredService<MainViewModel>().Navigate(page),
            sp.GetRequiredService<IMeasurementRegionService>(),
            sp.GetRequiredService<IBackgroundService>(),
            sp.GetRequiredService<BackgroundSubtractionViewModel>(),
            sp.GetRequiredService<SavedCalibrationLoader>(),
            sp.GetRequiredService<IMeasurementLogService>()));
        // Depth Anything V3 (DA3) sections (section 2: DA V3 only, section 3: DA V3 + RealSense), both with image subtraction.
        services.AddSingleton(_ => new DepthAnythingMeasurementService(settingsService.Current.DepthAnythingModelPath));
        services.AddSingleton(sp => new DepthAnythingSectionViewModel(
            sp.GetRequiredService<ICameraManager>(),
            sp.GetRequiredService<IActiveCalibrationService>(),
            sp.GetRequiredService<IActiveMeasurementService>(),
            sp.GetRequiredService<ISettingsService>(),
            sp.GetRequiredService<DepthAnythingMeasurementService>(),
            page => sp.GetRequiredService<MainViewModel>().Navigate(page),
            sp.GetRequiredService<IMeasurementRegionService>(),
            sp.GetRequiredService<IBackgroundService>(),
            sp.GetRequiredService<BackgroundSubtractionViewModel>(),
            sp.GetRequiredService<IMeasurementLogService>()));
        services.AddSingleton(sp => new CollaborativeSectionViewModel(
            sp.GetRequiredService<ICameraManager>(),
            sp.GetRequiredService<IActiveCalibrationService>(),
            sp.GetRequiredService<IActiveMeasurementService>(),
            sp.GetRequiredService<ISettingsService>(),
            sp.GetRequiredService<DepthAnythingMeasurementService>(),
            page => sp.GetRequiredService<MainViewModel>().Navigate(page),
            sp.GetRequiredService<IMeasurementRegionService>(),
            sp.GetRequiredService<IBackgroundService>(),
            sp.GetRequiredService<BackgroundSubtractionViewModel>(),
            sp.GetRequiredService<IMeasurementLogService>()));
        services.AddSingleton(sp => new MeasurementHistoryViewModel(
            sp.GetRequiredService<IMeasurementRepository>(),
            sp.GetRequiredService<ICalibrationRepository>(),
            sp.GetRequiredService<IActiveMeasurementService>(),
            page => sp.GetRequiredService<MainViewModel>().Navigate(page)));
        services.AddSingleton<SettingsViewModel>();

        services.AddSingleton(sp => new MainViewModel(
            sp.GetRequiredService<ICameraManager>(),
            sp.GetRequiredService<CameraManagementViewModel>(),
            sp.GetRequiredService<LiveVisionViewModel>(),
            sp.GetRequiredService<MasterCalibrationViewModel>(),
            sp.GetRequiredService<MeasurementStudioViewModel>(),
            sp.GetRequiredService<Viewer3DViewModel>(),
            sp.GetRequiredService<MeasurementHistoryViewModel>(),
            sp.GetRequiredService<SettingsViewModel>(),
            sp.GetRequiredService<DepthAnythingSectionViewModel>(),
            sp.GetRequiredService<CollaborativeSectionViewModel>(),
            sp.GetRequiredService<MeasurementLogViewModel>()));

        services.AddSingleton<MainWindow>();
    }
}
