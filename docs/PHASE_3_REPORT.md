# 3D Dimensioning Studio — Phase 3 Report (Floor Calibration)

## 1. Summary

Phase 3 implements the guided **Master Calibration** workflow establishing the rigid transformation between the Intel RealSense D405 camera coordinate frame and the floor plane (`Z = 0`, `+Z` upward toward the camera), **completely separated** from physical reference-object validation and **without any arbitrary global depth scaling**.

## 2. Implemented Components

### Core Contracts (`DimensioningStudio.Core`)
- [CalibrationModels.cs](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.Core/Calibration/CalibrationModels.cs):
  - `FloorPlaneParameters` (`ax + by + cz + d = 0`, unit normal oriented toward camera, camera height, inlier ratio, RMS error).
  - `WorldReferenceKind` (`FloorPlaneOnly`, `ArUcoMarker`, `ReferenceFixture`).
  - `ReferenceObjectDimensions` & `ReferenceValidationResult` (actual vs. measured L/W/H, mm & % errors, pass/fail).
  - `CalibrationProfile` (serial number, intrinsics, depth config, 4×4 transform, floor plane, validation result, timestamp, mounting & fiducial notes).
  - `IFloorCalibrator`, `IActiveCalibrationService`, `RansacPlaneOptions`.

### Measurement Engine (`DimensioningStudio.Measurement`)
- [FloorCalibrator.cs](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.Measurement/FloorCalibrator.cs):
  - Deterministic-seeded RANSAC plane estimation over multi-frame merged point clouds.
  - Least-squares normal refinement via smallest eigenvector of the inlier 3×3 covariance matrix (exact Jacobi eigensolver, zero heavy native dependencies).
  - Orthonormal rigid 4×4 camera-to-floor transformation (`MatrixToArray` / `ArrayToMatrix` lossless serialization).
- [ReferenceObjectValidator.cs](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.Measurement/ReferenceObjectValidator.cs):
  - Floor-relative point separation, 2D PCA principal orientation in floor `XY`, robust 99th-percentile height `H`, absolute (mm) and percentage errors against known physical dimensions.
- [ActiveCalibrationService.cs](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.Measurement/ActiveCalibrationService.cs): Shared active profile state across Calibration, 3D Viewer, and upcoming Measurement Studio.

### Data Layer (`DimensioningStudio.Data`)
- [JsonCalibrationRepository.cs](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.Data/JsonCalibrationRepository.cs): Multi-profile persistence under `%LocalAppData%\DimensioningStudio\calibrations\`, implementing `ICalibrationRepository` so SQLite (Phase 7) drops in seamlessly.

### Presentation Layer (`DimensioningStudio.App`)
- [MasterCalibrationViewModel.cs](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.App/ViewModels/MasterCalibrationViewModel.cs) & [MasterCalibrationView.xaml](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.App/Views/MasterCalibrationView.xaml):
  - Step 1: Capture Empty Floor (multi-frame average → RANSAC plane equation, height, inliers, RMS error).
  - Step 2: Independent Reference Object Validation (separate operation — actual L/W/H vs measured L/W/H & errors, no global scaling).
  - Step 3: Profile Metadata (including explicit ArUco/fixture note reminding that floor plane alone does not constrain XY/yaw) & Saved Profiles manager.
- **3D Viewer Integration:** Enabled the **Floor Plane** toggle in [Viewer3DView.xaml](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.App/Views/Viewer3DView.xaml) / [Viewer3DView.xaml.cs](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/src/DimensioningStudio.App/Views/Viewer3DView.xaml.cs) to render the calibrated translucent floor plane quad (90×90 cm) and upward floor normal arrow.

## 3. Verification Results

- **Build:** `Succeeded` — `0 Warning(s), 0 Error(s)` across all 7 projects.
- **Automated Tests:** **20 / 20 passed** (5.83 s), adding [Phase3Tests.cs](file:///c:/Users/Surya/Documents/Opencode/Realsense_D405_Measurement/tests/DimensioningStudio.Tests/Phase3Tests.cs):
  - Tilted floor RANSAC recovery with 20% outliers (normal alignment `> 0.999`, RMS `< 2 mm`, `D > 0`).
  - Camera-to-floor transform maps floor points to `Z ≈ 0` and serializes losslessly.
  - Rotated (28°) `220 × 140 × 110 mm` box on a 15°-tilted floor measures accurately within tolerance, and mismatched dimensions (`300 × 140 × 110 mm`) fail honestly without arbitrary scaling.
  - `JsonCalibrationRepository` save/reload verified.
- **App Startup:** Verified cleanly (`3D Dimensioning Studio started (Phase 3 build).`).

## 4. Known Limitations & Pending Work

- No physical calibration run has been captured yet because the D405 is currently connected for reference only (unmounted). Once mounted over the actual floor with a measured reference box, record experimental results here.
- Full ArUco marker 6-DoF detection (for repeatable absolute XY/yaw positioning) is represented in the profile schema and notes, ready to add with OpenCvSharp in future iterations if needed.
- **Next phase:** **Phase 4 – Rectangular Object Measurement** (object-floor separation, statistical outlier filtering, 3D/2D PCA oriented bounding box, live OBB visualization in the 3D Viewer, and Measurement Quality scoring).
