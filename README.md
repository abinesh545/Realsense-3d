# 3D Dimensioning Studio — Intel RealSense D405

Windows desktop application (WPF, .NET 8) for non-contact dimensional measurement with an Intel RealSense D405 depth camera: live RGB-D capture, metric 3D point clouds, RANSAC floor calibration, **ArUco board world calibration (floor-anchored world frame with camera pose/pointer)**, oriented bounding-box measurement of rectangular objects, AI-segmented measurement of suitcases and bags (external + main-body dimensions, operator boundary correction), and a SQLite-backed history with CSV/JSON/HTML/PDF reporting.

## Roadmap status

| Phase | Scope | Status |
|-------|-------|--------|
| 1 | Camera integration, D405 detection, connect/disconnect, live RGB + depth | Complete — [report](docs/PHASE_1_REPORT.md) |
| 2 | Point clouds, XYZ display, rotation/zoom, depth information | Complete — [report](docs/PHASE_2_REPORT.md) |
| 3 | Empty-floor capture, RANSAC floor plane, floor-aligned coordinates, reference validation | Complete — [report](docs/PHASE_3_REPORT.md) |
| 4 | Rectangular object detection, floor separation, filtered cloud, oriented bounding box L×W×H | Complete — [report](docs/PHASE_4_REPORT.md) |
| 5 | Measurement Studio: manual Measure, capture/processing workflow, dimensions, re-measure, save | Complete — [report](docs/PHASE_5_REPORT.md) |
| 6 | Irregular objects: AI segmentation, suitcases/bags, external + main-body dimensions, operator boundary correction | Complete — [report](docs/PHASE_6_REPORT.md) |
| 7 | SQLite integration, measurement history, CSV/JSON export, HTML/PDF measurement reports | Complete — [report](docs/PHASE_7_REPORT.md) |
| 8 | Dual-camera multi-view fusion | Planned |

## Solution structure

| Project | Responsibility |
|---------|----------------|
| `src/DimensioningStudio.Core` | Contracts & models: camera, calibration, measurement (rectangular + irregular/segmentation), data repositories, settings |
| `src/DimensioningStudio.Camera` | RealSense D405 interop + clearly-labelled simulated camera source |
| `src/DimensioningStudio.Vision` | RGB-D → metric point-cloud generation, colourisation |
| `src/DimensioningStudio.Measurement` | RANSAC floor calibration, reference validation, rectangular OBB engine, **geometric + ONNX AI segmentation**, **main-body extractor**, **irregular-object engine**, **measurement pipeline** |
| `src/DimensioningStudio.Data` | **SQLite database**, measurement & calibration repositories, **idempotent legacy JSON migration** |
| `src/DimensioningStudio.Reporting` | **CSV / JSON exporters**, **self-contained HTML report**, **dependency-free PDF 1.4 report writer** |
| `src/DimensioningStudio.App` | WPF UI: Dashboard, Camera Management, Live Vision, Master Calibration, Measurement Studio, 3D Viewer, Measurement History, Settings |
| `tests/DimensioningStudio.Tests` | xUnit test-suite (75 tests across Phases 1–7 plus the surface-fitting port) |
| `tools/DimensioningStudio.RealtimeProbe` | Console probe for live D405 validation: connect → capture → point cloud → RANSAC floor calibration → pose report → repeatability → AI segmentation + measurement check; `--aruco` runs the ArUco board world-pose calibration instead |
| `models/` | Bundled AI saliency model (`u2netp.onnx`, see [models/README.md](models/README.md)) |

## Prerequisites

- Windows 10/11 x64
- .NET 8 runtime (the solution targets `net8.0` / `net8.0-windows`; developed with the .NET 11 SDK)
- Intel RealSense D405 camera with a USB 3 connection and the RealSense SDK binaries delivered by the `DotNetWrapper.Intel.Realsense` NuGet package (the app also starts without a camera)
- Internet access on first build for NuGet restore (`Microsoft.Data.Sqlite`, `Microsoft.ML.OnnxRuntime`, `CommunityToolkit.Mvvm`, `HelixToolkit.Core.Wpf`, `Serilog`, xUnit)

## Build, run, test

```powershell
# Build everything
dotnet build DimensioningStudio.sln

# Run the desktop application
dotnet run --project src/DimensioningStudio.App

# Run the automated test-suite (66 tests)
dotnet test DimensioningStudio.sln

# Headless UI self-check: navigates through every page, then exits with code 0/1
src\DimensioningStudio.App\bin\Debug\net8.0-windows\DimensioningStudio.exe --smoke-test

# Live D405 validation probe (close the desktop app or disconnect the camera in it first)
dotnet run --project tools/DimensioningStudio.RealtimeProbe -- --frames 12

# Live D405 ArUco world-pose probe (printed 3x4 board flat on the floor in view)
dotnet run --project tools/DimensioningStudio.RealtimeProbe -- --aruco --frames 12 --aruco-save "$env:TEMP\aruco_probe"
```

## Floor mapping & camera pose alignment (how it works)

The app never needs a manually entered camera position or tilt. The rigid camera-to-floor pose is derived from the floor itself:

1. **Capture empty floor** — `Master Calibration → Step 1: Capture Empty Floor` grabs 8 frames, builds a merged metric point cloud and runs RANSAC (8 mm threshold, 500 iterations) followed by a least-squares plane refinement. Result: plane `ax + by + cz + d = 0` in camera coordinates, with `(a,b,c)` oriented toward the camera.
2. **Camera-to-floor transform** — `FloorCalibrator.BuildCameraToFloorTransform` builds a 4×4 rigid transform:
   - `+Z_floor` = floor normal (up, toward the camera) → any camera tilt/roll is removed, the floor becomes `Z = 0`, and objects above the floor have `Z > 0` (heights are measured along the true floor normal).
   - Floor origin = perpendicular projection of the camera optical centre onto the plane → the camera sits at `(0, 0, camera height)` in floor coordinates; the camera height is `|d|`.
   - `X_floor = normalize(cross(UnitX, n))`, `Y_floor = cross(n, X_floor)` → a deterministic, right-handed horizontal basis.
3. **What is and is not fixed** — the floor plane fully constrains pitch, roll and height relative to the floor. It does **not** constrain yaw about the floor normal or the XY origin (any rotation/translation of the coordinate frame within the floor plane leaves `Z = 0` unchanged). This does not affect measurements: the oriented bounding box is computed in the floor frame from the point cloud itself, so L/W/H and yaw are independent of that arbitrary choice. Absolute world XY/yaw (e.g. for a robot cell) would require a fiducial such as an ArUco marker or a fixture (`WorldReferenceKind` is stored in the profile; marker detection is not implemented yet).
4. **Persistence** — saved profiles store the plane, the 4×4 matrix, intrinsics, stream config and optional reference-object validation. `Measurement Studio` refuses to measure until a profile is active; the 3D Viewer draws the floor quad and normal arrow in the live cloud.

### ArUco board world calibration (floor-anchored world frame)

The printed target (`assets\aruco\aruco_target.png`, 3×4 `DICT_5X5_50`, 55 mm markers, 5.5 mm gaps, 176 × 236.5 mm outer size) anchors the world frame to the floor so XY origin and yaw are repeatable — a floor plane alone leaves them arbitrary.

1. **Place the board** flat on the floor inside the D405 view. `Master Calibration → Step 1 — ArUco Board World Calibration` holds the board definition (dictionary, markers X/Y, marker size/gap in mm, minimum markers to solve) and the optional board placement in world (X/Y/Z mm, roll/pitch/yaw°; default = board frame is the world frame).
2. **Preview / Capture** — *Preview Live Detection* overlays decoded markers, IDs, the board hull and a status banner on the latest frame and renders a top-down world map. *Capture ArUco World Pose* captures `Frames to Average` colour frames and runs `ArucoBoardPoseEstimator`:
   - OpenCV `CvAruco.DetectMarkers` with sub-pixel corner refinement (`CornerRefineMethod.Subpix`, window 5, 30 iterations);
   - object points built exactly like OpenCV `GridBoard` (IDs row-major, corners TL/TR/BR/BL per marker) and `cv2.solvePnP` (`SOLVEPNP_ITERATIVE`) with the D405 colour intrinsics and Brown–Conrady distortion;
   - `R_board = R_raw · diag(1, −1, −1)` (180° about board X) so board +Z points up toward the camera;
   - `T_W_B` from the placement (`Rz(yaw)·Ry(pitch)·Rx(roll)`) and `T_W_C = T_W_B · inv(T_C_B)`; multi-frame poses are averaged in SE(3) (Markley quaternion average + mean translation).
3. **World/board frame convention** — origin = **marker 0 top-left corner** (the OpenCV `GridBoard` object origin), +X to the right along the top row, +Y up the board, +Z out of the floor toward the camera. The printed board occupies X ∈ [0, 176] mm, Y ∈ [−236.5, 0] mm, Z = 0. Camera position = translation of `T_W_C`; the pointer heading/yaw comes from the camera's optical axis / up vector, with tilt from nadir, optical-frame RPY (sxyz of `R_W_C`) and height above floor reported alongside.
4. **Persistence & 3D viewer** — the profile stores `WorldReference = ArUcoMarker`, `WorldPose` (board, placement, both transforms, pose metrics, warnings), `CameraToFloorTransform4x4 = T_W_C` and the floor plane derived from it (`ArucoPoseMath.FloorPlaneFromCameraToWorld`). In the 3D Viewer the ArUco layer draws the board footprint and marker grid on the floor, the world +X/+Y/+Z axes at the board origin, and the camera pointer (optical axis + FOV frustum + nadir drop line/ring marking the camera's world XY position on the floor) in the camera-centric scene. The reference grid is laid on the world floor plane (Z = 0) and aligned with world +X/+Y whenever an ArUco world pose (or floor plane) is active, so it is level with the board; the right-hand panel prints the camera's world XYZ/height/yaw/tilt. Because the stored `CameraToFloorTransform4x4` is `T_W_C`, measurement/validation in Measurement Studio already operate in this board-anchored world/floor frame.

> Note: the object-measurement/segmentation logic is unchanged; the ArUco calibration establishes the world reference for the camera pose and pointer.

A live run against the connected D405 on 2026-12-21 is recorded in [docs/REALTIME_VALIDATION.md](docs/REALTIME_VALIDATION.md) (camera height 83.34 cm, floor inliers 64.2 %, RMS 4.36 mm, height spread 1.65 mm across 12 frames, AI segmentation active).

## Operator workflow

1. **Camera Management** — refresh devices, connect the D405 (or enable the simulated source in *Settings* for offline UI checks).
2. **Master Calibration** — place the printed 3×4 ArUco board flat on the floor and run *Step 1 — Capture ArUco World Pose* (recommended: anchors the world frame to the board and reports the camera pose/pointer in world coordinates); optionally also capture the empty floor with RANSAC, validate against a known reference object, then save/activate the profile.
3. **Measurement Studio**
   - Select the **Object Category** (`Box / Package` → rectangular OBB pipeline; `Suitcase / Luggage`, `Backpack`, `Handbag`, `Duffel Bag`, `Irregular Object` → segmentation + main-body pipeline).
   - Select **Measurement Mode** (`ExternalDimensions` or `MainBodyDimensions`) and **Display Unit**.
   - Select the **Fitting Method** (default `Auto`): `Auto`, `Box / suitcase`, `Soft bag`, or `Legacy PCA oriented box` — see [Surface fitting](#surface-fitting-luggagebound3d-port) below.
   - Click **MEASURE** (or **Re-measure**). The app captures multiple frames, measures each frame for repeatability, merges the clouds, and shows the result with quality diagnostics.
   - For irregular objects the panel shows **External dimensions** (everything, including wheels/handles/straps) and **Main body** dimensions (automated estimate excluding thin protrusions).
   - **Operator boundary correction**: drag a rectangle on the LIVE RGB view, choose `IncludeOnly` or `ExcludeInside`, then click **Apply Correction** to re-process the last capture without re-capturing.
   - **Save Measurement** stores the record in SQLite with a JPEG RGB snapshot, a PNG depth snapshot and a binary PLY point cloud of the capture.
   - **Export Report** writes PDF/HTML/CSV/JSON for the current result; **Open 3D View** shows the oriented bounding box.
4. **Measurement History** — search, filter by category/mode, sort, inspect snapshot and quality, open a record in the 3D Viewer, delete with confirmation, export the filtered list to CSV/JSON, and export a single record as a PDF or HTML report.

## Surface fitting (LuggageBound3D port)

The envelope fitting from `D:\Realsense_Documents_Tools\LuggageBound3D` (`src/lbt/fitting.py`) is ported into `src\DimensioningStudio.Measurement\Luggage\` and exposed as **Fitting Method** in Measurement Studio. It runs in the calibrated world/floor frame (Z = 0, +Z up) on the object points produced by the existing floor separation and clustering; the ArUco calibration and world frame are untouched.

| Mode | Algorithm | Use for |
|------|-----------|---------|
| `Auto` (UI default) | Runs both fits; keeps the box fit only when the top plane covers ≥ 10 % of the object, its rectangle area is ≥ 72 % of the soft footprint, RMS ≤ 4 mm and tilt ≤ 24°; otherwise uses the soft fit. | Mixed objects |
| `Box` / suitcase | RANSAC near-horizontal top plane on the upper band → least-squares refinement → minimum-area rectangle of the top-face inliers (0.15 % footprint trim) → extents refined by peaks in the histogram of visible vertical-wall points → height from the top plane at the highest corner. | Hard luggage, boxes, crates |
| `Soft` bag | 4 mm height grid → 3×3 closing + 28 mm disk opening of the XY occupancy (removes thin straps) → fill holes → greyscale opening of the height map with a 36 mm disk (removes narrow high ridges such as handles) → 99.5th-percentile height → minimum-area rectangle of the surviving body points. | Duffel bags, backpacks, soft luggage |
| `Legacy PCA oriented box` | The original `OrientedBoundingBoxCalculator` (PCA of the object cloud + height percentile). | Reference / fallback |

Notes:
- The engine default remains `PcaOrientedBox`, so all Phase 4–7 expectations are unchanged; the Measurement Studio UI defaults to `Auto`. The chosen fit is reported in the result notes (`Surface fit: ...`), together with the decision reason for `Auto` and the soft-mode kernel warning.
- The app's clouds are stride-decimated, so empty 4 mm cells between samples are filled from neighbouring samples before the height-map opening (original samples are never overwritten); `SparseFillCells = 2` in `LuggageFitConfig`.
- Soft mode uses the minimum-area rectangle of the body points instead of LuggageBound3D's PCA axes: PCA on a rotated footprint whose corners are cut by the rasterised opening mask was measured ~8° off on synthetic bags (~15 % breadth error), while the rectangle is insensitive to point density and matches the box fit.
- Morphological opening removes *isolated* thin protrusions and narrows extensions; a strap lying flush along a wider body side is retained by the 28 mm XY kernel (e.g. the 35 mm duffel strap). The 36 mm height kernel removes top handles up to ~35 mm wide.

## AI segmentation (Phase 6)

- Backend: ONNX Runtime + U²-Net portable salient-object model (`models/u2netp.onnx`, 4.6 MB, Apache-2.0 — copied to `models\u2netp.onnx` next to the executable).
- The AI saliency mask is **always intersected with the calibrated depth foreground** (pixels whose 3D points lie above the floor plane), so a model false-positive on the background can never become a measured point.
- If the model is missing, disabled in *Settings*, fails to load, or produces a degenerate mask, the deterministic **geometric depth segmenter** is used and the result is explicitly labelled `Geometric depth segmentation (AI fallback)` — fallback output is never presented as AI output.
- Model path and AI on/off are configurable in *Settings* → *Irregular Object Segmentation (AI)*.

## Data storage

Everything lives under `%LocalAppData%\DimensioningStudio\`:

| Path | Content |
|------|---------|
| `data\dimensioning_studio.db` | SQLite database (`measurements`, `calibrations`, `schema_info`) |
| `snapshots\<id>.jpg`, `snapshots\<id>-depth.png` | Captured RGB / depth snapshots per saved measurement |
| `pointclouds\<id>.ply` | Binary little-endian PLY of the merged capture (camera frame, metres, RGB) |
| `logs\studio-*.log` | Serilog rolling log files |
| `settings.json` | Persisted application settings |
| `measurements\*.json`, `calibrations\*.json` | Legacy Phase 3–5 JSON files — imported once (idempotently, never overwritten) into SQLite at startup |

## Known limitations (honest notes)

- **Physical validation is still required.** The test-suite proves the geometry and workflows on deterministic synthetic RGB-D scenes (carry-on suitcase 382/360 × 220 × 600/420 mm external/main body, duffel bag 600/520 × 335/300 × 370/280 mm, boxes). Measurements of real objects with a ruler/caliper on the mounted D405 remain to be recorded.
- **D405 working range.** The D405 is specified for ~7–50 cm (extended use to ~1 m with higher uncertainty). A full-size suitcase (60–80 cm tall) cannot be captured completely at close range; mount the camera high enough for the object to fit the frame, or expect the `Working range` / `Boundary` warnings. The engine refuses/flag results when the object is truncated by the frame edge.
- **AI model domain.** `u2netp.onnx` is a general salient-object model trained on natural images. It is a saliency prior gated by depth, not a luggage-specific detector; transparent, reflective, very dark or texture-less surfaces may need the geometric fallback or operator ROI correction. Validated here on synthetic RGB-D scenes only.
- **Aligned streams assumed.** Segmentation operates on the depth image grid; the default `AlignDepthToColor` stream profile is assumed.
- **Main-body dimensions are an estimate.** The main-body extractor finds the densest horizontal cross-section (top surface), extends the height band while slice coverage of that footprint stays ≥ 60 %, and reports robust percentile extents. Wide flat handles lying across the top or protrusions wider than the top surface can be included; strongly domed or tapered shapes can be under-measured in height. Always review the reported base height and point count.
- **Operator correction is one rectangle.** A single ROI with `IncludeOnly` (trim) or `ExcludeInside` (cut out) modes; there is no freehand mask painting.
- **Floor-plane calibration constrains Z only.** XY origin/yaw are not fixed by the floor plane; the OBB is computed in floor-aligned coordinates and is invariant to that yaw choice. Use the ArUco board world calibration (Step 1) when a repeatable world XY/yaw is required.
- **ArUco world calibration** requires the printed 3×4 `DICT_5X5_50` board (55 mm markers, 5.5 mm gaps) and at least 4 visible markers (`Min Markers to Solve`); keep the board flat on the floor, inside the D405 ideal 7–50 cm range, with all four board corners visible for the best yaw/XY accuracy. Missing markers or a narrow marker spread trigger warnings in the calibration panel. Changing the physical print size or layout requires updating the board definition fields to match.
- **Surface fitting limits.** `Box` requires a visible flat top face (≥ 3 % of object points within 4 mm of the plane, tilt ≤ 24°) and fails with an explicit message on soft/domed bags — use `Auto` or `Soft`. `Soft` suppresses handles/protrusions narrower than the ~36 mm height kernel and straps narrower than the ~28 mm XY kernel; wider or body-attached protrusions remain in the plan footprint. If the selected fit fails, the measurement is reported invalid with the fit reason rather than silently falling back.
- **ArUco does not change measurement segmentation.** Object measurement still uses the same floor plane / OBB / segmentation pipeline; the world pose only anchors the world frame and camera pointer.
- **3D Viewer history overlay.** “Open in 3D Viewer” from History shows the saved OBB in the camera frame of the original capture; if the camera has moved, it will not align with the live point cloud.
- **PDF reports** are generated by a small built-in PDF 1.4 writer (Helvetica text, vector rules, JPEG snapshot embedding). Legacy PNG-only snapshots are embedded in HTML reports and converted to JPEG on the fly for PDF reports exported from the History page.

## Troubleshooting

- **`librealsense` not loaded / no devices**: confirm USB 3.x, close other RealSense tools, use *Camera Management → Refresh*, and check `%LocalAppData%\DimensioningStudio\logs`.
- **AI segmentation unavailable**: verify `models\u2netp.onnx` exists next to `DimensioningStudio.exe` (or configure an absolute path in Settings). The app continues with geometric segmentation.
- **“No active floor calibration”**: run *Master Calibration → Capture Empty Floor* (or *Capture ArUco World Pose*) or load a saved profile before measuring.
- **ArUco board not solved**: confirm the printed board matches the definition (dictionary, 3×4, 55 mm / 5.5 mm), keep it flat and fully inside the view at 7–50 cm, avoid glare/partial occlusion, and check that at least `Min Markers to Solve` markers are visible. Use *Preview Live Detection* to see which IDs are decoded.
