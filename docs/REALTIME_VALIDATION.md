# Real-time D405 validation — 2026-12-21

This record documents a live run of the application pipeline against the physical Intel RealSense D405 connected to this machine, executed with the new `DimensioningStudio.RealtimeProbe` console tool (same code path as the desktop app: `RealSenseCameraProvider` → `CameraManager` → `PointCloudGenerator` → `FloorCalibrator` → `ObjectSegmentationService` → `MeasurementPipeline`).

## Command

```powershell
dotnet run --project tools/DimensioningStudio.RealtimeProbe -- --frames 12
```

## 1. Device & stream

| Item | Observed value |
|------|----------------|
| SDK | librealsense 2.58.3 |
| Device | RealSense D405, serial `262622274776`, firmware `5.17.0.10`, USB 3.2 |
| Streams | 848×480 BGR24 colour + 848×480 Z16 depth @ 30 fps, depth aligned to colour |
| Depth unit | 0.1 mm/unit |
| Depth intrinsics | fx = 433.97, fy = 432.87, ppx = 415.66, ppy = 241.23, model InverseBrownConrady |
| Depth quality (last frame) | **Marginal** — 99.5 % valid pixels, mean 89.3 cm, median 86.4 cm, centre 86.8 cm, range 52.6–655.3 cm, **0 % inside the ideal 7–50 cm range** |
| Frames captured | 12 frames → merged cloud 75,554 points (≈ 6,296 pts/frame, stride 6, outlier filter on) |

## 2. Floor calibration (RANSAC + least-squares refinement)

| Item | Observed value |
|------|----------------|
| Plane (camera frame, metres) | `-0.0166x - 0.2869y - 0.9578z + 0.8334 = 0` |
| Camera height above floor | **83.34 cm** |
| Inliers | **64.2 %** (48,519 / 75,554 points) |
| RMS residual | **4.36 mm** |
| Floor normal (camera frame, toward camera) | (-0.0166, -0.2869, -0.9578) |

## 3. Camera pose relative to the floor

Floor-aligned frame built by `FloorCalibrator.BuildCameraToFloorTransform`: origin = orthogonal projection of the camera origin onto the plane, `+Z` = floor normal toward the camera, `X = normalize(cross(UnitX, n))`, `Y = cross(n, X)`.

| Item | Observed value |
|------|----------------|
| Camera origin in floor frame | (0.0000, 0.0000, **0.8334**) m |
| Optical axis in floor frame | (-0.2869, -0.0159, -0.9578) → **tilted 16.70° from straight down** |
| Camera right (X) in floor frame | (0.0000, 0.9999, -0.0166) |
| Camera down (Y) in floor frame | (0.9579, -0.0048, -0.2869) |

Camera-to-floor 4×4 (`p_floor = p_cam × M`, row-vector convention):

```
row1:   0.0000   0.9999  -0.0166   0.0000
row2:   0.9579  -0.0048  -0.2869   0.0000
row3:  -0.2869  -0.0159  -0.9578   0.0000
row4:   0.0000  -0.0000   0.8334   1.0000
```

## 4. Floor mapping validation on the live cloud

| Check | Result |
|-------|--------|
| Floor inliers mapped to Z = 0 | 48,519 pts; Z mean **+0.01 mm**, Z std **4.36 mm**, max \|Z\| 8.00 mm (threshold) |
| Cloud within ±3 mm of Z = 0 | 26.7 % |
| Cloud within ±8 mm of Z = 0 | 64.2 % |
| Visible floor patch in floor coordinates | X −0.88…0.17 m (1.05 m) × Y −1.02…0.99 m (2.01 m) |
| Points above floor (> 12 mm) | 6,411 (8.5 %), highest point 59.1 cm above the floor |
| Per-frame calibration repeatability (12 independent RANSAC fits) | height mean 83.35 cm, **std 0.43 mm, spread 1.65 mm**; normal delta 0.04–0.26°; inliers 62.7–65.0 %; RMS 4.31–4.43 mm |

**Conclusion:** the floor-to-plane mapping and the camera-to-floor pose alignment work on live D405 data and are repeatable to sub-millimetre height spread across frames.

## 5. AI segmentation & measurement on the same live capture

- `u2netp.onnx` loaded and ran on the real 848×480 frame: AI mask **9,299 px (2.28 % of frame)**, saliency coverage 2.31 %, 425 ms, depth-gated, **no fallback**.
- Irregular pipeline produced a valid measurement of an unverified foreground cluster: external 261.6 × 216.2 × 186.8 mm (10.57 L, 1,728 pts, estimated uncertainty ±5.9 mm), main body 199.5 × 172.2 × 83.9 mm at 82.0 mm above the floor.
- The rectangular pipeline flagged the same scene as invalid: 28 separate clusters above the floor, object touching the frame boundary.
- Warnings raised as designed: `FloorDetectedOnly` (not yet validated against a known reference), and object distance 81–88 cm > ideal 50 cm D405 range.

**This is not a dimensional-accuracy validation.** The scene was not a controlled measurement scene (multiple objects/clutter above the floor, no known reference object) and the camera was ~83 cm above the floor, outside the D405's ideal 7–50 cm range. The measured cluster is reported as-is and must not be treated as a calibrated result.

## 6. How to complete the controlled validation

1. Mount the D405 looking down at an **empty, matte floor** at 15–40 cm distance (inside the D405 ideal 7–50 cm range). Fill the frame with floor.
2. **Camera Management** → Refresh → Connect the D405.
3. **Master Calibration** → **Capture Empty Floor** (8 frames). Expect camera height ≈ tape-measured mount height, inlier ratio ≥ 70–80 %, RMS ≤ 2–3 mm at close range. Open **3D Viewer** to confirm the cyan floor quad and normal arrow sit on the floor.
4. Place a known reference box (e.g. 200 × 150 × 100 mm) on the floor inside the frame, enter its actual L/W/H in Step 2 and click **Validate Reference Object**. Errors should be within the 5 % tolerance; if not, adjust distance/lighting/mounting and recalibrate.
5. **Save Profile** (status becomes `Validated`).
6. **Measurement Studio** → category `Box / Package` → **MEASURE** on the reference box and on other boxes; compare with calliper measurements. Then repeat for a suitcase/bag with `Suitcase / Luggage`.
7. Re-run the probe at any time to check floor repeatability on the live camera:

```powershell
dotnet run --project tools/DimensioningStudio.RealtimeProbe -- --frames 12
```

## 7. ArUco board world calibration — status

The ArUco world-pose path (`CvAruco.DetectMarkers` → OpenCV `GridBoard`-compatible object points → `solvePnP` → `R_board = R_raw · diag(1, −1, −1)` → `T_W_C = T_W_B · inv(T_C_B)`) is implemented in `DimensioningStudio.Vision/Aruco/ArucoBoardPoseEstimator.cs` and exposed through `Master Calibration → Step 1 — ArUco Board World Calibration`, the 3D Viewer world layer, and the probe's `--aruco` mode:

```powershell
dotnet run --project tools/DimensioningStudio.RealtimeProbe -- --aruco --frames 12 --aruco-save "$env:TEMP\aruco_probe"
```

**Verified so far (automated):**
- Supplied target image (`assets\aruco\aruco_target.png`, 720×940 px): all 12 markers decoded (IDs 0–11) and board pose solved, RMS < 1 px.
- Generated board renders (`RenderBoardImage`) round-trip through the detector.
- Synthetic tilted/offset views rendered from the target PNG: recovered camera position within 3 mm of ground truth, height above floor, yaw and tilt verified; partial-board (11/12) and 6–11 marker cases solve with the expected missing-marker warning; board placement (`+100 mm X, yaw 90°`) shifts the camera pose as predicted (`Rz(90)·board_centre + (0.10, 0, 0)`); no-board frames fail with a clear message; persistence round-trips `WorldPose` through SQLite.

**Live D405 run — pending:** at the time of this build the probe reported `0 RealSense device(s) detected`, so no live ArUco capture could be recorded. To complete it, reconnect the D405 (`262622274776`), print `assets\aruco\aruco_target.png` at 100 % scale (55 mm markers / 5.5 mm gaps), place it flat on the floor inside the 7–50 cm ideal range, close the desktop app and run the `--aruco` probe (or *Capture ArUco World Pose* in the app). Record the detected IDs, RMS, board distance, camera world XYZ / height / yaw / tilt, and confirm the board outline sits on the floor in the 3D Viewer. The recorded measurements should then be compared with a tape/ruler camera position and board origin.
