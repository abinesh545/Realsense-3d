# Measurement Log

Every measurement taken in **Measurement Studio** is recorded automatically, whichever **Measurement Method** is
selected: **RealSense** (single or dual camera), **Depth Anything V3**, **Fusion** (RealSense + Depth Anything V3)
or **Silhouette** (visual hull, see `SILHOUETTE_METHOD.md`).
Open it from the left menu: **METROLOGY → Measurement Log**.

## What is recorded per measurement

| Group | Contents |
|---|---|
| Measurement | date / time, method (page), **object type** (Box, Suitcase, Duffel Bag, …), **measurement mode** (External / Main body (internal)), capture frames, fit mode, DA V3 metric anchor, crop box, image subtraction on/off, Depth Anything model, app version, PC name |
| Methods | one record per method that ran: **RealSense**, **Depth Anything V3**, **Combined** (DA V3 + RealSense pixel fusion), **Combined final** (best of each, with where each of L / W / H came from) and **Silhouette** |
| Per method — external | L × W × H (mm, cm), box / envelope / occupied volume (L), footprint (m²) |
| Per method — main body (internal) | L × W × H of the shell without wheels, handles and straps (mm, cm), base height, volume |
| Per method — quality | valid / check / failed, object points, valid depth %, uncertainty, object distance, cross-view residual, % seen by both cameras, object model + fit score, empty-scene points removed by image subtraction, noise points removed, object features (wheel height, handle, …), warnings |
| **3D point clouds** | the measured object's point cloud of **each method** (RealSense, DA V3, Combined) as binary PLY, millimetres, ArUco world frame (floor Z = 0), with RGB colour |
| **ArUco calibration** (per camera) | sheet: preset, dictionary, markers X × Y, IDs, marker size, gap, sheet width × height, sheet placement — in **mm, cm and px**; camera: height above floor and **camera-to-sheet distance (mm, cm)**, position X/Y/Z, yaw, tilt; image: size, fx / fy, cx / cy (px), **mm per pixel and pixels per mm at the sheet**; quality: reprojection error (px and mm), markers detected, frames used, pose spread, floor-plane RMS |
| **Distance between cameras** (per pair) | straight-line distance (mm, cm, and px at each camera's sheet scale), horizontal distance, height difference, angle between optical axes |
| Depth Anything V3 (per camera) | inference time, input size (px), metric-scale fit (a, b, error mm / %, inliers), pixel-fusion statistics |
| Silhouette (per camera) | outline size (% of image), RealSense-depth pixels, pixels filled from the hull, colour used, touches image edge, voxel size, hull voxels and volume |
| Operator | note, tags, **known (true) L × W × H** → the error of every method in mm and % |

Pixel values at the sheet: a length *s* at camera-to-sheet distance *d* appears *f · s / d* pixels long
(*f* = focal length in px), and one pixel covers *d / f* mm.

## What you can do on the Measurement Log page

- **Filter** by text (ID, object type, tag, note, camera serial), object type, page / method, mode, result
  (valid, check / failed, with known size) and period (today, 7 days, 30 days); show values in mm or cm.
- **Inspect** an entry: every method side by side (external, volumes, main body, error vs known size, points,
  image subtraction), the ArUco calibration of each camera, the distance between the cameras, Depth Anything V3
  diagnostics, and all warnings / findings / dimension sources.
- **Annotate**: enter the known size (tape-measured L, W, H in mm), a note and tags, then **Save** — errors and
  statistics update everywhere, including the exports.
- **Statistics** of the filtered entries per object type and method: mean, spread (std), min / max, mean volumes
  and — for entries with a known size — mean absolute error (mm and %) and worst error. Use it to see which
  method is most accurate and most repeatable for each object type.
- **Export Excel** (`.xlsx`): sheets *Summary* (one row per measurement, all methods side by side),
  *Measurements* (one row per method, every value), *Statistics*, *ArUco Calibration*, *Camera Distances*,
  *Depth Anything V3*, *Silhouette*, *Warnings & Findings*, *Point Clouds* (index); with **incl. point clouds** every cloud also
  gets its own sheet (x, y, z in mm, r, g, b). Every sheet has frozen headers and auto-filters.
- **Export CSV**: the same tables as separate CSV files (`<name>.csv` = measurements, `_summary`, `_calibration`,
  `_camera_distances`, `_depth_anything_v3`, `_silhouette`, `_warnings`, `_statistics`); with **incl. point clouds** a
  `<name>_point_clouds` folder with one CSV per cloud.
- **Export scope**: all filtered entries or only the selected one.
- **Export Point Clouds (PLY + CSV)** of the selected entry into a folder (PLY opens in CloudCompare, MeshLab,
  Open3D, Blender).
- **Open Entry Folder / Open Log Folder**, **Reload** (after copying log folders from another PC), **Delete**.
- Switches: **Auto-log** (record new measurements) and **Point clouds** (store clouds with each entry). Both are
  remembered in the settings.

## Where the log is stored

`%LocalAppData%\DimensioningStudio\MeasurementLog\yyyy-MM\yyyyMMdd_HHmmss_<id>\`

- `entry.json` — the full record (readable, also by other tools)
- `realsense.ply`, `depthanythingv3.ply`, `combined.ply`, `silhouette.ply` — object point clouds

Another folder can be set with `MeasurementLogFolder` in `%LocalAppData%\DimensioningStudio\settings.json`.
