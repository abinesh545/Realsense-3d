# 3D Dimensioning Studio — Phase 6 Report (Irregular Object Measurement)

## 1. Summary

Phase 6 adds measurement of irregular objects (suitcases, bags, backpacks, duffel bags) on top of the calibrated floor:

- **AI segmentation** using an ONNX salient-object model (bundled U²-Net portable, `u2netp.onnx`) executed with ONNX Runtime, **always gated by the calibrated depth foreground**, with an explicit deterministic geometric fallback when the model is unavailable, disabled, or degenerate.
- **External dimensions** (oriented bounding box of the whole segmented object, including wheels, handles and straps).
- **Main-body dimensions** (automated estimate of the dense shell/compartment, excluding thin protrusions) with its base height above the floor and point count.
- **Operator boundary correction**: a mouse-drawn image ROI applied in `IncludeOnly` (trim over-segmentation) or `ExcludeInside` (cut out clutter/unwanted parts) mode, re-processed on the last capture without re-capturing.

## 2. Implemented Components

### Core contracts (`DimensioningStudio.Core`)
- [IrregularMeasurementModels.cs](../src/DimensioningStudio.Core/Measurement/IrregularMeasurementModels.cs):
  - `ImageRegion`, `BoundaryCorrectionMode` (`None`, `IncludeOnly`, `ExcludeInside`), `OperatorBoundaryCorrection`.
  - `SegmentationRequest`, `SegmentationResult`, `IObjectSegmenter`.
  - `MainBodyDimensions`, `IrregularMeasurementOptions`, `IIrregularObjectMeasurementEngine`.
- [MeasurementModels.cs](../src/DimensioningStudio.Core/Measurement/MeasurementModels.cs): `MeasurementResult` extended with `MainBody`, `SegmentationBackend`, `IsAiSegmented`, `OperatorCorrected` (backward compatible — all new parameters are optional).

### Segmentation & measurement engine (`DimensioningStudio.Measurement`)
- [GeometricObjectSegmenter.cs](../src/DimensioningStudio.Measurement/GeometricObjectSegmenter.cs): deterministic fallback — deprojects each depth pixel, keeps points whose floor height is inside the object band, applies 2D closing/opening and largest-component isolation, then operator correction.
- [OnnxSaliencySegmenter.cs](../src/DimensioningStudio.Measurement/OnnxSaliencySegmenter.cs): ONNX Runtime inference (NCHW RGB input normalised with ImageNet mean/std, bilinear resize to the model input, min–max normalised saliency map resized and thresholded at 0.5). The AI mask is intersected with the geometric depth foreground. Degenerate saliency (< 0.05 % or > 95 % coverage, or insufficient overlap with the depth foreground) falls back to the geometric mask and **labels the result as fallback** (`IsAiModel = false`, `UsedFallback = true`).
- [ObjectSegmentationService.cs](../src/DimensioningStudio.Measurement/ObjectSegmentationService.cs): selects AI vs. geometric backend from settings and model-path resolution (absolute, app directory, `%LocalAppData%\DimensioningStudio`), exposes honest status text.
- [SegmentationMaskOps.cs](../src/DimensioningStudio.Measurement/SegmentationMaskOps.cs): binary morphology, largest component, operator ROI correction.
- [MainBodyExtractor.cs](../src/DimensioningStudio.Measurement/MainBodyExtractor.cs):
  1. Horizontal 1 cm slices; the densest slice (dominant top surface) defines the main-body footprint (closed, largest component).
  2. Each slice is scored by how much of that footprint's columns/rows it covers; slices of the shell walls cover it, wheels below and handles above do not.
  3. Starting from the anchor slice the band grows up/down while coverage ≥ 60 %.
  4. Robust percentile extents of band points inside the footprint give main-body L, W, H and base height.
- [IrregularObjectMeasurementEngine.cs](../src/DimensioningStudio.Measurement/IrregularObjectMeasurementEngine.cs): mask + operator correction point selection → floor separation, radius outlier filter, dominant cluster → external OBB → main-body extraction → same quality gating as Phase 4 (working range, valid depth, boundary truncation, repeatability, calibration status) plus segmentation/correction notes.
- [MeasurementPipeline.cs](../src/DimensioningStudio.Measurement/MeasurementPipeline.cs): category routing (`Box / Package` → rectangular, other categories → irregular) and multi-frame repeatability.

### Application (`DimensioningStudio.App`)
- Measurement Studio now runs segmentation per captured frame for irregular categories, displays **External vs. Main Body** dimensions, segmentation backend badge, main-body base height/volume, and switches the prominent L × W × H card between external and main-body mode.
- **ROI boundary correction UI**: drag on the LIVE RGB view to draw a rectangle, choose `IncludeOnly` / `ExcludeInside`, click **Apply Correction**; **Clear ROI** resets it. The ROI rectangle is rendered as a dashed cyan overlay.
- Settings → *Irregular Object Segmentation (AI)*: enable/disable AI and configure the ONNX model path; shows whether the model file was found.
- [App.xaml.cs](../src/DimensioningStudio.App/App.xaml.cs): DI registration of `IrregularObjectMeasurementEngine`, `MeasurementPipeline`, `ObjectSegmentationService`; segmentation reconfigured on settings changes.
- [DimensioningStudio.App.csproj](../src/DimensioningStudio.App/DimensioningStudio.App.csproj): copies `models\u2netp.onnx` to the output directory.

### Model
- [models/README.md](../models/README.md): provenance, license (Apache-2.0), SHA-256 and tensor contract of `u2netp.onnx` (4.57 MB).

## 3. Verification Results

- **Build:** `Succeeded` — 0 warnings, 0 errors across all 8 projects.
- **Automated tests:** [Phase6Tests.cs](../tests/DimensioningStudio.Tests/Phase6Tests.cs) (12 test cases) — whole suite **52 / 52 passed**:

| Scenario (synthetic RGB-D scene) | Nominal | Measured |
|---|---|---|
| Standing carry-on suitcase (shell 360 × 220 × 420 mm, 40 mm wheels, telescopic handle to 600 mm, 22 mm side handle), yaw 0° and 25° | external 382 × 220 × 600 mm; main body 360 × 220 × 420 mm | **external 382.5 × 221.1 × 599.7 mm; main body 360.7 × 221.1 × 428.0 mm** (identical at both yaws, base 31.7 mm, 6,475 pts) |
| Soft duffel bag (body 520 × 300 × 280 mm, two 15 mm top handles to 370 mm, 35 mm shoulder strap to 600 mm), yaw 0° and 18° | external 600 × 335 × 370 mm; main body 520 × 300 × 280 mm | **external 600.0 × 335.0 × 370.0 mm; main body 520.0 × 300.0 × 260–270 mm** (base 20 mm, 6,363 pts) |
| AI end-to-end: 848 × 480 synthetic frame → `u2netp.onnx` → depth gating → engine | external ≈ 382 × 220 × 600 mm; main body ≈ 360 × 220 × 420 mm | **AI mask 58,201 px (saliency coverage 14.48 %, ONNX Runtime CPU ≈ 175–290 ms), result 382.5 × 221.1 × 599.7 mm / main body 360.7 × 221.1 × 428.0 mm, valid, `IsAiSegmented = true`** |
| Operator correction `ExcludeInside` around the side handle | external length drops from 382 mm to shell 360 mm | **passes: corrected length 345–372 mm, fewer points, main body unchanged, `OperatorCorrected = true`** |
| Operator correction `IncludeOnly` on the left half (floor X ≤ 0) | half footprint 180 × 220 mm, ~half the points | **passes: 200–250 × 160–215 mm box, 35–62 % of baseline points** |
| Geometric segmenter (160 × 120 synthetic depth) | object pixels in mask, floor pixels out | **passes; IncludeOnly + ExcludeInside pixel counts sum to the uncorrected mask** |
| Missing model | honest fallback | **`IsAvailable = false`, `UsedFallback = true`, `IsAiModel = false`, backend name contains “AI fallback”, notes explain why** |
| No calibration | refuses to measure | **invalid result, no main body, zero dimensions** |

- **UI smoke test:** `--smoke-test` navigates through Measurement Studio and all other pages successfully.

## 4. Known Limitations (documented, by design)

- **Synthetic validation only so far.** No physical suitcase/bag has been measured on the mounted D405 yet; the numbers above are from deterministic synthetic scenes. Real objects will show depth noise, missing grazing-angle side walls and material-dependent dropouts.
- **AI model scope.** `u2netp` is a generic salient-object model trained on natural images. It produced a usable saliency mask on the synthetic suitcase (gated by depth), but it is not a luggage-specific detector and may under-segment transparent, glossy, very dark or cluttered scenes. Fallback/ROI correction exists for exactly those cases, and fallback output is never labelled as AI.
- **Main-body heuristic limits.** The densest horizontal slice must represent the body's top surface. Wide flat objects/handles lying on top and spanning ≥ 60 % of the footprint columns can extend the height band; strongly domed/tapered bags can be under-measured in height (duffel test: 260–270 mm vs. nominal 280 mm, base 20 mm). Band edges are quantised to the 1 cm slice, so treat main-body dimensions as an estimate (± ~1 cm plus depth uncertainty).
- **Side protrusions are excluded via the anchor cross-section**, not by 3D shape classification: a side protrusion present at the exact anchor height would be included.
- **Single rectangular ROI.** Only one correction rectangle (include-only or exclude-inside) per capture; no freehand mask editing.
- **D405 range.** Large luggage may exceed the D405's ideal 7–50 cm range or the camera frame; the engine reports working-range and boundary warnings and marks truncated captures invalid.
- **Aligned depth-to-color assumed** for the AI saliency mask (default stream profile).

## 5. Next Phase

Phase 7 – SQLite database, measurement history, export functionality and measurement reports (see [PHASE_7_REPORT.md](PHASE_7_REPORT.md)).
