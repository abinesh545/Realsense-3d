# Accuracy tools (Measurement Studio)

Five additions that make results more trustworthy without changing how any method measures.

## 1. Measure all methods

**MEASURE ALL METHODS** (next to MEASURE) captures every world-calibrated camera once. It then runs
RealSense, Silhouette, Depth Anything V3 and Fusion on that same capture. Each result goes into its own card
in *Results by Method*. The status line lists all four results side by side. If a method cannot run (for
example, Silhouette with one camera), the line says why and the other methods still run. RealSense follows the
SINGLE / DUAL CAMERA switch. Each method is logged as usual.

## 2. Reference box (Accuracy Checks card)

1. Put a rigid box of known size (tape-measured) in the measuring area and measure it, ideally with *Measure all methods*.
2. Enter its length, width and height in mm.
3. **Compare** lists every method's error per axis (mm and %). Length and width are matched by size, so the
   order you enter them in does not matter.
4. **Learn** stores a per-axis scale correction for the method shown in the main panels (click *Show* on a
   card first). It is learnt from that method's own uncorrected result.
   - A correction is refused when an axis is off by more than 10 %. An error that large points to a
     calibration, placement or segmentation problem, and a scale factor would only hide it.
5. With **Apply corrections to new results** switched on, every new result of that method is corrected. This
   covers L, W, H, the main body, the volumes and the footprint. The card shows "Reference-box corrected" and
   the raw numbers. The Measurement Log stores the corrected values, with the uncorrected values in the
   method's Notes.
6. **Reset all** removes every correction.

Corrections are saved in the settings file (`ReferenceCorrections`), one per method.
Learn them again after recalibrating.

## 3. Calibration health

**Check Calibration** captures every world-calibrated camera with the area empty (the floor must be visible). It reports:

| Check | Good | Warning | Bad |
|---|---|---|---|
| Calibrations from the same run | ≤ 1 min apart | — | different runs |
| Floor offset per camera | < 4 mm | 4–12 mm | ≥ 12 mm |
| Floor tilt per camera | < 0.5° | 0.5–1.5° | ≥ 1.5° |
| Camera ↔ camera agreement | < 5 mm / 0.5° | up to 15 mm / 1.5° | above |

Warnings are corrected automatically while measuring. **Bad** means a camera has moved (or the calibrations
do not belong together), so run Master Calibration again.

## 4. Exposure fixed with the empty scene

**Capture Empty Scene** now briefly reads the exposure and gain that auto exposure chose for each camera. It
then fixes them before capturing, so later frames have the same brightness as the empty scene. Without this,
a dark bag makes auto exposure brighten the whole image, and the colour test of image subtraction (Depth
Anything V3, Fusion, Silhouette) then sees the floor as "changed".

- Cameras you set to manual exposure in Camera Management are left alone.
- The fixed values are saved as the camera's manual exposure (Camera Management shows them) and come back
  when the camera is switched on.
- **Clear** switches auto exposure back on.
- If the camera does not report its exposure (frame metadata not available on this PC), the status line says
  so. In that case set a manual exposure in Camera Management instead.
- Setting: `LockExposureWithEmptyScene` (on by default).

## 5. Placement guide

Once an empty scene exists, the live views show the bag's outline (the Silhouette method's cut-out) about
three times a second:

- **green**: the bag is fully inside that camera's image;
- **red**: the bag touches the image edge. The text names the edge; move the bag towards the centre.

No method can measure a bag that one camera only partly sees. The guide is only for the live view and is never
used for measuring. Use the *Placement guide* checkbox to switch it off.
