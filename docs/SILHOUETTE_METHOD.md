# Silhouette method (visual hull)

**Measurement Studio → Measurement Method → Silhouette (visual hull)**

Measures a bag from its **outline** in every camera instead of from depth alone. Black, shiny and very dark bags,
where the RealSense stereo depth has large holes, still get their full length, width and height.

## How it works

1. **Outlines.** Each camera's image is compared with its empty scene. Where RealSense has depth now and in the
   empty scene, depth decides, so shadows on the floor keep the floor's depth and are not part of the bag.
   Everywhere else the colour image decides, compensated for auto-exposure. Specks, small colour-only blobs
   (shadows, reflections) and one-pixel fringes are removed, and holes inside the bag are filled.
2. **Visual hull.** A 3D voxel grid (about 3–12 mm voxels) over the shared floor area. A voxel stays only if it
   falls inside the outline in **every** camera.
3. **Free-space carving.** Voxels in front of a surface RealSense actually measured are empty space and are removed.
   This trims most of the oversize that two angled cameras give.
4. **Back to depth.** The hull is rendered into each camera as a depth image:
   - RealSense depth where it agrees with the hull;
   - on the bag's own RealSense holes, the median depth of nearby pixels of the same bag;
   - the hull surface where the bag has no depth at all.

   That depth goes through the same engine as RealSense, Depth Anything V3 and Fusion, so the L × W × H, main body,
   volumes, overlay, 3D view, Save and Measurement Log work the same.

## Requirements

- **Empty scene:** remove the bag and click **Capture Empty Scene** (Image Subtraction card). Recapture it whenever
  the lighting or the scene changes. An empty scene captured before this version has no colour image; capture it
  again.
- **Two or more cameras** with an ArUco world calibration **from the same Master Calibration run**.
- **The bag must be fully visible in every camera.** If it touches the edge of an image, the result warns you.

## Accuracy on simulated scenes (two-camera rig, 400 × 300 × 250 mm box)

| Scene | RealSense | Silhouette |
|---|---|---|
| Light box, full depth | 400.0 × 296.0 × 250.0 | 400.1 × 299.1 × 250.0 |
| Dark box, RealSense depth on 30 % of its pixels | 402.1 × 292.4 × 250.0 | 400.2 × 297.5 × 249.9 |
| Black box, no RealSense depth at all | fails (0 × 0 × 0) | 433.5 × 295.4 × 241.7 |

With no depth at all, two angled cameras cannot remove a wedge beside the faces each camera sees alone, so the long
side reads about 8 % too long. A **third camera looking straight down** removes that wedge. Real dark bags usually
give some depth (seams, zips, texture), which brings the result back to the second row.

## Tips

- A matte floor in a colour different from most bags, and even lighting, give the cleanest outlines.
- Compare methods on the same bag: every method keeps its own result card. The Measurement Log statistics, with
  known sizes entered, show which method is best for each bag type.
