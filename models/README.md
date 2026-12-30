# Bundled AI segmentation model

| File | Source | License | Purpose |
|------|--------|---------|---------|
| `u2netp.onnx` | [U²-Net portable (u2netp)](https://github.com/danielgatis/rembg/releases/tag/v0.0.0) — release asset `u2netp.onnx` of the rembg project, original U²-Net by Qin et al. (Apache-2.0) | Apache-2.0 | Salient-object saliency mask for irregular objects (suitcases, bags), gated by calibrated depth |

- Size: 4,574,861 bytes; SHA-256: `309c8469258dda742793dce0ebea8e6dd393174f89934733ecc8b14c76f4ddd8` (verified against the downloaded file with `Get-FileHash`).
- Input: `input.1` — float32 `[1, 3, 320, 320]`, RGB, scaled to `[0,1]` then normalised with mean `(0.485, 0.456, 0.406)` and std `(0.229, 0.224, 0.225)`.
- Output: first output tensor (U²-Net fused saliency `d0`), min–max normalised, resized bilinearly to the frame and thresholded at `0.5`.
- The app copies this file to `models\u2netp.onnx` in the build output (`DimensioningStudio.App.csproj`). To use a different single-input/single-output salient-object ONNX model, place it anywhere and set the path in **Settings → Irregular Object Segmentation (AI)**.

```powershell
# Verify the bundled file
Get-FileHash models\u2netp.onnx -Algorithm SHA256
```

If the file is removed or cannot be loaded, the application falls back to the deterministic geometric depth segmenter and labels every result accordingly.

# Depth Anything V3 (sections 2 and 3)

| File | Source | License | Purpose |
|------|--------|---------|---------|
| `depth_anything_v3_small.onnx` + `depth_anything_v3_small.onnx_data0` + `depth_anything_v3_small.onnx_data1` | [onnx-community/depth-anything-v3-small](https://huggingface.co/onnx-community/depth-anything-v3-small) `onnx/model.onnx` + `onnx/model.onnx_data` (Depth Anything 3 DA3-SMALL, ByteDance Seed 2025), re-saved with the weights split into two files so each stays under GitHub's 100 MB limit (output identical, max abs diff 0.0) | Apache-2.0 (DA3-SMALL / DA3-BASE only — DA3-LARGE / GIANT are CC-BY-NC-4.0) | Monocular relative depth for the **Depth Anything V3** and **DA + RealSense Fusion** pages |

- The three files must stay together in the same folder: the `.onnx` graph references the two `.onnx_data*` weight files by name.
- SHA-256: graph `36864086c029b8af8b4a7463ea91f3f785933a63ca924922077d0cf7b4664b75`, data0 `281f805f6808a4acc604275befe776e879a916244b0ca3d34383be43aec7b652`, data1 `13cf5e93690558535d70fa970d89c2f87dded1d22910b7de6af1c93c18de782c`.
- Input: `pixel_values` float32 `[batch, views, 3, H, W]` (5-D, dynamic; the app feeds one view at a 504 px short side, both sides multiples of 14), RGB, ImageNet mean/std.
- Outputs: `predicted_depth` `[batch, views, H, W]` — **depth up to scale (larger = farther)**, the opposite of V2's inverse depth; `confidence` `[batch, views, H, W]` (≥ 1, higher = more reliable; carried in `DepthAnythingPrediction.Confidence`); `extrinsics` / `intrinsics` (not used — the app has exact RealSense intrinsics and ArUco poses).
- The app fits `z = a·d + b` against the calibrated floor or RealSense depth to get metres (see `src/DimensioningStudio.Measurement/DepthAnything`). A file whose name contains `metric` (e.g. DA3METRIC-LARGE) is treated as metric depth (still re-aligned). The Depth Anything V2 model is no longer shipped.
- Configure another path with `DepthAnythingModelPath` in `%LocalAppData%\DimensioningStudio\settings.json`. Saved settings that still name any Depth Anything V2 file (relative or full path) are switched to the V3 model automatically on load.
- **Image subtraction** works on both Depth Anything pages: capture the empty scene once (IMAGE SUBTRACTION card, shared with Measurement Studio and the 3D Viewer). Every RealSense, Depth Anything V3 and fused view then drops the pixels that match the empty scene — decided on RealSense depth where it is valid and on the view's own depth in RealSense holes.
