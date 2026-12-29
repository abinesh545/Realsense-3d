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

# Depth Anything V2 (sections 2 and 3)

| File | Source | License | Purpose |
|------|--------|---------|---------|
| `depth_anything_v2_small.onnx` | [onnx-community/depth-anything-v2-small](https://huggingface.co/onnx-community/depth-anything-v2-small) `onnx/model.onnx` (Depth Anything V2 Small, Yang et al. 2024) | Apache-2.0 (Small only — Base/Large are CC-BY-NC-4.0) | Monocular relative depth for the **Depth Anything V2** and **DA + RealSense Fusion** pages |

- Size: 99,060,839 bytes; SHA-256: `afb6a5c28f3b6bf1618c6e43f02073ef9dfdc70e937502d51603e57b0a1df10c`.
- Input: `pixel_values` float32 `[1, 3, H, W]` (dynamic; the app uses a 518 px short side, both sides multiples of 14), RGB, ImageNet mean/std.
- Output: `predicted_depth` `[1, H, W]` — affine-invariant inverse depth (relative). The app fits `1/z = a·d + b` against the calibrated floor or RealSense depth to get metres (see `src/DimensioningStudio.Measurement/DepthAnything`). A metric fine-tune whose file name contains `metric` is treated as depth in metres (still re-aligned).
- Configure another path with `DepthAnythingModelPath` in `%LocalAppData%\DimensioningStudio\settings.json`.
