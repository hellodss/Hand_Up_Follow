# ReID model deployment

This directory intentionally does not track model binaries. Generate the
pinned OSNet model from the repository root with:

```bash
python3 tools/reid/download_model.py
python3 tools/reid/fetch_upstream.py
python3 tools/reid/export_onnx.py --opencv-smoke-test
```

The expected runtime artifact is:

`osnet_x0_25_msmt17_n1_256x128_opset12.onnx`

Its verified Jetson SHA-256 is recorded in the manifest under
`tools/reid/`. The launch file checks that checksum before permitting the
backend to report a healthy gallery. Model files and generated provenance
sidecars are ignored by Git.
