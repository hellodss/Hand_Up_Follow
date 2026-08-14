# OSNet-x0.25 MSMT17 model pipeline

This directory reproduces the static ReID model used by `hand_up_follow` without
committing binary model artifacts. The manifest pins the official checkpoint,
its byte size and SHA-256, the exact deep-person-reid source revision, ONNX
opset 12, static tensor shapes, preprocessing, and acceptance checks.

From the repository root:

```bash
python3 tools/reid/download_model.py
python3 tools/reid/fetch_upstream.py
python3 tools/reid/export_onnx.py --opencv-smoke-test
```

No script installs Python packages. Export requires an existing PyTorch and
ONNX installation; the optional runtime parity check also requires OpenCV.
Every checkpoint is size- and SHA-256-checked before `torch.load`, and the
generated ONNX checksum and provenance are written beside the model.

On the tested Jetson environment, NVIDIA PyTorch's CPU execution path produced
non-finite OSNet features even though the pinned checkpoint tensors were all
finite. `--reference-device auto` therefore prefers CUDA and fails closed if
its reference output is non-finite. The deployed inference runtime remains
OpenCV-DNN on CPU. Use `--reference-device cpu` only on an environment where
the strict finite-output and OpenCV parity checks pass.

The verified Jetson export (Python 3.8.10, NVIDIA PyTorch
2.1.0a0+41361538.nv23.06 with CUDA 11.4, ONNX 1.17.0, OpenCV 4.8.1) is
891,620 bytes with SHA-256
`f667c7c3ecca106f3b093699e97ed43ed87a16a216464880bb6468cdf85bede7`.
For the static `[1,3,256,128] -> [1,512]` graph, CUDA PyTorch versus OpenCV-DNN
CPU produced cosine similarity `0.9999961498` and maximum L2-normalized
per-dimension error `0.0011538436`. This ONNX hash is distinct from the source
PTH hash `cf55163d78fc44c62c82f85ab62d39f10438679b5abe8c698ae08cfa84aa6e18`.

The model expects RGB person crops resized directly to 256x128, ImageNet
normalization, and produces a raw 512-dimensional embedding. Consumers must
L2-normalize it before cosine comparison. ReID can confuse people with similar
appearance, is sensitive to crop quality, occlusion, pose and lighting, and
must not be treated as identity authentication or biometric proof.

Upstream code and weights are published by Kaiyang Zhou under the MIT license:

- https://github.com/KaiyangZhou/deep-person-reid
- https://huggingface.co/kaiyangzhou/osnet
- https://github.com/KaiyangZhou/deep-person-reid/blob/f8cd150fdf77e8d9e1ed143b7f308c2c609ded50/LICENSE

Copyright (c) 2019 Kaiyang Zhou. Preserve the upstream MIT notice when
redistributing the code or derived model artifacts. A local copy is stored at
`LICENSES/OSNet-MIT.txt`.
