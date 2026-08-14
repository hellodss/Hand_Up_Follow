#!/usr/bin/env python3
"""Strictly load the pinned OSNet checkpoint and export a static ONNX model."""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import platform
import subprocess
import sys
import tempfile
from collections import OrderedDict
from pathlib import Path
from typing import Any, List, Mapping, Optional

from manifest_utils import (
    DEFAULT_MANIFEST,
    ManifestError,
    load_manifest,
    resolve_repo_path,
    sha256_file,
    verify_file,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--weights", type=Path, help="override the manifest checkpoint path")
    parser.add_argument("--upstream-dir", type=Path, help="override the pinned source checkout path")
    parser.add_argument("--output", type=Path, help="override the manifest ONNX output path")
    parser.add_argument("--force", action="store_true", help="atomically replace existing output files")
    parser.add_argument(
        "--reference-device",
        choices=("auto", "cpu", "cuda"),
        default="auto",
        help="PyTorch export/parity device; auto prefers CUDA and falls back to CPU",
    )
    parser.add_argument(
        "--opencv-smoke-test",
        action="store_true",
        help="also load and compare the ONNX model with the installed OpenCV-DNN runtime",
    )
    return parser.parse_args()


def git_head(path: Path) -> Optional[str]:
    if not (path / ".git").exists():
        return None
    completed = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=path,
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    return completed.stdout.strip()


def load_osnet_module(source_path: Path) -> Any:
    spec = importlib.util.spec_from_file_location("pinned_deep_person_reid_osnet", source_path)
    if spec is None or spec.loader is None:
        raise ManifestError(f"cannot import OSNet source: {source_path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def extract_state_dict(checkpoint: Any, torch_module: Any) -> OrderedDict:
    if isinstance(checkpoint, Mapping) and "state_dict" in checkpoint:
        checkpoint = checkpoint["state_dict"]
    if not isinstance(checkpoint, Mapping):
        raise ManifestError("checkpoint is not a state_dict mapping")

    state_dict = OrderedDict()
    for key, value in checkpoint.items():
        if not isinstance(key, str) or not isinstance(value, torch_module.Tensor):
            raise ManifestError("checkpoint contains a non-tensor state_dict entry")
        normalized_key = key[7:] if key.startswith("module.") else key
        if normalized_key in state_dict:
            raise ManifestError(f"duplicate normalized checkpoint key: {normalized_key}")
        state_dict[normalized_key] = value
    return state_dict


def tensor_shape(value_info: Any) -> List[Optional[int]]:
    dims = []
    for dim in value_info.type.tensor_type.shape.dim:
        dims.append(dim.dim_value if dim.HasField("dim_value") else None)
    return dims


def validate_onnx(path: Path, manifest: dict, onnx_module: Any) -> None:
    conversion = manifest["conversion"]
    model = onnx_module.load(str(path))
    onnx_module.checker.check_model(model)
    inferred = onnx_module.shape_inference.infer_shapes(model)

    default_opsets = [item.version for item in inferred.opset_import if item.domain in ("", "ai.onnx")]
    if default_opsets != [conversion["opset"]]:
        raise ManifestError(f"unexpected ONNX opset imports: {default_opsets}")
    if len(inferred.graph.input) != 1 or len(inferred.graph.output) != 1:
        raise ManifestError("ONNX model must expose exactly one input and one output")

    graph_input = inferred.graph.input[0]
    graph_output = inferred.graph.output[0]
    expected_input = conversion["input"]
    expected_output = conversion["output"]
    if graph_input.name != expected_input["name"] or tensor_shape(graph_input) != expected_input["shape"]:
        raise ManifestError(
            f"unexpected ONNX input: {graph_input.name} {tensor_shape(graph_input)}"
        )
    if graph_output.name != expected_output["name"] or tensor_shape(graph_output) != expected_output["shape"]:
        raise ManifestError(
            f"unexpected ONNX output: {graph_output.name} {tensor_shape(graph_output)}"
        )
    tensor_float = onnx_module.TensorProto.FLOAT
    if graph_input.type.tensor_type.elem_type != tensor_float:
        raise ManifestError("ONNX input is not float32")
    if graph_output.type.tensor_type.elem_type != tensor_float:
        raise ManifestError("ONNX output is not float32")


def main() -> int:
    args = parse_args()
    manifest_path = args.manifest.expanduser().resolve()
    manifest = load_manifest(manifest_path)
    weights_info = manifest["weights"]
    upstream = manifest["upstream_code"]
    conversion = manifest["conversion"]
    model_info = manifest["model"]

    weights = args.weights.expanduser().resolve() if args.weights else resolve_repo_path(weights_info["default_local_path"])
    upstream_dir = (
        args.upstream_dir.expanduser().resolve()
        if args.upstream_dir
        else resolve_repo_path(upstream["default_checkout_path"])
    )
    output = args.output.expanduser().resolve() if args.output else resolve_repo_path(conversion["default_local_path"])
    checksum_path = output.with_name(output.name + ".sha256")
    provenance_path = output.with_name(output.name + ".provenance.json")

    if any(path.exists() for path in (output, checksum_path, provenance_path)) and not args.force:
        raise ManifestError(f"output already exists; use --force to replace atomically: {output}")

    verify_file(weights, weights_info["size_bytes"], weights_info["sha256"], "checkpoint")
    source_path = upstream_dir / upstream["model_source_path"]
    if not source_path.is_file():
        raise ManifestError(f"missing pinned OSNet source: {source_path}")
    source_sha = sha256_file(source_path)
    if source_sha != upstream["model_source_sha256"]:
        raise ManifestError(
            f"OSNet source SHA-256 mismatch: expected {upstream['model_source_sha256']}, got {source_sha}"
        )
    head = git_head(upstream_dir)
    if head is not None and head != upstream["commit"]:
        raise ManifestError(f"upstream HEAD mismatch: expected {upstream['commit']}, got {head}")

    try:
        import onnx
        import torch
    except ImportError as exc:
        raise ManifestError(f"missing export dependency (no package is installed automatically): {exc}") from exc

    if args.reference_device == "auto":
        reference_device = "cuda" if torch.cuda.is_available() else "cpu"
    else:
        reference_device = args.reference_device
    if reference_device == "cuda" and not torch.cuda.is_available():
        raise ManifestError("CUDA reference was requested but torch.cuda.is_available() is false")

    osnet = load_osnet_module(source_path)
    builder = getattr(osnet, model_info["architecture"], None)
    if builder is None:
        raise ManifestError(f"upstream source does not define {model_info['architecture']}")
    model = builder(num_classes=model_info["classifier_num_classes"], pretrained=False)

    checkpoint = torch.load(str(weights), map_location="cpu")
    state_dict = extract_state_dict(checkpoint, torch)
    model.load_state_dict(state_dict, strict=True)
    model.to(reference_device).eval()

    input_shape = conversion["input"]["shape"]
    pixel_values = torch.arange(1 * 3 * 256 * 128, dtype=torch.int64)
    pixel_values = ((pixel_values * 73 + 19) % 256).to(torch.float32).reshape(input_shape)
    channel_mean = torch.tensor(manifest["preprocess"]["mean"], dtype=torch.float32).reshape(1, 3, 1, 1)
    channel_std = torch.tensor(manifest["preprocess"]["std"], dtype=torch.float32).reshape(1, 3, 1, 1)
    dummy_cpu = (pixel_values * manifest["preprocess"]["scale"] - channel_mean) / channel_std
    dummy = dummy_cpu.to(reference_device)
    with torch.no_grad():
        reference = model(dummy)
    if list(reference.shape) != conversion["output"]["shape"]:
        raise ManifestError(f"unexpected PyTorch output shape: {list(reference.shape)}")
    if not torch.isfinite(reference).all():
        raise ManifestError("PyTorch output contains non-finite values")

    output.parent.mkdir(parents=True, exist_ok=True)
    file_descriptor, temporary_name = tempfile.mkstemp(prefix=f".{output.name}.", suffix=".onnx", dir=output.parent)
    os.close(file_descriptor)
    temporary = Path(temporary_name)
    temporary.unlink()
    try:
        torch.onnx.export(
            model,
            dummy,
            str(temporary),
            export_params=True,
            opset_version=conversion["opset"],
            do_constant_folding=True,
            input_names=[conversion["input"]["name"]],
            output_names=[conversion["output"]["name"]],
            dynamic_axes=None,
        )
        validate_onnx(temporary, manifest, onnx)

        opencv_version = None
        opencv_parity = None
        if args.opencv_smoke_test:
            try:
                import cv2
                import numpy as np
            except ImportError as exc:
                raise ManifestError(f"OpenCV smoke test dependency is missing: {exc}") from exc
            net = cv2.dnn.readNetFromONNX(str(temporary))
            net.setInput(dummy_cpu.numpy())
            actual = net.forward(conversion["output"]["name"])
            if list(actual.shape) != conversion["output"]["shape"]:
                raise ManifestError(f"unexpected OpenCV-DNN output shape: {list(actual.shape)}")
            if not np.isfinite(actual).all():
                raise ManifestError("OpenCV-DNN output contains non-finite values")
            actual_flat = actual.astype(np.float64, copy=False).reshape(-1)
            reference_flat = reference.detach().cpu().numpy().astype(np.float64, copy=False).reshape(-1)
            actual_norm = float(np.linalg.norm(actual_flat))
            reference_norm = float(np.linalg.norm(reference_flat))
            denominator = actual_norm * reference_norm
            if denominator <= 0.0:
                raise ManifestError("cannot compare zero-norm OpenCV/PyTorch embeddings")
            cosine_similarity = float(np.dot(actual_flat, reference_flat) / denominator)
            maximum_absolute_error = float(np.max(np.abs(actual_flat - reference_flat)))
            maximum_normalized_absolute_error = float(
                np.max(np.abs(actual_flat / actual_norm - reference_flat / reference_norm))
            )
            thresholds = conversion["opencv_parity"]
            if cosine_similarity < thresholds["minimum_cosine_similarity"]:
                raise ManifestError(
                    f"OpenCV/PyTorch cosine mismatch: {cosine_similarity} < "
                    f"{thresholds['minimum_cosine_similarity']}"
                )
            if maximum_normalized_absolute_error > thresholds["maximum_normalized_absolute_error"]:
                raise ManifestError(
                    "OpenCV/PyTorch max normalized absolute error: "
                    f"{maximum_normalized_absolute_error} > "
                    f"{thresholds['maximum_normalized_absolute_error']}"
                )
            opencv_parity = {
                "cosine_similarity": cosine_similarity,
                "maximum_absolute_error": maximum_absolute_error,
                "maximum_normalized_absolute_error": maximum_normalized_absolute_error,
            }
            opencv_version = cv2.__version__

        onnx_sha = sha256_file(temporary)
        expected_artifact = conversion.get("expected_artifact")
        if expected_artifact is not None:
            if temporary.stat().st_size != expected_artifact["size_bytes"]:
                raise ManifestError(
                    f"ONNX size mismatch: expected {expected_artifact['size_bytes']}, "
                    f"got {temporary.stat().st_size}"
                )
            if onnx_sha != expected_artifact["sha256"]:
                raise ManifestError(
                    f"ONNX SHA-256 mismatch: expected {expected_artifact['sha256']}, got {onnx_sha}"
                )
        provenance = {
            "schema_version": 1,
            "model_id": model_info["id"],
            "manifest_path": str(manifest_path),
            "manifest_sha256": sha256_file(manifest_path),
            "weights_sha256": weights_info["sha256"],
            "upstream_commit": upstream["commit"],
            "upstream_head_verified": head,
            "model_source_sha256": source_sha,
            "onnx_sha256": onnx_sha,
            "onnx_size_bytes": temporary.stat().st_size,
            "opset": conversion["opset"],
            "input": conversion["input"],
            "output": conversion["output"],
            "python_version": platform.python_version(),
            "torch_version": torch.__version__,
            "torch_cuda_version": torch.version.cuda,
            "reference_device": reference_device,
            "onnx_version": onnx.__version__,
            "opencv_version": opencv_version,
            "opencv_parity": opencv_parity,
        }

        temporary_checksum = temporary.with_name(temporary.name + ".sha256")
        temporary_provenance = temporary.with_name(temporary.name + ".provenance.json")
        temporary_checksum.write_text(f"{onnx_sha}  {output.name}\n", encoding="utf-8")
        temporary_provenance.write_text(
            json.dumps(provenance, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        os.replace(temporary, output)
        os.replace(temporary_checksum, checksum_path)
        os.replace(temporary_provenance, provenance_path)
    finally:
        temporary.unlink(missing_ok=True)
        temporary.with_name(temporary.name + ".sha256").unlink(missing_ok=True)
        temporary.with_name(temporary.name + ".provenance.json").unlink(missing_ok=True)

    print(f"exported verified ONNX model: {output}")
    print(f"sha256: {onnx_sha}")
    print(f"provenance: {provenance_path}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ManifestError, OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
