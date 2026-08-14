#!/usr/bin/env python3
"""Shared fail-fast validation for pinned ReID model artifacts."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Dict


SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[1]
DEFAULT_MANIFEST = SCRIPT_DIR / "osnet_x0_25_msmt17.manifest.json"


class ManifestError(RuntimeError):
    pass


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def resolve_repo_path(value: str) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else REPO_ROOT / path


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ManifestError(message)


def load_manifest(path: Path) -> Dict[str, Any]:
    path = path.expanduser().resolve()
    try:
        manifest = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ManifestError(f"cannot read manifest {path}: {exc}") from exc

    try:
        weights = manifest["weights"]
        upstream = manifest["upstream_code"]
        conversion = manifest["conversion"]
        model = manifest["model"]
    except (KeyError, TypeError) as exc:
        raise ManifestError(f"manifest is missing required section: {exc}") from exc

    _require(manifest.get("schema_version") == 1, "unsupported manifest schema")
    _require(model.get("architecture") == "osnet_x0_25", "unexpected architecture")
    _require(model.get("classifier_num_classes") == 4101, "unexpected class count")
    _require(model.get("feature_dimension") == 512, "unexpected feature dimension")
    _require(len(weights.get("sha256", "")) == 64, "invalid weight SHA-256")
    _require(weights.get("size_bytes", 0) > 0, "invalid weight size")
    _require(weights.get("url", "").startswith("https://huggingface.co/"), "untrusted weight URL")
    _require(len(upstream.get("commit", "")) == 40, "invalid upstream commit")
    _require(len(upstream.get("model_source_sha256", "")) == 64, "invalid source SHA-256")
    _require(conversion.get("opset") == 12, "unexpected ONNX opset")
    _require(conversion.get("static_shapes") is True, "dynamic shapes are forbidden")
    _require(conversion["input"].get("shape") == [1, 3, 256, 128], "unexpected input shape")
    _require(conversion["output"].get("shape") == [1, 512], "unexpected output shape")
    expected_artifact = conversion.get("expected_artifact", {})
    _require(len(expected_artifact.get("sha256", "")) == 64, "invalid expected ONNX SHA-256")
    _require(expected_artifact.get("size_bytes", 0) > 0, "invalid expected ONNX size")
    return manifest


def verify_file(path: Path, expected_size: int, expected_sha256: str, label: str) -> str:
    if not path.is_file():
        raise ManifestError(f"{label} does not exist: {path}")
    actual_size = path.stat().st_size
    if actual_size != expected_size:
        raise ManifestError(
            f"{label} size mismatch for {path}: expected {expected_size}, got {actual_size}"
        )
    actual_sha256 = sha256_file(path)
    if actual_sha256 != expected_sha256:
        raise ManifestError(
            f"{label} SHA-256 mismatch for {path}: expected {expected_sha256}, got {actual_sha256}"
        )
    return actual_sha256
