#!/usr/bin/env python3
"""Download the pinned OSNet checkpoint and verify it before installation."""

from __future__ import annotations

import argparse
import os
import ssl
import sys
import tempfile
import urllib.request
from pathlib import Path

from manifest_utils import (
    DEFAULT_MANIFEST,
    ManifestError,
    load_manifest,
    resolve_repo_path,
    verify_file,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--output", type=Path, help="override the manifest output path")
    parser.add_argument(
        "--verify-only",
        action="store_true",
        help="verify an existing checkpoint without network access",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="atomically replace an existing invalid checkpoint after a valid download",
    )
    return parser.parse_args()


def download(url: str, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    request = urllib.request.Request(url, headers={"User-Agent": "go2-follow-ros-model-fetch/1"})
    context = ssl.create_default_context()
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="wb", prefix=f".{destination.name}.", suffix=".part", dir=destination.parent, delete=False
        ) as temporary:
            temporary_path = Path(temporary.name)
            with urllib.request.urlopen(request, context=context, timeout=60) as response:
                while True:
                    block = response.read(1024 * 1024)
                    if not block:
                        break
                    temporary.write(block)
            temporary.flush()
            os.fsync(temporary.fileno())
        os.replace(temporary_path, destination)
        temporary_path = None
    finally:
        if temporary_path is not None:
            temporary_path.unlink(missing_ok=True)


def main() -> int:
    args = parse_args()
    manifest = load_manifest(args.manifest)
    weights = manifest["weights"]
    output = args.output.expanduser().resolve() if args.output else resolve_repo_path(weights["default_local_path"])

    if output.exists():
        try:
            digest = verify_file(output, weights["size_bytes"], weights["sha256"], "checkpoint")
            print(f"verified checkpoint: {output}")
            print(f"sha256: {digest}")
            return 0
        except ManifestError:
            if args.verify_only or not args.force:
                raise

    if args.verify_only:
        raise ManifestError(f"checkpoint does not exist: {output}")

    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        prefix=f".{output.name}.", suffix=".download", dir=output.parent, delete=False
    ) as marker:
        candidate = Path(marker.name)
    candidate.unlink()
    try:
        print(f"downloading pinned checkpoint to temporary file: {candidate}")
        download(weights["url"], candidate)
        digest = verify_file(candidate, weights["size_bytes"], weights["sha256"], "download")
        os.replace(candidate, output)
    finally:
        candidate.unlink(missing_ok=True)

    print(f"installed verified checkpoint: {output}")
    print(f"sha256: {digest}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ManifestError, OSError, urllib.error.URLError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
