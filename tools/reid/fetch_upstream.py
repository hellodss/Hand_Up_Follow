#!/usr/bin/env python3
"""Fetch and verify the exact deep-person-reid source revision used for export."""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Optional

from manifest_utils import (
    DEFAULT_MANIFEST,
    ManifestError,
    load_manifest,
    resolve_repo_path,
    sha256_file,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--destination", type=Path, help="override the manifest checkout path")
    return parser.parse_args()


def run_git(*args: str, cwd: Optional[Path] = None) -> str:
    completed = subprocess.run(
        ["git", *args],
        cwd=cwd,
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    return completed.stdout.strip()


def verify_checkout(path: Path, upstream: dict) -> None:
    source = path / upstream["model_source_path"]
    if not source.is_file():
        raise ManifestError(f"missing pinned model source: {source}")
    actual_source_sha = sha256_file(source)
    if actual_source_sha != upstream["model_source_sha256"]:
        raise ManifestError(
            f"model source SHA-256 mismatch: expected {upstream['model_source_sha256']}, got {actual_source_sha}"
        )
    if (path / ".git").exists():
        head = run_git("rev-parse", "HEAD", cwd=path)
        if head != upstream["commit"]:
            raise ManifestError(f"upstream HEAD mismatch: expected {upstream['commit']}, got {head}")


def main() -> int:
    args = parse_args()
    manifest = load_manifest(args.manifest)
    upstream = manifest["upstream_code"]
    destination = (
        args.destination.expanduser().resolve()
        if args.destination
        else resolve_repo_path(upstream["default_checkout_path"])
    )

    if destination.exists():
        verify_checkout(destination, upstream)
        print(f"verified upstream checkout: {destination}")
        print(f"commit: {upstream['commit']}")
        return 0

    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = Path(tempfile.mkdtemp(prefix=".deep-person-reid.", dir=destination.parent))
    try:
        run_git("init", "--quiet", str(temporary))
        run_git("remote", "add", "origin", upstream["repository"], cwd=temporary)
        run_git("fetch", "--quiet", "--depth=1", "origin", upstream["commit"], cwd=temporary)
        run_git("checkout", "--quiet", "--detach", "FETCH_HEAD", cwd=temporary)
        verify_checkout(temporary, upstream)
        temporary.rename(destination)
    finally:
        if temporary.exists():
            shutil.rmtree(temporary)

    print(f"installed verified upstream checkout: {destination}")
    print(f"commit: {upstream['commit']}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ManifestError, OSError, subprocess.CalledProcessError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
