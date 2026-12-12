#!/usr/bin/env python3
"""Fetch and verify OmniMorph Runtime binary policy checkpoints from MANIFEST.yaml."""

import argparse
import hashlib
import os
import shutil
import sys
import urllib.request
from pathlib import Path

try:
    import yaml
except ImportError:
    print("ERROR: PyYAML is required (pip install pyyaml or apt install python3-yaml)", file=sys.stderr)
    sys.exit(1)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    default_manifest = repo_root / "src/omnimorph_rl_controller/rl_master/policies/MANIFEST.yaml"

    parser = argparse.ArgumentParser(description="Fetch and verify OmniMorph policy ONNX assets.")
    parser.add_argument("--manifest", type=Path, default=default_manifest, help="Path to MANIFEST.yaml")
    parser.add_argument(
        "--mirror",
        default=os.environ.get("OMNIMORPH_ASSETS_MIRROR", ""),
        help="Base URL (http/https) or local directory containing the policy files",
    )
    parser.add_argument("--only", nargs="*", default=None, help="Optional subset of filenames to fetch")
    parser.add_argument("--verify-only", action="store_true", help="Only verify already-present files")
    parser.add_argument("--list", action="store_true", help="List all assets declared in the manifest")
    args = parser.parse_args()

    data = yaml.safe_load(args.manifest.read_text(encoding="utf-8"))
    policies = data.get("policies", [])
    target_dir = args.manifest.parent
    mirror = args.mirror or data.get("base_url", "")

    if args.list:
        for item in policies:
            mb = item["size_bytes"] / (1024 * 1024)
            present = "OK" if (target_dir / item["file"]).exists() else "MISSING"
            print(f"[{present:7s}] {mb:6.2f} MB  {item['file']}  sha256={item['sha256'][:12]}...")
        return 0

    selected = policies
    if args.only:
        wanted = set(args.only)
        selected = [p for p in policies if p["file"] in wanted]
        missing_names = wanted - {p["file"] for p in selected}
        if missing_names:
            print(f"ERROR: unknown policy names: {sorted(missing_names)}", file=sys.stderr)
            return 2

    failures = 0
    for item in selected:
        fname = item["file"]
        expected_sha = item["sha256"]
        dest = target_dir / fname

        if dest.exists():
            actual_sha = sha256_file(dest)
            if actual_sha == expected_sha:
                print(f"[VERIFIED] {fname}")
                continue
            print(f"[MISMATCH] {fname}: expected {expected_sha[:12]}, got {actual_sha[:12]}")
            if args.verify_only:
                failures += 1
                continue

        if args.verify_only:
            print(f"[MISSING ] {fname}")
            failures += 1
            continue

        if not mirror:
            print(
                f"ERROR: {fname} is missing and no --mirror or OMNIMORPH_ASSETS_MIRROR was provided.",
                file=sys.stderr,
            )
            failures += 1
            continue

        if mirror.startswith(("http://", "https://")):
            url = mirror.rstrip("/") + "/" + fname
            print(f"[DOWNLOAD] {url} -> {dest}")
            try:
                urllib.request.urlretrieve(url, dest)
            except Exception as exc:
                print(f"ERROR downloading {url}: {exc}", file=sys.stderr)
                failures += 1
                continue
        else:
            src = Path(mirror) / fname
            if not src.exists():
                print(f"ERROR: local mirror missing {src}", file=sys.stderr)
                failures += 1
                continue
            print(f"[COPY    ] {src} -> {dest}")
            shutil.copy2(src, dest)

        actual_sha = sha256_file(dest)
        if actual_sha != expected_sha:
            print(f"ERROR: checksum mismatch after fetching {fname}!", file=sys.stderr)
            dest.unlink(missing_ok=True)
            failures += 1
        else:
            print(f"[OK      ] {fname}")

    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
