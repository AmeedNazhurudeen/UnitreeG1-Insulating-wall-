#!/usr/bin/env python3
"""Prove recordings were not modified: write a checksum manifest, later verify against it.

    checksums.py make   <folder> <manifest>     record sha256 of every file under <folder>
    checksums.py verify <folder> <manifest>     exit 0 only if every file still matches

Paths in the manifest are relative to <folder>. Pure Python, any interpreter works.
"""
from __future__ import annotations

import argparse
import hashlib
from pathlib import Path

_CHUNK = 1 << 20


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while chunk := handle.read(_CHUNK):
            digest.update(chunk)
    return digest.hexdigest()


def make(folder: Path, manifest: Path) -> int:
    files = sorted(p for p in folder.rglob("*") if p.is_file())
    manifest.write_text("".join(f"{sha256(p)}  {p.relative_to(folder)}\n" for p in files))
    print(f"{len(files)} files hashed -> {manifest}")
    return 0


def verify(folder: Path, manifest: Path) -> int:
    bad = []
    lines = manifest.read_text().splitlines()
    for line in lines:
        expected, name = line.split("  ", 1)
        path = folder / name
        if not path.is_file() or sha256(path) != expected:
            bad.append(name)
    print(f"{len(lines) - len(bad)}/{len(lines)} files match")
    for name in bad[:10]:
        print(f"  CHANGED OR MISSING: {name}")
    return 1 if bad else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("action", choices=["make", "verify"])
    parser.add_argument("folder", type=Path)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args()
    return (make if args.action == "make" else verify)(args.folder, args.manifest)


if __name__ == "__main__":
    raise SystemExit(main())
