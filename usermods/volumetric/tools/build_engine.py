#!/usr/bin/env python3
"""Build the phone's scan engine: phone/native compiled to WebAssembly (phone/native/build_wasm.sh),
gzipped reproducibly into assets/WLED_volumetric_engine.wasm.gz.

That file is what the phone page installs on the device (once) and then loads from it; the
firmware's page checks it by its SHA-256 (tools/embed_assets.py), so rebuild the firmware after
rebuilding the engine. Needs Rust with the wasm32-unknown-unknown target.

  python3 tools/build_engine.py [--no-build]   (--no-build: gzip the existing phone/native/wasm/engine.wasm)
"""

from __future__ import annotations

import argparse
import gzip
import hashlib
import io
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
UM = HERE.parent
NATIVE = UM / "phone" / "native"
OUT = UM / "assets" / "WLED_volumetric_engine.wasm.gz"


def gzip_bytes(data: bytes) -> bytes:
    buf = io.BytesIO()
    with gzip.GzipFile(fileobj=buf, mode="wb", compresslevel=9, mtime=0, filename="") as f:
        f.write(data)
    return buf.getvalue()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-build", action="store_true")
    a = ap.parse_args()
    if not a.no_build:
        subprocess.run(["bash", str(NATIVE / "build_wasm.sh")], check=True)
    raw = (NATIVE / "wasm" / "engine.wasm").read_bytes()
    if raw[:4] != b"\0asm":
        sys.exit("engine.wasm is not a WebAssembly module")
    gz = gzip_bytes(raw)
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_bytes(gz)
    print(f"{OUT.relative_to(UM)}: {len(raw)} bytes, {len(gz)} gzipped, sha256 {hashlib.sha256(raw).hexdigest()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
