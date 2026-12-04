#!/usr/bin/env python3
"""Generate usermods/volumetric/vol_assets.h: the phone page (web/index.html), gzipped, as a C array.

Runs as the usermod's PlatformIO library extra script (library.json: "build": {"extraScript":
"tools/embed_assets.py"}) and standalone (`python3 usermods/volumetric/tools/embed_assets.py`).

The Python bundle and the kernels are not embedded (flash budget): the page loads them from the
device (/vol/py.zip, /vol/kernels.wasm, optional local copies) or else from jsDelivr, pinned to the
last WLED commit that touched usermods/volumetric/assets, and checks their SHA-256 from
assets/manifest.json. Both the URL and the hashes are baked into the page here.

  vol_assets.h:  static const uint8_t VOL_PAGE_GZ[] PROGMEM = {...};  static const size_t VOL_PAGE_GZ_LEN = ...;
"""

from __future__ import annotations

import gzip
import io
import json
import os
import re
import subprocess
import sys
from pathlib import Path

REPO_SLUG = "vinnesttree/WLED"
ASSET_DIR = "usermods/volumetric/assets"
CDN = "https://cdn.jsdelivr.net/gh/{slug}@{commit}/{dir}/"


_LIB_PATH: str | None = None  # set by PlatformIO (the library's folder)


def _usermod_dir() -> Path:
    if _LIB_PATH:
        return Path(_LIB_PATH).resolve()
    try:
        return Path(__file__).resolve().parent.parent
    except NameError:  # PlatformIO runs library scripts with the library folder as working directory
        return Path(os.getcwd()).resolve()


def _git(cwd: Path, *args: str) -> str | None:
    try:
        r = subprocess.run(["git", *args], cwd=str(cwd), capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return None
    return r.stdout.strip() if r.returncode == 0 else None


def asset_commit(umdir: Path) -> tuple[str, list[str]]:
    """The last commit touching the assets folder; warnings (git missing, uncommitted assets)."""
    warns = []
    top = _git(umdir, "rev-parse", "--show-toplevel")
    if not top:
        return "main", ["git not available: the page loads the Python bundle from the 'main' branch"]
    rel = os.path.relpath(umdir / "assets", top).replace(os.sep, "/")
    commit = _git(Path(top), "log", "-1", "--format=%H", "--", rel)
    if not commit:
        return "main", [f"{rel} has no commit yet: the page loads the Python bundle from the 'main' branch "
                        "(commit and push the assets, then rebuild)"]
    dirty = _git(Path(top), "status", "--porcelain", "--", rel)
    if dirty:
        warns.append(f"{rel} has uncommitted changes: the page points at {commit[:10]}, whose assets differ "
                     "(their checksums won't match until the assets are committed, pushed and the firmware rebuilt)")
    return commit, warns


def minify(html: str) -> str:
    """Light, safe minification: CSS comments and whitespace, JS indentation and full-line
    comments, whitespace between tags. Python (text/x-python) is kept verbatim."""
    out = []
    pos = 0
    for m in re.finditer(r"(<style[^>]*>)(.*?)(</style>)|(<script[^>]*>)(.*?)(</script>)", html, re.S):
        out.append(re.sub(r">\s+<", "><", html[pos:m.start()]).strip())
        if m.group(1):
            css = re.sub(r"/\*.*?\*/", "", m.group(2), flags=re.S)
            css = re.sub(r"\s+", " ", css)
            css = re.sub(r"\s*([{};:,>])\s*", r"\1", css).replace(";}", "}")
            out.append(m.group(1) + css.strip() + m.group(3))
        else:
            body = m.group(5)
            if "x-python" not in m.group(4):
                lines = []
                for ln in body.split("\n"):
                    s = ln.strip()
                    if not s or s.startswith("//") or (s.startswith("/*") and s.endswith("*/")):
                        continue
                    lines.append(s)
                body = "\n".join(lines)
            out.append(m.group(4) + body + m.group(6))
        pos = m.end()
    out.append(re.sub(r">\s+<", "><", html[pos:]).strip())
    return "".join(out)


def render_page(umdir: Path, base_url: str | None = None, shas: dict | None = None) -> tuple[str, dict]:
    """The page with its constants filled in; info (commit, URL, warnings)."""
    html = (umdir / "web" / "index.html").read_text("utf-8")
    info: dict = {"warnings": []}
    if base_url is None:
        commit, w = asset_commit(umdir)
        info["warnings"] += w
        info["commit"] = commit
        base_url = CDN.format(slug=REPO_SLUG, commit=commit, dir=ASSET_DIR)
    if shas is None:
        shas = {}
        mf = umdir / "assets" / "manifest.json"
        try:
            files = json.loads(mf.read_text("utf-8")).get("files", {})
            shas = {k: v["sha256"] for k, v in files.items()}
        except (OSError, ValueError, KeyError):
            info["warnings"].append(f"{mf} missing or unreadable: run tools/build_assets.py")
    if "py_bundle.zip" not in shas:
        info["warnings"].append("no py_bundle.zip checksum: the page can't verify the Python bundle")
    if "treelights_native.wasm" not in shas:
        info["warnings"].append("no kernels (treelights_native.wasm): the page will use the Python fallbacks")
    info["base_url"] = base_url
    rep = {"__ASSET_BASE__": base_url, "__SHA_PYZIP__": shas.get("py_bundle.zip", ""),
           "__SHA_WASM__": shas.get("treelights_native.wasm", "")}
    for k, v in rep.items():
        if k not in html:
            raise RuntimeError(f"placeholder {k} missing from web/index.html")
        html = html.replace(k, v)
    return html, info


def gzip_bytes(data: bytes) -> bytes:
    buf = io.BytesIO()
    with gzip.GzipFile(fileobj=buf, mode="wb", compresslevel=9, mtime=0, filename="") as f:
        f.write(data)
    return buf.getvalue()


def c_array(name: str, data: bytes) -> str:
    rows = [", ".join(f"0x{b:02x}" for b in data[i:i + 20]) for i in range(0, len(data), 20)]
    return (f"static const uint8_t {name}[] PROGMEM = {{\n  " + ",\n  ".join(rows) + "\n};\n"
            f"static const size_t {name}_LEN = {len(data)};\n")


def build(umdir: Path | None = None, quiet: bool = False) -> dict:
    umdir = umdir or _usermod_dir()
    html, info = render_page(umdir)
    page = minify(html).encode("utf-8")
    gz = gzip_bytes(page)
    head = ("// Generated by tools/embed_assets.py from web/index.html - do not edit.\n"
            f"// Assets: {info['base_url']}\n#pragma once\n#include <stdint.h>\n#include <stddef.h>\n"
            "#ifndef PROGMEM\n#define PROGMEM\n#endif\n\n")
    text = head + c_array("VOL_PAGE_GZ", gz)
    out = umdir / "vol_assets.h"
    if not out.exists() or out.read_text("utf-8") != text:  # don't touch it (no rebuild) when unchanged
        out.write_text(text, "utf-8")
    info.update(html_bytes=len(page), gz_bytes=len(gz), header=str(out))
    if not quiet:
        for w in info["warnings"]:
            print(f"volumetric: warning: {w}")
        print(f"volumetric: page {len(page)} bytes, {len(gz)} gzipped -> {out.name}")
    return info


try:
    Import("env")  # type: ignore[name-defined]  # noqa: F821
    _PIO = True
except NameError:
    _PIO = False
if _PIO:
    try:
        Import("pio_lib_builder")  # type: ignore[name-defined]  # noqa: F821
        _LIB_PATH = pio_lib_builder.path  # type: ignore[name-defined]  # noqa: F821
    except Exception:  # noqa: BLE001
        _LIB_PATH = None

if _PIO:
    try:
        build()
    except Exception as e:  # noqa: BLE001 - never break the firmware build over the page
        print(f"volumetric: warning: couldn't generate vol_assets.h ({e})")
        if not (_usermod_dir() / "vol_assets.h").exists():
            raise
elif __name__ == "__main__":
    i = build()
    sys.exit(0)
