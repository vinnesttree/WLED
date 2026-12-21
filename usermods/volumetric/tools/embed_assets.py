#!/usr/bin/env python3
"""Generate usermods/volumetric/vol_assets.h: the phone page (web/index.html) and the 3D Peek page
(web/peek.html), gzipped, as C arrays.

Runs as the usermod's PlatformIO library extra script (library.json: "build": {"extraScript":
"tools/embed_assets.py"}) and standalone (`python3 usermods/volumetric/tools/embed_assets.py`).

The scan engine (assets/WLED_volumetric_engine.wasm.gz, ~230 KB) is not embedded: the flash has
no room for it next to WLED. It is installed once from the page onto the device's LittleFS, and
the page loads it from there (/vol/engine.wasm). Its SHA-256 is baked into the page here, so the
page can tell a missing or mismatched engine and ask for the right one. So are the addresses the
page can download it from (jsDelivr, then GitHub), pinned to the last commit of the asset: the
asset must be committed and pushed before the firmware is built, or the page offers only the file.

  vol_assets.h:  static const uint8_t VOL_PAGE_GZ[] PROGMEM = {...};  static const size_t VOL_PAGE_GZ_LEN = ...;
                 static const uint8_t VOL_PEEK_GZ[] PROGMEM = {...};  static const size_t VOL_PEEK_GZ_LEN = ...;
"""

from __future__ import annotations

import gzip
import hashlib
import io
import os
import re
import subprocess
import sys
from pathlib import Path

ENGINE = "assets/WLED_volumetric_engine.wasm.gz"
REPO = "vinnesttree/WLED-Volumetric"


_LIB_PATH: str | None = None  # set by PlatformIO (the library's folder)


def _usermod_dir() -> Path:
    if _LIB_PATH:
        return Path(_LIB_PATH).resolve()
    try:
        return Path(__file__).resolve().parent.parent
    except NameError:  # PlatformIO runs library scripts with the library folder as working directory
        return Path(os.getcwd()).resolve()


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


def engine_sha(umdir: Path) -> tuple[str, list[str]]:
    """SHA-256 of the engine (the WebAssembly module itself, not its gzip); warnings."""
    p = umdir / ENGINE
    try:
        raw = gzip.decompress(p.read_bytes())
    except (OSError, EOFError, gzip.BadGzipFile) as e:
        return "", [f"{p} missing or unreadable ({e}): the page won't check the engine's version "
                    "(build it with tools/build_engine.py)"]
    if raw[:4] != b"\0asm":
        return "", [f"{p} is not a WebAssembly module"]
    return hashlib.sha256(raw).hexdigest(), []


def engine_urls(umdir: Path) -> tuple[str, list[str]]:
    """Download addresses of the engine (space-separated), pinned to the last commit that touched it,
    if the working-tree file is that commit's; warnings."""
    git = lambda *a: subprocess.run(["git", *a], cwd=umdir, capture_output=True, text=True, check=True).stdout.strip()
    try:
        commit = git("log", "-1", "--format=%H", "--", ENGINE)
        same = commit and git("rev-parse", f"{commit}:./{ENGINE}") == git("hash-object", ENGINE)
        path = git("rev-parse", "--show-prefix") + ENGINE
    except (OSError, subprocess.CalledProcessError):
        commit = same = False
    if not same:
        return "", [f"{ENGINE} is not committed as it is: the page can't download the engine (commit and push it, "
                    "then build the firmware)"]
    return (f"https://cdn.jsdelivr.net/gh/{REPO}@{commit}/{path} "
            f"https://raw.githubusercontent.com/{REPO}/{commit}/{path}"), []


def render_page(umdir: Path, sha: str | None = None) -> tuple[str, dict]:
    """The page with its constants filled in; info (engine SHA-256, warnings)."""
    html = (umdir / "web" / "index.html").read_text("utf-8")
    info: dict = {"warnings": []}
    if sha is None:
        sha, w = engine_sha(umdir)
        info["warnings"] += w
    info["engine_sha"] = sha
    urls, w = engine_urls(umdir)
    info["warnings"] += w
    info["engine_urls"] = urls
    if "__ENGINE_SHA__" not in html:
        raise RuntimeError("placeholder __ENGINE_SHA__ missing from web/index.html")
    return html.replace("__ENGINE_SHA__", sha).replace("__ENGINE_URLS__", urls), info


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
    head = ("// Generated by tools/embed_assets.py from web/index.html and web/peek.html - do not edit.\n"
            f"// Scan engine SHA-256: {info['engine_sha'] or 'unknown'}\n"
            f"// Scan engine download: {info['engine_urls'].split(' ')[0] or 'none'}\n#pragma once\n#include <stdint.h>\n#include <stddef.h>\n"
            "#ifndef PROGMEM\n#define PROGMEM\n#endif\n\n")
    peek = gzip_bytes(minify((umdir / "web" / "peek.html").read_text("utf-8")).encode("utf-8"))
    text = head + c_array("VOL_PAGE_GZ", gz) + c_array("VOL_PEEK_GZ", peek)
    out = umdir / "vol_assets.h"
    if not out.exists() or out.read_text("utf-8") != text:  # don't touch it (no rebuild) when unchanged
        out.write_text(text, "utf-8")
    info.update(html_bytes=len(page), gz_bytes=len(gz), peek_gz_bytes=len(peek), header=str(out))
    if not quiet:
        for w in info["warnings"]:
            print(f"volumetric: warning: {w}")
        print(f"volumetric: page {len(page)} bytes, {len(gz)} gzipped, peek {len(peek)} gzipped -> {out.name}")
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
