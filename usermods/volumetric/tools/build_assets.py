#!/usr/bin/env python3
"""Build the phone page's Python bundle and kernels from usermods/volumetric/phone.

    python3 usermods/volumetric/tools/build_assets.py

phone/ holds the TreeLights code the phone runs (see phone/README.md). Build the kernels first with
phone/native/build_wasm.sh.

Writes, under usermods/volumetric/assets/:
  py_bundle.zip           the subset of the `treelights` package the phone runs (walk processing,
                          the solver, the effects' geometry, treelights.wled_volumetric), plus
                          treelights_native.py (the Pyodide shim over the wasm kernels) at its root.
                          Deterministic: sorted entries, fixed timestamps and permissions.
  treelights_native.wasm  the Rust kernels built for wasm32 (phone/native/build_wasm.sh), if built.
  manifest.json           sha256 and size of each file, the commit of phone/, the bundled modules.

The subset is found by following every import statement (also those inside functions) from
the roots below. Only the standard library, numpy, scipy and cv2 may be imported (Pyodide
provides them); anything else imported at module level is an error, inside a function a warning.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOTS = ["treelights.wled_volumetric", "treelights.walk.process", "treelights.effects"]
ALLOWED = {"numpy", "scipy", "cv2", "treelights_native"}
ZIP_TIME = (1980, 1, 1, 0, 0, 0)
HERE = Path(__file__).resolve().parent
ASSETS = HERE.parent / "assets"
PHONE = HERE.parent / "phone"


def module_file(pkg_root: Path, name: str) -> Path | None:
    p = pkg_root.joinpath(*name.split("."))
    if (p / "__init__.py").is_file():
        return p / "__init__.py"
    if p.with_suffix(".py").is_file():
        return p.with_suffix(".py")
    return None


def _resolve(name: str, is_pkg: bool, node: ast.ImportFrom) -> str:
    if not node.level:
        return node.module or ""
    base = name.split(".") if is_pkg else name.split(".")[:-1]
    if node.level > 1:
        base = base[: len(base) - (node.level - 1)]
    return ".".join(base + ([node.module] if node.module else []))


def trace(pkg_root: Path, roots: list[str]) -> tuple[set[str], list[str], list[str]]:
    """treelights modules reachable from roots; errors; warnings."""
    seen: set[str] = set()
    errors: list[str] = []
    warnings: list[str] = []
    stdlib = set(sys.stdlib_module_names)
    todo = list(roots)
    while todo:
        name = todo.pop()
        if name in seen:
            continue
        f = module_file(pkg_root, name)
        if f is None:
            continue  # e.g. `from .x import y` where y is a name, not a module
        seen.add(name)
        # parent packages are imported first
        parts = name.split(".")
        todo += [".".join(parts[:k]) for k in range(1, len(parts))]
        is_pkg = f.name == "__init__.py"
        tree = ast.parse(f.read_text("utf-8"), str(f))
        for node, lazy in _imports(tree):
            targets: list[str] = []
            if isinstance(node, ast.Import):
                targets = [a.name for a in node.names]
            else:
                mod = _resolve(name, is_pkg, node)
                targets = [mod] + [f"{mod}.{a.name}" for a in node.names if a.name != "*"]
            for t in targets:
                top = t.split(".")[0]
                if top == "treelights":
                    todo.append(t)
                elif top == "__future__" or top in stdlib or top in ALLOWED:
                    continue
                elif lazy:
                    warnings.append(f"{name} imports {t} (inside a function or try: not used on the phone)")
                else:
                    errors.append(f"{name} imports {t}")
    return seen, errors, warnings


def _imports(tree: ast.Module):
    """(import node, lazy): lazy = inside a function or a try block (optional imports)."""
    out = []

    def visit(node: ast.AST, lazy: bool) -> None:
        for ch in ast.iter_child_nodes(node):
            if isinstance(ch, (ast.Import, ast.ImportFrom)):
                out.append((ch, lazy))
            visit(ch, lazy or isinstance(ch, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda, ast.Try)))

    visit(tree, False)
    return out


def write_zip(path: Path, files: dict[str, bytes]) -> None:
    tmp = path.with_suffix(".tmp")
    with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for arc in sorted(files):
            zi = zipfile.ZipInfo(arc, ZIP_TIME)
            zi.compress_type = zipfile.ZIP_DEFLATED
            zi.external_attr = 0o644 << 16
            zi.create_system = 3
            z.writestr(zi, files[arc], compresslevel=9)
    tmp.replace(path)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git(repo: Path, *args: str) -> str:
    try:
        return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True, text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return ""


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--src", type=Path, default=PHONE, help="folder with treelights/ and native/ (default: phone/)")
    ap.add_argument("--out", type=Path, default=ASSETS)
    a = ap.parse_args(argv)
    server = a.src.resolve()
    if not (server / "treelights" / "__init__.py").is_file():
        ap.error(f"{server}/treelights not found")
    mods, errors, warnings = trace(server, ROOTS)
    for w in sorted(set(warnings)):
        print("warning:", w)
    if errors:
        for e in sorted(set(errors)):
            print("error:", e)
        return 1
    files: dict[str, bytes] = {}
    for m in mods:
        f = module_file(server, m)
        files[f.relative_to(server).as_posix()] = f.read_bytes()
    shim = server / "treelights" / "pyodide" / "treelights_native.py"
    if shim.is_file():
        files["treelights_native.py"] = shim.read_bytes()
    else:
        print(f"warning: {shim} not found: the bundle has no kernels shim (Python fallbacks only)")
    a.out.mkdir(parents=True, exist_ok=True)
    zpath = a.out / "py_bundle.zip"
    write_zip(zpath, files)
    manifest = {"source": "usermods/volumetric/phone",
                "source_commit": git(server, "log", "-1", "--format=%H", "--", "."),
                "source_dirty": bool(git(server, "status", "--porcelain", "--", "treelights", "native")),
                "modules": sorted(files), "files": {}}
    wasm_src = server / "native" / "wasm" / "treelights_native.wasm"
    wasm = a.out / "treelights_native.wasm"
    if wasm_src.is_file():
        shutil.copyfile(wasm_src, wasm)
    else:
        print(f"warning: {wasm_src} not found (build it with phone/native/build_wasm.sh); "
              + ("keeping the existing copy" if wasm.is_file() else "no kernels"))
    for p in (zpath, wasm):
        if p.is_file():
            manifest["files"][p.name] = {"sha256": sha256(p), "size": p.stat().st_size}
    (a.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"{zpath.name}: {len(files)} files, {zpath.stat().st_size} bytes")
    if wasm.is_file():
        print(f"{wasm.name}: {wasm.stat().st_size} bytes")
    return 0


if __name__ == "__main__":
    sys.exit(main())
