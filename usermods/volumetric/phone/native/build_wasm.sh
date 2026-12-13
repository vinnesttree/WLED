#!/usr/bin/env bash
# Build the scan engine for the phone page: WebAssembly (wasm32-unknown-unknown, SIMD128,
# optimised for size; the per-pixel loops use SIMD explicitly, so they stay fast),
# see WASM.md.
#   ./build_wasm.sh  ->  wasm/engine.wasm
# Needs the target once: rustup target add wasm32-unknown-unknown.
set -euo pipefail
cd "$(dirname "$0")"
RUSTFLAGS="-C target-feature=+simd128" CARGO_PROFILE_RELEASE_STRIP=symbols CARGO_PROFILE_RELEASE_PANIC=abort \
    CARGO_PROFILE_RELEASE_OPT_LEVEL=s \
    cargo build --release --target wasm32-unknown-unknown --no-default-features --features wasm
mkdir -p wasm
out=wasm/engine.wasm
cp target/wasm32-unknown-unknown/release/treelights_native.wasm "$out"
echo "$out: $(wc -c <"$out") bytes, $(gzip -9c "$out" | wc -c) gzipped"
