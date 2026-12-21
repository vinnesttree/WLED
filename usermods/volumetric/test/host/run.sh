#!/bin/sh
# Host tests of the volumetric usermod core. usage: sh run.sh   (PYTHON=... to override the TreeLights venv)
set -e
cd "$(dirname "$0")"
PY=${PYTHON:-/home/user/.venv-tl/bin/python}
OUT=${OUT:-build}
mkdir -p "$OUT"
"$PY" gen_ref.py "$OUT/ref"
CXX=${CXX:-g++}
FLAGS="-std=c++17 -O2 -Wall -Wextra -Werror -Istandin"
FX=""
if [ -f ../../fx/vol_fx.h ]; then FX="-DVOL_WITH_FX ../../fx/*.cpp"; fi
$CXX $FLAGS -o "$OUT/test_vol" test_main.cpp $FX -lm
"$OUT/test_vol" "$OUT/ref"
