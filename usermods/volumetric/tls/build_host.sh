#!/usr/bin/env bash
# Build the HTTPS terminator for a PC (tests): tls/build_host.sh OUT_BINARY
# The same sources as the firmware (vol_tls.cpp and the BearSSL subset in bearssl/); BearSSL's
# x86-specific code is switched off, as it is absent on the ESP32.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="${1:-$here/vol_tls_host}"
obj="$(mktemp -d)"
trap 'rm -rf "$obj"' EXIT
for f in "$here"/bearssl/*.c; do
  cc -O2 -DBR_AES_X86NI=0 -DBR_SSE2=0 -DBR_POWER8=0 -DBR_RDRAND=0 -I"$here/bearssl" -c "$f" -o "$obj/$(basename "$f" .c).o"
done
c++ -O2 -std=c++17 -I"$here" "$here/host_main.cpp" "$here/vol_tls.cpp" "$obj"/*.o -o "$out"
echo "$out"
