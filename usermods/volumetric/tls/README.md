# tls/ — HTTPS for the scan page

`vol_tls.cpp`/`vol_tls.h`: a TLS terminator in front of WLED's web server, and a maker of the
device's key and self-signed certificate (see `docs/volumetric/README.md`, HTTPS). Portable: BSD sockets (lwIP on
the ESP32, POSIX on a PC) and BearSSL.

`bearssl/`: a subset of [BearSSL](https://bearssl.org) 0.6 by Thomas Pornin (MIT, `bearssl/LICENSE.txt`),
copied unchanged from the copy in Arduino's `ArduinoBearSSL` library 1.8.0 (which adds
`br_sslio_read_available`/`br_sslio_peek` and `BR_LOMUL` on Arduino). Only the files a TLS 1.2
ECDHE-ECDSA / AES-128-GCM / P-256 server needs (with the key and certificate maker), plus the
32-bit AES and GHASH variants the ESP32 uses. The headers are BearSSL's own.

`host_main.cpp`, `build_host.sh`: the terminator built for a PC, for `tools/test_live_browser.cjs`:

    tls/build_host.sh /tmp/vol_tls_host
    /tmp/vol_tls_host 8443 8080 [DNS_NAME [CERT_OUT.der]]   # TLS on 8443 -> http://127.0.0.1:8080
