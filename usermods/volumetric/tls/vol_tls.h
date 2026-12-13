// HTTPS for the volumetric usermod's scan page: a TLS terminator in front of WLED's own HTTP server.
//
// Browsers give a page the live camera and the motion sensors only in a secure context (HTTPS),
// and WLED serves plain HTTP. The usermod starts this on demand: it accepts TLS on port 443 and
// passes each connection's plaintext to WLED's web server on the loopback interface, so every
// WLED route works over HTTPS without changes. The certificate is self-signed, made on the
// device (an ECDSA P-256 key); browsers warn about it once.
//
// Portable: BSD sockets (lwIP on the ESP32, POSIX on a PC for the tests) and BearSSL
// (bearssl/, MIT, Thomas Pornin; the copy from Arduino's ArduinoBearSSL 1.8.0).
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace voltls {

// Fills buf with len random bytes (the platform's RNG).
typedef void (*RandomFn)(void* buf, size_t len);

struct Identity {
  uint8_t key[32];         // the private scalar (P-256)
  uint8_t cert[640];       // the certificate (DER)
  size_t certLen = 0;
};

// A new key and a self-signed certificate for it: CN = `name`, subjectAltName = `dns` (a host
// name, may be null) and the IPv4 address `ip` (network order bytes, null: none). Valid from 2024
// to 2049. false if something failed (it shouldn't).
bool makeIdentity(Identity& id, RandomFn rnd, const char* name, const char* dns, const uint8_t ip[4]);

// The public key of id's certificate key matches its private key (a stored identity is sound).
bool checkIdentity(const Identity& id);

struct Stats {
  uint32_t accepted = 0, handshakes = 0, failed = 0, active = 0;
  int lastError = 0;   // BearSSL's error code of the last failed connection (BR_ERR_*)
};

// The terminator. `serve` runs until `stop` is set (it checks every ~200 ms); run it in a task
// or a thread. At most MAX_CONN connections are served at once; further ones wait in the
// listen backlog. Each connection needs ~22 KB of heap (a 16.7 KB TLS record buffer and the
// BearSSL context), allocated while it is open.
constexpr int MAX_CONN = 2;

class Terminator {
 public:
  // Listen on `port`; pass connections to `backendPort` at `backendIp` (network order, e.g.
  // 127.0.0.1). false if the socket can't be opened.
  bool open(const Identity& id, RandomFn rnd, uint16_t port, const uint8_t backendIp[4], uint16_t backendPort);
  void serve(volatile bool& stop);
  void close();
  const Stats& stats() const { return st; }
  ~Terminator() { close(); }

 private:
  int lfd = -1;
  const Identity* idp = nullptr;
  RandomFn rnd = nullptr;
  uint8_t bip[4] = {127, 0, 0, 1};
  uint16_t bport = 80;
  void* cache = nullptr;   // TLS session cache (resumption: no EC operations for a new connection)
  void* conns[MAX_CONN] = {nullptr};
  Stats st;
};

}  // namespace voltls
