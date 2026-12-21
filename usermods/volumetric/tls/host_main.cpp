// The HTTPS terminator on a PC, for tests (tools/test_live_browser.cjs, tls/test_host.sh):
//   vol_tls_host LISTEN_PORT BACKEND_PORT [DNS_NAME [CERT_OUT.der]]
// Makes an identity, writes its certificate if asked, prints "listening" and serves until killed.
#include <stdio.h>
#include <stdlib.h>
#include <sys/random.h>

#include <thread>

#include "vol_tls.h"

static void rnd(void* b, size_t n) {
  if (getrandom(b, n, 0) != (ssize_t)n) abort();
}

int main(int argc, char** argv) {
  if (argc < 3) {
    fprintf(stderr, "usage: %s LISTEN_PORT BACKEND_PORT [DNS_NAME [CERT_OUT.der]]\n", argv[0]);
    return 2;
  }
  static voltls::Identity id;
  const uint8_t ip[4] = {127, 0, 0, 1};
  const char* dns = argc > 3 ? argv[3] : "localhost";   // the certificate's names: this host name and 127.0.0.1
  if (!voltls::makeIdentity(id, rnd, "WLED test", dns, ip) || !voltls::checkIdentity(id)) {
    fprintf(stderr, "identity failed\n");
    return 1;
  }
  if (argc > 4) {
    FILE* f = fopen(argv[4], "wb");
    if (f) {
      fwrite(id.cert, 1, id.certLen, f);
      fclose(f);
    }
  }
  voltls::Terminator t;
  const uint8_t lo[4] = {127, 0, 0, 1};
  if (!t.open(id, rnd, (uint16_t)atoi(argv[1]), lo, (uint16_t)atoi(argv[2]))) {
    fprintf(stderr, "can't listen on %s\n", argv[1]);
    return 1;
  }
  printf("listening\n");
  fflush(stdout);
  volatile bool stop = false;
  std::thread watch([&] {   // report failed handshakes (stderr)
    uint32_t seen = 0, acc = 0;
    const bool verbose = getenv("VOL_TLS_VERBOSE") != nullptr;
    for (;;) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      const voltls::Stats& s = t.stats();
      if (s.failed != seen) {
        seen = s.failed;
        fprintf(stderr, "vol_tls: connection failed, BearSSL error %d\n", s.lastError);
      }
      if (verbose && s.accepted != acc) {
        acc = s.accepted;
        fprintf(stderr, "vol_tls: accepted %u, handshakes %u, failed %u, active %u\n", s.accepted, s.handshakes, s.failed, s.active);
      }
    }
  });
  watch.detach();
  t.serve(stop);
  return 0;
}
