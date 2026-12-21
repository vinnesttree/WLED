// HTTPS for the scan page: see vol_tls.h.
#include "vol_tls.h"

#include <string.h>

#include <new>
#include <vector>

#include "bearssl/bearssl.h"

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
  #include <lwip/sockets.h>
  #include <esp_timer.h>
  static uint32_t nowMs() { return (uint32_t)(esp_timer_get_time() / 1000); }
#else
  #include <arpa/inet.h>
  #include <errno.h>
  #include <fcntl.h>
  #include <netinet/in.h>
  #include <netinet/tcp.h>
  #include <sys/select.h>
  #include <sys/socket.h>
  #include <time.h>
  #include <unistd.h>
  static uint32_t nowMs() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
  }
#endif

namespace voltls {

// ---------------------------------------------------------------------------------------------
// The certificate: a minimal self-signed X.509 v3 certificate, DER, written by hand (BearSSL
// has no certificate writer), signed with ECDSA P-256 / SHA-256.
// ---------------------------------------------------------------------------------------------
namespace {

typedef std::vector<uint8_t> Bytes;

Bytes tlv(uint8_t tag, const Bytes& v) {
  Bytes o{tag};
  size_t n = v.size();
  if (n < 128) o.push_back((uint8_t)n);
  else if (n < 256) { o.push_back(0x81); o.push_back((uint8_t)n); }
  else { o.push_back(0x82); o.push_back((uint8_t)(n >> 8)); o.push_back((uint8_t)n); }
  o.insert(o.end(), v.begin(), v.end());
  return o;
}

Bytes cat(std::initializer_list<Bytes> parts) {
  Bytes o;
  for (const Bytes& p : parts) o.insert(o.end(), p.begin(), p.end());
  return o;
}

Bytes seq(std::initializer_list<Bytes> parts) { return tlv(0x30, cat(parts)); }
Bytes raw(std::initializer_list<uint8_t> b) { return Bytes(b); }
Bytes str(const char* s) { return Bytes(s, s + strlen(s)); }

// OIDs (contents, without the tag)
const Bytes OID_ECDSA_SHA256 = {0x2a, 0x86, 0x48, 0xce, 0x3d, 0x04, 0x03, 0x02};  // 1.2.840.10045.4.3.2
const Bytes OID_EC_PUBLIC_KEY = {0x2a, 0x86, 0x48, 0xce, 0x3d, 0x02, 0x01};       // 1.2.840.10045.2.1
const Bytes OID_P256 = {0x2a, 0x86, 0x48, 0xce, 0x3d, 0x03, 0x01, 0x07};          // 1.2.840.10045.3.1.7
const Bytes OID_CN = {0x55, 0x04, 0x03};                                          // 2.5.4.3
const Bytes OID_SAN = {0x55, 0x1d, 0x11};                                         // 2.5.29.17
const Bytes OID_BASIC = {0x55, 0x1d, 0x13};                                       // 2.5.29.19
const Bytes OID_KEY_USAGE = {0x55, 0x1d, 0x0f};                                   // 2.5.29.15
const Bytes OID_EXT_KEY_USAGE = {0x55, 0x1d, 0x25};                               // 2.5.29.37
const Bytes OID_SERVER_AUTH = {0x2b, 0x06, 0x01, 0x05, 0x05, 0x07, 0x03, 0x01};   // 1.3.6.1.5.5.7.3.1

Bytes name(const char* cn) { return seq({tlv(0x31, seq({tlv(0x06, OID_CN), tlv(0x0c, str(cn))}))}); }

}  // namespace

bool makeIdentity(Identity& id, RandomFn rnd, const char* cn, const char* dns, const uint8_t ip[4]) {
  const br_ec_impl* ec = &br_ec_p256_m31;
  uint8_t seed[48];
  rnd(seed, sizeof(seed));
  br_hmac_drbg_context drbg;
  br_hmac_drbg_init(&drbg, &br_sha256_vtable, seed, sizeof(seed));
  br_ec_private_key sk;
  uint8_t kbuf[BR_EC_KBUF_PRIV_MAX_SIZE];
  if (br_ec_keygen(&drbg.vtable, ec, &sk, kbuf, BR_EC_secp256r1) != 32) return false;
  br_ec_public_key pk;
  uint8_t pbuf[BR_EC_KBUF_PUB_MAX_SIZE];
  if (br_ec_compute_pub(ec, &pk, pbuf, &sk) != 65) return false;

  uint8_t serial[16];
  rnd(serial, sizeof(serial));
  serial[0] = (serial[0] & 0x7f) | 0x40;   // positive, 16 bytes
  Bytes sigAlg = seq({tlv(0x06, OID_ECDSA_SHA256)});
  Bytes validity = seq({tlv(0x17, str("240101000000Z")), tlv(0x17, str("491231235959Z"))});
  Bytes spki = seq({seq({tlv(0x06, OID_EC_PUBLIC_KEY), tlv(0x06, OID_P256)}),
                    tlv(0x03, cat({raw({0x00}), Bytes(pk.q, pk.q + pk.qlen)}))});
  Bytes alt;
  if (dns && *dns) alt = cat({alt, tlv(0x82, str(dns))});
  if (ip) alt = cat({alt, tlv(0x87, Bytes(ip, ip + 4))});
  Bytes exts = seq({
      seq({tlv(0x06, OID_BASIC), tlv(0x04, seq({}))}),                                       // CA: false
      seq({tlv(0x06, OID_KEY_USAGE), raw({0x01, 0x01, 0xff}), tlv(0x04, tlv(0x03, raw({0x07, 0x80})))}),  // critical, digitalSignature
      seq({tlv(0x06, OID_EXT_KEY_USAGE), tlv(0x04, seq({tlv(0x06, OID_SERVER_AUTH)}))}),
  });
  if (!alt.empty()) {
    Bytes inner(exts.begin() + 2, exts.end());   // exts is short enough for a 1-byte length
    if (exts[1] & 0x80) return false;
    exts = tlv(0x30, cat({inner, seq({tlv(0x06, OID_SAN), tlv(0x04, tlv(0x30, alt))})}));
  }
  Bytes tbs = seq({tlv(0xa0, tlv(0x02, raw({0x02}))),                // version 3
                   tlv(0x02, Bytes(serial, serial + sizeof(serial))),
                   sigAlg, name(cn), validity, name(cn), spki,
                   tlv(0xa3, exts)});
  uint8_t hash[32];
  br_sha256_context h;
  br_sha256_init(&h);
  br_sha256_update(&h, tbs.data(), tbs.size());
  br_sha256_out(&h, hash);
  uint8_t sig[80];
  size_t sl = br_ecdsa_i31_sign_asn1(ec, &br_sha256_vtable, hash, &sk, sig);
  if (!sl) return false;
  Bytes cert = seq({tbs, sigAlg, tlv(0x03, cat({raw({0x00}), Bytes(sig, sig + sl)}))});
  if (cert.size() > sizeof(id.cert)) return false;
  memcpy(id.key, sk.x, 32);
  memcpy(id.cert, cert.data(), cert.size());
  id.certLen = cert.size();
  return true;
}

bool checkIdentity(const Identity& id) {
  if (id.certLen < 100 || id.certLen > sizeof(id.cert)) return false;
  br_ec_private_key sk = {BR_EC_secp256r1, const_cast<uint8_t*>(id.key), 32};
  br_ec_public_key pk;
  uint8_t pbuf[BR_EC_KBUF_PUB_MAX_SIZE];
  if (br_ec_compute_pub(&br_ec_p256_m31, &pk, pbuf, &sk) != 65) return false;
  for (size_t i = 0; i + pk.qlen <= id.certLen; i++)
    if (memcmp(id.cert + i, pk.q, pk.qlen) == 0) return true;
  return false;
}

// ---------------------------------------------------------------------------------------------
// The terminator
// ---------------------------------------------------------------------------------------------
namespace {

constexpr uint32_t IDLE_MS = 15000;          // close a connection quiet this long (browsers keep them)
constexpr uint32_t HANDSHAKE_MS = 10000;     // ...or a handshake that takes this long
constexpr size_t CACHE_BYTES = 1200;         // ~12 sessions for resumption

struct Conn {
  int cfd = -1, bfd = -1;
  bool shaken = false, backEof = false, closing = false;
  uint32_t t0 = 0, last = 0;
  br_ssl_server_context sc;
  br_x509_certificate chain;
  br_ec_private_key sk;
  uint8_t buf[BR_SSL_BUFSIZE_MONO];
};

struct Cache {
  br_ssl_session_cache_lru lru;
  uint8_t store[CACHE_BYTES];
};

void setNonBlocking(int fd) {
  int fl = fcntl(fd, F_GETFL, 0);
  fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}

void closeFd(int& fd) {
  if (fd >= 0) ::close(fd);
  fd = -1;
}

int connectBackend(const uint8_t ip[4], uint16_t port) {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return -1;
  sockaddr_in a;
  memset(&a, 0, sizeof(a));
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  memcpy(&a.sin_addr, ip, 4);
  if (connect(fd, (sockaddr*)&a, sizeof(a)) != 0) {  // loopback: immediate
    ::close(fd);
    return -1;
  }
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  setNonBlocking(fd);
  return fd;
}

// BearSSL's br_ssl_server_init_minf2g (TLS 1.2, ECDHE_ECDSA_WITH_AES_128_GCM_SHA256, which
// Chrome, Safari and Firefox all offer) with P-256 alone: its default EC implementation also
// carries Curve25519, P-384 and P-521, which cost flash and no browser needs here.
void initServer(br_ssl_server_context* cc, const br_x509_certificate* chain, const br_ec_private_key* sk) {
  static const uint16_t suites[] = {BR_TLS_ECDHE_ECDSA_WITH_AES_128_GCM_SHA256};
  br_ssl_server_zero(cc);
  br_ssl_engine_set_versions(&cc->eng, BR_TLS12, BR_TLS12);
  br_ssl_engine_set_suites(&cc->eng, suites, sizeof(suites) / sizeof(suites[0]));
  br_ssl_engine_set_ec(&cc->eng, &br_ec_p256_m31);
  br_ssl_server_set_single_ec(cc, chain, 1, sk, BR_KEYTYPE_SIGN, 0, &br_ec_p256_m31, br_ecdsa_i31_sign_asn1);
  br_ssl_engine_set_hash(&cc->eng, br_sha256_ID, &br_sha256_vtable);
  br_ssl_engine_set_prf_sha256(&cc->eng, &br_tls12_sha256_prf);
  br_ssl_engine_set_default_aes_gcm(&cc->eng);
}

bool wouldBlock() { return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR; }

}  // namespace

bool Terminator::open(const Identity& id, RandomFn r, uint16_t port, const uint8_t backendIp[4], uint16_t backendPort) {
  close();
  idp = &id;
  rnd = r;
  memcpy(bip, backendIp, 4);
  bport = backendPort;
  lfd = socket(AF_INET, SOCK_STREAM, 0);
  if (lfd < 0) return false;
  int one = 1;
  setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in a;
  memset(&a, 0, sizeof(a));
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_ANY);
  if (bind(lfd, (sockaddr*)&a, sizeof(a)) != 0 || listen(lfd, 4) != 0) {
    closeFd(lfd);
    return false;
  }
  setNonBlocking(lfd);
  Cache* c = new (std::nothrow) Cache();
  if (!c) {
    closeFd(lfd);
    return false;
  }
  br_ssl_session_cache_lru_init(&c->lru, c->store, sizeof(c->store));
  cache = c;
  return true;
}

void Terminator::close() {
  for (int i = 0; i < MAX_CONN; i++) {
    Conn* c = static_cast<Conn*>(conns[i]);
    if (!c) continue;
    closeFd(c->cfd);
    closeFd(c->bfd);
    delete c;
    conns[i] = nullptr;
  }
  st.active = 0;
  closeFd(lfd);
  delete static_cast<Cache*>(cache);
  cache = nullptr;
}

void Terminator::serve(volatile bool& stop) {
  while (!stop && lfd >= 0) {
    fd_set rd, wr;
    FD_ZERO(&rd);
    FD_ZERO(&wr);
    int maxfd = -1;
    auto add = [&](int fd, fd_set& s) { FD_SET(fd, &s); if (fd > maxfd) maxfd = fd; };
    int freeSlot = -1;
    for (int i = 0; i < MAX_CONN; i++) if (!conns[i]) { freeSlot = i; break; }
    if (freeSlot >= 0) add(lfd, rd);
    for (int i = 0; i < MAX_CONN; i++) {
      Conn* c = static_cast<Conn*>(conns[i]);
      if (!c) continue;
      unsigned s = br_ssl_engine_current_state(&c->sc.eng);
      if (s & BR_SSL_SENDREC) add(c->cfd, wr);
      if (s & BR_SSL_RECVREC) add(c->cfd, rd);
      if (c->bfd >= 0) {
        if (s & BR_SSL_RECVAPP) add(c->bfd, wr);
        if ((s & BR_SSL_SENDAPP) && !c->backEof) add(c->bfd, rd);
      }
    }
    timeval tv = {0, 200000};
    int n = select(maxfd + 1, &rd, &wr, nullptr, &tv);
    if (n < 0) {
      if (wouldBlock()) continue;
      break;
    }
    uint32_t now = nowMs();
    // a new connection
    if (freeSlot >= 0 && FD_ISSET(lfd, &rd)) {
      int fd = accept(lfd, nullptr, nullptr);
      if (fd >= 0) {
        Conn* c = new (std::nothrow) Conn();
        if (!c) ::close(fd);
        else {
          st.accepted++;
          setNonBlocking(fd);
          int one = 1;
          setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
          c->cfd = fd;
          c->t0 = c->last = now;
          c->chain.data = const_cast<uint8_t*>(idp->cert);
          c->chain.data_len = idp->certLen;
          c->sk.curve = BR_EC_secp256r1;
          c->sk.x = const_cast<uint8_t*>(idp->key);
          c->sk.xlen = 32;
          initServer(&c->sc, &c->chain, &c->sk);
          br_ssl_engine_set_buffer(&c->sc.eng, c->buf, sizeof(c->buf), 0);
          br_ssl_server_set_cache(&c->sc, &static_cast<Cache*>(cache)->lru.vtable);
          uint8_t seed[32];
          rnd(seed, sizeof(seed));
          br_ssl_engine_inject_entropy(&c->sc.eng, seed, sizeof(seed));
          br_ssl_server_reset(&c->sc);
          conns[freeSlot] = c;
          st.active++;
        }
      }
    }
    // traffic
    for (int i = 0; i < MAX_CONN; i++) {
      Conn* c = static_cast<Conn*>(conns[i]);
      if (!c) continue;
      br_ssl_engine_context* e = &c->sc.eng;
      bool drop = false;
      unsigned s = br_ssl_engine_current_state(e);
      if ((s & BR_SSL_SENDREC) && FD_ISSET(c->cfd, &wr)) {
        size_t len;
        uint8_t* b = br_ssl_engine_sendrec_buf(e, &len);
        ssize_t k = send(c->cfd, b, len, 0);
        if (k > 0) { br_ssl_engine_sendrec_ack(e, (size_t)k); c->last = now; }
        else if (k < 0 && !wouldBlock()) drop = true;
      }
      s = br_ssl_engine_current_state(e);
      if (!drop && (s & BR_SSL_RECVREC) && FD_ISSET(c->cfd, &rd)) {
        size_t len;
        uint8_t* b = br_ssl_engine_recvrec_buf(e, &len);
        ssize_t k = recv(c->cfd, b, len, 0);
        if (k > 0) { br_ssl_engine_recvrec_ack(e, (size_t)k); c->last = now; }
        else if (k == 0 || !wouldBlock()) drop = true;
      }
      s = br_ssl_engine_current_state(e);
      if (!drop && !c->shaken && (s & (BR_SSL_SENDAPP | BR_SSL_RECVAPP))) {
        c->shaken = true;   // handshake done: connect to WLED's web server
        st.handshakes++;
        c->bfd = connectBackend(bip, bport);
        if (c->bfd < 0) drop = true;
      }
      if (!drop && c->bfd >= 0 && (s & BR_SSL_RECVAPP) && FD_ISSET(c->bfd, &wr)) {
        size_t len;
        uint8_t* b = br_ssl_engine_recvapp_buf(e, &len);
        ssize_t k = send(c->bfd, b, len, 0);
        if (k > 0) { br_ssl_engine_recvapp_ack(e, (size_t)k); c->last = now; }
        else if (k < 0 && !wouldBlock()) drop = true;
      }
      s = br_ssl_engine_current_state(e);
      if (!drop && c->bfd >= 0 && !c->backEof && (s & BR_SSL_SENDAPP) && FD_ISSET(c->bfd, &rd)) {
        size_t len;
        uint8_t* b = br_ssl_engine_sendapp_buf(e, &len);
        ssize_t k = recv(c->bfd, b, len, 0);
        if (k > 0) {
          br_ssl_engine_sendapp_ack(e, (size_t)k);
          br_ssl_engine_flush(e, 0);
          c->last = now;
        } else if (k == 0 || !wouldBlock()) {
          c->backEof = true;    // WLED closed the connection: so do we, after the last record
          br_ssl_engine_close(e);
        }
      }
      s = br_ssl_engine_current_state(e);
      if (s == BR_SSL_CLOSED) {
        int err = br_ssl_engine_last_error(e);
        if (err != BR_ERR_OK) { st.failed++; st.lastError = err; }
        drop = true;
      }
      if (!c->shaken && now - c->t0 > HANDSHAKE_MS) { st.failed++; drop = true; }
      if (!drop && now - c->last > IDLE_MS) {
        // Idle: say goodbye with close_notify, so the browser doesn't reuse a closed connection
        // for its next request (a POST on a dead keep-alive connection fails); then close.
        if (!c->closing && c->shaken) {
          c->closing = true;
          c->last = now - IDLE_MS + 1000;   // one more second for the alert to go out
          br_ssl_engine_close(e);
        } else {
          drop = true;
        }
      }
      if (drop) {
        closeFd(c->cfd);
        closeFd(c->bfd);
        delete c;
        conns[i] = nullptr;
        st.active--;
      }
    }
  }
}

}  // namespace voltls
