/* Headless guard for devourer::ampdu_covers_frame (src/AmpduMode.h): against
 * a real BlockAck peer only unicast QoS data of the agreed TID, with a body,
 * may be marked for aggregation. Prints the failing case, exits nonzero. */
#include <cstdint>
#include <cstdio>
#include <vector>

#include "AmpduMode.h"

static int g_fail = 0;

static void expect(bool want, const char *what, const std::vector<uint8_t> &f,
                   uint8_t tid) {
  if (devourer::ampdu_covers_frame(f.data(), f.size(), tid) != want) {
    ++g_fail;
    std::printf("FAIL: %s\n", what);
  }
}

static std::vector<uint8_t> frame(uint8_t fc0, uint8_t fc1, uint8_t ra0,
                                  size_t qos_at, uint8_t qos0) {
  std::vector<uint8_t> f(64, 0);
  f[0] = fc0;
  f[1] = fc1;
  f[4] = ra0;
  if (qos_at)
    f[qos_at] = qos0;
  return f;
}

int main() {
  expect(true, "QoS data, TID 0", frame(0x88, 0x01, 0x02, 24, 0x00), 0);
  expect(true, "protected QoS data, TID 5", frame(0x88, 0x41, 0x02, 24, 0x05), 5);
  expect(true, "4-address QoS data", frame(0x88, 0x03, 0x02, 30, 0x03), 3);
  expect(false, "another TID", frame(0x88, 0x01, 0x02, 24, 0x06), 0);
  expect(false, "group-addressed", frame(0x88, 0x02, 0x01, 24, 0x00), 0);
  expect(false, "plain data (EAPOL goes this way)", frame(0x08, 0x01, 0x02, 0, 0), 0);
  expect(false, "QoS Null", frame(0xc8, 0x01, 0x02, 24, 0x00), 0);
  expect(false, "management (deauthentication)", frame(0xc0, 0x00, 0x02, 0, 0), 0);
  expect(false, "management (ADDBA action)", frame(0xd0, 0x00, 0x02, 0, 0), 0);
  expect(false, "control (BlockAckReq)", frame(0x84, 0x00, 0x02, 0, 0), 0);
  std::vector<uint8_t> cut = frame(0x88, 0x01, 0x02, 24, 0x00);
  cut.resize(25);
  expect(false, "truncated before the QoS field", cut, 0);
  cut = frame(0x88, 0x03, 0x02, 30, 0x00);
  cut.resize(31);
  expect(false, "4-address, truncated", cut, 0);
  if (devourer::ampdu_covers_frame(nullptr, 64, 0)) {
    ++g_fail;
    std::printf("FAIL: null frame\n");
  }
  /* Cleartext EAPOL in a QoS frame, with and without an HT Control field. */
  for (const size_t llc : {size_t(26), size_t(30)}) {
    std::vector<uint8_t> e =
        frame(0x88, llc == 30 ? 0x81 : 0x01, 0x02, 24, 0x00);
    e[llc] = e[llc + 1] = 0xaa;
    e[llc + 2] = 0x03;
    e[llc + 6] = 0x08; /* IPv4 */
    expect(true, "QoS data, IPv4", e, 0);
    e[llc + 6] = 0x88;
    e[llc + 7] = 0x8e;
    expect(false, "QoS EAPOL in the clear", e, 0);
  }

  /* Batching: what may share a USB transfer. */
  const auto cls = [](const std::vector<uint8_t> &f,
                      const devourer::AmpduMode &m, bool be) {
    return devourer::tx_run_class(f.data(), f.size(), m, be);
  };
  const auto check = [](bool ok, const char *what) {
    if (!ok) {
      ++g_fail;
      std::printf("FAIL: %s\n", what);
    }
  };
  const std::vector<uint8_t> qos = frame(0x88, 0x01, 0x02, 24, 0x00);
  const std::vector<uint8_t> mgmt = frame(0xd0, 0x00, 0x02, 0, 0);
  const std::vector<uint8_t> plain = frame(0x08, 0x01, 0x02, 0, 0);
  devourer::AmpduMode off, peer, bcast;
  peer.enabled = bcast.enabled = true;
  peer.no_ack = false;
  check(cls(qos, peer, false) != cls(mgmt, peer, false),
        "peer mode: covered data and management never share a transfer");
  check(cls(qos, peer, false) != cls(plain, peer, false),
        "peer mode: covered and other data never share a transfer");
  check(cls(plain, peer, false) == cls(mgmt, peer, false),
        "peer mode: uncovered frames may share one");
  check(cls(qos, off, false) == cls(mgmt, off, false) &&
            cls(qos, bcast, false) == cls(mgmt, bcast, false),
        "mode off or no-ack: batching as before");
  check(cls(plain, off, true) != cls(mgmt, off, true) &&
            cls(plain, off, true) == cls(qos, off, true),
        "data_on_be: data apart from the rest");

  if (!g_fail)
    std::printf("ampdu_cover_selftest: ok\n");
  return g_fail ? 1 : 0;
}
