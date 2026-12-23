/* Headless guard for the Jaguar1 CCK receive power.
 *
 * A CCK frame's PHY-status report shares its bytes with the OFDM layout but
 * means something else: the power is the AGC report in byte 5, and the
 * per-path gain bytes the OFDM path reads are not written for the frame. A
 * parser that reads them anyway reports a value unrelated to the signal, on
 * every 2.4 GHz beacon — silent on air and in every other test, because the
 * number is still a plausible RSSI. Pinned here: the vendor table, and that
 * the parser takes the CCK branch by RX rate and leaves the OFDM one alone. */
#include <cstdint>
#include <cstdio>
#include <memory>
#include <span>
#include <vector>

#include "jaguar1/CckRssi.h"
#include "jaguar1/FrameParser.h"

namespace {
int g_fail = 0;

void expect(const char *what, bool condition) {
  if (condition)
    return;
  ++g_fail;
  std::printf("FAIL: %s\n", what);
}

using devourer::jaguar1::cck_rssi_raw;
using devourer::jaguar1::cck_rx_power_dbm;

constexpr uint8_t agc(unsigned lna, unsigned vga) {
  return static_cast<uint8_t>((lna << 5) | vga);
}

/* phydm_cck_rssi_8812a, one point per LNA step plus the lna-7 floor. */
static_assert(cck_rx_power_dbm(agc(7, 0)) == -40);
static_assert(cck_rx_power_dbm(agc(7, 27)) == -94);
static_assert(cck_rx_power_dbm(agc(7, 31)) == -94);
static_assert(cck_rx_power_dbm(agc(6, 2)) == -42);
static_assert(cck_rx_power_dbm(agc(5, 20)) == -62);
static_assert(cck_rx_power_dbm(agc(4, 7)) == -30);
static_assert(cck_rx_power_dbm(agc(3, 7)) == -18);
static_assert(cck_rx_power_dbm(agc(2, 5)) == 0);
static_assert(cck_rx_power_dbm(agc(1, 0)) == 14);
static_assert(cck_rx_power_dbm(agc(0, 0)) == 20);
static_assert(cck_rssi_raw(agc(5, 20)) == 48);
static_assert(cck_rssi_raw(agc(7, 31)) == 16);
/* Never 0 ("no PHY status") for a frame that carried a report. */
static_assert(cck_rssi_raw(agc(0, 31)) >= 1);

/* 24-byte descriptor + 32-byte PHY status + a 60-byte PSDU. */
std::vector<uint8_t> frame(uint8_t rx_rate, bool physt) {
  std::vector<uint8_t> b(24 + 32 + 60, 0);
  const uint32_t dw0 = 60u | (4u << 16) | (physt ? (1u << 26) : 0u);
  for (int i = 0; i < 4; i++)
    b[i] = static_cast<uint8_t>(dw0 >> (8 * i));
  b[12] = rx_rate;
  uint8_t *ps = b.data() + 24;
  ps[0] = 70;            /* gain_trsw[0] */
  ps[1] = 66;            /* gain_trsw[1] */
  ps[5] = agc(5, 20);    /* cfosho[0]: CCK AGC report / OFDM short CFO */
  ps[9] = 7;             /* cfotail[0] */
  ps[13] = static_cast<uint8_t>(-30); /* rxevm[0] */
  ps[15] = 40;           /* rxsnr[0] */
  ps[23] = 50;           /* gain_trsw_cd[0] */
  return b;
}
} // namespace

int main() {
  FrameParser fp{std::make_shared<Logger>()};

  for (uint8_t rate = 0; rate <= 3; rate++) {
    auto b = frame(rate, true);
    auto v = fp.recvbuf2recvframe(std::span<uint8_t>{b});
    expect("cck: one frame", v.size() == 1);
    if (v.size() != 1)
      continue;
    const auto &a = v[0].RxAtrib;
    expect("cck: rssi[0] is the AGC-report power", a.rssi[0] == 48);
    expect("cck: no per-path power beyond path A",
           a.rssi[1] == 0 && a.rssi[2] == 0 && a.rssi[3] == 0);
    expect("cck: no snr/evm/cfo", a.snr[0] == 0 && a.evm[0] == 0 &&
                                      a.cfo_tail == 0);
  }

  {
    auto b = frame(4, true); /* 6M OFDM */
    auto v = fp.recvbuf2recvframe(std::span<uint8_t>{b});
    expect("ofdm: one frame", v.size() == 1);
    if (v.size() == 1) {
      const auto &a = v[0].RxAtrib;
      expect("ofdm: per-path gain bytes", a.rssi[0] == 70 && a.rssi[1] == 66 &&
                                              a.rssi[2] == 50);
      expect("ofdm: snr/evm/cfo kept", a.snr[0] == 40 && a.evm[0] == -30 &&
                                           a.cfo_tail == 7);
    }
  }

  {
    auto b = frame(0, false); /* CCK rate, no report written */
    auto v = fp.recvbuf2recvframe(std::span<uint8_t>{b});
    expect("cck without physt: one frame", v.size() == 1);
    if (v.size() == 1)
      expect("cck without physt: rssi stays 0", v[0].RxAtrib.rssi[0] == 0);
  }

  if (g_fail == 0)
    std::printf("jaguar1_cck_rssi_selftest: OK\n");
  return g_fail == 0 ? 0 : 1;
}
