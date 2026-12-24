/* RTL8822C: the device programs the EFUSE's TX-power references, on a fake
 * transport with an EFUSE behind it: read from the chip's packed layout, per
 * path, and following the channel through every way to change it. The values
 * are made up; TxPwrPg8822cSelftest checks the arithmetic. The device stays 24
 * steps under the calibrated index. */
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <vector>

#include "jaguar3/RtlJaguar3Device.h"
#include "logger.h"

using namespace devourer;

namespace {

struct FakeTransport final : ITransport {
  std::map<int, uint8_t> reg;
  std::vector<uint8_t> efuse; /* physical */

  bool is_usb() const override { return false; }
  uint8_t read8(uint16_t a) override { return reg[a]; }
  uint16_t read16(uint16_t a) override {
    return static_cast<uint16_t>(reg[a] | reg[a + 1] << 8);
  }
  uint32_t read32(uint16_t a) override {
    return read16(a) | static_cast<uint32_t>(read16(static_cast<uint16_t>(a + 2))) << 16;
  }
  bool write8(uint16_t a, uint8_t v) override {
    reg[a] = v;
    if (a == 0x33 && !(v & 0x80)) { /* EFUSE_CTRL: a read, done at once */
      const size_t at = reg[0x31] | (reg[0x32] & 3u) << 8;
      reg[0x30] = at < efuse.size() ? efuse[at] : 0xFF;
      reg[0x33] = 0x80;
    }
    return true;
  }
  bool write16(uint16_t a, uint16_t v) override {
    return write8(a, static_cast<uint8_t>(v)) &&
           write8(static_cast<uint16_t>(a + 1), static_cast<uint8_t>(v >> 8));
  }
  bool write32(uint16_t a, uint32_t v) override {
    return write16(a, static_cast<uint16_t>(v)) &&
           write16(static_cast<uint16_t>(a + 2), static_cast<uint16_t>(v >> 16));
  }
  bool write_bytes(uint16_t, const uint8_t *, size_t) override { return true; }
  bool tx_async(uint8_t, uint8_t *, size_t, unsigned) override { return true; }
  int tx_sync(uint8_t, uint8_t *, size_t n, int) override {
    return static_cast<int>(n);
  }
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &) override {}

  int ofdm_a() { return static_cast<int>(read32(0x18e8) >> 10 & 0x7f); }
  int ofdm_b() { return static_cast<int>(read32(0x41e8) >> 10 & 0x7f); }
  int cck_a() { return static_cast<int>(read32(0x18a0) >> 16 & 0x7f); }
  int cck_b() { return static_cast<int>(read32(0x41a0) >> 16 & 0x7f); }
};

/* One whole 8-byte block of the logical map in the chip's packed layout. */
void block(std::vector<uint8_t> &e, int offset, const uint8_t *d) {
  const int n = offset >> 3;
  e.push_back(static_cast<uint8_t>((n & 7) << 5 | 0x0F)); /* extended header */
  e.push_back(static_cast<uint8_t>((n & 0x78) << 1));     /* all four words */
  e.insert(e.end(), d, d + 8);
}

int g_fail = 0;

} // namespace

struct Jaguar3TxPowerTest {
  std::shared_ptr<FakeTransport> t = std::make_shared<FakeTransport>();
  Logger_t log = std::make_shared<Logger>();
  DeviceConfig cfg;
  RtlJaguar3Device dev{RtlAdapter(t, log, cfg), log,
                       jaguar3::ChipVariant::C8822C, cfg};

  explicit Jaguar3TxPowerTest(bool path_b = true) {
    uint8_t m[0x60];
    for (uint8_t &x : m)
      x = 0xFF;
    for (int g = 0; g < 14; ++g) {
      m[0x22 + g] = static_cast<uint8_t>(80 - g);
      if (path_b)
        m[0x4C + g] = static_cast<uint8_t>(60 + g);
    }
    m[0x22 + 14] = 0xF0; /* BW20 -1: two steps down */
    m[0x4C + 14] = 0x10; /* BW20 +1: two steps up */
    for (int o = 0x20; o < 0x60; o += 8)
      block(t->efuse, o, m + o);
  }
  static SelectedChannel ch(uint8_t c) {
    return {c, 0, CHANNEL_WIDTH_20};
  }
  /* What InitWrite does to the power state, without the rest of it. */
  void bring_up(uint8_t c) {
    dev.forget_tx_power();
    dev._hal.cache_efuse();
    t->write32(0x3a04, 0x24282828); /* the BB table's per-rate diffs */
    dev._channel = ch(c);
    dev.apply_tx_power_current(true);
    dev._brought_up = true;
  }
  void refs(const char *what, int a, int b) {
    if (t->ofdm_a() == a && t->ofdm_b() == b && t->cck_a() == a &&
        t->cck_b() == b)
      return;
    ++g_fail;
    std::printf("FAIL %s: OFDM %d/%d CCK %d/%d, not %d/%d\n", what, t->ofdm_a(),
                t->ofdm_b(), t->cck_a(), t->cck_b(), a, b);
  }
  void diffs(const char *what, bool zero) {
    if ((t->read32(0x3a04) == 0) == zero)
      return;
    ++g_fail;
    std::printf("FAIL %s: per-rate diffs %szeroed\n", what, zero ? "not " : "");
  }

  static void channels() {
    Jaguar3TxPowerTest x;
    x.bring_up(36);
    x.refs("ch36", 54, 38);
    x.diffs("ch36", true);
    x.dev.SetMonitorChannel(ch(140));
    x.refs("ch140", 45, 47);
    x.dev.SetMonitorChannel(ch(6));
    x.refs("2.4 GHz", 40, 40);
    x.dev.SetMonitorChannel(ch(36));
    x.refs("back on ch36", 54, 38);
    x.dev.FastRetune(6, false);
    x.refs("a hop to 2.4 GHz", 40, 40);
    x.dev.FastRetune(149, false);
    x.refs("a hop to ch149", 44, 48);
    x.dev.FastRetune(36, false);
    x.refs("a lean hop keeps the references", 44, 48);
    x.dev.SetMonitorChannel(ch(36));
    x.refs("a set of the channel hopped to", 54, 38);
    x.dev.FastRetune(149, false);
    x.dev.SetTxPowerOffsetQdb(-10);
    x.refs("an offset after a hop", 34, 38);
    x.dev._cw_active = true;
    x.dev.SetTxPowerOffsetQdb(0); /* refused */
    x.dev._tx_pwr_offset_steps = 0;
    x.dev.SetMonitorChannel(ch(6));
    x.refs("a set during a CW tone", 34, 38);
    x.dev.StopCwTone();
    x.refs("the CW tone's end", 40, 40);
  }
  static void knobs() {
    Jaguar3TxPowerTest x;
    x.bring_up(36);
    x.dev.SetTxPowerOffsetQdb(-40);
    x.refs("offset -40", 14, 0);
    x.dev.SetTxPowerOffsetQdb(0);
    x.refs("offset 0", 54, 38);
    x.dev.SetTxPowerIndexOverride(40);
    x.refs("flat 40", 40, 40);
    x.dev.SetMonitorChannel(ch(140));
    x.refs("flat 40 on ch140", 40, 40);
    x.dev.SetTxPowerIndexOverride(-1);
    x.refs("flat off", 45, 47);
    devourer::TxRateDiffsQdb d{};
    d.legacy = 8;
    x.dev.SetTxPowerRateDiffs(d);
    x.refs("rate diffs", 45, 47);
    x.diffs("rate diffs", false);
    x.t->write32(0x3a04, 0x01020304);
    x.dev.SetMonitorChannel(ch(36));
    x.refs("rate diffs on ch36", 54, 38);
    if (x.t->read32(0x3a04) != 0x01020304) {
      ++g_fail;
      std::printf("FAIL a channel set rewrote the per-rate diffs\n");
    }
    x.dev.SetMonitorChannel(ch(140));
    x.dev.SetTxPowerRateDiffs(std::nullopt);
    x.refs("rate diffs off", 45, 47);
    x.diffs("rate diffs off", true);
    x.bring_up(36);
    x.refs("a second bring-up", 54, 38);
    x.diffs("a second bring-up", true);
  }
  static void fallback() {
    Jaguar3TxPowerTest x(/*path_b=*/false);
    x.bring_up(36);
    x.refs("one path unprogrammed", 40, 40);
    /* An RX-only bring-up applies no power, and a channel set starts none. */
    Jaguar3TxPowerTest y;
    y.bring_up(36);
    y.dev.forget_tx_power();
    y.dev.SetMonitorChannel(ch(140));
    y.refs("no power applied yet", 54, 38);
    /* Its first power call then brings a table set before it. */
    devourer::TxRateDiffsQdb d{};
    d.legacy = 8;
    y.dev._rate_diffs = d;
    y.dev.SetTxPowerOffsetQdb(-10);
    y.refs("the first offset step", 35, 37);
    if (y.t->read32(0x3a04) != 0x08080808) {
      ++g_fail;
      std::printf("FAIL the first offset step left the rate diffs out\n");
    }
  }
};

int main() {
  Jaguar3TxPowerTest::channels();
  Jaguar3TxPowerTest::knobs();
  Jaguar3TxPowerTest::fallback();
  std::printf("jaguar3_txpower_8822c_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
