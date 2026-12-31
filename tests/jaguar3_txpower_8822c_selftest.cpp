/* RTL8822C: the device programs the EFUSE's TX-power references, on a fake
 * transport with an EFUSE behind it: read from the chip's packed layout, per
 * path, and following the channel through every way to change it. The values
 * are made up; TxPwrPg8822cSelftest checks the arithmetic. The device stays 24
 * steps under the calibrated index. The bring-ups are the device's own Init and
 * InitWrite; the fake takes no firmware, so the BB tables are not loaded and the
 * test writes a table's per-rate diffs itself.
 *
 * And the crystal code of a bring-up, which the same fake serves. */
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <vector>

#include "jaguar3/RtlJaguar3Device.h"
#include "logger.h"

using namespace devourer;

namespace {

struct FakeTransport final : ITransport {
  std::map<int, uint8_t> reg;
  std::vector<uint8_t> efuse; /* physical */
  int efuse_dead = -1; /* the physical byte whose read is never done */
  bool eu = false; /* the 8822E's EFUSE_CTRL: address in [26:16], done in 29 */
  bool xtal_fails = false; /* writes to 0x1040 */
  bool pipelined = false;  /* as USB: in a batch a write fails at its close */
  bool batch = false, batch_ok = true;

  void write_batch_begin() override { batch = pipelined, batch_ok = true; }
  bool write_batch_end() override { return batch = false, batch_ok; }

  bool is_usb() const override { return false; }
  uint8_t read8(uint16_t a) override {
    if (a == 0x06)
      return reg[a] | 0x02; /* power ready */
    if (a == 0x1703)
      return reg[a] | 0x20; /* coex register access ready */
    return reg[a];
  }
  uint16_t read16(uint16_t a) override {
    return static_cast<uint16_t>(read8(a) | read8(static_cast<uint16_t>(a + 1)) << 8);
  }
  uint32_t read32(uint16_t a) override {
    return read16(a) | static_cast<uint32_t>(read16(static_cast<uint16_t>(a + 2))) << 16;
  }
  bool write8(uint16_t a, uint8_t v) override {
    reg[a] = a == 0x05 ? v & ~0x03 : v; /* power on and off: done at once */
    if (a == 0x33 && !eu && !(v & 0x80)) { /* EFUSE_CTRL: a read, done at once */
      const size_t at = reg[0x31] | (reg[0x32] & 3u) << 8;
      reg[0x30] = at < efuse.size() ? efuse[at] : 0xFF;
      reg[0x33] = static_cast<int>(at) == efuse_dead ? 0 : 0x80;
    }
    return true;
  }
  bool write16(uint16_t a, uint16_t v) override {
    return write8(a, static_cast<uint8_t>(v)) &&
           write8(static_cast<uint16_t>(a + 1), static_cast<uint8_t>(v >> 8));
  }
  bool write32(uint16_t a, uint32_t v) override {
    if (a == 0x30 && eu) {
      const size_t at = v >> 16 & 0x7ff;
      v = (v & 0xDFFF0000u) | (at < efuse.size() ? efuse[at] : 0xFFu) |
          (static_cast<int>(at) == efuse_dead ? 0 : 1u << 29);
    }
    if (a == 0x1040 && xtal_fails)
      return batch ? batch_ok = false, true : false;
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
  RtlJaguar3Device dev;

  static DeviceConfig config(int fw, std::optional<uint8_t> xtal_cap, bool cw) {
    DeviceConfig c;
    c.tuning.j3_runtime_thread = false; /* the fake is single-threaded */
    c.tuning.skip_iqk = true; /* it would wait for a calibration engine */
    c.tuning.fastretune_fw = fw;
    c.tuning.xtal_cap = xtal_cap;
    c.tx.cw_tone = cw;
    return c;
  }
  /* `xtal`: the EFUSE's crystal code at 0xB9, -1 for no block there. */
  explicit Jaguar3TxPowerTest(bool path_b = true, int fw = 0, int xtal = -1,
                              std::optional<uint8_t> xtal_cap = {},
                              bool cw = false)
      : cfg(config(fw, xtal_cap, cw)), dev(RtlAdapter(t, log, cfg), log,
                                       jaguar3::ChipVariant::C8822C, cfg) {
    if (xtal >= 0) {
      const uint8_t b[8] = {0xFF, static_cast<uint8_t>(xtal), 0xFF, 0xFF,
                            0xFF, 0xFF,                       0xFF, 0xFF};
      block(t->efuse, 0xB8, b);
    }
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
  void bring_up(uint8_t c) {
    t->write32(0x3a04, 0x24282828); /* the BB table's per-rate diffs */
    dev.InitWrite(ch(c));
  }
  void bring_up_rx(uint8_t c) {
    t->write32(0x3a04, 0x24282828);
    dev.Init([](const Packet &) {}, ch(c));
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
    /* An RX-only bring-up after it applies no power, and a channel set starts
     * none. */
    Jaguar3TxPowerTest y;
    y.bring_up(36);
    y.bring_up_rx(36);
    y.dev.SetMonitorChannel(ch(140));
    y.refs("no power applied yet", 54, 38);
    y.diffs("no power applied yet", false);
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
  /* DEVOURER_FASTRETUNE_FW=2: the firmware takes the hop to the other band. */
  static void firmware_hop() {
    Jaguar3TxPowerTest x(/*path_b=*/true, /*fw=*/2);
    x.bring_up(36);
    x.rf18(36);
    x.dev.FastRetune(6, false);
    x.expect_rf18("the firmware's hop writes no RF18 itself", 36);
    x.refs("a firmware hop to 2.4 GHz", 40, 40);
    /* This firmware never switched, which the next hop has to find out. */
    x.dev.FastRetune(149, false);
    x.expect_rf18("a hop after a lost firmware switch tunes in full", 149);
    x.refs("a hop after a lost firmware switch", 44, 48);
    x.dev.FastRetune(6, false);
    x.rf18(6); /* this one lands */
    x.dev.FastRetune(36, false);
    x.expect_rf18("a hop after a landed one leaves RF18 to the firmware", 6);
    x.refs("a firmware hop to ch36", 54, 38);
    /* A full set in between ends the wait for a switch. */
    x.dev.SetMonitorChannel(ch(149));
    x.dev.FastRetune(6, false);
    x.expect_rf18("a hop after a full set", 149);
  }
  /* The crystal: a bring-up loads the module's own code from the EFUSE over
   * what the session before left, by either path; the caller's where there is
   * one; the vendor's 0x3F where the EFUSE is blank. The caps name no default
   * before the EFUSE is read. */
  static void crystal() {
    constexpr uint32_t kRest = 0xa5000155; /* made up, around the two fields */
    const auto left = [](Jaguar3TxPowerTest &x, uint32_t code) {
      x.t->write32(0x1040, kRest | (code | code << 7) << 10);
    };
    const auto is = [](const char *what, Jaguar3TxPowerTest &x, uint32_t code,
                       int cap) {
      if (x.t->read32(0x1040) == (kRest | (code | code << 7) << 10) &&
          x.dev.GetXtalCap() == cap)
        return;
      ++g_fail;
      std::printf("FAIL crystal, %s: 0x1040 = %08x, code %d\n", what,
                  static_cast<unsigned>(x.t->read32(0x1040)), x.dev.GetXtalCap());
    };
    const auto caps = [](const char *what, Jaguar3TxPowerTest &x, bool known,
                         int code) {
      const AdapterCaps c = x.dev.GetAdapterCaps();
      if (c.xtal_cap_default_known == known && c.xtal_cap_default == code)
        return;
      ++g_fail;
      std::printf("FAIL crystal, %s: default %d, known %d\n", what,
                  c.xtal_cap_default, c.xtal_cap_default_known);
    };
    for (int tx = 0; tx < 2; tx++) {
      const auto up = [tx](Jaguar3TxPowerTest &x) {
        tx ? x.bring_up(36) : x.bring_up_rx(36);
      };
      Jaguar3TxPowerTest top(true, 0, 0xA7); /* seven bits of the byte */
      left(top, 0x35);
      up(top);
      is("a set top bit", top, 0x27, 0x27);

      Jaguar3TxPowerTest x(true, 0, 0x27);
      left(x, 0x35);
      caps("before the EFUSE is read", x, false, 0);
      up(x);
      is("the module's own", x, 0x27, 0x27);
      caps("after a bring-up", x, true, 0x27);
      x.dev.SetXtalCap(0x50); /* as a tracker leaves it */
      is("set", x, 0x50, 0x50);
      up(x);
      is("the module's own again", x, 0x27, 0x27);
      x.dev.SetXtalCap(0x50);
      if (x.dev.SetXtalCap(-1) != 0x27)
        ++g_fail;
      is("a revert", x, 0x27, 0x27);

      /* An application that keeps the tracked code hands it to the next. */
      Jaguar3TxPowerTest keep(true, 0, 0x27, uint8_t{0x50});
      left(keep, 0x35);
      up(keep);
      is("the caller's", keep, 0x50, 0x50);

      /* No code in the EFUSE: 0xFF or no such block. 0x7F is one. */
      for (int blank : {0xFF, 0x7F, -1}) {
        Jaguar3TxPowerTest y(true, 0, blank);
        const int code = blank == 0x7F ? 0x7F : 0x3F;
        left(y, 0x35);
        up(y);
        is("blank", y, static_cast<uint32_t>(code), code);
        caps("blank", y, true, code);
      }
      /* With Bluetooth 0x7F is none either, and the code is elsewhere. */
      for (int blank : {0xFF, 0x7F, -1}) {
        Jaguar3TxPowerTest y(true, 0, blank);
        const uint8_t c0[8] = {0xFF, 0x3F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        block(y.t->efuse, 0xC0, c0);
        left(y, 0x35);
        up(y);
        is("none in the EFUSE", y, 0x35, -1);
        caps("none in the EFUSE", y, false, 0);
        if (y.dev.SetXtalCap(-1) != -1) {
          ++g_fail;
          std::printf("FAIL crystal: a revert to a code the EFUSE has not\n");
        }
        is("a revert to none", y, 0x35, -1);
      }

      /* The EFUSE does not answer for that byte, the fourth there is. */
      Jaguar3TxPowerTest dead(true, 0, 0x27);
      dead.t->efuse_dead = 3;
      left(dead, 0x35);
      up(dead);
      is("not read", dead, 0x35, -1);
      caps("not read", dead, false, 0);

      /* Not one section: that may be a failed read. */
      Jaguar3TxPowerTest empty;
      empty.t->efuse.clear();
      left(empty, 0x35);
      up(empty);
      is("an empty EFUSE", empty, 0x35, -1);

      /* The write fails: no code is claimed, nor over one that is there. */
      Jaguar3TxPowerTest f(true, 0, 0x27);
      left(f, 0x35);
      f.t->xtal_fails = true;
      up(f);
      is("the write failed", f, 0x35, -1);
      f.t->xtal_fails = false;
      f.dev.SetXtalCap(0x50);
      f.t->xtal_fails = true;
      if (f.dev.SetXtalCap(0x20) != -1) {
        ++g_fail;
        std::printf("FAIL crystal: a failed set returned a code\n");
      }
      is("a set failed", f, 0x50, 0x50);
    }

    /* A pipelined TX bring-up: the write counts as done until the batch
     * closes, and then the bring-up fails. No code is claimed, nor the one of
     * the session before. */
    Jaguar3TxPowerTest p(true, 0, 0x27);
    p.t->pipelined = true;
    left(p, 0x35);
    p.bring_up(36);
    is("pipelined", p, 0x27, 0x27);
    p.dev.SetXtalCap(0x50);
    p.t->xtal_fails = true;
    bool threw = false;
    try {
      p.bring_up(36);
    } catch (const std::exception &) {
      threw = true;
    }
    if (!threw) {
      ++g_fail;
      std::printf("FAIL crystal: a failed batch passed\n");
    }
    is("a failed batch", p, 0x50, -1);

    /* The CW tone's short bring-up loads the code as well. */
    for (int own = 0; own < 2; own++) {
      Jaguar3TxPowerTest w(true, 0, 0x27,
                           own ? std::nullopt : std::optional<uint8_t>{0x20},
                           true);
      w.t->pipelined = true;
      left(w, 0x35);
      w.bring_up(36);
      is("a CW tone", w, own ? 0x27 : 0x20, own ? 0x27 : 0x20);
    }

    /* The 8822E, from its own EFUSE layout: no exception for Bluetooth, and no
     * code where 0xB9 looks blank in a map that was not read whole. */
    const auto e_is = [](const char *what, std::optional<uint8_t> code, int b9,
                         int first = 0xFF, int dead = -1, int tail = -1) {
      Jaguar3TxPowerTest x;
      x.t->eu = true;
      x.t->efuse_dead = dead;
      auto &e = x.t->efuse;
      e = {static_cast<uint8_t>(first), 0xFF, 0xFF, 0xFF};
      const auto sect = [&e](int n, uint8_t second) {
        e.push_back(static_cast<uint8_t>(0x30 | n >> 4));
        e.push_back(static_cast<uint8_t>((n & 0x0F) << 4)); /* all words */
        e.insert(e.end(), {0xFF, second, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF});
      };
      sect(0xC0 >> 3, 0x3F); /* Bluetooth */
      if (b9 >= 0)
        sect(0xB8 >> 3, static_cast<uint8_t>(b9));
      if (tail >= 0)
        e.push_back(static_cast<uint8_t>(tail));
      jaguar3::HalJaguar3 hal(RtlAdapter(x.t, x.log, x.cfg), x.log,
                              jaguar3::ChipVariant::C8822E, x.cfg);
      const bool before = hal.crystal_cap_default().has_value();
      hal.cache_efuse();
      if (!before && hal.crystal_cap_default() == code)
        return;
      ++g_fail;
      std::printf("FAIL crystal, 8822E: %s\n", what);
    };
    e_is("programmed", 0x27, 0x27);
    e_is("blank", 0x3F, -1);
    e_is("0x7F", 0x7F, 0x7F);
    e_is("not answered", std::nullopt, 0x27, 0xFF, 17);
    e_is("read, another byte not", 0x27, 0x27, 0xFF, 6);
    e_is("the walk ends at once", std::nullopt, 0x27, 0x01);
    e_is("the walk ends on no header", std::nullopt, -1, 0xFF, -1, 0x01);
    Jaguar3TxPowerTest none;
    none.t->eu = true;
    none.t->efuse.clear();
    jaguar3::HalJaguar3 hal(RtlAdapter(none.t, none.log, none.cfg), none.log,
                            jaguar3::ChipVariant::C8822E, none.cfg);
    hal.cache_efuse();
    if (hal.crystal_cap_default()) {
      ++g_fail;
      std::printf("FAIL crystal, 8822E: a code from an empty map\n");
    }
  }
  /* Path A's RF 0x18 in the BB window: the channel is its low byte. */
  void rf18(uint8_t c) { t->write8(0x3c60, c); }
  void expect_rf18(const char *what, uint8_t c) {
    if (t->read8(0x3c60) == c)
      return;
    ++g_fail;
    std::printf("FAIL %s: RF18 on ch%d, not %d\n", what, t->read8(0x3c60), c);
  }
};

int main() {
  Jaguar3TxPowerTest::channels();
  Jaguar3TxPowerTest::knobs();
  Jaguar3TxPowerTest::fallback();
  Jaguar3TxPowerTest::firmware_hop();
  Jaguar3TxPowerTest::crystal();
  std::printf("jaguar3_txpower_8822c_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
