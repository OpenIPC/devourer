/* RTL8822C: the TX trims, from a physical EFUSE on a fake transport to the RF
 * registers, and the antenna map of the TX path. The RF gain-trim table sits
 * behind two registers (index 0x33, value 0x3f, open while 0xee[19] is set), so
 * the fake keeps what lands in it. */
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>

#include "jaguar3/HalJaguar3.h"
#include "logger.h"

using namespace devourer;

namespace {

int g_fail = 0;
void expect(bool ok, const char *what) {
  if (ok)
    return;
  ++g_fail;
  std::printf("FAIL %s\n", what);
}

struct FakeTransport final : ITransport {
  std::map<int, uint32_t> dw; /* by aligned address */
  std::map<int, uint8_t> efuse;
  std::map<uint32_t, uint32_t> table[2]; /* the gain-trim table per path */
  int answers = 1000, reads = 0; /* EFUSE reads until it stops answering */

  bool is_usb() const override { return false; }
  uint32_t rf(int p, int a) { return dw[(p ? 0x4c00 : 0x3c00) + (a << 2)]; }
  uint32_t read32(uint16_t a) override { return dw[a & ~3] >> (8 * (a & 3)); }
  uint16_t read16(uint16_t a) override { return static_cast<uint16_t>(read32(a)); }
  uint8_t read8(uint16_t a) override { return static_cast<uint8_t>(read32(a)); }
  bool write32(uint16_t a, uint32_t v) override {
    dw[a] = v;
    for (int p = 0; p < 2; ++p)
      if (a == (p ? 0x4c00 : 0x3c00) + (0x3f << 2) && (rf(p, 0xee) >> 19 & 1))
        table[p][rf(p, 0x33)] = v;
    return true;
  }
  bool write8(uint16_t a, uint8_t v) override {
    const int s = 8 * (a & 3);
    uint32_t &d = dw[a & ~3];
    d = (d & ~(0xFFu << s)) | static_cast<uint32_t>(v) << s;
    if (a == 0x33 && !(v & 0x80)) { /* EFUSE_CTRL: a read, done at once */
      const int at = static_cast<int>(d >> 8 & 0x3ff);
      if (++reads > answers)
        return true;
      d = (d & ~0xFFu) | (efuse.count(at) ? efuse[at] : 0xFFu) | 0x80000000u;
    }
    return true;
  }
  bool write16(uint16_t a, uint16_t v) override {
    return write8(a, static_cast<uint8_t>(v)) &&
           write8(static_cast<uint16_t>(a + 1), static_cast<uint8_t>(v >> 8));
  }
  bool write_bytes(uint16_t, const uint8_t *, size_t) override { return true; }
  bool tx_async(uint8_t, uint8_t *, size_t, unsigned) override { return true; }
  int tx_sync(uint8_t, uint8_t *, size_t n, int) override {
    return static_cast<int>(n);
  }
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &) override {}
};

struct Rig {
  std::shared_ptr<FakeTransport> t = std::make_shared<FakeTransport>();
  Logger_t log = std::make_shared<Logger>();
  DeviceConfig cfg;
  Rig() { /* what the RF table leaves, with bits a trim must not touch */
    t->dw[0x3c00 + (0x60 << 2)] = 0x55abc;
    t->dw[0x4c00 + (0x60 << 2)] = 0x55abc;
    t->dw[0x0a70] = 0xabcd0000;
  }
  void run(jaguar3::ChipVariant v) {
    jaguar3::HalJaguar3 hal(RtlAdapter(t, log, cfg), log, v, cfg);
    hal.config_tx_trim_8822c();
  }
};

} // namespace

int main() {
  using jaguar3::ChipVariant;
  {
    Rig r;
    r.t->efuse = {{0x1d4, 0x21}, {0x1ee, 0x43}, {0x1d2, 0x65}, /* 2.4 GHz B|A */
                  {0x1ec, 0xe7}, {0x1e8, 0x08}, {0x1e4, 0x09}, {0x1e0, 0x0a},
                  {0x1dc, 0x1b}, /* 5 GHz A, the first with bits over [4:0] */
                  {0x1eb, 0x11}, {0x1e7, 0xff}, {0x1e3, 0x13}, {0x1df, 0x14},
                  {0x1db, 0x15}, /* B, the second not programmed */
                  {0x1d6, 0xf2}, {0x1d5, 0x04}, {0x1d8, 0x04}, {0x1d7, 0x00}};
    r.run(ChipVariant::C8822C);
    const uint32_t a[15] = {1, 3, 5, 5, 7, 8, 9, 10, 27, 7, 8, 9, 10, 27, 27};
    const uint32_t b[15] = {2, 4, 6, 6, 17, 0, 19, 20, 21, 17, 0, 19, 20, 21, 21};
    bool ok = r.t->table[0].size() == 15 && r.t->table[1].size() == 15;
    for (uint32_t i = 0; i < 15; ++i)
      ok = ok && r.t->table[0][i] == a[i] && r.t->table[1][i] == b[i];
    expect(ok, "the gain-trim table");
    expect(!(r.t->rf(0, 0xee) >> 19 & 1) && !(r.t->rf(1, 0xee) >> 19 & 1),
           "the gain-trim table is closed again");
    expect(r.t->rf(0, 0x60) == 0x42abc, "path A's PA bias");
    expect(r.t->rf(1, 0x60) == 0x04abc, "path B's PA bias");
    expect(r.t->dw[0x0a70] == 0xabcd03ff, "the pre-distorter's low rates");
  }
  {
    Rig r; /* path A's 2.4 GHz bias missing: none; no gain byte: no gain trim */
    r.t->efuse = {{0x1d5, 0x04}, {0x1d8, 0x04}, {0x1d7, 0x04}};
    r.run(ChipVariant::C8822C);
    expect(r.t->table[0].empty() && r.t->table[1].empty(), "no gain trim");
    expect(r.t->rf(0, 0x60) == 0x55abc && r.t->rf(1, 0x60) == 0x55abc,
           "no PA bias");
  }
  {
    Rig r; /* one missing 5 GHz bias leaves the table's value */
    r.t->efuse = {{0x1d6, 0x02}, {0x1d5, 0x04}, {0x1d8, 0x04}};
    r.run(ChipVariant::C8822C);
    expect(r.t->rf(1, 0x60) == 0x54abc, "a missing 5 GHz bias");
  }
  {
    Rig r; /* an EFUSE that stops half way: no trim, and one wait for it */
    r.t->efuse = {{0x1d4, 0x21}, {0x1ee, 0x43}, {0x1d6, 0x02}, {0x1d8, 0x04}};
    r.t->answers = 2;
    r.run(ChipVariant::C8822C);
    expect(r.t->reads == 3, "no read after the first that failed");
    expect(r.t->table[0].empty() && r.t->table[1].empty() &&
               r.t->rf(0, 0x60) == 0x55abc && r.t->rf(1, 0x60) == 0x55abc,
           "no trim from an EFUSE that does not answer");
  }
  {
    Rig r;
    r.t->efuse = {{0x1d4, 0x21}, {0x1d6, 0x02}};
    r.run(ChipVariant::C8822E);
    expect(r.t->table[0].empty() && r.t->table[1].empty() &&
               r.t->rf(0, 0x60) == 0x55abc && r.t->rf(1, 0x60) == 0x55abc &&
               r.t->dw[0x0a70] == 0xabcd0000,
           "nothing written on the 8822E");
  }
  for (const int k : {0, 1, 2}) { /* two streams on both antennas, 8822C 2T2R */
    const bool two = k != 1, eu = k == 2, c = k == 0;
    Rig r;
    r.t->dw[0x0820] = 0x11111111;
    r.t->dw[0x1e2c] = 0xe4e40000;
    jaguar3::HalJaguar3 hal(RtlAdapter(r.t, r.log, r.cfg), r.log,
                            eu ? ChipVariant::C8822E : ChipVariant::C8822C, r.cfg);
    r.t->dw[0x00f0] = two ? 1u << 27 : 0; /* REG_SYS_CFG1: 2T2R */
    hal.read_chip_version();
    hal.config_tx_path_8822c();
    expect(r.t->dw[0x0820] == (c ? 0x11111131u : 0x11111111u) &&
               r.t->dw[0x1e2c] == (c ? 0xe4e40400u : 0xe4e40000u),
           c ? "the 8822C's antenna map" : "a one-antenna part or an 8822E keeps its map");
  }
  std::printf("jaguar3_trim_8822c_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
