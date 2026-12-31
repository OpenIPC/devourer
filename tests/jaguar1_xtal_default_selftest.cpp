/* Jaguar1: the crystal code is known only from a valid EFUSE map. The fake
 * serves the EFUSE's bytes; the values are made up. */
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <vector>

#include "jaguar1/EepromManager.h"
#include "logger.h"

namespace {

struct FakeTransport final : devourer::ITransport {
  std::map<int, uint8_t> reg;
  std::vector<uint8_t> efuse; /* physical */

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override { return reg[a]; }
  uint16_t read16(uint16_t a) override {
    return static_cast<uint16_t>(read8(a) | read8(static_cast<uint16_t>(a + 1)) << 8);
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
};

/* One word of the logical map in the chip's packed layout. */
void word(std::vector<uint8_t> &e, int offset, uint8_t lo, uint8_t hi) {
  const int n = offset >> 3;
  e.push_back(static_cast<uint8_t>((n & 7) << 5 | 0x0F)); /* extended header */
  e.push_back(static_cast<uint8_t>((n & 0x78) << 1 | (0x0F & ~(1 << (offset >> 1 & 3)))));
  e.push_back(lo);
  e.push_back(hi);
}

int fails = 0;

void expect(const char *what, bool id, int xtal, bool known, int code) {
  auto t = std::make_shared<FakeTransport>();
  t->reg[0x0A] = 0x20; /* REG_9346CR: the autoload went well */
  if (id)
    word(t->efuse, 0, 0x29, 0x81);
  if (xtal >= 0)
    word(t->efuse, 0xB8, 0xFF, static_cast<uint8_t>(xtal));
  auto log = std::make_shared<Logger>();
  devourer::DeviceConfig cfg;
  EepromManager m(RtlAdapter(t, log, cfg), log, cfg);
  if (m.crystal_cap_known == known && m.crystal_cap == code)
    return;
  ++fails;
  std::printf("FAIL %s: code 0x%02x, known %d\n", what, m.crystal_cap,
              m.crystal_cap_known);
}

} // namespace

int main() {
  expect("a valid map", true, 0x17, true, 0x17);
  expect("a valid map without a code", true, -1, true, 0x20);
  expect("no EEPROM ID", false, 0x17, false, 0x20);
  expect("an empty EFUSE", false, -1, false, 0x20);
  if (!fails)
    std::puts("jaguar1_xtal_default: ok");
  return fails ? 1 : 0;
}
