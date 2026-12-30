/* The RTL8822C's RX DC-offset calibration on a register file: each path gets one
 * pulse of RF 0x92[0], 1 ms at least, while its 3-wire is off and the RF is in RX
 * at the lowest gain; and after a transfer that fails, a second run ends as the
 * first would have, the 3-wire on. Silicon is not covered here. */
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <stdexcept>
#include <vector>

#include "jaguar3/Halrf8822c.h"
#include "logger.h"

namespace {

using Clock = std::chrono::steady_clock;

int failures = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                              \
    }                                                                          \
  } while (0)

class Chip final : public devourer::ITransport {
public:
  std::vector<uint8_t> reg = std::vector<uint8_t>(65536 + 8, 0);
  int pulses[2] = {0, 0};
  int fail_at = -1; /* the access that throws, counted from 0 */
  int accesses = 0;
  int igi_moves = 0; /* writes of 0x1d70 that change it */

  uint32_t get(uint16_t a, int n = 4) const {
    uint32_t v = 0;
    for (int i = 0; i < n; i++)
      v |= static_cast<uint32_t>(reg[a + i]) << (8 * i);
    return v;
  }
  void set(uint16_t a, uint32_t v, int n = 4) {
    for (int i = 0; i < n; i++)
      reg[a + i] = static_cast<uint8_t>(v >> (8 * i));
  }

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override { return static_cast<uint8_t>(read(a, 1)); }
  uint16_t read16(uint16_t a) override { return static_cast<uint16_t>(read(a, 2)); }
  uint32_t read32(uint16_t a) override { return read(a, 4); }
  bool write8(uint16_t a, uint8_t v) override { return write(a, v, 1); }
  bool write16(uint16_t a, uint16_t v) override { return write(a, v, 2); }
  bool write32(uint16_t a, uint32_t v) override { return write(a, v, 4); }
  bool write_bytes(uint16_t, const uint8_t *, size_t) override { return true; }
  bool tx_async(uint8_t, uint8_t *, size_t, unsigned) override { return true; }
  int tx_sync(uint8_t, uint8_t *, size_t n, int) override {
    return static_cast<int>(n);
  }
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &) override {}

private:
  Clock::time_point _up[2];

  void count() {
    if (accesses++ == fail_at)
      throw std::runtime_error("transfer failed");
  }
  uint32_t read(uint16_t a, int n) {
    count();
    return get(a, n);
  }
  bool write(uint16_t a, uint32_t v, int n) {
    count();
    const int port = a == 0x1808 ? 0 : a == 0x4108 ? 1 : -1;
    if (port >= 0) { /* RF 0x00 goes by this port only: address, data */
      if (((v >> 20) & 0xff) == 0)
        set(port ? 0x4c00 : 0x3c00, v & 0xfffff);
      return true;
    }
    const int path = a == 0x3c00 + 0x92 * 4 ? 0 : a == 0x4c00 + 0x92 * 4 ? 1 : -1;
    if (path >= 0) {
      const bool was = get(a) & 1, is = v & 1;
      CHECK((v & ~1u) == 0x84800);
      if (!was && is) {
        _up[path] = Clock::now();
        CHECK((get(path ? 0x410c : 0x180c) & 3) == 0);
        CHECK(get(path ? 0x4c00 : 0x3c00) == 0x30000);
      }
      if (was && !is) {
        CHECK(Clock::now() - _up[path] >= std::chrono::milliseconds(1));
        pulses[path]++;
      }
    }
    if (a == 0x1d70)
      igi_moves += get(a) != v;
    set(a, v, n);
    return true;
  }
};

/* what a bring-up leaves in the registers the calibration borrows */
const struct { uint16_t reg; uint32_t v; } kBorrowed[] = {
    {0x180c, 0x17f40063}, {0x410c, 0x17f40063}, {0x1d70, 0x20202020}};

std::shared_ptr<Chip> make_chip() {
  auto chip = std::make_shared<Chip>();
  for (const auto &b : kBorrowed)
    chip->set(b.reg, b.v);
  chip->set(0x3c00, 0x31e20);
  chip->set(0x4c00, 0x31e20);
  return chip;
}
bool borrowed_is_back(const Chip &chip) {
  for (const auto &b : kBorrowed)
    if (chip.get(b.reg) != b.v)
      return false;
  return true;
}

} // namespace

int main() {
  auto log = std::make_shared<Logger>();
  log->set_level(Logger::Level::Silent);

  auto chip = make_chip();
  jaguar3::Halrf8822c(RtlAdapter(chip, log), log).rx_dc_calibrate();
  CHECK(chip->pulses[0] == 1 && chip->pulses[1] == 1);
  CHECK(borrowed_is_back(*chip));
  CHECK(chip->get(0x3c00) == 0x3ffff && chip->get(0x4c00) == 0x3ffff);
  CHECK(chip->igi_moves == 2); /* away and back: the AGC takes over again */
  const int all = chip->accesses;

  /* A transfer that fails anywhere throws, and the retry puts things right. */
  for (int at = 0; at < all; at++) {
    chip = make_chip();
    chip->fail_at = at;
    bool threw = false;
    try {
      jaguar3::Halrf8822c(RtlAdapter(chip, log), log).rx_dc_calibrate();
    } catch (const std::exception &) {
      threw = true;
    }
    CHECK(threw);
    CHECK((chip->get(0x180c) & 3) == 3 && (chip->get(0x410c) & 3) == 3);
    chip->fail_at = -1; /* as HalJaguar3 does: again */
    jaguar3::Halrf8822c(RtlAdapter(chip, log), log).rx_dc_calibrate();
    if (at < all - 1) /* the last access puts the IGI back: see restore() */
      CHECK(borrowed_is_back(*chip));
    CHECK(chip->get(0x180c) == 0x17f40063 && chip->get(0x410c) == 0x17f40063);
  }
  if (failures == 0)
    std::printf("jaguar3_rx_dc_cal: ok (%d accesses)\n", all);
  return failures ? 1 : 0;
}
