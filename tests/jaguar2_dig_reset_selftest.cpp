/* HalJaguar2::dig_step's counter reset against a chip whose register writes can
 * go wrong: the register takes the answer of the control read before instead of
 * the value sent, and no error is reported. Seen on an RTL8812BU: 0x9a4 took
 * 0x990's 0x2710c350 and TX was silent until the next init (0x9a4[31] is the
 * DAC clock select).
 *
 * Every write of the steps goes wrong in turn. The bits outside the three bytes
 * written must never change, and the step after must put the bytes right.
 * Silicon behaviour is not covered here. */
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <vector>

#include "RtlAdapter.h"
#include "jaguar2/HalJaguar2.h"

static int failures = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                              \
    }                                                                          \
  } while (0)

namespace {

class FaultyRegs final : public devourer::ITransport {
public:
  std::map<uint16_t, uint8_t> mem;
  std::vector<uint32_t> v9a4, va2c, vb58; /* each after every write */
  int writes = 0, wrong_at = -1; /* the write that stores `last` */
  uint32_t last = 0; /* what it stores: the answer of a read before */

  uint32_t get(uint16_t a, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++)
      v |= static_cast<uint32_t>(mem[static_cast<uint16_t>(a + i)]) << (8 * i);
    return v;
  }
  void set(uint16_t a, uint32_t v, int n) {
    for (int i = 0; i < n; i++)
      mem[static_cast<uint16_t>(a + i)] = static_cast<uint8_t>(v >> (8 * i));
  }
  uint32_t read(uint16_t a, int n) { return get(a, n); }
  bool put(uint16_t a, uint32_t v, int n) {
    set(a, writes++ == wrong_at ? last : v, n);
    v9a4.push_back(get(0x9a4, 4));
    va2c.push_back(get(0xa2c, 4));
    vb58.push_back(get(0xb58, 4));
    return true;
  }
  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override { return static_cast<uint8_t>(read(a, 1)); }
  uint16_t read16(uint16_t a) override { return static_cast<uint16_t>(read(a, 2)); }
  uint32_t read32(uint16_t a) override { return read(a, 4); }
  bool write8(uint16_t a, uint8_t v) override { return put(a, v, 1); }
  bool write16(uint16_t a, uint16_t v) override { return put(a, v, 2); }
  bool write32(uint16_t a, uint32_t v) override { return put(a, v, 4); }
  bool write_bytes(uint16_t, const uint8_t *, size_t) override { return true; }
  bool tx_async(uint8_t, uint8_t *, size_t, unsigned) override { return true; }
  int tx_sync(uint8_t, uint8_t *, size_t len, int) override {
    return static_cast<int>(len);
  }
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &) override {}
};

/* The values a healthy 8812BU has while linked. */
constexpr uint32_t k9a4 = 0x80000088, kA2c = 0x00928000, kB58 = 0xe0008208;

} // namespace

int main() {
  auto logger = std::make_shared<Logger>();
  int writes = 0;
  /* 0x990's value while linked, all ones and zeros: what a read before may
   * have answered, this thread's or another's. */
  for (uint32_t before : {0x2710c350u, 0xffffffffu, 0u})
    for (int wrong = -1; wrong < 40; wrong++) {
      auto regs = std::make_shared<FaultyRegs>();
      regs->set(0x9a4, k9a4, 4);
      regs->set(0xa2c, kA2c, 4);
      regs->set(0xb58, kB58, 4);
      regs->set(0xc50, 0x1c, 4);
      regs->set(0xe50, 0x1c, 4);
      regs->last = before;
      regs->wrong_at = wrong;
      jaguar2::HalJaguar2 hal(RtlAdapter(regs, logger), logger);
      hal.dig_step();
      hal.dig_step();
      writes = regs->writes;
      regs->wrong_at = -1;
      hal.dig_step(); /* one clean step */
      CHECK(regs->get(0x9a4, 4) == k9a4);
      CHECK(regs->get(0xa2c, 4) == kA2c);
      CHECK(regs->get(0xb58, 4) == kB58);
      for (uint32_t v : regs->v9a4)
        CHECK(((v ^ k9a4) & ~0x00ff0000u) == 0);
      for (uint32_t v : regs->va2c)
        CHECK(((v ^ kA2c) & ~0x0000ff00u) == 0);
      for (uint32_t v : regs->vb58)
        CHECK(((v ^ kB58) & ~0x000000ffu) == 0);
      if (wrong < 0) { /* it still resets: each bit there and back, each step */
        const auto flips = [](const std::vector<uint32_t> &h, uint32_t v, uint32_t bit) {
          int n = 0;
          for (uint32_t x : h) {
            n += ((x ^ v) & bit) != 0;
            v = x;
          }
          return n;
        };
        CHECK(flips(regs->v9a4, k9a4, 1u << 17) == 6);
        CHECK(flips(regs->va2c, kA2c, 1u << 15) == 6);
        CHECK(flips(regs->vb58, kB58, 1u) == 6);
      }
    }
  CHECK(writes > 0 && writes < 40); /* so every write had its turn */
  std::printf("jaguar2_dig_reset: %s\n", failures ? "FAILED" : "ok");
  return failures ? 1 : 0;
}
