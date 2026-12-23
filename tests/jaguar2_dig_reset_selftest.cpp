/* What the driver writes to an 8822B again and again on its own - dig_step()'s
 * counter reset and gain, and the thermal tracker's two fields - against a chip whose register writes can
 * go wrong: the register takes the answer of the control read before instead of
 * the value sent, and no error is reported. Seen on an RTL8812BU: 0x9a4 took
 * 0x990's 0x2710c350 and TX was silent until the next init (0x9a4[31] is the
 * DAC clock select).
 *
 * Every write of the steps goes wrong in turn. The bits outside the five bytes
 * written must never change, the step after must put the three reset bytes right
 * and both paths on one gain, and the gain must get back to where it belongs.
 * Silicon behaviour is not covered here. */
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <vector>

#include "RtlAdapter.h"
#include "jaguar2/HalJaguar2.h"
#include "jaguar2/Halrf8822b.h"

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
  std::vector<uint32_t> v9a4, va2c, vb58, vc50, ve50; /* each after every write */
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
  bool fixed_e50 = false;
  bool put(uint16_t a, uint32_t v, int n) {
    if (fixed_e50 && a == 0xe50) {
      writes++;
      return true;
    }
    set(a, writes++ == wrong_at ? last : v, n);
    v9a4.push_back(get(0x9a4, 4));
    va2c.push_back(get(0xa2c, 4));
    vb58.push_back(get(0xb58, 4));
    vc50.push_back(get(0xc50, 4));
    ve50.push_back(get(0xe50, 4));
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
constexpr uint32_t k9a4 = 0x80000088, kA2c = 0x00928000, kB58 = 0xe0008208,
                   kGain = 0x5a5a5a00; /* the upper bits are made up */

/* The thermal tracker, its meter going up and down: a wrong write must not get
 * past the byte and the half-word written, and the next tick must put it right
 * although nothing moved. */
void thermal(const std::shared_ptr<Logger> &logger) {
  constexpr uint16_t kReg[4] = {0xc94, 0xe94, 0xc1c, 0xe1c};
  constexpr uint32_t kTable[4] = {0x01000100, 0x01000100, 0x40040053, 0x40040053};
  constexpr uint32_t kField[4] = {0x3e000000, 0x3e000000, 0xffe00000, 0xffe00000};
  constexpr uint32_t kReach[4] = {0xff000000, 0xff000000, 0xffff0000, 0xffff0000};
  uint32_t right[4] = {};
  int writes = 0;
  for (int ofdm : {30, 60}) /* headroom for the TXAGC field, and little of it */
    for (uint32_t before : {0x2710c350u, 0xffffffffu, 0u})
      for (int wrong = -1; wrong < 40; wrong++) {
        auto regs = std::make_shared<FaultyRegs>();
        for (int i = 0; i < 4; i++)
          regs->set(kReg[i], kTable[i], 4);
        jaguar2::Halrf8822b rf(RtlAdapter(regs, logger), logger, 1, true);
        const auto tick = [&](uint32_t meter) {
          regs->set(0x2908, meter << 10, 4); /* RF 0x42[15:10], path A */
          rf.pwr_track(ofdm);
          for (int i = 0; i < 4; i++)
            CHECK(((regs->get(kReg[i], 4) ^ kTable[i]) & ~kReach[i]) == 0);
        };
        rf.set_pwr_track_ctx(30, 36);
        regs->last = before;
        regs->wrong_at = wrong;
        for (int i = 0; i < 12; i++)
          tick(i / 4 % 2 ? 30 : 50);
        writes = std::max(writes, regs->writes);
        regs->wrong_at = -1;
        for (int i = 0; i < 4; i++)
          tick(50);
        for (int i = 0; i < 4; i++) {
          const uint32_t v = regs->get(kReg[i], 4);
          if (wrong < 0)
            right[i] = v;
          CHECK(v == right[i] && ((v ^ kTable[i]) & ~kField[i]) == 0);
        }
        CHECK(right[0] != kTable[0] || right[2] != kTable[2]); /* it tracks */
        const int steady = regs->writes;
        tick(50);
        CHECK(regs->writes == steady); /* nothing to do, nothing written */
        regs->wrong_at = steady; /* the last write of a move goes wrong ... */
        tick(30);
        regs->wrong_at = -1;
        tick(30);
        tick(30);
        tick(30);
        regs->set(kReg[3], 0xffff0053, 4); /* ... or was: nothing moves now */
        tick(30);
        CHECK(((regs->get(kReg[3], 4) ^ kTable[3]) & ~kField[3]) == 0);
      }
  CHECK(writes > 0 && writes < 40);
}

} // namespace

int main() {
  auto logger = std::make_shared<Logger>();
  int writes = 0;
  /* 0x990's value while linked, all ones and zeros: what a read before may
   * have answered, this thread's or another's. */
  for (bool two : {true, false}) /* 2T2R or not */
  for (uint32_t start : {0x1eu, 0x30u}) /* the gain: near the floor, or not */
  for (uint32_t before : {0x2710c350u, 0xffffffffu, 0u})
    for (int wrong = -1; wrong < 40; wrong++) {
      auto regs = std::make_shared<FaultyRegs>();
      regs->set(0x9a4, k9a4, 4);
      regs->set(0xa2c, kA2c, 4);
      regs->set(0xb58, kB58, 4);
      regs->set(0xc50, kGain | start, 4);
      regs->set(0xe50, kGain | start, 4);
      regs->last = before;
      regs->wrong_at = wrong;
      jaguar2::HalJaguar2 hal(RtlAdapter(regs, logger), logger);
      regs->set(0xf0, two ? 1u << 27 : 0, 4);
      hal.read_chip_version();
      if (!two) /* its 0xe50 need not hold a gain: not to be chased */
        regs->fixed_e50 = true;
      hal.dig_step();
      hal.dig_step();
      writes = std::max(writes, regs->writes);
      regs->wrong_at = -1;
      hal.dig_step(); /* one clean step */
      CHECK(regs->get(0x9a4, 4) == k9a4);
      CHECK(regs->get(0xa2c, 4) == kA2c);
      CHECK(regs->get(0xb58, 4) == kB58);
      CHECK(!two || regs->get(0xc50, 4) == regs->get(0xe50, 4));
      for (int i = 0; i < 20; i++) /* no false alarms: down to the floor */
        hal.dig_step();
      CHECK(regs->get(0xc50, 4) == ((kGain & ~0xffu) | 0x1c));
      CHECK(!two || regs->get(0xe50, 4) == ((kGain & ~0xffu) | 0x1c));
      const int steady = regs->writes;
      hal.dig_step(); /* on its gain: the reset's six writes and no more */
      CHECK(regs->writes == steady + 6);
      for (const auto *h : {&regs->vc50, &regs->ve50})
        for (uint32_t v : *h)
          CHECK(((v ^ kGain) & ~0xffu) == 0);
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
        CHECK(flips(regs->v9a4, k9a4, 1u << 17) == 48);
        CHECK(flips(regs->va2c, kA2c, 1u << 15) == 48);
        CHECK(flips(regs->vb58, kB58, 1u) == 48);
      }
    }
  CHECK(writes > 0 && writes < 40); /* so every write had its turn */
  thermal(logger);
  std::printf("jaguar2_dig_reset: %s\n", failures ? "FAILED" : "ok");
  return failures ? 1 : 0;
}
