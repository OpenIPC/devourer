// Headless guard for kestrel::try_read_indirect, the all-ones rule behind
// HalKestrel::try_read_mac_mem32: one failed read must never pass as data,
// and a real all-ones word passes only with the select read back.
#include <cstdint>
#include <cstdio>
#include <vector>

#include "kestrel/KestrelIndirectRead.h"

namespace {

int failures = 0;

void expect_true(const char *what, bool v) {
  if (!v) {
    std::printf("FAIL %s\n", what);
    ++failures;
  }
}

struct Fake {
  std::vector<bool> selects;    // result of each select, in order
  std::vector<uint32_t> reads;  // value of each window read, in order
  uint32_t select_reg = 0;      // what the select register reads back
  size_t s = 0, r = 0;
  bool run(uint32_t addr, uint32_t &out) {
    return kestrel::try_read_indirect(
        addr, out, [&](uint32_t) { return selects.at(s++); },
        [&] { return reads.at(r++); }, [&] { return select_reg; });
  }
};

} // namespace

int main() {
  const uint32_t a = 0x18840000u + 63u * 32u + 24u;
  uint32_t out = 0;
  {
    Fake f{{true}, {0x12345678u}, 0};
    expect_true("plain word passes", f.run(a, out) && out == 0x12345678u);
    expect_true("plain word: one read", f.r == 1);
  }
  {
    Fake f{{false}, {}, a};
    expect_true("failed select refused", !f.run(a, out));
  }
  {
    Fake f{{true, true}, {0xFFFFFFFFu, 0x00001000u}, 0};
    expect_true("failed first read, real second word passes",
                f.run(a, out) && out == 0x00001000u);
  }
  {
    Fake f{{true, true}, {0xFFFFFFFFu, 0xFFFFFFFFu}, a};
    expect_true("two all-ones reads + select read back pass",
                f.run(a, out) && out == 0xFFFFFFFFu);
  }
  {
    Fake f{{true, true}, {0xFFFFFFFFu, 0xFFFFFFFFu}, 0xFFFFFFFFu};
    expect_true("two all-ones reads, select reads all ones: refused",
                !f.run(a, out));
  }
  {
    Fake f{{true, true}, {0xFFFFFFFFu, 0xFFFFFFFFu}, a + 4};
    expect_true("two all-ones reads, select moved: refused", !f.run(a, out));
  }
  {
    Fake f{{true, false}, {0xFFFFFFFFu}, a};
    expect_true("all-ones then failed re-select refused", !f.run(a, out));
  }
  if (failures == 0)
    std::printf("kestrel_indirect_read: ok\n");
  return failures == 0 ? 0 : 1;
}
