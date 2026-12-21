// Headless guard for the select and window transfer status.
#include <cstdint>
#include <cstdio>
#include <optional>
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
  std::vector<std::optional<uint32_t>> reads;
  size_t s = 0, r = 0;
  bool run(uint32_t addr, uint32_t &out) {
    return kestrel::try_read_indirect(
        addr, out, [&](uint32_t) { return selects.at(s++); },
        [&](uint32_t &word) {
          const auto value = reads.at(r++);
          word = value.value_or(0xffffffffu);
          return value.has_value();
        });
  }
};

} // namespace

int main() {
  const uint32_t a = 0x18840000u + 63u * 32u + 24u;
  uint32_t out = 0;
  {
    Fake f{{true}, {0x12345678u}};
    expect_true("plain word", f.run(a, out) && out == 0x12345678u);
  }
  {
    Fake f{{false}, {}};
    expect_true("failed select", !f.run(a, out));
  }
  {
    Fake f{{true, true}, {std::nullopt, 0x1000u}};
    expect_true("retry succeeds", f.run(a, out) && out == 0x1000u);
  }
  {
    Fake f{{true, true}, {std::nullopt, std::nullopt}};
    expect_true("two failed transfers leave output intact",
                !f.run(a, out) && out == 0x1000u);
  }
  {
    Fake f{{true}, {0xffffffffu}};
    expect_true("confirmed all ones", f.run(a, out) && out == 0xffffffffu);
  }
  {
    Fake f{{true, false}, {std::nullopt}};
    expect_true("failed re-select", !f.run(a, out));
  }
  if (failures == 0)
    std::printf("kestrel_indirect_read: ok\n");
  return failures == 0 ? 0 : 1;
}
