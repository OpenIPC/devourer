/* WritePrime against the worst chip there can be: EVERY register write stores
 * the data of the control transfer before it (an RTL8812BU does so now and
 * then, with traffic). With the scratch write each register still gets its own
 * value, also with other threads reading and writing; without it, none does.
 * Whether silicon behaves like this model is not covered here. */
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include "WritePrime.h"

static int failures = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                              \
    }                                                                          \
  } while (0)

namespace {

constexpr uint16_t kScratch = 0x11F0;

struct Chip {
  std::mutex mu; /* one transfer at a time, as on EP0 */
  std::map<uint32_t, uint32_t> reg;
  uint32_t last = 0xdeadbeef; /* what the transfer before carried */
  long xfers = 0;
  int fail_at = -1; /* a register whose writes fail */

  int out(uint16_t v, uint16_t i, void *d, size_t n) {
    std::lock_guard<std::mutex> lk(mu);
    xfers++;
    if (v == fail_at)
      return -9;
    uint32_t sent = 0;
    if (n <= 4)
      std::memcpy(&sent, d, n);
    const uint32_t mask = n >= 4 ? ~0u : (1u << (8 * n)) - 1;
    uint32_t &r = reg[(static_cast<uint32_t>(i) << 16) | v];
    r = (r & ~mask) | (last & mask);
    last = sent;
    return static_cast<int>(n);
  }
  int in(uint16_t v, uint16_t i, void *d, size_t n) {
    std::lock_guard<std::mutex> lk(mu);
    xfers++;
    last = reg[(static_cast<uint32_t>(i) << 16) | v];
    std::memcpy(d, &last, n);
    return static_cast<int>(n);
  }
};

struct Bus {
  Chip chip;
  devourer::WritePrime prime;
  int write(uint32_t a, uint32_t v, size_t n) {
    return prime.write(static_cast<uint16_t>(a), static_cast<uint16_t>(a >> 16),
                       &v, n, [this](uint16_t x, uint16_t i, void *d, size_t l) {
                         return chip.out(x, i, d, l);
                       });
  }
  uint32_t read(uint32_t a) {
    uint32_t v = 0;
    prime.read(static_cast<uint16_t>(a), static_cast<uint16_t>(a >> 16), &v, 4,
               [this](uint16_t x, uint16_t i, void *d, size_t l) {
                 return chip.in(x, i, d, l);
               });
    return v;
  }
};

} // namespace

int main() {
  { /* off: the fault is there, and nothing is added */
    Bus b;
    CHECK(b.write(0x9a4, 0x80000088, 4) == 4);
    CHECK(b.chip.xfers == 1);
    CHECK(b.read(0x9a4) != 0x80000088);
  }
  { /* on: each width, and the address above 16 bits; one transfer more */
    Bus b;
    b.prime.set_scratch(kScratch);
    CHECK(b.write(0x9a4, 0x80000088, 4) == 4);
    CHECK(b.chip.xfers == 2);
    CHECK(b.read(0x9a4) == 0x80000088);
    CHECK(b.write(0x9a4, 0x5a, 1) == 1 && b.read(0x9a4) == 0x8000005a);
    CHECK(b.write(0x9a4, 0x1234, 2) == 2 && b.read(0x9a4) == 0x80001234);
    CHECK(b.write(0x109a4, 7, 4) == 4 && b.read(0x109a4) == 7);
    CHECK(b.read(0x9a4) == 0x80001234);
    /* a block longer than a register goes as it is */
    uint8_t block[16] = {};
    const long before = b.chip.xfers;
    CHECK(b.prime.write(0x1000, 0, block, sizeof(block),
                        [&](uint16_t x, uint16_t i, void *d, size_t l) {
                          return b.chip.out(x, i, d, l);
                        }) == 16);
    CHECK(b.chip.xfers == before + 1);
    /* the caller gets the result of its own write, not the scratch one's */
    b.chip.fail_at = 0x9a4;
    CHECK(b.write(0x9a4, 1, 4) == -9);
    b.chip.fail_at = kScratch;
    CHECK(b.write(0xa2c, 1, 4) == 4);
    /* and off again */
    b.chip.fail_at = -1;
    b.prime.set_scratch(0);
    const long off = b.chip.xfers;
    b.write(0xa2c, 2, 4);
    CHECK(b.chip.xfers == off + 1);
  }
  { /* four threads, each with its own register, reading in between */
    Bus b;
    b.prime.set_scratch(kScratch);
    std::vector<std::thread> t;
    std::vector<long> wrong(4);
    for (uint32_t id = 0; id < 4; id++)
      t.emplace_back([&, id] {
        for (uint32_t k = 1; k <= 20000; k++) {
          const uint32_t v = (id << 28) | k;
          b.write(0x800 + 4 * id, v, 4);
          wrong[id] += b.read(0x800 + 4 * id) != v;
        }
      });
    for (auto &x : t)
      x.join();
    for (long n : wrong)
      CHECK(n == 0);
  }
  { /* a transfer whose wait runs a callback that touches a register: it goes
       straight through (libusb refuses it there), and does not hang */
    devourer::WritePrime p;
    p.set_scratch(kScratch);
    uint32_t v = 1;
    int inner = 0;
    auto busy = [](uint16_t, uint16_t, void *, size_t) { return -6; };
    const int outer = p.read(0x838, 0, &v, 4, [&](uint16_t, uint16_t, void *, size_t) {
      devourer::WritePrime::InCallback cb;
      inner += p.read(0x9a4, 0, &v, 4, busy);
      inner += p.write(0x9a4, 0, &v, 4, busy);
      return 4;
    });
    CHECK(outer == 4 && inner == -12);
    Bus b; /* and the thread is protected again afterwards */
    b.prime.set_scratch(kScratch);
    b.write(0x9a4, 5, 4);
    CHECK(b.chip.xfers == 2);
  }
  { /* turns in order: one thread holds its turn while a second asks, then asks
       again itself. The second goes first, every time. */
    int second_first = 0;
    for (int round = 0; round < 20; round++) {
      devourer::WritePrime p;
      p.set_scratch(kScratch);
      std::atomic<bool> held{false};
      std::atomic<int> order{0};
      int again = 0, second = 0;
      std::thread t([&] {
        while (!held)
          std::this_thread::yield();
        uint32_t x = 0;
        p.read(0x9a4, 0, &x, 4, [&](uint16_t, uint16_t, void *, size_t) {
          second = ++order;
          return 4;
        });
      });
      uint32_t v = 0;
      p.read(0x838, 0, &v, 4, [&](uint16_t, uint16_t, void *, size_t) {
        held = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        return 4;
      });
      p.read(0x838, 0, &v, 4, [&](uint16_t, uint16_t, void *, size_t) {
        again = ++order;
        return 4;
      });
      t.join();
      second_first += second < again;
    }
    /* A second thread that a loaded machine wakes too late asks last; a plain
     * mutex lets the first thread in again nearly every time. */
    CHECK(second_first >= 15);
  }
  std::printf("write_prime: %s\n", failures ? "FAILED" : "ok");
  return failures ? 1 : 0;
}
