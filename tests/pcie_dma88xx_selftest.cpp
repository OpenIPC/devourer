/* The 88xx PCIe rings on a register file in memory. The test plays the chip's
 * index (the upper half of the queue's index register), so it can hold a frame
 * in the TX ring and fill the RX one. Pins what a send reports: false only for
 * a frame that was not queued, and that a queued frame's bytes and descriptor
 * stay as they are; and what rx_peek and rx_release hand out and give back.
 * Prints the failing case and exits nonzero. */
#include <sys/mman.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "PcieDma88xx.h"
#include "PcieTransport.h"

namespace devourer {

struct PcieDma88xxTest {
  static constexpr size_t kBar = 65536;
  static constexpr uint32_t kIdxBe = 0x3A8, kIdxH2c = 0x132C, kIdxRx = 0x3B4;
  std::shared_ptr<PcieTransport> t;
  std::vector<uint8_t> slab;

  explicit PcieDma88xxTest(const Logger_t &logger)
      : t(new PcieTransport(logger, PcieTransport::Config{})) {
    void *m = mmap(nullptr, kBar, PROT_READ | PROT_WRITE,
                   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (m == MAP_FAILED)
      return;
    t->_mmio = static_cast<volatile uint8_t *>(m);
    t->_mmio_len = kBar;
    auto dma = std::make_unique<PcieDma88xx>(*t, logger, 4, 2048, 200);
    slab.resize(dma->slab_bytes());
    ok = dma->attach(slab.data(), 0x10000000);
    t->_dma = std::move(dma);
  }
  bool ok = false;

  /* the chip has fetched everything up to `rp` */
  void fetched(uint32_t idx, uint16_t rp) { t->mmio_write<uint16_t>(idx + 2, rp); }
  /* direct mode, running, a check due or not */
  void direct(bool due) {
    t->_cfg.direct = true;
    t->_fault.store(false);
    t->_dma_on.store(due);
    t->_next_check_ns.store(0);
  }
  uint16_t wp(uint32_t idx) { return t->mmio_read<uint16_t>(idx); }
};

} /* namespace devourer */

namespace {

using devourer::PcieDma88xx;
constexpr size_t kPage = 4096, kBounce = 32768;
constexpr int kMs = 5;
int g_fail;

void check(bool ok, const char *what) {
  if (!ok) {
    std::printf("FAIL %s\n", what);
    g_fail = 1;
  }
}

std::vector<uint8_t> frame(uint8_t qsel, uint8_t fill, size_t body) {
  std::vector<uint8_t> f(48 + body, fill);
  std::memset(f.data(), 0, 48);
  f[5] = qsel;
  return f;
}

} // namespace

int main() {
  auto logger = std::make_shared<Logger>();
  devourer::PcieDma88xxTest x(logger);
  if (!x.ok) {
    std::printf("FAIL set-up\n");
    return 1;
  }
  const uint8_t *bd = x.slab.data() + PcieDma88xx::Q_BE * kPage;
  const uint8_t *bounce = x.slab.data() + PcieDma88xx::Q_MAX * kPage +
                          PcieDma88xx::Q_BE * kBounce;
  auto send = [&](std::vector<uint8_t> &f) {
    return x.t->tx_sync(0, f.data(), f.size(), kMs) == static_cast<int>(f.size());
  };
  auto a = frame(0, 0xaa, 100), b = frame(0, 0xbb, 300), c = frame(0, 0xcc, 200);

  /* the chip does not fetch: A is queued and will air, so it was sent */
  check(send(a), "a queued frame that is not fetched yet counts as sent");
  check(x.wp(x.kIdxBe) == 1, "A's doorbell");
  check(x.t->tx_stats().failed == 0, "no failure counted for A");
  std::vector<uint8_t> bd_a(bd, bd + 16);

  /* B finds the ring busy: not queued, and A is left as it is */
  check(!send(b), "a frame that was not queued is a failure");
  check(x.wp(x.kIdxBe) == 1, "no doorbell for B");
  check(x.t->tx_stats().failed == 1, "one failure counted for B");
  check(std::memcmp(bounce, a.data(), a.size()) == 0, "A's bytes are untouched");
  check(std::memcmp(bd, bd_a.data(), 16) == 0, "A's descriptor is untouched");

  /* the chip fetches A: the next one goes into the next slot */
  x.fetched(x.kIdxBe, 1);
  check(send(c), "a send after the ring drained");
  check(x.wp(x.kIdxBe) == 2, "C's doorbell");
  check(std::memcmp(bounce, c.data(), c.size()) == 0, "C's bytes");
  check(bd[16 + 8] == 200 && bd[16 + 9] == 0, "C's length in slot 1");

  /* a command that is not fetched is a failure */
  auto h = frame(0x13, 0x11, 32);
  check(!send(h), "an H2C command that is not fetched");
  check(x.wp(x.kIdxH2c) == 1, "its doorbell");

  /* RX: four buffers of 2048 bytes, the last thing in the slab */
  auto &rx = static_cast<PcieDma88xx &>(x.t->dma_plane());
  const uint8_t *bufs = x.slab.data() + x.slab.size() - 2 * kPage;
  x.t->hci_setup();
  check(rx.rx_peek() == nullptr, "an empty ring");
  x.fetched(x.kIdxRx, 3);
  for (int i = 0; i < 3; i++) {
    check(rx.rx_peek() == bufs + i * 2048, "the oldest filled buffer");
    check(rx.rx_peek() == bufs + i * 2048, "a second look without a release");
    check(x.wp(x.kIdxRx) == i, "nothing given back by a look");
    rx.rx_release();
    check(x.wp(x.kIdxRx) == i + 1, "one buffer given back");
  }
  check(rx.rx_peek() == nullptr, "three filled, three read");
  x.fetched(x.kIdxRx, 1); /* round the end: buffers 3 and 0 */
  check(rx.rx_peek() == bufs + 3 * 2048, "the last buffer");
  rx.rx_release();
  check(x.wp(x.kIdxRx) == 0, "the index goes round");
  check(rx.rx_peek() == bufs, "the first buffer again");
  rx.rx_release();
  check(rx.rx_peek() == nullptr, "empty again");
  for (const uint16_t out : {4, 0xFFF}) { /* a card that is gone reads all ones */
    x.fetched(x.kIdxRx, out);
    check(rx.rx_peek() == nullptr, "an index outside the ring");
  }
  x.fetched(x.kIdxRx, 2);
  check(rx.rx_peek() == bufs + 2048, "and it goes on where it was");
  x.t->hci_setup(); /* a new bring-up starts at the first buffer */
  x.fetched(x.kIdxRx, 0);
  check(rx.rx_peek() == nullptr, "nothing old after a second set-up");
  x.fetched(x.kIdxRx, 1);
  check(rx.rx_peek() == bufs, "after a second set-up");

  /* a buffer is given back with its descriptor filled in again */
  uint8_t *rx_bd = x.slab.data() + x.slab.size() - 2 * kPage - kPage;
  const std::vector<uint8_t> armed(rx_bd, rx_bd + 8);
  std::memset(rx_bd, 0, 8);
  rx.rx_release();
  check(armed[1] != 0 && std::memcmp(rx_bd, armed.data(), 8) == 0,
        "the descriptor armed again");

  /* rx_loop hands on what is filled, and leaves nothing old for a peek */
  uint8_t *b1 = x.slab.data() + x.slab.size() - 2 * kPage + 2048;
  b1[0] = 100; /* packet length; no driver info, no shift */
  x.fetched(x.kIdxRx, 3);
  int n = 0, got = 0;
  const uint8_t *at = nullptr;
  x.t->rx_loop(0, 0, [&](const uint8_t *p, int len) { at = p, got += len; },
               [&] { return ++n > 9; });
  check(at == b1 && got == 124, "rx_loop hands on the one packet");
  check(x.wp(x.kIdxRx) == 3, "rx_loop gives them all back");
  check(rx.rx_peek() == nullptr, "nothing left after rx_loop");

  /* without an IOMMU: a peek runs the DMA check when it is due (here it fails,
   * the test has no pinned page), and so is an index outside the ring a fault */
  for (const bool due : {true, false}) {
    x.direct(due);
    x.fetched(x.kIdxRx, due ? 3 : 0xFFF);
    check(rx.rx_peek() == nullptr && x.t->dma_fault(), "direct: a DMA fault");
    x.fetched(x.kIdxRx, 2);
    check(rx.rx_peek() == nullptr, "direct: nothing after a fault");
  }

  if (!g_fail)
    std::printf("PASS\n");
  return g_fail;
}
