/* Which queue a Jaguar3 frame's descriptor names, asked of the device itself
 * on a fake transport: on PCIe (no endpoints) data rides BE and the lifetime
 * is reported to reach it; over USB without three endpoints it stays on MGMT.
 * TxQueueSelftest covers the map; this covers that the device uses it.
 * And Stop(): on PCIe the RX DMA is paused and idle before CR is cleared.
 * Prints the failing case and exits nonzero. */
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <vector>

#include "RadiotapBuilder.h"
#include "jaguar3/RtlJaguar3Device.h"
#include "logger.h"

using namespace devourer;

namespace {

struct FakeTransport final : ITransport {
  explicit FakeTransport(bool usb) : usb(usb) {}
  bool usb;
  int qsel = -1; /* of the last frame sent */
  std::map<int, uint8_t> reg;
  bool paused = false, idle_seen = false;
  int busy_reads = 2; /* of a paused RX DMA, before it says idle */
  int idle_at_cr0 = -1; /* what idle_seen was when CR was cleared */

  bool is_usb() const override { return usb; }
  uint8_t read8(uint16_t a) override { return reg[a]; }
  uint16_t read16(uint16_t a) override {
    return static_cast<uint16_t>(read8(a) | read8(static_cast<uint16_t>(a + 1)) << 8);
  }
  uint32_t read32(uint16_t a) override {
    if (a == 0x0284 && paused) {
      if (busy_reads-- > 0)
        return 1u << 18; /* RW_RELEASE, and still writing */
      idle_seen = true;
      return 1u << 18 | 1u << 17; /* RW_RELEASE, RXDMA_IDLE */
    }
    return read16(a) | static_cast<uint32_t>(read16(static_cast<uint16_t>(a + 2))) << 16;
  }
  bool write8(uint16_t a, uint8_t v) override {
    reg[a] = v;
    return true;
  }
  bool write16(uint16_t a, uint16_t v) override {
    if (a == 0x0100 && v == 0 && idle_at_cr0 < 0)
      idle_at_cr0 = idle_seen;
    return write8(a, static_cast<uint8_t>(v)) &&
           write8(static_cast<uint16_t>(a + 1), static_cast<uint8_t>(v >> 8));
  }
  bool write32(uint16_t a, uint32_t v) override {
    if (a == 0x0284)
      paused = v & 1u << 18;
    return write16(a, static_cast<uint16_t>(v)) &&
           write16(static_cast<uint16_t>(a + 2), static_cast<uint16_t>(v >> 16));
  }
  bool write_bytes(uint16_t, const uint8_t *, size_t) override { return true; }
  bool tx_async(uint8_t ep, uint8_t *b, size_t n, unsigned) override {
    return tx_sync(ep, b, n, 0) > 0;
  }
  int tx_sync(uint8_t, uint8_t *b, size_t n, int) override {
    qsel = b[5] & 0x1F;
    return static_cast<int>(n);
  }
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &) override {}
};

int g_fail = 0;
void check(int got, int want, const char *bus, const char *what) {
  if (got == want)
    return;
  ++g_fail;
  std::printf("FAIL %s: %s is 0x%02x, not 0x%02x\n", bus, what, unsigned(got),
              unsigned(want));
}

void run(bool usb) {
  const char *bus = usb ? "usb, no endpoints" : "pcie";
  auto log = std::make_shared<Logger>();
  auto t = std::make_shared<FakeTransport>(usb);
  DeviceConfig cfg;
  RtlJaguar3Device dev(RtlAdapter(t, log, cfg), log,
                       jaguar3::ChipVariant::C8822C, cfg);
  const auto send = [&](uint8_t fc) {
    auto f = build_stream_radiotap(parse_tx_mode_str("6M"));
    f.push_back(fc);
    f.resize(f.size() + 100, 0);
    t->qsel = -1;
    dev.send_packet(f.data(), f.size());
    return t->qsel;
  };
  const int data = usb ? 0x12 : 0x00;
  check(send(0x08), data, bus, "data");
  check(send(0x88), data, bus, "QoS data");
  check(send(0x80), 0x12, bus, "a beacon");
  check(send(0xb4), 0x12, bus, "an RTS");
  check(dev.GetAdapterCaps().tx_ac_lifetime_ok, !usb, bus, "tx_ac_lifetime_ok");
  dev.Stop();
  check(t->idle_at_cr0, !usb, bus, "RX DMA idle before CR is cleared");
  check(t->paused, !usb, bus, "RX DMA paused");
}

} // namespace

int main() {
  run(true);
  run(false);
  std::printf("jaguar3_tx_queue_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
