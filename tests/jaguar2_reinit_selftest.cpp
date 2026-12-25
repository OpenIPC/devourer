/* Jaguar2: InitWrite on a device that is already up, through the device's own
 * bring-up on a fake transport that takes the firmware. The first bring-up leaves
 * the thermal-tracking thread running; starting the next one over it ended the
 * process (std::terminate). Prints the failing case and exits nonzero. */
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "jaguar2/RtlJaguar2Device.h"
#include "logger.h"

using namespace devourer;

namespace {

/* Register memory whose handshakes complete at once. */
struct FakeTransport final : ITransport {
  std::recursive_mutex mu; /* the thermal thread reads too */
  std::map<int, uint8_t> reg;
  std::vector<uint8_t> efuse; /* physical */
  const std::thread::id main = std::this_thread::get_id();
  int ticks = 0; /* thermal-meter reads by another thread */

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override {
    std::lock_guard<std::recursive_mutex> lk(mu);
    if (a == 0x06)
      return reg[a] | 0x02; /* power ready */
    if (a == 0x1703)
      return reg[a] | 0x20; /* coex register access ready */
    return reg[a];
  }
  uint16_t read16(uint16_t a) override {
    std::lock_guard<std::recursive_mutex> lk(mu);
    return static_cast<uint16_t>(read8(a) | read8(static_cast<uint16_t>(a + 1)) << 8);
  }
  uint32_t read32(uint16_t a) override {
    std::lock_guard<std::recursive_mutex> lk(mu);
    if (a == 0x2908 && std::this_thread::get_id() != main)
      ++ticks; /* RF 0x42, path A */
    return read16(a) | static_cast<uint32_t>(read16(static_cast<uint16_t>(a + 2))) << 16;
  }
  bool write8(uint16_t a, uint8_t v) override {
    std::lock_guard<std::recursive_mutex> lk(mu);
    if (a == 0x05)
      v &= 0xFC; /* power on and off: done */
    if (a == 0x208)
      v &= 0xFE; /* link list: built */
    if (a == 0x120b)
      v &= 0x77; /* firmware DMA: done, checksum good */
    reg[a] = v;
    if (a == 0x03 && (v & 0x04) && (reg[0x81] & 0x40)) { /* CPU on, firmware in */
      reg[0x80] = 0x78;
      reg[0x81] = 0xC0;
    }
    if (a == 0x33 && !(v & 0x80)) { /* EFUSE_CTRL: a read, done */
      const size_t at = reg[0x31] | (reg[0x32] & 3u) << 8;
      reg[0x30] = at < efuse.size() ? efuse[at] : 0xFF;
      reg[0x33] = 0x80;
    }
    return true;
  }
  bool write16(uint16_t a, uint16_t v) override {
    std::lock_guard<std::recursive_mutex> lk(mu);
    return write8(a, static_cast<uint8_t>(v)) &&
           write8(static_cast<uint16_t>(a + 1), static_cast<uint8_t>(v >> 8));
  }
  bool write32(uint16_t a, uint32_t v) override {
    std::lock_guard<std::recursive_mutex> lk(mu);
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

  /* The tracker ticks for the first time after 200 ms. */
  bool ticks_again() {
    int before;
    {
      std::lock_guard<std::recursive_mutex> lk(mu);
      before = ticks;
    }
    for (int i = 0; i < 500; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      std::lock_guard<std::recursive_mutex> lk(mu);
      if (ticks != before)
        return true;
    }
    return false;
  }
};

int g_fail = 0;
void check(bool ok, const char *what) {
  if (ok)
    return;
  ++g_fail;
  std::printf("FAIL %s\n", what);
}

} // namespace

int main() {
  const Logger_t log = std::make_shared<Logger>();
  DeviceConfig cfg;
  cfg.tuning.skip_iqk = true; /* it would wait for a calibration engine */
  auto t = std::make_shared<FakeTransport>();
  /* One EFUSE block, 0xB8..0xBF, in the packed layout: the thermal baseline at
   * 0xBA. Without one the device starts no tracker. */
  t->efuse = {0xEF, 0x20, 0xFF, 0xFF, 0x1E, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  const SelectedChannel ch{36, 0, CHANNEL_WIDTH_20};
  {
    RtlJaguar2Device dev(RtlAdapter(t, log, cfg), log,
                         jaguar2::ChipVariant::C8822B, cfg);
    dev.InitWrite(ch);
    check(t->ticks_again(), "no thermal tracking after the first bring-up");
    dev.InitWrite(ch); /* ends the process if the tracker is started over */
    check(t->ticks_again(), "no thermal tracking after a second bring-up");
    dev.Stop();
    dev.InitWrite(ch);
    check(t->ticks_again(), "no thermal tracking after Stop and a bring-up");
  }
  std::printf("jaguar2_reinit_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
