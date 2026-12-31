/* Jaguar2: InitWrite on a device that is already up, and Init again after one that
 * threw, through the device's own bring-up on a fake transport that takes the
 * firmware. Both left a thread running (thermal tracking, DIG), and starting the
 * next one over it ended the process (std::terminate). Prints the failing case and
 * exits nonzero. */
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <ios>
#include <map>
#include <memory>
#include <stdexcept>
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
  bool efuse_dead = false;    /* no read of it is ever done */
  const std::thread::id main = std::this_thread::get_id();
  int boots = 0; /* firmware starts */
  int ticks = 0; /* thermal-meter reads by another thread */
  bool wait_at_boot = false; /* let an old tracker's 2 s tick come round */
  int ticks_at_boot = 0;     /* ... and count what it did */
  bool fail_mask = false;    /* the read after the tone mask's words throws */
  bool mask_written = false;
  std::atomic<bool> hold_mask{false}; /* the tone mask's first word waits */
  std::atomic<bool> in_mask{false};

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override {
    std::lock_guard<std::recursive_mutex> lk(mu);
    if (fail_mask && mask_written && a == 0x874)
      throw std::ios_base::failure("read");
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
    if (wait_at_boot && a == 0x03 && (v & 0x04)) { /* the CPU goes on: mid bring-up */
      wait_at_boot = false;
      ticks_at_boot = count();
      std::this_thread::sleep_for(std::chrono::milliseconds(2500));
      ticks_at_boot = count() - ticks_at_boot;
    }
    std::lock_guard<std::recursive_mutex> lk(mu);
    if (a == 0x05)
      v &= 0xFC; /* power on and off: done */
    if (a == 0x208)
      v &= 0xFE; /* link list: built */
    if (a == 0x120b)
      v &= 0x77; /* firmware DMA: done, checksum good */
    reg[a] = v;
    if (a == 0x03 && (v & 0x04) && (reg[0x81] & 0x40)) { /* CPU on, firmware in */
      ++boots;
      reg[0x80] = 0x78;
      reg[0x81] = 0xC0;
    }
    if (a == 0x33 && !(v & 0x80) && !efuse_dead) { /* EFUSE_CTRL: a read, done */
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
    if (a == 0x880 && v == 1 && hold_mask) {
      in_mask = true;
      while (hold_mask)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::lock_guard<std::recursive_mutex> lk(mu);
    if (a == 0x880 && v == 1) /* the first word of main()'s tone mask */
      mask_written = true;
    return write16(a, static_cast<uint16_t>(v)) &&
           write16(static_cast<uint16_t>(a + 2), static_cast<uint16_t>(v >> 16));
  }
  bool write_bytes(uint16_t, const uint8_t *, size_t) override { return true; }
  bool tx_async(uint8_t, uint8_t *, size_t, unsigned) override { return true; }
  int tx_sync(uint8_t, uint8_t *, size_t n, int) override {
    return static_cast<int>(n);
  }
  std::atomic<bool> rx_on{false}; /* the loop runs until it is stopped */
  std::atomic<bool> in_loop{false};
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &stop) override {
    in_loop = rx_on.load();
    while (rx_on && !stop())
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    in_loop = false;
  }

  int count() {
    std::lock_guard<std::recursive_mutex> lk(mu);
    return ticks;
  }
  /* The tracker ticks for the first time after 200 ms. */
  bool ticks_again() {
    const int before = count();
    for (int i = 0; i < 500; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      if (count() != before)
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
  /* The caps' crystal default, which this generation reads from the EFUSE on
   * demand, before any bring-up: the module's code, the vendor's 0x20 where
   * 0xB9 is blank, and not known where the EFUSE gives no answer. */
  for (int code : {0x0F, 0xFF, -1}) {
    t->efuse[3] = static_cast<uint8_t>(code < 0 ? 0x0F : code);
    t->efuse_dead = code < 0;
    RtlJaguar2Device dev(RtlAdapter(t, log, cfg), log,
                         jaguar2::ChipVariant::C8822B, cfg);
    const AdapterCaps c = dev.GetAdapterCaps();
    check(c.xtal_cap_default_known == (code >= 0) &&
              c.xtal_cap_default == (code < 0 ? 0 : code == 0xFF ? 0x20 : code),
          "the crystal default of the caps");
  }
  t->efuse[3] = 0xFF;
  t->efuse_dead = false;
  {
    RtlJaguar2Device dev(RtlAdapter(t, log, cfg), log,
                         jaguar2::ChipVariant::C8822B, cfg);
    dev.InitWrite(ch);
    check(t->ticks_again(), "no thermal tracking after the first bring-up");
    t->wait_at_boot = true;
    dev.InitWrite(ch); /* ends the process if the tracker is started over */
    check(!t->wait_at_boot && t->ticks_at_boot == 0,
          "the old thermal thread runs during the second bring-up");
    check(t->ticks_again(), "no thermal tracking after a second bring-up");
    dev.Stop();
    dev.InitWrite(ch);
    check(t->ticks_again(), "no thermal tracking after Stop and a bring-up");
  }
  {
    /* The tone mask is set after the DIG thread has started. */
    cfg.rx.csi_mask = "5178-5180";
    cfg.tuning.thermal_track = false;
    RtlJaguar2Device dev(RtlAdapter(t, log, cfg), log,
                         jaguar2::ChipVariant::C8822B, cfg);
    const auto rx = [](const Packet &) {};
    bool threw = false;
    t->fail_mask = true;
    t->mask_written = false;
    try {
      dev.Init(rx, ch);
    } catch (const std::ios_base::failure &) {
      threw = true;
    }
    check(threw, "Init did not pass on a failed read");
    t->fail_mask = false;
    dev.Init(rx, ch); /* ends the process if the DIG thread is started over */

    /* While a receive loop runs, nothing may start another or bring the chip up
     * under it: refused, and the loop goes on. */
    t->rx_on = true;
    t->hold_mask = true;
    std::thread loop([&] { dev.StartRxLoop(rx); });
    while (!t->in_mask)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const int boots = t->boots;
    const auto refused = [](const std::function<void()> &call) {
      try {
        call();
      } catch (const std::runtime_error &) {
        return true;
      }
      return false;
    };
    check(refused([&] { dev.InitWrite(ch); }), "InitWrite while an RX loop starts");
    t->hold_mask = false;
    while (!t->in_loop)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    check(refused([&] { dev.InitWrite(ch); }), "InitWrite under a running RX loop");
    check(refused([&] { dev.Init(rx, ch); }), "Init under a running RX loop");
    check(refused([&] { dev.StartRxLoop(rx); }), "a second RX loop beside the first");
    check(t->in_loop, "a refused call ended the running RX loop");
    check(t->boots == boots, "a refused call restarted the chip first");
    dev.StopRxLoop();
    dev.Stop(); /* while the loop winds down: hangs if both join the DIG thread */
    loop.join();
    t->rx_on = false;
    dev.InitWrite(ch);
  }
  std::printf("jaguar2_reinit_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
