// band_change_rxcheck.cpp — does RX after a retune across bands match a
// bring-up in the target band? Brings the device up on one 20 MHz channel,
// switches to another (SetMonitorChannel, or FastRetune when the third
// argument is "fast": with DEVOURER_FASTRETUNE_FW=2 that is the firmware
// cross-band hop), and listens there. Needs ambient beacons on the target
// channel. Prints the antenna switch (0xcbc[9:8]: 1 = 5G, 2 = 2.4G) and RF18
// of both paths as read back after the switch, CRC-good frames per second,
// and for the two most-heard beaconing transmitters the mean RSSI A/B, SNR
// A/B, EVM A/B and CFO tail of their beacons. EVM is the figure an RX IQ
// imbalance or phase noise left by a calibration from the other band would
// move; RSSI/SNR the front-end path. from == to is the fresh-bring-up
// reference. The antenna switch and RF18 readouts are the 8822B's registers (on other
// chips they mean nothing; the frame counts and beacon figures still hold).
//
// Build: g++ -std=c++20 -O2 -Isrc -Iexamples/common tests/band_change_rxcheck.cpp \
//   examples/common/env_config.cpp build/libdevourer.a \
//   $(pkg-config --cflags --libs libusb-1.0) -lpthread -o build/band_change_rxcheck
// Run: DEVOURER_VID=0x0bda DEVOURER_PID=0xb812 build/band_change_rxcheck <from> <to> [fast]
//   (8812CU: DEVOURER_PID=0xc812 BAND_CHANGE_SETTLE_S=6)
//   from/to: 20 MHz channel numbers, e.g. 36 1 (5G bring-up, then ch 1).
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <libusb.h>

#include "RxPacket.h"
#include "SelectedChannel.h"
#include "UsbOpen.h"
#include "WiFiDriver.h"
#include "env_config.h"
#include "logger.h"

static std::atomic<uint64_t> g_ok{0};
static std::atomic<bool> g_after{false}; // beacons count once the switch is done
struct Beacon {
  std::array<uint8_t, 6> sa;
  int rssi[2], snr[2], evm[2], cfo;
};
static std::mutex g_mu;
static std::vector<Beacon> g_beacons;

/* Realtek vendor register read (bRequest 0x05, wValue = address). */
static uint32_t rd32(libusb_device_handle *h, uint16_t addr) {
  uint8_t b[4] = {};
  if (libusb_control_transfer(h, 0xc0, 0x05, addr, 0, b, 4, 500) != 4)
    return 0xffffffffu;
  return b[0] | b[1] << 8 | b[2] << 16 | (uint32_t)b[3] << 24;
}

int main(int argc, char **argv) {
  const int from = argc > 1 ? atoi(argv[1]) : 36;
  const int to = argc > 2 ? atoi(argv[2]) : 1;
  const bool fast = argc > 3 && std::string(argv[3]) == "fast";

  auto logger = std::make_shared<Logger>();
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) < 0) return 1;
  uint16_t vid = 0x0bda, pid = 0;
  if (const char *e = std::getenv("DEVOURER_VID")) vid = (uint16_t)strtoul(e, 0, 0);
  if (const char *e = std::getenv("DEVOURER_PID")) pid = (uint16_t)strtoul(e, 0, 0);
  auto *h = libusb_open_device_with_vid_pid(ctx, vid, pid);
  if (!h) { fprintf(stderr, "open %04x:%04x failed\n", vid, pid); return 1; }
  std::shared_ptr<devourer::UsbDeviceLock> lock;
  if (devourer::claim_interface_then_reset(h, devourer::find_wifi_interface(h), logger, true, lock) != 0) return 1;
  WiFiDriver wifi(logger);
  auto dev = wifi.CreateRadio(h, ctx, lock, devourer_config_from_env());
  if (!dev) return 1;

  auto cb = [](const Packet &p) {
    if (p.RxAtrib.crc_err)
      return;
    g_ok.fetch_add(1, std::memory_order_relaxed);
    if (g_after.load() && p.Data.size() >= 16 && p.Data[0] == 0x80) { // beacon
      Beacon b{{}, {p.RxAtrib.rssi[0], p.RxAtrib.rssi[1]}, {p.RxAtrib.snr[0], p.RxAtrib.snr[1]},
               {p.RxAtrib.evm[0], p.RxAtrib.evm[1]}, p.RxAtrib.cfo_tail};
      std::memcpy(b.sa.data(), p.Data.data() + 10, 6);
      std::lock_guard<std::mutex> lk(g_mu);
      g_beacons.push_back(b);
    }
  };
  std::atomic<bool> rx_done{false};
  std::thread rx([&] {
    dev->Init(cb, SelectedChannel{(uint8_t)from, 0, CHANNEL_WIDTH_20});
    rx_done = true;
  });
  /* wait for the first frame (bring-up done: the coex grant comes before RX is enabled), then settle
   * (Jaguar3's is longer: BAND_CHANGE_SETTLE_S=6) */
  for (int i = 0; i < 300 && g_ok.load() == 0 && !rx_done; i++)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const char *se = std::getenv("BAND_CHANGE_SETTLE_S");
  std::this_thread::sleep_for(std::chrono::seconds(se ? atoi(se) : 2));

  auto second = [] {
    g_ok.store(0);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    return (unsigned long long)g_ok.load();
  };
  printf("ch %d:", from);
  for (int i = 0; i < 2; i++) printf(" %llu", second());
  if (to != from) {
    if (fast)
      dev->FastRetune((uint8_t)to);
    else
      dev->SetMonitorChannel(SelectedChannel{(uint8_t)to, 0, CHANNEL_WIDTH_20});
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  g_after = true;
  printf(" | -> ch %d%s:", to, to == from ? " (bring-up)" : fast ? " (FastRetune)" : "");
  for (int i = 0; i < 8; i++) printf(" %llu", second());
  printf("\n  cbc[9:8]=%u rf18 A=%05x B=%05x\n", (rd32(h, 0x0cbc) >> 8) & 3, rd32(h, 0x2860) & 0xfffff,
         rd32(h, 0x2c60) & 0xfffff);
  /* StartRxLoop clears the stop flag on entry, so repeat the stop until the
   * RX thread has really ended, then tear down in order. */
  while (!rx_done) {
    dev->StopRxLoop();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  rx.join();
  dev->Stop();

  std::map<std::array<uint8_t, 6>, std::vector<const Beacon *>> by;
  for (const auto &b : g_beacons) by[b.sa].push_back(&b);
  std::vector<std::pair<size_t, std::array<uint8_t, 6>>> order;
  for (const auto &[sa, v] : by) order.push_back({v.size(), sa});
  std::sort(order.rbegin(), order.rend());
  if (order.empty())
    printf("  no beacons\n");
  for (size_t k = 0; k < order.size() && k < 2; k++) {
    const auto &v = by[order[k].second];
    double s[7] = {};
    for (const auto *b : v) {
      s[0] += b->rssi[0]; s[1] += b->rssi[1]; s[2] += b->snr[0]; s[3] += b->snr[1];
      s[4] += b->evm[0]; s[5] += b->evm[1]; s[6] += b->cfo;
    }
    const double n = (double)v.size();
    const auto &a = order[k].second;
    printf("  %02x:..:%02x n=%zu rssi %.1f/%.1f snr %.1f/%.1f evm %.1f/%.1f cfo %.1f\n",
           a[0], a[5], v.size(), s[0] / n, s[1] / n, s[2] / n, s[3] / n,
           s[4] / n, s[5] / n, s[6] / n);
  }
  return 0;
}
