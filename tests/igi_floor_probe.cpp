/* igi_floor_probe — drive IRtlRadio::SetWideTxIgiFloor and GetTxQueuePages
 * from the tree.
 *
 * The in-tree caller for the run-time wide-TX IGI floor and the PUB TX queue
 * reading, and the reproducer
 * for the two tables in docs/experiments/8822c-ht40-tx-stall.md ("Edge per
 * channel, and what the floor costs"). It brings a Jaguar3 radio up on a
 * 40 MHz tune, sends --rate frames of --len bytes with no gap from the main
 * thread, and walks the floor through --floors, --dwell ms per step. One
 * line per step:
 *
 *   STEP floor=0x22 ret=1 igi=0x22 sent=8370 failed=0 per_s=2790
 *        max_send_ms=3 rx=0 rx_rssi=0 pub_total=1745 pub_min=17
 *        pub_empty=0/30
 *
 * A floor below the unit's edge shows as a lower per_s, failed sends and a
 * long max_send_ms. `igi` is read at the END of the step through
 * GetRxEnergy(false), which also resets the false-alarm counters DIG reads:
 * one reset per step, after its window. Each raise lands at once; a lowered
 * floor lands at max(floor, DIG window top) at once and DIG walks it the
 * rest of the way one step per tick, so walk upward or dwell long. The setter
 * cannot take IGI below the channel's DIG window (non-DFS 0x1e, DFS 0x20).
 *
 * pub_*: GetTxQueuePages sampled every 100 ms from a second thread during
 * the step — the configured pages, the fewest free seen, and how many samples
 * read the queue empty (free == total). Under a no-gap flood the sender keeps
 * the queue full whatever the floor; --gap-us N sleeps N us after each send,
 * so the offered load sits under the air's ceiling and a stalled queue stands
 * out from a busy one.
 *
 * --rx-ta MAC counts CRC-ok frames whose addr2 is MAC, and their mean RSSI
 * (max over paths, chip units): point a second card at the DUT sending
 * MCS0/20 at a fixed level and walk the floor up to find where the DUT goes
 * deaf to it — the receiver-cost table.
 *
 *   sudo build/IgiFloorProbe --pid 0xa81a --channel 157 --offset 1 \
 *        --floors 0x1e,0x1f,0x20,0x22,0x24
 *   sudo build/IgiFloorProbe --pid 0xa81a --channel 157 --offset 1 \
 *        --rx-ta 02:11:22:33:44:55 --floors 0x30,0x38,0x40,0x44,0x48,0x4c
 *
 * --offset: 1 = secondary channel above (157+), 2 = below (144-).
 * --pwr-qdb N applies SetTxPowerOffsetQdb(N) after bring-up (quarter-dB,
 * relative to the efuse table): -80 = the -20 dB of the doc's "At run time"
 * row, and a bench whose supply sags under a full-power flood.
 * A step whose register access throws prints `FAIL step ... threw` and the
 * walk goes on to the next floor (the setter records the floor first).
 * Exit 0 = the API checks held (a floor above 0x7f is refused, the queue
 * reading refuses before bring-up and reads after it, every step accepted); 1 = a check failed; 3 = no adapter / bring-up; 4 = not a
 * Realtek radio; 5 = the backend has no setter (the not-ported default).
 */
#ifdef _WIN32
#define NOMINMAX /* keep windows.h (via libusb.h) from defining min/max macros */
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#if __has_include(<libusb.h>)
#include <libusb.h>
#else
#include <libusb-1.0/libusb.h>
#endif

#include "DeviceSession.h"
#include "IRtlRadio.h"
#include "RadiotapBuilder.h"
#include "RxPacket.h"
#include "WiFiDriver.h"
#include "logger.h"

namespace {

using Clock = std::chrono::steady_clock;

std::atomic<unsigned long> g_rx{0};
std::atomic<unsigned long> g_rx_rssi_sum{0};

} // namespace

int main(int argc, char **argv) {
  uint16_t vid = 0x0bda, pid = 0xa81a;
  int channel = 157, offset = 1, dwell_ms = 3000, len = 1400, gap_us = 0,
      pwr_qdb = 0;
  std::string rate = "MCS2/40/LDPC", floors_arg = "0x1e,0x20,0x22,0x24,0x35";
  uint8_t rx_ta[6] = {};
  bool rx_on = false;
  for (int i = 1; i < argc; i++) {
    if (!std::strcmp(argv[i], "--vid") && i + 1 < argc)
      vid = (uint16_t)std::strtoul(argv[++i], nullptr, 0);
    else if (!std::strcmp(argv[i], "--pid") && i + 1 < argc)
      pid = (uint16_t)std::strtoul(argv[++i], nullptr, 0);
    else if (!std::strcmp(argv[i], "--channel") && i + 1 < argc)
      channel = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--offset") && i + 1 < argc)
      offset = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--floors") && i + 1 < argc)
      floors_arg = argv[++i];
    else if (!std::strcmp(argv[i], "--dwell") && i + 1 < argc)
      dwell_ms = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--rate") && i + 1 < argc)
      rate = argv[++i];
    else if (!std::strcmp(argv[i], "--gap-us") && i + 1 < argc)
      gap_us = std::max(0, std::atoi(argv[++i]));
    else if (!std::strcmp(argv[i], "--len") && i + 1 < argc)
      len = std::max(24, std::atoi(argv[++i]));
    else if (!std::strcmp(argv[i], "--pwr-qdb") && i + 1 < argc)
      pwr_qdb = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--rx-ta") && i + 1 < argc)
      rx_on = std::sscanf(argv[++i], "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx", &rx_ta[0],
                          &rx_ta[1], &rx_ta[2], &rx_ta[3], &rx_ta[4],
                          &rx_ta[5]) == 6;
  }
  std::vector<int> floors;
  for (const char *q = floors_arg.c_str(); *q;) {
    char *end;
    const long v = std::strtol(q, &end, 0);
    if (end == q)
      break;
    floors.push_back((int)v);
    q = *end == ',' ? end + 1 : end;
  }

  auto logger = std::make_shared<Logger>();
  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) < 0) {
    std::fprintf(stderr, "libusb_init failed\n");
    return 3;
  }
  devourer::DeviceSession session(logger);
  libusb_device_handle *handle = libusb_open_device_with_vid_pid(ctx, vid, pid);
  if (!handle) {
    std::fprintf(stderr, "no adapter %04x:%04x\n", vid, pid);
    return 3;
  }
  std::shared_ptr<devourer::UsbDeviceLock> lock;
  if (devourer::claim_interface_then_reset(
          handle, devourer::find_wifi_interface(handle), logger,
          /*do_reset=*/true, lock, {}, ctx) != 0) {
    session.adopt_handle(handle);
    return 3;
  }
  session.adopt_handle(handle);
  session.adopt_lock(lock);

  /* Floor 0 at construction: every value this probe reports is one it set. */
  devourer::DeviceConfig cfg;
  cfg.tuning.wide_tx_igi_floor = 0;
  WiFiDriver driver(logger);
  std::unique_ptr<IRadio> owned = driver.CreateRadio(handle, ctx, lock, cfg);
  if (!owned) {
    std::fprintf(stderr, "CreateRadio failed (chip support not built?)\n");
    return 3;
  }
  session.adopt_device(std::move(owned));
  IRadio *const dev = session.device();
  auto *const rtl = dynamic_cast<IRtlRadio *>(dev);
  if (!rtl) {
    std::printf("SKIP not a Realtek radio (IRtlRadio cast failed)\n");
    return 4;
  }

  int fails = 0;
  /* Poisoned so a refusal that writes its outputs anyway is visible. */
  uint16_t pre_free = 0xbeef, pre_total = 0xbeef;
  if (rtl->GetTxQueuePages(pre_free, pre_total) || pre_free != 0xbeef ||
      pre_total != 0xbeef) {
    std::printf("FAIL GetTxQueuePages before bring-up: must refuse and leave "
                "its outputs alone (free=%u total=%u)\n", pre_free, pre_total);
    fails++;
  }

  dev->InitWrite(SelectedChannel{.Channel = static_cast<uint8_t>(channel),
                                 .ChannelOffset = static_cast<uint8_t>(offset),
                                 .ChannelWidth = CHANNEL_WIDTH_40});
  if (pwr_qdb)
    std::printf("NOTE tx power offset %d qdB applied\n",
                dev->SetTxPowerOffsetQdb(pwr_qdb));
  uint16_t q_free = 0, q_total = 0;
  const bool have_pub = rtl->GetTxQueuePages(q_free, q_total);
  if (!have_pub)
    std::printf("NOTE backend has no GetTxQueuePages: pub_* columns are 0\n");
  if (rtl->SetWideTxIgiFloor(0x80)) {
    std::printf("FAIL a floor above 0x7f is accepted\n");
    fails++;
  }
  if (!rtl->SetWideTxIgiFloor(0)) {
    std::printf("SKIP backend has no SetWideTxIgiFloor (not-ported default)\n");
    return fails ? 1 : 5;
  }

  std::thread rx_thread;
  if (rx_on) {
    rx_thread = std::thread([dev, rx_ta] {
      try {
        dev->StartRxLoop([rx_ta](const Packet &p) {
          if (p.RxAtrib.crc_err || p.Data.size() < 16 ||
              std::memcmp(p.Data.data() + 10, rx_ta, 6) != 0)
            return;
          g_rx++;
          g_rx_rssi_sum += std::max(p.RxAtrib.rssi[0], p.RxAtrib.rssi[1]);
        });
      } catch (const std::exception &e) {
        std::fprintf(stderr, "RX loop died: %s\n", e.what());
      }
    });
  }

  /* A broadcast data frame: BMC, so nothing waits for an ACK. */
  static const uint8_t dot11[24] = {
      0x08, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x02, 0x49,
      0x47, 0x49, 0x00, 0x01, 0x02, 0x49, 0x47, 0x49, 0x00, 0x01, 0x00, 0x00};
  const std::vector<uint8_t> rt =
      devourer::build_stream_radiotap(devourer::parse_tx_mode_str(rate));
  std::vector<uint8_t> buf(rt.begin(), rt.end());
  buf.insert(buf.end(), dot11, dot11 + sizeof dot11);
  buf.resize(rt.size() + (size_t)len, 0x5a);

  for (const int f : floors) {
    try {
      const bool ret = rtl->SetWideTxIgiFloor((uint8_t)f);
      if (!ret)
        fails++;
      unsigned long sent = 0, failed = 0;
      long long max_us = 0;
      const unsigned long rx0 = g_rx, rssi0 = g_rx_rssi_sum;
      const auto t0 = Clock::now();
      const auto t_end = t0 + std::chrono::milliseconds(dwell_ms);
      /* The sampler thread: never on the send path, never per frame. */
      unsigned pub_total = 0, pub_min = 0xffff, pub_n = 0, pub_empty = 0;
      std::thread sampler([&] {
        while (have_pub && Clock::now() < t_end) {
          uint16_t fr = 0, tot = 0;
          try {
            if (rtl->GetTxQueuePages(fr, tot)) {
              pub_total = tot;
              pub_min = std::min<unsigned>(pub_min, fr);
              pub_n++;
              pub_empty += fr == tot;
            }
          } catch (const std::exception &) {
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      });
      /* A throw below must not destroy a joinable thread (terminate). */
      struct JoinOnExit {
        std::thread &t;
        ~JoinOnExit() {
          if (t.joinable())
            t.join();
        }
      } join_sampler{sampler};
      while (Clock::now() < t_end) {
        const auto s0 = Clock::now();
        (dev->send_packet(buf.data(), buf.size()) ? sent : failed)++;
        max_us = std::max<long long>(
            max_us, std::chrono::duration_cast<std::chrono::microseconds>(
                        Clock::now() - s0)
                        .count());
        if (gap_us)
          std::this_thread::sleep_for(std::chrono::microseconds(gap_us));
      }
      sampler.join();
      const double secs =
          std::chrono::duration<double>(Clock::now() - t0).count();
      const RxEnergy e = rtl->GetRxEnergy(false);
      const unsigned long rx = g_rx - rx0;
      std::printf("STEP floor=0x%02x ret=%d igi=0x%02x sent=%lu failed=%lu "
                  "per_s=%.0f max_send_ms=%lld rx=%lu rx_rssi=%lu "
                  "pub_total=%u pub_min=%u pub_empty=%u/%u\n",
                  f, ret ? 1 : 0, e.valid_igi ? e.igi : 0, sent, failed,
                  sent / secs, max_us / 1000, rx,
                  rx ? (g_rx_rssi_sum - rssi0) / rx : 0UL, pub_total,
                  pub_n ? pub_min : 0u, pub_empty, pub_n);
      std::fflush(stdout);
    } catch (const std::exception &e) {
      std::printf("FAIL step floor=0x%02x threw: %s\n", f, e.what());
      std::fflush(stdout);
      fails++;
    }
  }

  if (rx_thread.joinable()) {
    dev->StopRxLoop();
    rx_thread.join();
  }
  std::printf("%s\n", fails ? "igi_floor_probe: FAIL" : "igi_floor_probe: PASS");
  return fails ? 1 : 0;
}
