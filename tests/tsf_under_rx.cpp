// tsf_under_rx.cpp — is ReadTsf() usable while the receiver is busy?
//
// On USB the TSF is read by vendor control transfers that share the device
// with a continuous bulk-IN stream; the documented failure is a read that
// throws or comes back 0 under a heavy RX load. On a bus with a separate
// register path the same read should not care. This runs the RX loop on one
// thread and reads the TSF from another, and reports how many reads failed,
// how long they took, and how many frames arrived meanwhile — so the load the
// reads were taken under is in the same line as the result.
//
//   DEVOURER_PID=0xb733 DEVOURER_CHANNEL=36 build/tsf_under_rx [reads] [gap_us]
//   DEVOURER_SDIO_DEV=/dev/devourer_sdio0 DEVOURER_CHANNEL=36 build/tsf_under_rx
//   TSF_NO_RX=1 ... build/tsf_under_rx [reads] [gap_us]   the control: no RX loop
//
// Run it twice per bus: on the channel as it is, and with a second adapter
// flooding the channel (txdemo, DEVOURER_TX_GAP_US=0). The flood is the test.
#include <atomic>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <thread>
#include <unistd.h>
#include <vector>

#include "RxPacket.h"
#include "SelectedChannel.h"
#include "logger.h"
#include "radio_open.h"

static std::atomic<uint64_t> g_frames{0};
static std::atomic<uint64_t> g_bytes{0};

int main(int argc, char **argv) {
  const int reads = argc > 1 ? atoi(argv[1]) : 2000;
  const int gap_us = argc > 2 ? atoi(argv[2]) : 2000;
  uint8_t ch = 36;
  if (const char *c = std::getenv("DEVOURER_CHANNEL"))
    ch = static_cast<uint8_t>(atoi(c));

  auto logger = std::make_shared<Logger>();
  OpenedRadio radio = open_radio_from_env(logger, 0x0bda, 0xb733);
  if (!radio.dev)
    return 1;
  IRadio *dev = radio.dev.get();

  /* TSF_NO_RX=1: the same reads on a chip that is up with no RX loop, the
   * control for what the loop itself adds to a read. */
  const char *nr = std::getenv("TSF_NO_RX");
  const bool no_rx = nr && *nr && std::strcmp(nr, "0") != 0;
  std::atomic<bool> rx_failed{false};
  std::thread rx([&] {
    try {
      if (no_rx) {
        dev->InitWrite(SelectedChannel{ch, 0, CHANNEL_WIDTH_20});
        return;
      }
      dev->Init(
          [](const Packet &p) {
            ++g_frames;
            g_bytes += p.Data.size();
          },
          SelectedChannel{ch, 0, CHANNEL_WIDTH_20});
    } catch (const std::exception &e) {
      fprintf(stderr, "tsf_under_rx: bring-up failed: %s\n", e.what());
      rx_failed = true;
    }
  });
  // Bring-up, then a settle so the frame rate below is the steady one.
  bool up = false;
  for (int i = 0; i < 100 && !up && !rx_failed; i++) {
    try {
      up = dev->ReadTsf() != 0;
    } catch (const std::exception &) {
      // A read that fails this early is the same as a chip not up yet.
    }
    if (!up)
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (rx_failed || !up) {
    if (!rx_failed)
      fprintf(stderr, "tsf_under_rx: the TSF never read nonzero\n");
    _exit(1);
  }
  std::this_thread::sleep_for(std::chrono::seconds(2));

  std::vector<double> us;
  us.reserve(reads);
  int threw = 0, zero = 0, backwards = 0;
  uint64_t prev = 0;
  const uint64_t f0 = g_frames.load(), b0 = g_bytes.load();
  const auto t_start = std::chrono::steady_clock::now();
  for (int i = 0; i < reads; i++) {
    const auto t0 = std::chrono::steady_clock::now();
    uint64_t tsf = 0;
    bool ok = true;
    try {
      tsf = dev->ReadTsf();
    } catch (const std::exception &) {
      ok = false;
      ++threw;
    }
    const double d = std::chrono::duration<double, std::micro>(
                         std::chrono::steady_clock::now() - t0)
                         .count();
    if (ok && tsf == 0)
      ++zero;
    else if (ok) {
      if (tsf < prev)
        ++backwards;
      prev = tsf;
      us.push_back(d);
    }
    std::this_thread::sleep_for(std::chrono::microseconds(gap_us));
  }
  const double secs = std::chrono::duration<double>(
                          std::chrono::steady_clock::now() - t_start)
                          .count();
  const uint64_t frames = g_frames.load() - f0, bytes = g_bytes.load() - b0;

  std::sort(us.begin(), us.end());
  double sum = 0;
  for (double x : us)
    sum += x;
  auto q = [&](double p) {
    return us.empty() ? 0.0 : us[static_cast<size_t>(p * (us.size() - 1))];
  };
  printf("{\"ev\":\"tsf_under_rx\",\"radio\":\"%s\",\"ch\":%u,\"rx_loop\":%d,"
         "\"gap_us\":%d,\"reads\":%d,"
         "\"ok\":%zu,\"threw\":%d,\"zero\":%d,\"backwards\":%d,"
         "\"mean_us\":%.1f,\"p50_us\":%.1f,\"p99_us\":%.1f,\"max_us\":%.1f,"
         "\"rx_fps\":%.0f,\"rx_kbps\":%.0f}\n",
         radio.label.c_str(), ch, no_rx ? 0 : 1, gap_us, reads, us.size(), threw, zero, backwards,
         us.empty() ? 0.0 : sum / us.size(), q(.50), q(.99),
         us.empty() ? 0.0 : us.back(), frames / secs, bytes * 8 / secs / 1000);
  fflush(stdout);
  _exit(0);
}
