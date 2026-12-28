// reglat.cpp — register round-trip latency of the transport: USB vendor-control
// transfer vs PCIe BAR2 MMIO vs SDIO CMD52/CMD53. Times RtlAdapter::rtw_read32
// in a tight loop — the SAME call on every bus, so it's a fair comparison of the
// per-op latency and jitter that bound AdjustBeaconTimingFine (read-modify-write
// of the TSF) and hence the closed-loop uplink timing advance. No bring-up: the
// read works right after claim (USB) / vfio-map (PCIe) / shim open (SDIO).
//
//   USB:  sudo ./build/reglat                    (DEVOURER_PID/VID pick the adapter)
//   PCIe: sudo DEVOURER_PCIE_BDF=0000:01:00.0 ./build/reglat   (vfio-bind first:
//         sudo tests/pcie_vfio_bind.sh 0000:01:00.0)
//   SDIO: DEVOURER_SDIO_DEV=/dev/devourer_sdio0 ./build/reglat  (shim bound:
//         tests/sdio_shim_bind.sh bind)
//
// An SDIO part has two register paths and only one of them is what a running
// session uses. With the MAC off (how this tool finds it) a MAC register goes
// through the SDIO-local indirect window, several CMD52s per byte; with it on,
// one CMD53 reaches the register. DEVOURER_REGLAT_UP=<channel> brings the chip
// up through the ordinary factory + InitWrite first, on any bus, and times the
// same calls on the live chip — that is the row to compare across buses. It
// adds a 6-read chain, the shape of the TSF actuator's register sequence.
//
// DEVOURER_REGLAT_RT=1 (Linux) runs the loop SCHED_FIFO with memory locked, so
// the tail is the bus and its kernel path rather than this process waiting for
// a CPU. On a small busy host the difference is the whole p99.
//
// Bench numbers (this rig): USB 8822EU ~66 us/op (jitter p99-p50 ~48 us); PCIe
// 8821CE MMIO ~2.2 us/op (jitter ~0.09 us) — ~30x faster, ~600x lower jitter.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <vector>
#include <libusb.h>
#include "RtlAdapter.h"
#include "UsbOpen.h"
#include "logger.h"
#if defined(DEVOURER_HAVE_PCIE)
#include "PcieTransport.h"
#endif
#if defined(DEVOURER_HAVE_SDIO)
#include "SdioTransport.h"
#endif
#include "SelectedChannel.h"
#include "WiFiDriver.h"
#if defined(__linux__)
#include <sched.h>
#include <sys/mman.h>
#endif

static int N = 3000;
static constexpr uint32_t kReg = 0x00F0;  // SYS_CFG1 — safe read-only, any state

template <typename Op>
static void time_op(const char *what, const char *op_name, Op op) {
  std::vector<double> us(N);
  for (int i = 0; i < N; i++) {
    auto t0 = std::chrono::steady_clock::now();
    op();
    us[i] = std::chrono::duration<double, std::micro>(
                std::chrono::steady_clock::now() - t0)
                .count();
  }
  std::sort(us.begin(), us.end());
  double sum = 0;
  for (double x : us) sum += x;
  auto q = [&](double p) { return us[(int)(p * N)]; };
  printf("%s %s x%d: mean=%.3f p50=%.3f p90=%.3f p99=%.3f "
         "min=%.3f max=%.3f us  jitter(p99-p50)=%.3f\n",
         what, op_name, N, sum / N, q(.50), q(.90), q(.99), us.front(),
         us.back(), q(.99) - q(.50));
}

static void report(const char *what, RtlAdapter &a) {
  char name[40];
  snprintf(name, sizeof name, "rtw_read32(0x%04x)", kReg);
  time_op(what, name, [&] {
    volatile uint32_t v = a.rtw_read32(kReg);
    (void)v;
  });
}

/* The rows that only mean something on a live chip: a byte read, and six
 * 32-bit reads back to back — the length of the TSF actuator's sequence, so
 * its spread is the actuator's per-correction floor on this bus. */
static void report_live(const char *what, RtlAdapter &a) {
  report(what, a);
  time_op(what, "rtw_read8(0x00f0)", [&] {
    volatile uint8_t v = a.rtw_read8(kReg);
    (void)v;
  });
  time_op(what, "6x rtw_read32 chain", [&] {
    for (int k = 0; k < 6; k++) {
      volatile uint32_t v = a.rtw_read32(k & 1 ? 0x0564 : 0x0560);
      (void)v;
    }
  });
}

static void maybe_realtime() {
#if defined(__linux__)
  const char *rt = std::getenv("DEVOURER_REGLAT_RT");
  if (!rt || atoi(rt) == 0)
    return;
  sched_param sp{};
  sp.sched_priority = 50;
  // Memory first: a failure then leaves the scheduling class untouched, so
  // the run is either wholly real-time or wholly ordinary, as reported.
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    fprintf(stderr, "DEVOURER_REGLAT_RT: mlockall failed, running ordinary\n");
    return;
  }
  if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
    munlockall();
    fprintf(stderr,
            "DEVOURER_REGLAT_RT: SCHED_FIFO refused (root?), running ordinary\n");
    return;
  }
  printf("reglat: SCHED_FIFO 50, memory locked\n");
#endif
}

static int up_channel() {
  const char *c = std::getenv("DEVOURER_REGLAT_UP");
  return c ? atoi(c) : 0;
}

static bool bring_up(IRadio *dev, int ch) {
  if (!dev) {
    fprintf(stderr, "no driver for this chip in this build\n");
    return false;
  }
  try {
    dev->InitWrite(SelectedChannel{static_cast<uint8_t>(ch), 0, CHANNEL_WIDTH_20});
  } catch (const std::exception &e) {
    fprintf(stderr, "bring-up failed: %s\n", e.what());
    return false;
  }
  return true;
}

int main() {
  auto lg = std::make_shared<Logger>();
  if (const char *n = std::getenv("DEVOURER_REGLAT_N")) {
    int nn = atoi(n);  // (not std::max: <windows.h> defines a max() macro on MSVC)
    N = nn > 100 ? nn : 100;
  }
  maybe_realtime();

#if defined(DEVOURER_HAVE_PCIE)
  if (const char *bdf = std::getenv("DEVOURER_PCIE_BDF")) {
    auto t = devourer::PcieTransport::Open(bdf, lg);
    if (!t) {
      fprintf(stderr, "pcie open failed for %s (vfio-bound?)\n", bdf);
      return 1;
    }
    RtlAdapter a(t, lg, {});
    report("PCIe MMIO", a);
    return 0;
  }
#endif

#if defined(DEVOURER_HAVE_SDIO)
  if (const char *path = std::getenv("DEVOURER_SDIO_DEV")) {
    auto t = devourer::SdioTransport::Open(path, lg);
    if (!t) {
      fprintf(stderr, "sdio open failed for %s (shim bound?)\n", path);
      return 1;
    }
    RtlAdapter a(t, lg, {});
    /* One CMD52, no MAC register behind it: the bus's own floor. */
    time_op("SDIO", "CMD52 read (SDIO-local HIMR)", [&] {
      volatile uint8_t v = a.rtw_read8_wide(devourer::kSdioLocalBase | 0x14);
      (void)v;
    });
    if (const int ch = up_channel()) {
      WiFiDriver wifi(lg);
      auto dev = wifi.CreateRadioSdio(t, {});
      if (!bring_up(dev.get(), ch))
        return 1;
      report_live("SDIO live (CMD53)", a);
      dev->Stop();
      return 0;
    }
    report("SDIO MAC-off (indirect, CMD52)", a);
    return 0;
  }
#endif

  libusb_context *ctx = nullptr;
  libusb_init(&ctx);
  libusb_set_option(ctx, LIBUSB_OPTION_LOG_LEVEL, LIBUSB_LOG_LEVEL_WARNING);
  uint16_t vid = 0x0bda, pid = 0;
  if (const char *v = std::getenv("DEVOURER_VID")) vid = (uint16_t)strtoul(v, 0, 0);
  if (const char *p = std::getenv("DEVOURER_PID")) pid = (uint16_t)strtoul(p, 0, 0);
  auto *h = libusb_open_device_with_vid_pid(ctx, vid, pid);
  if (!h) {
    fprintf(stderr, "usb open %04x:%04x failed (set DEVOURER_PID)\n", vid, pid);
    return 1;
  }
  std::shared_ptr<devourer::UsbDeviceLock> lk;
  if (devourer::claim_interface_then_reset(h, devourer::find_wifi_interface(h), lg, true, lk, {}, ctx) != 0) return 1;
  RtlAdapter a(h, lg, ctx, lk, {});
  if (const int ch = up_channel()) {
    WiFiDriver wifi(lg);
    auto dev = wifi.CreateRadio(h, ctx, lk, {});
    if (!bring_up(dev.get(), ch))
      return 1;
    report_live("USB live", a);
    dev->Stop();
    return 0;
  }
  report("USB ctrl-xfer", a);
  return 0;
}
