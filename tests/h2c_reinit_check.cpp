// h2c_reinit_check.cpp — do firmware channel switches arrive, and does the radio
// end where the driver says? Three checks with the firmware switch (H2C 0x1D,
// tuning.fastretune_fw=2) on one USB adapter. Sends no frames.
//
// 1. RTL8822B, 5 GHz: hops that end on channel 52, whose CCA word 0x838 must be
//    the one a full channel set writes. The firmware writes its own. First, since a
//    driver that loses its mailboxes over the other checks would hide it.
// 2. Eight hops 100 ms apart, after InitWrite and again after Stop() and a second
//    InitWrite. "sent" counts the hops the firmware served, "lost" the switches
//    that never landed (found at the next hop, so the last one is not checked),
//    "dropped" the commands not sent because the firmware had not read the
//    mailbox. "first" and "slowest" are how long FastRetune took.
// 3. Three hops 1, 3 and 10 ms apart right after a bring-up, when the firmware is
//    slowest: the channel the radio is on 400 ms later, from its RF18.
//
// Exit 1 if a switch was lost, a series sent none, or a result of 1 or 3 is wrong.
//
// Built by CMake as H2cReinitCheck. Run:
//   DEVOURER_VID=0x0bda DEVOURER_PID=0xc812 build/H2cReinitCheck [from to [passes]]
//   default 36 40 2; two bands: 36 6. Takes 10 to 40 s.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <thread>

#include <libusb.h>

#include "SelectedChannel.h"
#include "UsbOpen.h"
#include "WiFiDriver.h"
#include "env_config.h"
#include "logger.h"

static uint32_t reg32(libusb_device_handle *h, uint16_t addr) {
  uint8_t b[4] = {0};
  if (libusb_control_transfer(h, 0xc0, 0x05, addr, 0, b, 4, 500) != 4)
    return 0xffffffff;
  return b[0] | b[1] << 8 | b[2] << 16 | static_cast<uint32_t>(b[3]) << 24;
}
static void sleep_ms(int n) {
  std::this_thread::sleep_for(std::chrono::milliseconds(n));
}
/* What the driver logged from `at` on. After Stop(), which ends its threads. */
struct Log {
  int sent = 0, lost = 0, dropped = 0;
};
static long log_end(std::FILE *diag) {
  std::fflush(diag);
  std::fseek(diag, 0, SEEK_END);
  return std::ftell(diag);
}
static Log log_since(std::FILE *diag, long at) {
  Log l;
  std::fflush(diag);
  std::fseek(diag, at, SEEK_SET);
  for (char line[1024]; std::fgets(line, sizeof line, diag);) {
    l.sent += std::strstr(line, "\"fw_us\"") != nullptr;
    l.lost += std::strstr(line, "never landed") != nullptr;
    l.dropped += std::strstr(line, "H2C 0x") && std::strstr(line, "dropped");
  }
  std::fseek(diag, 0, SEEK_END);
  return l;
}
static SelectedChannel mhz20(int ch) {
  return {static_cast<uint8_t>(ch), 0, CHANNEL_WIDTH_20};
}

int main(int argc, char **argv) {
  const int from = argc > 2 ? std::atoi(argv[1]) : 36;
  const int to = argc > 2 ? std::atoi(argv[2]) : 40;
  const int passes = argc > 3 ? std::atoi(argv[3]) : 2;

  std::FILE *diag = std::tmpfile();
  if (!diag)
    return 2;
  auto logger = std::make_shared<Logger>();
  logger->set_diag_stream(diag);
  logger->events().configure(diag);

  libusb_context *ctx = nullptr;
  if (libusb_init(&ctx) < 0)
    return 2;
  uint16_t vid = 0x0bda, pid = 0;
  if (const char *e = std::getenv("DEVOURER_VID"))
    vid = static_cast<uint16_t>(std::strtoul(e, nullptr, 0));
  if (const char *e = std::getenv("DEVOURER_PID"))
    pid = static_cast<uint16_t>(std::strtoul(e, nullptr, 0));
  auto *h = libusb_open_device_with_vid_pid(ctx, vid, pid);
  if (!h) {
    std::fprintf(stderr, "open %04x:%04x failed\n", vid, pid);
    return 2;
  }
  std::shared_ptr<devourer::UsbDeviceLock> lock;
  if (devourer::claim_interface_then_reset(h, devourer::find_wifi_interface(h),
                                           logger, true, lock, {}, ctx) != 0)
    return 2;
  auto cfg = devourer_config_from_env();
  cfg.tuning.fastretune_fw = 2;
  cfg.debug.hop_prof = true;
  WiFiDriver wifi(logger);
  auto dev = wifi.CreateRadio(h, ctx, lock, cfg);
  if (!dev)
    return 2;
  const auto caps = dev->GetAdapterCaps();
  /* RF18 of path A, whose low byte is the channel, as the baseband shows it. */
  uint16_t rf18 = 0;
  if (caps.generation == devourer::ChipGeneration::Jaguar2)
    rf18 = 0x2860;
  else if (caps.generation == devourer::ChipGeneration::Jaguar3)
    rf18 = 0x3c60;
  if (!rf18) {
    std::fprintf(stderr, "%s has no firmware channel switch\n", caps.chip_name);
    return 2;
  }

  int bad = 0;
  if (caps.chip_id == 0x0a && from > 14) { /* the 8822B, whichever its bus */
    dev->InitWrite(mhz20(52));
    const uint32_t full = reg32(h, 0x838);
    const long at = log_end(diag);
    for (int dwell : {5, 30, 100}) {
      dev->SetMonitorChannel(mhz20(from));
      for (int i = 0; i < 3; ++i) {
        dev->FastRetune(static_cast<uint8_t>(i % 2 ? from : 52), true);
        sleep_ms(dwell);
      }
      sleep_ms(300);
      const uint32_t hop = reg32(h, 0x838);
      const int on = static_cast<int>(reg32(h, rf18) & 0xff);
      std::printf("3 hops %d ms apart to 52: radio on %d%s, 0x838 %08x, a full set "
                  "writes %08x%s\n",
                  dwell, on, on == 52 ? "" : " WRONG", hop, full,
                  hop == full ? "" : " WRONG");
      bad += on != 52 || hop != full;
    }
    dev->Stop();
    const int sent = log_since(diag, at).sent;
    std::printf("9 hops, %d sent\n", sent);
    bad += sent == 0;
  }

  for (int pass = 1; pass <= passes; ++pass) {
    dev->InitWrite(mhz20(from));
    const long at = log_end(diag);
    long first_us = 0, slowest_us = 0;
    for (int i = 0; i < 8; ++i) {
      const auto t0 = std::chrono::steady_clock::now();
      dev->FastRetune(static_cast<uint8_t>(i % 2 ? from : to), true);
      const long us = static_cast<long>(
          std::chrono::duration_cast<std::chrono::microseconds>(
              std::chrono::steady_clock::now() - t0)
              .count());
      if (i == 0)
        first_us = us;
      slowest_us = us > slowest_us ? us : slowest_us;
      sleep_ms(100);
    }
    dev->Stop(); /* joins the runtime thread: the log is complete */
    const Log l = log_since(diag, at);
    std::printf("bring-up %d: %d hops, %d sent, %d lost, %d dropped, first %ld us, "
                "slowest %ld us\n",
                pass, 8, l.sent, l.lost, l.dropped, first_us, slowest_us);
    bad += l.lost + (l.sent == 0);
  }

  for (int dwell : {1, 3, 10}) {
    dev->InitWrite(mhz20(from));
    const long at = log_end(diag);
    for (int i = 0; i < 3; ++i) {
      dev->FastRetune(static_cast<uint8_t>(i % 2 ? from : to), true);
      sleep_ms(dwell);
    }
    sleep_ms(400);
    const int on = static_cast<int>(reg32(h, rf18) & 0xff);
    dev->Stop();
    const int sent = log_since(diag, at).sent;
    std::printf("3 hops %d ms apart, %d sent: to %d, radio on %d%s\n", dwell, sent,
                to, on, on == to ? "" : " WRONG");
    bad += on != to || sent == 0;
  }

  dev.reset();
  libusb_release_interface(h, 0);
  libusb_close(h);
  libusb_exit(ctx);
  return bad ? 1 : 0;
}
