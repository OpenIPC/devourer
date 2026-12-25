// h2c_reinit_check.cpp — do firmware channel switches still arrive right after
// a bring-up, and after a second one? Hops with the firmware switch
// (H2C 0x1D, tuning.fastretune_fw) between two channels, 100 ms apart: right
// after InitWrite, then after Stop() and a second InitWrite in the same
// process. A switch that never landed is found at the next hop (one RF18 read)
// and logged; this counts those lines, so the last hop of a pass is not
// checked. Sends no frames.
//
// "sent" counts the hops the firmware path served, "lost" the switches that
// never landed, "dropped" the commands not sent because the firmware had not
// read the mailbox. Exit 1 if any was lost or a pass sent none. "first" is how
// long the first hop took.
//
// Build: g++ -std=c++20 -O2 -Isrc -Iexamples/common tests/h2c_reinit_check.cpp \
//   examples/common/env_config.cpp build/libdevourer.a \
//   $(pkg-config --cflags --libs libusb-1.0) -lpthread -o build/h2c_reinit_check
// Run: DEVOURER_VID=0x0bda DEVOURER_PID=0xc812 build/h2c_reinit_check [from to [passes]]
//   default 36 40 2; two bands (36 6) use DEVOURER_FASTRETUNE_FW=2's switch.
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

  int lost_all = 0;
  for (int pass = 1; pass <= passes; ++pass) {
    if (pass > 1)
      dev->Stop();
    dev->InitWrite(SelectedChannel{static_cast<uint8_t>(from), 0,
                                   CHANNEL_WIDTH_20});
    std::fflush(diag);
    const long at = std::ftell(diag);
    long first_us = 0;
    for (int i = 0; i < 8; ++i) {
      const auto t0 = std::chrono::steady_clock::now();
      dev->FastRetune(static_cast<uint8_t>(i % 2 ? from : to), true);
      if (i == 0)
        first_us = static_cast<long>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - t0)
                .count());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    dev->Stop(); /* joins the runtime thread: the log is complete */
    std::fflush(diag);
    std::fseek(diag, at, SEEK_SET);
    int sent = 0, lost = 0, dropped = 0;
    for (char line[1024]; std::fgets(line, sizeof line, diag);) {
      sent += std::strstr(line, "\"fw_us\"") != nullptr;
      lost += std::strstr(line, "never landed") != nullptr;
      dropped += std::strstr(line, "H2C 0x") && std::strstr(line, "dropped");
    }
    std::fseek(diag, 0, SEEK_END);
    std::printf("bring-up %d: %d hops, %d sent, %d lost, %d dropped, first %ld us\n",
                pass, 8, sent, lost, dropped, first_us);
    lost_all += lost + (sent == 0);
  }
  dev.reset();
  libusb_release_interface(h, 0);
  libusb_close(h);
  libusb_exit(ctx);
  return lost_all ? 1 : 0;
}
