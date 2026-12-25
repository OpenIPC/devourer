/* The four H2C mailboxes (0x1d0 + 4 * box, busy bits in 0x1cc) of Jaguar2 and
 * Jaguar3, on a fake transport whose firmware reads the boxes in turn, as the
 * real one does. A box still unread is not written over: the firmware would then
 * wait at another box than the one the driver writes next, and no later command
 * would arrive. Prints the failing case and exits nonzero. */
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <vector>

#include "jaguar2/HalJaguar2.h"
#include "jaguar3/HalJaguar3.h"
#include "jaguar3/RadioManagementJaguar3.h"
#include "logger.h"

using namespace devourer;

namespace {

struct FakeTransport final : ITransport {
  std::map<int, uint8_t> reg;
  int next = 0;              /* the box the firmware reads next */
  std::vector<uint8_t> read; /* the commands it has read */

  void firmware_runs() {
    for (; reg[0x1cc] >> next & 1; next = (next + 1) & 3) {
      read.push_back(reg[0x1d0 + 4 * next]);
      reg[0x1cc] &= static_cast<uint8_t>(~(1u << next));
    }
  }

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override { return reg[a]; }
  uint16_t read16(uint16_t a) override {
    return static_cast<uint16_t>(reg[a] | reg[a + 1] << 8);
  }
  uint32_t read32(uint16_t a) override {
    return read16(a) | static_cast<uint32_t>(read16(static_cast<uint16_t>(a + 2))) << 16;
  }
  bool write8(uint16_t a, uint8_t v) override {
    reg[a] = v;
    return true;
  }
  bool write16(uint16_t a, uint16_t v) override {
    return write8(a, static_cast<uint8_t>(v)) &&
           write8(static_cast<uint16_t>(a + 1), static_cast<uint8_t>(v >> 8));
  }
  bool write32(uint16_t a, uint32_t v) override {
    if (a >= 0x1d0 && a < 0x1e0)
      reg[0x1cc] |= static_cast<uint8_t>(1u << (a - 0x1d0) / 4);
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
};

int g_fail = 0;
void check(bool ok, const char *gen, const char *what) {
  if (ok)
    return;
  ++g_fail;
  std::printf("FAIL %s: %s\n", gen, what);
}

template <class Hal>
void mailbox(const char *gen, FakeTransport &t, Hal &hal) {
  bool sent = true;
  for (uint32_t id = 1; id <= 6; ++id) {
    sent = hal.send_h2c_raw(id, 0) && sent;
    if (id == 2)
      t.firmware_runs(); /* start in the middle: the next box is 2 */
  }
  check(sent, gen, "a command for a free box was not sent");
  check(!hal.send_h2c_raw(7, 0), gen, "a command for an unread box was sent");
  check(t.reg[0x1d8] == 3, gen, "an unread box was written over");
  t.firmware_runs();
  check(hal.send_h2c_raw(8, 0), gen, "no command goes out after a dropped one");
  t.firmware_runs();
  check(t.read == std::vector<uint8_t>({1, 2, 3, 4, 5, 6, 8}), gen,
        "the firmware did not read each sent command once, in order");
}

} // namespace

int main() {
  const Logger_t log = std::make_shared<Logger>();
  DeviceConfig cfg;
  cfg.tuning.fastretune_fw = 1;
  {
    auto t = std::make_shared<FakeTransport>();
    jaguar2::HalJaguar2 hal(RtlAdapter(t, log, cfg), log,
                            jaguar2::ChipVariant::C8822B, cfg);
    mailbox("Jaguar2", *t, hal);
  }
  {
    auto t = std::make_shared<FakeTransport>();
    jaguar3::HalJaguar3 hal(RtlAdapter(t, log, cfg), log,
                            jaguar3::ChipVariant::C8822C, cfg);
    mailbox("Jaguar3", *t, hal);
  }
  {
    auto t = std::make_shared<FakeTransport>();
    jaguar3::RadioManagementJaguar3 rm(RtlAdapter(t, log, cfg), log,
                                       jaguar3::ChipVariant::C8822C, cfg);
    bool takes = false;
    rm.set_h2c_sender([&](uint32_t, uint32_t) { return takes; });
    rm.set_channel_bwmode(36, 0, CHANNEL_WIDTH_20);
    check(!rm.fast_retune(40, 0, CHANNEL_WIDTH_20, true), "Jaguar3",
          "a hop whose command was not sent counts as done");
    takes = true;
    check(rm.fast_retune(40, 0, CHANNEL_WIDTH_20, true), "Jaguar3",
          "a hop is refused after one that was not sent");
  }
  std::printf("h2c_box_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
