/* The four H2C mailboxes (0x1d0 + 4 * box, busy bits in 0x1cc) of Jaguar2 and
 * Jaguar3, on a fake transport whose firmware reads the boxes in turn, as the
 * real one does, and starts at box 0 when it boots. A box still unread is not
 * written over, and the driver starts at box 0 after a download too: otherwise
 * the firmware waits at another box than the one the driver writes next, and no
 * later command arrives. The bring-ups are the devices' own. Prints the failing
 * case and exits nonzero. */
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <ios>
#include <map>
#include <memory>
#include <thread>
#include <vector>

#include "jaguar2/HalJaguar2.h"
#include "jaguar2/RtlJaguar2Device.h"
#include "jaguar3/HalJaguar3.h"
#include "jaguar3/RadioManagementJaguar3.h"
#include "jaguar3/RtlJaguar3Device.h"
#include "logger.h"

using namespace devourer;

namespace {

struct FakeTransport final : ITransport {
  std::map<int, uint8_t> reg;
  int next = 0;              /* the box the firmware reads next */
  std::vector<uint8_t> read; /* the commands it has read */
  int polls = 0;             /* reads of the busy bits */
  int slow = 0;              /* > 0: it reads the boxes after so many polls */
  /* A channel switch it has read moves the radio (RF18 of either generation)
   * this much later. */
  std::chrono::milliseconds lag{0};
  std::chrono::steady_clock::time_point land_at;
  uint8_t landing = 0;
  bool poll_throws = false; /* the next read of the busy bits */
  enum { Works, Lost, SaidLost } box_write = Works;

  void land() {
    if (landing && std::chrono::steady_clock::now() >= land_at) {
      reg[0x2860] = reg[0x3c60] = landing;
      landing = 0;
    }
  }

  void firmware_runs() {
    for (; reg[0x1cc] >> next & 1; next = (next + 1) & 3) {
      read.push_back(reg[0x1d0 + 4 * next]);
      if (read.back() == 0x1d) {
        reg[0x838] = 0x41; /* the 8822B firmware's word on a DFS channel */
        landing = reg[0x1d1 + 4 * next];
        land_at = std::chrono::steady_clock::now() + lag;
        land();
      }
      reg[0x1cc] &= static_cast<uint8_t>(~(1u << next));
    }
  }

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override {
    if (a == 0x2860 || a == 0x3c60)
      land();
    if (a == 0x1cc) {
      if (poll_throws) {
        poll_throws = false;
        throw std::ios_base::failure("read");
      }
      ++polls;
      if (slow > 0 && --slow == 0)
        firmware_runs();
    }
    if (a == 0x06)
      return reg[a] | 0x02; /* power ready */
    if (a == 0x1703)
      return reg[a] | 0x20; /* coex register access ready */
    return reg[a];
  }
  uint16_t read16(uint16_t a) override {
    return static_cast<uint16_t>(read8(a) | read8(static_cast<uint16_t>(a + 1)) << 8);
  }
  uint32_t read32(uint16_t a) override {
    return read16(a) | static_cast<uint32_t>(read16(static_cast<uint16_t>(a + 2))) << 16;
  }
  bool write8(uint16_t a, uint8_t v) override {
    if (a == 0x05)
      v &= 0xFC; /* power on and off: done */
    if (a == 0x208)
      v &= 0xFE; /* link list: built */
    if (a == 0x120b)
      v &= 0x77; /* firmware DMA: done, checksum good */
    reg[a] = v;
    if (a == 0x03 && (v & 0x04) && reg[0x81] == 0x40) { /* CPU on, new firmware */
      reg[0x80] = 0x78;
      reg[0x81] = 0xC0;
      reg[0x1cc] = 0;
      next = 0;
    }
    if (a == 0x33 && !(v & 0x80)) { /* EFUSE_CTRL: a read, done, unprogrammed */
      reg[0x30] = 0xFF;
      reg[0x33] = 0x80;
    }
    return true;
  }
  bool write16(uint16_t a, uint16_t v) override {
    return write8(a, static_cast<uint8_t>(v)) &&
           write8(static_cast<uint16_t>(a + 1), static_cast<uint8_t>(v >> 8));
  }
  bool write32(uint16_t a, uint32_t v) override {
    if (a >= 0x1d0 && a < 0x1e0) {
      if (box_write == Lost)
        return false;
      reg[0x1cc] |= static_cast<uint8_t>(1u << (a - 0x1d0) / 4);
    }
    if (a == 0xc90 && (v >> 20 & 0xff) == 0x18) /* Jaguar2's RF18 write, path A */
      reg[0x2860] = static_cast<uint8_t>(v);
    return write16(a, static_cast<uint16_t>(v)) &&
           write16(static_cast<uint16_t>(a + 2), static_cast<uint16_t>(v >> 16)) &&
           !(a >= 0x1d0 && a < 0x1e0 && box_write == SaidLost);
  }
  /* The channel the radio ends on, once everything has been read and landed. */
  int ends_on(int rf18) {
    firmware_runs();
    std::this_thread::sleep_for(lag);
    land();
    return reg[rf18];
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
  /* A write that fails: not sent, and the next command goes to the same box. If
   * it arrived all the same, it counts as sent. */
  t.read.clear();
  t.box_write = FakeTransport::Lost;
  check(!hal.send_h2c_raw(9, 0), gen, "a command whose write failed was sent");
  t.box_write = FakeTransport::SaidLost;
  check(hal.send_h2c_raw(10, 0), gen, "a command that arrived was not sent");
  t.box_write = FakeTransport::Works;
  hal.send_h2c_raw(11, 0);
  t.firmware_runs();
  check(t.read == std::vector<uint8_t>({10, 11}), gen,
        "the boxes are out of step after a failed write");
}

using Cmds = std::vector<uint8_t>;
constexpr SelectedChannel kCh36{36, 0, CHANNEL_WIDTH_20};

/* A Jaguar2 hop: one whose command was not sent says so and is not waited for. */
void jaguar2_hop(const Logger_t &log, const DeviceConfig &cfg) {
  auto t = std::make_shared<FakeTransport>();
  jaguar2::HalJaguar2 hal(RtlAdapter(t, log, cfg), log,
                          jaguar2::ChipVariant::C8822B, cfg);
  hal.set_channel_bw(36, 0, 0, 0);
  check(hal.fast_retune(40, 0, 0, true), "Jaguar2", "a hop was refused");
  t->firmware_runs();
  for (uint32_t id = 1; id <= 4; ++id)
    hal.send_h2c_raw(id, 0);
  t->polls = 0;
  check(!hal.fast_retune(36, 0, 0, true), "Jaguar2",
        "a hop whose command was not sent counts as done");
  check(t->polls == 31, "Jaguar2", "a hop does not wait 30 tries");
  t->firmware_runs();
  check(hal.fast_retune(36, 0, 0, true), "Jaguar2",
        "a hop is refused after one that was not sent");
  t->firmware_runs();
  check(t->read == Cmds({0x1d, 1, 2, 3, 4, 0x1d}), "Jaguar2",
        "the firmware did not read each hop's command once");
  /* On a DFS channel the driver's 0x838 stands, not the firmware's. */
  t->slow = 20;
  hal.fast_retune(52, 0, 0, true);
  t->slow = 0;
  t->firmware_runs();
  check((t->reg[0x838] & 0xf0) == 0x50, "Jaguar2",
        "the firmware's 0x838 stands after a hop to a DFS channel");
  hal.set_channel_bw(36, 0, 0, 0);
  /* A switch the firmware has not read yet is late, not lost: neither the next
   * hop nor a full set may be undone by it, one repeated after a failed read
   * included. */
  t->lag = std::chrono::milliseconds(60);
  for (int c = 0; c < 3; ++c) {
    hal.fast_retune(40, 0, 0, true);
    t->slow = 40;
    if (c == 0)
      check(hal.fast_retune(44, 0, 0, true), "Jaguar2",
            "a hop after a late switch does not use the firmware");
    if (c == 2) {
      t->poll_throws = true;
      try {
        hal.set_channel_bw(44, 0, 0, 0);
      } catch (const std::ios_base::failure &) {
      }
      t->poll_throws = false;
    }
    if (c > 0)
      hal.set_channel_bw(44, 0, 0, 0);
    t->slow = 0;
    check(t->ends_on(0x2860) == 44, "Jaguar2",
          c == 0   ? "a late switch undoes the hop after it"
          : c == 1 ? "a late switch undoes the full set after it"
                   : "a late switch undoes a full set repeated after a throw");
    hal.set_channel_bw(36, 0, 0, 0);
  }
}

/* A second bring-up: the firmware starts at box 0 again, so must the driver. */
void jaguar2_reinit(const Logger_t &log, DeviceConfig cfg) {
  cfg.tuning.skip_iqk = true;      /* it would wait for a calibration engine */
  cfg.tuning.thermal_track = false; /* the fake is single-threaded */
  auto t = std::make_shared<FakeTransport>();
  RtlJaguar2Device dev(RtlAdapter(t, log, cfg), log,
                       jaguar2::ChipVariant::C8822B, cfg);
  for (int i = 0; i < 2; ++i) {
    dev.InitWrite(kCh36);
    t->read.clear();
    dev.FastRetune(40, true);
    t->firmware_runs();
    check(t->read == Cmds({0x1d}), "Jaguar2",
          i ? "a hop does not arrive after a second bring-up"
            : "a hop does not arrive after a bring-up");
  }
}

void jaguar3_reinit(const Logger_t &log, DeviceConfig cfg) {
  cfg.tuning.skip_iqk = true;
  cfg.tuning.j3_runtime_thread = false;
  auto t = std::make_shared<FakeTransport>();
  RtlJaguar3Device dev(RtlAdapter(t, log, cfg), log,
                       jaguar3::ChipVariant::C8822C, cfg);
  for (int i = 0; i < 2; ++i) {
    t->read.clear();
    t->slow = 100;
    dev.InitWrite(kCh36);
    check(t->read == Cmds({0x20, 0x61, 0x60}), "Jaguar3",
          i ? "a second bring-up ends before its commands are read"
            : "a bring-up ends before its commands are read");
  }
  /* A late switch, as for Jaguar2, and a bandwidth toggle between. */
  t->slow = 0;
  t->lag = std::chrono::milliseconds(60);
  const SelectedChannel ch44{44, 0, CHANNEL_WIDTH_20};
  for (int c = 0; c < 4; ++c) {
    dev.SetMonitorChannel(kCh36);
    t->read.clear();
    dev.FastRetune(40, true);
    t->slow = 40;
    if (c == 0)
      dev.FastRetune(44, true);
    if (c == 2) {
      t->poll_throws = true;
      try {
        dev.SetMonitorChannel(ch44);
      } catch (const std::ios_base::failure &) {
      }
      t->poll_throws = false;
    }
    if (c == 1 || c == 2)
      dev.SetMonitorChannel(ch44);
    if (c == 3) {
      dev.FastSetBandwidth(CHANNEL_WIDTH_10);
      dev.FastRetune(44, true);
    }
    t->slow = 0;
    check(t->ends_on(0x3c60) == 44, "Jaguar3",
          c == 0   ? "a late switch undoes the hop after it"
          : c == 1 ? "a late switch undoes the full set after it"
          : c == 2 ? "a late switch undoes a full set repeated after a throw"
                   : "a late switch undoes a hop after a bandwidth toggle");
    if (c == 0)
      check(t->read.size() == 2, "Jaguar3",
            "a hop after a late switch does not use the firmware");
  }
  t->lag = std::chrono::milliseconds(0);
  dev.SetMonitorChannel(kCh36);
  dev.InitWrite(kCh36);
  /* The beacon's command waits for the vendor's 100 tries. Boxes 3, 0, 1, 2: */
  for (uint8_t ch : {40, 36, 40, 36}) {
    dev.FastRetune(ch, true);
    t->reg[0x3c60] = ch; /* landed, though its box still reads as unread */
  }
  t->polls = 0;
  dev.FastRetune(40, true); /* refused: takes the full path */
  check(t->polls == 31, "Jaguar3", "a hop does not wait 30 tries");
  const uint8_t beacon[64] = {0x80};
  t->polls = 0;
  check(!dev.StartBeacon(beacon, sizeof beacon, 100), "Jaguar3",
        "a beacon counts as armed though its command was not sent");
  check(t->polls == 101, "Jaguar3", "the beacon's command does not wait 100 tries");
  t->firmware_runs();
  check(dev.StartBeacon(beacon, sizeof beacon, 100), "Jaguar3",
        "no beacon starts once the boxes are read");
  dev.StopBeacon();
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
  jaguar2_hop(log, cfg);
  jaguar2_reinit(log, cfg);
  jaguar3_reinit(log, cfg);
  std::printf("h2c_box_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
