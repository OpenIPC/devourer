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
#include <cstring>
#include <functional>
#include <ios>
#include <map>
#include <memory>
#include <stdexcept>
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
  std::chrono::milliseconds poll_takes{0}; /* a read of the busy bits */
  bool deaf = false; /* it reads the boxes, but no switch moves the radio */
  bool look_throws = false; /* so does the first read after a failed write */
  bool gone = false;        /* so do all of them */
  /* > 0: it reads a box this long after it was written (time, not polls: a sleep
   * of 1 ms can take 15). 0: only when told to. */
  std::chrono::milliseconds slow{0};
  std::chrono::steady_clock::time_point read_at;
  /* A channel switch it has read moves the radio (RF18 of either generation)
   * this much later. */
  std::chrono::milliseconds lag{0};
  std::chrono::steady_clock::time_point land_at;
  uint8_t landing = 0;
  /* The 8822B firmware writes its own word on a DFS channel, 0.3 ms after the
   * read of the switch. */
  bool word_due = false;
  std::chrono::steady_clock::time_point word_at;
  int poll_throws = 0; /* 1: the next read of the busy bits, 2: the one after */
  bool antenna_throws = false; /* the next read of the antenna switch, once sent */
  enum { Works, Lost, SaidLost, SaidLostRead } box_write = Works;
  bool failed = false; /* the last write of a box */

  void word(bool now) {
    if (word_due && (now || std::chrono::steady_clock::now() >= word_at)) {
      reg[0x838] = 0x41;
      word_due = false;
    }
  }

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
        word_due = true;
        word_at = std::chrono::steady_clock::now() + std::chrono::microseconds(300);
        landing = deaf ? 0 : reg[0x1d1 + 4 * next];
        land_at = std::chrono::steady_clock::now() + lag;
        land();
      }
      reg[0x1cc] &= static_cast<uint8_t>(~(1u << next));
    }
  }

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override {
    if (look_throws && failed) {
      failed = gone;
      throw std::ios_base::failure("read");
    }
    if (a == 0x2860 || a == 0x3c60)
      land();
    if (a == 0x1cc) {
      if (poll_throws && --poll_throws == 0)
        throw std::ios_base::failure("read");
      std::this_thread::sleep_for(poll_takes);
      if (slow.count() && std::chrono::steady_clock::now() >= read_at)
        firmware_runs();
    }
    if (a == 0xcbc && antenna_throws && (reg[0x1cc] & 0x0f)) {
      antenna_throws = false;
      throw std::ios_base::failure("read");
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
      failed = box_write != Works;
      if (box_write == Lost)
        return false;
      reg[0x1cc] |= static_cast<uint8_t>(1u << (a - 0x1d0) / 4);
      read_at = std::chrono::steady_clock::now() + slow;
    }
    if (a == 0x838)
      word(false);
    if (a == 0xc90 && (v >> 20 & 0xff) == 0x18) /* Jaguar2's RF18 write, path A */
      reg[0x2860] = static_cast<uint8_t>(v);
    write16(a, static_cast<uint16_t>(v));
    write16(static_cast<uint16_t>(a + 2), static_cast<uint16_t>(v >> 16));
    if (a >= 0x1d0 && a < 0x1e0 && box_write != Works) {
      if (box_write == SaidLostRead) /* read before the write came back failed */
        firmware_runs();
      return false;
    }
    return true;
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
   * it arrived all the same, it counts as sent, or throws where it was read already
   * and only looks so. The next command goes to the next box then. */
  t.read.clear();
  t.box_write = FakeTransport::Lost;
  check(!hal.send_h2c_raw(9, 0), gen, "a command whose write failed was sent");
  t.box_write = FakeTransport::SaidLost;
  check(hal.send_h2c_raw(10, 0), gen, "a command that arrived was not sent");
  t.firmware_runs();
  t.box_write = FakeTransport::SaidLostRead;
  bool threw = false;
  try {
    hal.send_h2c_raw(11, 0);
  } catch (const std::runtime_error &) {
    threw = true;
  }
  check(threw, gen, "a command that may have arrived is reported as certain");
  t.box_write = FakeTransport::Works;
  hal.send_h2c_raw(12, 0);
  t.firmware_runs();
  check(t.read == std::vector<uint8_t>({10, 11, 12}), gen,
        "the boxes are out of step after a failed write");
}

/* A failed write of a channel switch. Where the boxes may be out of step after it,
 * no switch is sent any more: one could stay in a box and move the radio later. */
template <class NewHal>
void failed_switch(const char *gen, const NewHal &new_hal) {
  for (int c = 0; c < 6; ++c) {
    auto t = std::make_shared<FakeTransport>();
    auto hal = new_hal(t);
    const uint32_t to36 = 0x0200241d, to40 = 0x0200281d;
    for (uint32_t m : {to36, to40, to36, to40}) { /* box 0 is next, and holds to36 */
      hal->send_h2c_raw(m, 0);
      t->firmware_runs();
    }
    t->read.clear();
    t->box_write = c == 1             ? FakeTransport::SaidLost
                   : c == 2 || c == 5 ? FakeTransport::SaidLostRead
                                      : FakeTransport::Lost;
    t->look_throws = c >= 4;
    bool sent = false, threw = false;
    try {
      sent = hal->send_h2c_raw(c == 3 ? to40 : to36, 0);
    } catch (const std::exception &) {
      threw = true;
    }
    t->look_throws = false;
    t->box_write = FakeTransport::Works;
    t->firmware_runs();
    /* 1: still unread, 3: another command is in the box. Both are certain. */
    const bool certain = c == 1 || c == 3;
    check(sent == (c == 1) && threw == !certain, gen,
          "a failed switch is reported wrong");
    check(hal->send_h2c_raw(to40, 0) == certain, gen,
          certain ? "no switch goes out after a failed write that is certain"
                  : "a switch goes out though the boxes may be out of step");
    t->firmware_runs();
    if (certain)
      check((t->reg[0x1cc] & 0x0f) == 0, gen, "a switch stays in its box");
    check(hal->send_h2c_raw(0x58, 0), gen, "no other command goes out");
  }
}

/* The same through a device whose radio is on 36 and whose four boxes hold hops
 * between 36 and 40: whatever becomes of the write, the hop to 40 ends there. */
template <class Dev>
void failed_hop(const char *gen, FakeTransport &t, Dev &dev, int rf18,
                const std::function<void()> &bring_up) {
  for (int c = 0; c < 5; ++c) {
    bring_up();
    for (uint8_t ch : {40, 36, 40, 36}) {
      dev.FastRetune(ch, true);
      t.firmware_runs();
    }
    t.lag = std::chrono::milliseconds(c == 3 ? 60 : 0);
    t.box_write = c == 3 ? FakeTransport::SaidLostRead : FakeTransport::Lost;
    t.look_throws = c == 1 || c == 4;
    t.gone = c == 4;
    if (c == 2) /* another command in the box: certain, not sent */
      t.reg[0x1d3] = t.reg[0x1d7] = t.reg[0x1db] = t.reg[0x1df] = 0;
    try {
      dev.FastRetune(40, true);
      check(c != 4, gen, "a hop on a dead bus counts as done");
    } catch (const std::exception &) {
      check(c == 4, gen, "a hop with one failed read throws");
    }
    t.box_write = FakeTransport::Works;
    t.look_throws = t.gone = false;
    if (c == 4)
      dev.FastRetune(40, true);
    if (c != 3) /* 3: it lands late, so hop back before it has */
      check(t.ends_on(rf18) == 40, gen,
            c == 0   ? "a hop whose write was lost leaves the radio behind"
            : c == 1 ? "a hop whose write and a read failed leaves the radio behind"
            : c == 2 ? "a hop that was not sent leaves the radio behind"
                     : "a hop repeated after it threw does nothing");
    dev.FastRetune(36, true);
    check(t.ends_on(rf18) == 36, gen,
          c != 3 ? "the hop back leaves the radio behind"
                 : "a hop said to be lost lands on top of the hop back");
    t.lag = std::chrono::milliseconds(0);
  }
}

/* How long f takes. */
template <class F> std::chrono::milliseconds took(const F &f) {
  const auto t0 = std::chrono::steady_clock::now();
  f();
  return std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - t0);
}
using std::chrono::milliseconds;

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
  bool hopped = true;
  const auto hop = [&] { hopped = hal.fast_retune(36, 0, 0, true); };
  check(took(hop) >= milliseconds(3), "Jaguar2", "a hop does not wait 3 ms");
  check(!hopped, "Jaguar2", "a hop whose command was not sent counts as done");
  t->poll_takes = milliseconds(10); /* as if on a coarse clock: 30 would be 300 ms */
  check(took(hop) < milliseconds(150), "Jaguar2", "a hop's wait counts tries, not time");
  t->poll_takes = milliseconds(0);
  t->firmware_runs();
  check(hal.fast_retune(36, 0, 0, true), "Jaguar2",
        "a hop is refused after one that was not sent");
  t->firmware_runs();
  check(t->read == Cmds({0x1d, 1, 2, 3, 4, 0x1d}), "Jaguar2",
        "the firmware did not read each hop's command once");
  /* On a DFS channel the driver's 0x838 stands, not the firmware's. */
  t->slow = std::chrono::milliseconds(30);
  hal.fast_retune(52, 0, 0, true);
  t->slow = std::chrono::milliseconds(0);
  t->firmware_runs();
  t->word(true);
  check((t->reg[0x838] & 0xf0) == 0x50, "Jaguar2",
        "the firmware's 0x838 stands after a hop to a DFS channel");
  hal.set_channel_bw(36, 0, 0, 0);
  /* A switch the firmware has not read yet is late, not lost: neither the next
   * hop nor a full set may be undone by it, one repeated after a failed read
   * included. */
  t->lag = std::chrono::milliseconds(60);
  for (int c = 0; c < 3; ++c) {
    t->slow = std::chrono::milliseconds(60);
    hal.fast_retune(40, 0, 0, true);
    if (c == 0)
      check(hal.fast_retune(44, 0, 0, true), "Jaguar2",
            "a hop after a late switch does not use the firmware");
    if (c == 2) {
      t->poll_throws = 1;
      try {
        hal.set_channel_bw(44, 0, 0, 0);
      } catch (const std::ios_base::failure &) {
      }
      t->poll_throws = 0;
    }
    if (c > 0)
      hal.set_channel_bw(44, 0, 0, 0);
    t->slow = std::chrono::milliseconds(0);
    check(t->ends_on(0x2860) == 44, "Jaguar2",
          c == 0   ? "a late switch undoes the hop after it"
          : c == 1 ? "a late switch undoes the full set after it"
                   : "a late switch undoes a full set repeated after a throw");
    hal.set_channel_bw(36, 0, 0, 0);
  }
}

/* A second bring-up: the firmware starts at box 0 again, so must the driver. */
[[maybe_unused]] void jaguar2_reinit(const Logger_t &log, DeviceConfig cfg) {
  cfg.tuning.skip_iqk = true;      /* it would wait for a calibration engine */
  cfg.tuning.thermal_track = false; /* the fake is single-threaded */
  cfg.tuning.fastretune_fw = 2;     /* across bands too */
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
    if (i)
      break;
    /* May be out of step now: no switch until the next bring-up. */
    t->box_write = FakeTransport::SaidLostRead;
    dev.FastRetune(36, true);
    t->box_write = FakeTransport::Works;
  }
  failed_hop("Jaguar2", *t, dev, 0x2860, [&] { dev.InitWrite(kCh36); });
  dev.InitWrite(kCh36);
  /* A read that fails once the switch to a DFS channel is sent: driver and radio
   * must still agree, or the hop back is taken for no change. */
  for (bool back : {true, false}) {
    dev.SetMonitorChannel(kCh36);
    t->poll_throws = 2;
    t->slow = std::chrono::milliseconds(30);
    dev.FastRetune(52, true);
    t->poll_throws = 0;
    if (back)
      dev.FastRetune(36, true);
    else
      dev.FastSetBandwidth(CHANNEL_WIDTH_10);
    t->slow = std::chrono::milliseconds(0);
    check(t->ends_on(0x2860) == (back ? 36 : 52), "Jaguar2",
          back ? "a failed read after the switch: the hop back does nothing"
               : "a failed read after the switch: the toggle retunes");
  }
  dev.SetMonitorChannel(kCh36);
  t->antenna_throws = true;
  t->slow = std::chrono::milliseconds(30);
  dev.FastRetune(6, true);
  check(!t->antenna_throws, "Jaguar2", "no antenna switch on a hop across bands");
  dev.FastRetune(36, true);
  t->slow = std::chrono::milliseconds(0);
  check(t->ends_on(0x2860) == 36, "Jaguar2",
        "a failed antenna switch: the hop back does nothing");
}

void jaguar3_reinit(const Logger_t &log, DeviceConfig cfg) {
  cfg.tuning.skip_iqk = true;
  cfg.tuning.j3_runtime_thread = false;
  auto t = std::make_shared<FakeTransport>();
  RtlJaguar3Device dev(RtlAdapter(t, log, cfg), log,
                       jaguar3::ChipVariant::C8822C, cfg);
  for (int i = 0; i < 2; ++i) {
    t->read.clear();
    t->slow = std::chrono::milliseconds(100);
    dev.InitWrite(kCh36);
    check(t->read == Cmds({0x20, 0x61, 0x60}), "Jaguar3",
          i ? "a second bring-up ends before its commands are read"
            : "a bring-up ends before its commands are read");
  }
  /* A late switch, as for Jaguar2, and a bandwidth toggle between. */
  t->slow = std::chrono::milliseconds(0);
  t->lag = std::chrono::milliseconds(60);
  const SelectedChannel ch44{44, 0, CHANNEL_WIDTH_20};
  for (int c = 0; c < 4; ++c) {
    dev.SetMonitorChannel(kCh36);
    t->read.clear();
    t->slow = std::chrono::milliseconds(60);
    dev.FastRetune(40, true);
    if (c == 0)
      dev.FastRetune(44, true);
    if (c == 2) {
      t->poll_throws = 1;
      try {
        dev.SetMonitorChannel(ch44);
      } catch (const std::ios_base::failure &) {
      }
      t->poll_throws = 0;
    }
    if (c == 1 || c == 2)
      dev.SetMonitorChannel(ch44);
    if (c == 3) {
      dev.FastSetBandwidth(CHANNEL_WIDTH_10);
      dev.FastRetune(44, true);
    }
    t->slow = std::chrono::milliseconds(0);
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
  /* A bring-up does not wait for a switch of the session before it. */
  for (bool rx : {true, false}) {
    dev.SetMonitorChannel(kCh36);
    t->deaf = true;
    dev.FastRetune(40, true);
    t->firmware_runs();
    t->deaf = false;
    std::FILE *diag = std::tmpfile();
    log->set_diag_stream(diag);
    if (rx)
      dev.Init([](const Packet &) {}, kCh36);
    else
      dev.InitWrite(kCh36);
    std::fflush(diag);
    log->set_diag_stream(stderr);
    std::rewind(diag);
    bool waited = false;
    for (char line[1024]; std::fgets(line, sizeof line, diag);)
      waited = waited || std::strstr(line, "never landed");
    std::fclose(diag);
    check(!waited, "Jaguar3",
          rx ? "Init waits for a switch of the session before it"
             : "InitWrite waits for a switch of the session before it");
  }
  /* It sends switches again where that session no longer could. */
  t->box_write = FakeTransport::SaidLostRead;
  dev.FastRetune(40, true);
  t->box_write = FakeTransport::Works;
  dev.InitWrite(kCh36);
  t->firmware_runs();
  t->read.clear();
  dev.FastRetune(40, true);
  t->firmware_runs();
  check(t->read == Cmds({0x1d}), "Jaguar3",
        "no hop arrives after a bring-up that follows a failed write");
  failed_hop("Jaguar3", *t, dev, 0x3c60, [&] {
    dev.SetMonitorChannel(kCh36);
    dev.InitWrite(kCh36);
    t->firmware_runs();
  });
  dev.SetMonitorChannel(kCh36);
  dev.InitWrite(kCh36);
  /* The beacon's command waits the vendor's 100 ms. Boxes 3, 0, 1, 2: */
  for (uint8_t ch : {40, 36, 40, 36}) {
    dev.FastRetune(ch, true);
    t->reg[0x3c60] = ch; /* landed, though its box still reads as unread */
  }
  const uint8_t beacon[64] = {0x80};
  bool armed = true;
  const auto arm = [&] { armed = dev.StartBeacon(beacon, sizeof beacon, 100); };
  check(took(arm) >= milliseconds(100), "Jaguar3",
        "the beacon's command does not wait 100 ms");
  check(!armed, "Jaguar3",
        "a beacon counts as armed though its command was not sent");
  t->poll_takes = milliseconds(10); /* 100 would be a second */
  check(took(arm) < milliseconds(500), "Jaguar3",
        "the beacon's wait counts tries, not time");
  t->poll_takes = milliseconds(0);
  t->firmware_runs();
  t->box_write = FakeTransport::Lost;
  t->look_throws = true;
  armed = true;
  try {
    armed = dev.StartBeacon(beacon, sizeof beacon, 100);
  } catch (const std::runtime_error &) {
    armed = false; /* rolled back */
  }
  check(!armed, "Jaguar3", "a beacon counts as armed though its command may be lost");
  t->look_throws = false;
  t->box_write = FakeTransport::Works;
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
  failed_switch("Jaguar2", [&](const std::shared_ptr<FakeTransport> &t) {
    return std::make_unique<jaguar2::HalJaguar2>(
        RtlAdapter(t, log, cfg), log, jaguar2::ChipVariant::C8822B, cfg);
  });
  failed_switch("Jaguar3", [&](const std::shared_ptr<FakeTransport> &t) {
    return std::make_unique<jaguar3::HalJaguar3>(
        RtlAdapter(t, log, cfg), log, jaguar3::ChipVariant::C8822C, cfg);
  });
  {
    auto t = std::make_shared<FakeTransport>();
    jaguar3::HalJaguar3 hal(RtlAdapter(t, log, cfg), log,
                            jaguar3::ChipVariant::C8822C, cfg);
    mailbox("Jaguar3", *t, hal);
    using Wait = jaguar3::HalJaguar3::H2cWait;
    for (uint32_t id = 1; id <= 4; ++id)
      hal.send_h2c_raw(id, 0);
    const auto hop = [&] { hal.send_h2c_raw(5, 0, Wait::Hop); };
    const auto quick = took(hop);
    check(quick >= milliseconds(3) && quick < milliseconds(90), "Jaguar3",
          "a hop does not wait 3 ms");
    t->poll_takes = milliseconds(10);
    check(took(hop) < milliseconds(150), "Jaguar3",
          "a hop's wait counts tries, not time");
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
#ifndef _WIN32 /* a Jaguar2 bring-up sleeps over 3000 times: half a minute there */
  jaguar2_reinit(log, cfg);
#endif
  jaguar3_reinit(log, cfg);
  std::printf("h2c_box_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
