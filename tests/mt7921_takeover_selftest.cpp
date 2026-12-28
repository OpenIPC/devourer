/* PcieBus::take_over_events() and halt() on a made-up card: what a process finds that goes
 * on where another one died (examples/mt7921probe program --kill does it on a real one).
 * Also the loader's queue and what Chip asks the boot ROM. No hardware. */
#include <csignal>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include <algorithm>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <unistd.h>

#include "mt7921/Chip.h"
#include "mt7921/PcieBus.h"
#include "mt7921/regs.h"

using namespace mt7921;
static constexpr uint8_t CMD_PATCH_SEM_ = 0x10;

static int g_fail = 0;
#define CHECK(x) \
  do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); g_fail++; } } while (0)

struct Card final : PcieBus {
  static constexpr uint32_t kEntries = 16, kParts = 3; /* entries per packet */
  std::map<uint32_t, uint32_t> reg;
  std::vector<uint32_t> order; /* registers written */
  uint32_t dma = 0, sent = 0, part = 0;
  int64_t held = 0, released = 0, up_at = 0;
  int64_t init_us = 0; /* from the end of a reset to INIT_DONE */
  int early = 0;       /* DMA registers touched before that */
  int cfg = memfd_create("config", 0);
  bool answers = true;
  /* The loader: armed, the bytes it still expects, what came, times armed while busy */
  bool armed = false, stuck = false;
  bool fresh = false; /* never used, which it says as if it were armed */
  uint32_t left = 0, consumed = 0;
  std::vector<uint8_t> memory;
  int rearmed = 0;
  /* The ROM: its answers to the semaphore, one after the other; what was sent to it */
  std::vector<uint8_t> semaphore;
  bool awake = false; /* by the restart command */
  std::vector<uint8_t> asked, reply;

  bool going = false; /* the firmware takes it back after the next look */
  int busy_rom = 0;   /* DMA touched while the ROM's MCU still starts */

  explicit Card(bool config_writable = true) : PcieBus("made-up", kEntries) {
    const std::string path = "/proc/self/fd/" + std::to_string(cfg);
    CHECK(!ftruncate(cfg, 64) &&
          rings(config_writable ? dup(cfg) : ::open(path.c_str(), O_RDONLY), 0));
    for (uint32_t i = 0; i < _rx_event.n; i++)
      _rx_event.desc[i].ctrl = PREP(CTL_SD_LEN0, _rx_event.buf_size);
    reg[_rx_event.regs + REG_CPU] = _rx_event.n - 1;
    reg[MT_WFSYS_SW_RST_B] = WFSYS_SW_RST_B | WFSYS_SW_INIT_DONE;
    reg[MT_MCU_DMA0_GLO_CFG] = MT_MCU_DMA0_FROM_HOST;
  }
  void hold() { reg[MT_WFSYS_SW_RST_B] = 0; }
  void dma_touched(uint32_t a) {
    const bool up = (reg[MT_WFSYS_SW_RST_B] & WFSYS_SW_RST_B) && now_us() >= up_at;
    const bool dma = (a >= MT_WFDMA0(0) && a < MT_WFDMA0(0x1000)) || a >> 12 == 0x54000;
    early += dma && !up;
    busy_rom += dma && up_at && now_us() < up_at + 1100;
  }
  void loader() {
    while (!stuck && consumed != reg[_fwdl.regs + REG_CPU] &&
           (reg[MT_MCU_DMA0_GLO_CFG] & MT_MCU_DMA0_FROM_HOST)) {
      const uint32_t n = GET(CTL_SD_LEN0, _fwdl.desc[consumed].ctrl);
      CHECK(n && n <= left);
      const uint8_t *b = _fwdl.buf + size_t{consumed} * _fwdl.buf_size;
      memory.insert(memory.end(), b, b + n);
      left -= n;
      armed = false;
      consumed = (consumed + 1) % _fwdl.n;
    }
  }
  bool send_command(const uint8_t *m, size_t n) override {
    CHECK(n > 64);
    asked.push_back(m[36]);
    awake |= m[36] == 0x04;
    reply.assign(48, 0);
    reply[29] = m[39];
    const uint32_t w = PREP(RXD0_PKT_TYPE, PKT_RX_EVENT) | 48;
    memcpy(reply.data(), &w, 4);
    if (m[36] == 0x10 && m[64] == 1) { /* get */
      reply[32] = semaphore.empty() ? 0 : semaphore[0];
      if (!semaphore.empty()) semaphore.erase(semaphore.begin());
    } else if (m[36] == 0x10) {
      reply[32] = 3; /* released */
    }
    return true;
  }
  int poll(const RxFn &fn) override {
    if (reply.empty()) return 0;
    const std::vector<uint8_t> r = std::move(reply);
    reply.clear();
    fn(r.data(), r.size());
    return 1;
  }
  ~Card() override { close(cfg); }

  uint32_t rr(uint32_t a) override {
    dma_touched(a);
    if (a == MT_CONN_ON_LPCTL && going) {
      going = false;
      reg[a] = PCIE_LPCR_HOST_OWN_SYNC;
      return 0;
    }
    if (a == _rx_event.regs + REG_DMA)
      return dma;
    if (a == _fwdl.regs + REG_DMA)
      return consumed;
    if (a == _cmd.regs + REG_DMA)
      return reg[_cmd.regs + REG_CPU];
    if (a == MT_PDA_STATUS && !reg.count(a))
      return armed || fresh ? uint32_t{MT_PDA_STATUS_ARMED} : left ? left << 8 | 0x20 : 0x25;
    if (a == MT_WFSYS_SW_RST_B && now_us() < up_at)
      return reg[a] & ~WFSYS_SW_INIT_DONE;
    if (a == MT_CONN_ON_MISC) /* the ROM's MCU, idle a while after a reset */
      return awake ? 1 : now_us() < up_at + 1100 ? 3 : 0;
    return reg[a];
  }
  void wr(uint32_t a, uint32_t v) override {
    order.push_back(a);
    if (a == MT_PDA_STATUS) return;
    dma_touched(a);
    if (a == MT_PDA_ADDR) {
      rearmed += left && !armed;
      armed = true;
    }
    if (a == MT_PDA_LEN)
      left = v;
    if (a == MT_CONN_ON_LPCTL) { /* gives ownership at once, or never */
      if (answers)
        reg[a] = v & PCIE_LPCR_HOST_CLR_OWN ? 0 : PCIE_LPCR_HOST_OWN_SYNC;
      return;
    }
    if (a == MT_WFSYS_SW_RST_B) {
      const bool was = reg[a] & WFSYS_SW_RST_B, is = v & WFSYS_SW_RST_B;
      if (was && !is) held = now_us();
      if (!was && is) released = now_us(), up_at = released + init_us;
      reg[a] = is ? WFSYS_SW_RST_B | WFSYS_SW_INIT_DONE : 0;
      return;
    }
    reg[a] = v;
    loader();
  }
  /* The chip fills entries as far as it may: packets of kParts, numbered. */
  void fill(uint32_t entries) {
    for (; entries && dma != reg[_rx_event.regs + REG_CPU]; entries--) {
      const uint32_t w[2] = {PREP(RXD0_PKT_TYPE, PKT_RX_EVENT), sent};
      memcpy(_rx_event.buf + size_t{dma} * _rx_event.buf_size, w, sizeof w);
      const bool last = ++part == kParts;
      _rx_event.desc[dma].ctrl =
          PREP(CTL_SD_LEN0, 64) | CTL_DMA_DONE | (last ? CTL_LAST_SEC0 : 0);
      if (last) part = 0, sent++;
      dma = (dma + 1) % _rx_event.n;
    }
  }
  /* The ROM's command `cid` in the ring, and its answer in the event ring, or none. */
  void told(uint8_t cid, uint8_t seq, bool answered) {
    uint8_t m[76] = {};
    m[36] = cid, m[39] = seq;
    CHECK(PcieBus::send_command(m, sizeof m));
    if (!answered) return;
    event(seq);
  }
  void event(uint8_t seq, uint32_t type = PKT_RX_EVENT) {
    uint8_t *p = _rx_event.buf + size_t{dma} * _rx_event.buf_size;
    const uint32_t w = PREP(RXD0_PKT_TYPE, type);
    memcpy(p, &w, 4);
    p[29] = seq;
    dma = (dma + 1) % _rx_event.n;
  }
  /* The other process's copy of this object is as old as the fork. */
  void as_forked() {
    _rx_event.idx = 0;
    _rx_event.part.clear();
    _rx_event.skip = false;
    _fwdl.idx = 0;
  }
  /* What a reader does with one entry, stopped after `steps` of: read, unmarked, given back. */
  void die_in_entry(uint32_t steps) {
    const uint32_t i = (reg[_rx_event.regs + REG_CPU] + 1) % _rx_event.n;
    if (steps > 0) _rx_event.desc[i].ctrl = PREP(CTL_SD_LEN0, _rx_event.buf_size);
    if (steps > 1) reg[_rx_event.regs + REG_CPU] = i;
  }
  std::vector<uint32_t> read() {
    std::vector<uint32_t> got;
    poll_events([&](const uint8_t *p, size_t n) {
      CHECK(n == 64 * kParts);
      uint32_t v;
      memcpy(&v, p + 4, 4);
      got.push_back(v);
    });
    return got;
  }
  uint16_t command() {
    uint16_t v = 0;
    CHECK(pread(cfg, &v, 2, 4) == 2);
    return v;
  }
};

/* Each entry of the ring, each step of an entry, ring full or with little in it. */
static void take_over() {
  for (uint32_t before = 0; before < 3 * Card::kEntries; before++)
    for (uint32_t steps = 0; steps < 3; steps++)
      for (uint32_t more : {1u, 7u, 100u}) {
        Card c;
        for (uint32_t i = 0; i < before; i++) { /* the other one, entry by entry */
          c.fill(1);
          c.die_in_entry(2);
        }
        c.fill(more);
        c.die_in_entry(steps);
        const uint32_t cut = (before + (steps ? 1 : 0)) / Card::kParts; /* it was in this one */
        c.as_forked();
        CHECK(c.take_over_events());
        std::vector<uint32_t> got;
        for (int k = 0; k < 20; k++) {
          for (uint32_t v : c.read()) got.push_back(v);
          c.fill(5);
        }
        /* The packet it died in may be missing; then one after the other, whole. */
        CHECK(got.size() > 10 && got[0] >= cut && got[0] <= cut + 1);
        for (size_t k = 1; k < got.size(); k++) CHECK(got[k] == got[k - 1] + 1);
      }
}

static size_t count(const Card &c, uint32_t a) {
  size_t n = 0;
  for (uint32_t x : c.order) n += x == a;
  return n;
}

static void halt() {
  { /* running: DMA off, a reset of its own */
    Card c;
    c.reg[MT_WFDMA0_GLO_CFG] = GLO_TX_DMA_EN | GLO_RX_DMA_EN;
    const uint16_t on = 0x6;
    CHECK(pwrite(c.cfg, &on, 2, 4) == 2);
    CHECK(c.halt());
    CHECK(!(c.reg[MT_WFDMA0_GLO_CFG] & (GLO_TX_DMA_EN | GLO_RX_DMA_EN)));
    CHECK(c.held && c.released - c.held >= 50000 && count(c, MT_CONN_ON_LPCTL) == 0);
    CHECK(c.command() == 0x2); /* no more bus master */
  }
  { /* held in reset by the dead one: let go once, not early, and asked for nothing */
    Card c;
    c.hold();
    c.init_us = 30000;
    CHECK(!c.take_over_events() && c.finish_load(0) == -1 && !c.early);
    const int64_t t = now_us();
    CHECK(c.halt() && !c.early);
    CHECK(!c.held && c.released - t >= 50000 && now_us() > c.up_at);
    CHECK(count(c, MT_WFSYS_SW_RST_B) == 1 && count(c, MT_CONN_ON_LPCTL) == 0);
  }
  { /* let go just now, and not ready yet: nothing is touched before it is */
    Card c;
    c.init_us = 30000;
    c.up_at = now_us() + 30000;
    CHECK(!c.take_over_events());
    CHECK(c.halt() && !c.early && !c.busy_rom && c.released - c.held >= 50000);
  }
  { /* signals don't cut the reset short */
    Card c;
    c.hold();
    struct sigaction sa = {};
    sa.sa_handler = [](int) {};
    sigaction(SIGALRM, &sa, nullptr);
    const struct itimerval every = {{0, 7000}, {0, 7000}}, off = {};
    setitimer(ITIMER_REAL, &every, nullptr);
    const int64_t t = now_us();
    CHECK(c.halt() && c.released - t >= 50000);
    setitimer(ITIMER_REAL, &off, nullptr);
  }
  { /* the firmware has it: asked for first */
    Card c;
    c.reg[MT_CONN_ON_LPCTL] = PCIE_LPCR_HOST_OWN_SYNC;
    CHECK(c.halt() && !c.order.empty() && c.order[0] == MT_CONN_ON_LPCTL);
  }
  { /* the first look was too early */
    Card c;
    c.going = true;
    CHECK(c.halt() && !c.order.empty() && c.order[0] == MT_CONN_ON_LPCTL);
  }
  { /* not cut off from the memory: said */
    Card c(false);
    CHECK(!c.halt());
  }
  { /* and doesn't give it: left alone, but cut off from memory */
    Card c;
    c.answers = false;
    c.reg[MT_CONN_ON_LPCTL] = PCIE_LPCR_HOST_OWN_SYNC;
    const uint16_t on = 0x6;
    CHECK(pwrite(c.cfg, &on, 2, 4) == 2);
    CHECK(!c.halt() && count(c, MT_WFSYS_SW_RST_B) == 0 && c.command() == 0x2);
  }
}

static void loads() {
  std::vector<uint8_t> d(300 * 128);
  for (size_t i = 0; i < d.size(); i++) d[i] = static_cast<uint8_t>(i * 7 + i / 256);
  Card c;
  for (int k = 0; k < 40; k++) { /* round the queue's end too */
    c.memory.clear();
    CHECK(c.load(0x02044000, d.data(), d.size()) && c.memory == d);
  }
  CHECK(!c.rearmed && c.finish_load(0) == 0);
  CHECK(!c.load(0, d.data(), 100) && !c.load(0, d.data(), 0) && !c.load(0, nullptr, 128) &&
        !c.load(0, d.data(), c.max_load() + 128));
  /* Not armed by anybody: it is left alone. */
  for (int k = 0; k < 4; k++) {
    Card f;
    f.fresh = true;
    if (k > 0) f.told(CMD_PATCH_SEM_, 4, true);
    if (k > 1) f.told(CMD_TARGET_ADDRESS_LEN, 5, false);
    if (k > 2) f.event(5, PKT_TXRX_NOTIFY); /* not an answer */
    const size_t n = f.order.size();
    CHECK(f.finish_load(0x02044000) == 0 && f.order.size() == n);
  }
  for (int after : {0, 1, 5}) { /* By the ROM, which has said so, and perhaps more since. */
    Card f;
    f.told(CMD_PATCH_SEM_, 4, true);
    f.told(CMD_TARGET_ADDRESS_LEN, 5, true);
    for (int k = 0; k < after; k++) f.event(0);
    f.armed = true;
    f.as_forked();
    CHECK(f.finish_load(0x02044000) == 128 && !f.left && !f.armed);
  }
  /* The answer wherever in the ring, round its end too. */
  for (uint32_t before = 0; before < 2 * Card::kEntries; before++) {
    Card f;
    for (uint32_t k = 0; k < before; k++) f.event(0);
    f.told(CMD_TARGET_ADDRESS_LEN, 5, true);
    f.armed = true;
    f.as_forked();
    CHECK(f.finish_load(0x02044000) == 128 && !f.left && !f.armed);
  }
  for (uint32_t bad : {0xdead0003u, ~0u}) { /* the chip's bus is dead: nothing is written */
    Card f;
    f.reg[MT_PDA_STATUS] = bad;
    const size_t n = f.order.size();
    CHECK(f.finish_load(0) == -1 && f.order.size() == n);
  }
  { /* A program runs, and was sent a command of its own since: the host may have armed it. */
    Card f;
    f.wr(MT_PDA_ADDR, 0);
    f.wr(MT_PDA_LEN, 128);
    CHECK(f.send_firmware(d.data(), 128));
    f.told(0x77, 3, true);
    f.wr(MT_PDA_ADDR, 0);
    f.wr(MT_PDA_LEN, 8192);
    CHECK(f.finish_load(0) == 128 && !f.left && !f.armed);
  }
  { /* Before anything was loaded, by a program started some other way */
    Card f;
    f.told(CMD_FW_START, 7, false);
    f.wr(MT_PDA_ADDR, 0);
    CHECK(f.finish_load(0) == 128 && !f.armed);
  }
  /* Told to expect 8 KiB, given none, half, or all of it but the last word. */
  for (uint32_t given : {0u, 4096u, 8188u}) {
    c.wr(MT_PDA_ADDR, 0x02044000);
    c.wr(MT_PDA_LEN, 8192);
    if (given) {
      CHECK(!c.load(0, d.data(), 128)); /* busy: not armed again */
      for (uint32_t o = 0; o < given; o += 4096)
        CHECK(c.send_firmware(d.data(), std::min(4096u, given - o)));
      CHECK(!c.load(0, d.data(), 128));
    }
    c.as_forked();
    CHECK(c.finish_load(0x02044000) == (given ? static_cast<int>(8192 - given) : 128));
    CHECK(!c.rearmed && !c.left && !c.armed);
    c.memory.clear();
    c.as_forked();
    CHECK(c.load(0, d.data(), 128) && c.memory.size() == 128 &&
          !memcmp(c.memory.data(), d.data(), 128));
  }
  /* The program has switched the direction off: on again for the rest. */
  c.wr(MT_PDA_ADDR, 0);
  c.wr(MT_PDA_LEN, 8192);
  c.wr(MT_MCU_DMA0_GLO_CFG, 0);
  CHECK(c.send_firmware(d.data(), 4096) && c.left == 8192);
  CHECK(c.finish_load(0) == 4096 && !c.left);
  /* With nothing to do it stays off. */
  c.wr(MT_MCU_DMA0_GLO_CFG, 0);
  CHECK(c.finish_load(0) == 0 && !c.reg[MT_MCU_DMA0_GLO_CFG]);
  c.wr(MT_MCU_DMA0_GLO_CFG, MT_MCU_DMA0_FROM_HOST);
  /* The queue doesn't move, or the state is none we know: nothing is armed. */
  c.reg[MT_PDA_STATUS] = 0x0c;
  const size_t n = c.order.size();
  CHECK(c.finish_load(0) == -1);
  for (size_t i = n; i < c.order.size(); i++)
    CHECK(c.order[i] != MT_PDA_ADDR && c.order[i] != MT_PDA_LEN);
  c.reg.erase(MT_PDA_STATUS);
  c.stuck = true;
  CHECK(c.send_firmware(d.data(), 128) && c.finish_load(0) == -1);
}

static void rom() {
  Card c;
  Chip chip(c);
  alignas(4) const uint8_t b[8] = {};
  CHECK(!chip.load_program(0x915000, nullptr, 8) && !chip.load_program(0x915000, b, 0));
  CHECK(!chip.load_program(0x915000, b, 6) && !chip.load_program(0x915000, b, 5ull << 30));
  CHECK(!chip.load_program(0x900000, b, 8));
  CHECK(c.order.empty() && c.asked.empty()); /* before the card is touched */
  const auto ready = [&](std::vector<uint8_t> answers) {
    c.semaphore = std::move(answers);
    return chip.rom_ready();
  };
  CHECK(ready({2}) && ready({0, 0, 2}));
  CHECK(!ready({1}) && !ready({5}) && !ready({}));
  /* The download's end by the status, and the image's checksum by the error. */
  c.left = 8;
  CHECK(chip.load_program(0x915000, b, 8) && c.memory.size() == 8);
  c.reg[MT_PDA_ERROR] = 0x7abee30a;
  c.left = 8;
  CHECK(!chip.load_program(0x915000, b, 8));
  c.reg[MT_PDA_ERROR] = 0;
  c.left = 16; /* and not all of it came */
  CHECK(!chip.load_program(0x915000, b, 8));
}

static void ring_sizes() {
  int said = 0; /* (it would fail anyway: there is no such card) */
  set_log([&](char, const char *text) { said += strstr(text, "event ring") != nullptr; });
  for (uint32_t n : {0u, 1u, 4096u}) CHECK(!PcieBus("made-up", n).open());
  CHECK(said == 3 && !PcieBus("made-up", 4095).open() && said == 3);
  set_log(nullptr);
}

int main() {
  take_over();
  halt();
  loads();
  rom();
  ring_sizes();
  if (!g_fail) printf("mt7921 takeover: ok\n");
  return g_fail != 0;
}
