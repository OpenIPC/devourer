/* PcieBus' rings against a made-up chip that is allowed to be wrong: poll_ring(),
 * tx_free() and send_frame() on plain memory. The chip fills the receive rings with
 * packets over one or several descriptors, longer than any packet, empty, never ended
 * or with nonsense in them; its TX-free reports name slots twice, slots that aren't in
 * flight or don't exist, and more entries than they have. A second, simpler model says
 * what has to come out. Seeded, so every run is the same; `Selftest SEED ROUNDS` for
 * others (whether every case came up is only judged from 4000 rounds on). No hardware,
 * no clock. */
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <random>
#include <vector>

#include <sys/mman.h>
#include <unistd.h>

#include "mt7921/Chip.h"
#include "mt7921/PcieBus.h"
#include "mt7921/regs.h"

using namespace mt7921;

static int g_fail = 0;
#define CHECK(x) \
  do { if (!(x) && g_fail++ < 20) printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); } while (0)

using Bytes = std::vector<uint8_t>;
constexpr size_t kMax = 65536; /* no packet is longer: RXD0's length has 16 bits */

namespace mt7921 { /* where PcieBus has its friend */
struct Mt7921BusTest {
  std::mt19937 rnd;
  PcieBus bus{"made-up"};
  uint32_t n(uint32_t below) { return static_cast<uint32_t>(rnd() % below); }
  bool one_in(uint32_t k) { return n(k) == 0; }

  /* What the driver has to make of what the chip wrote. */
  struct RxModel {
    PcieBus::Ring *ring;
    uint32_t at = 0;      /* the chip's: next descriptor to fill */
    uint32_t left = 0;    /* descriptors to come of the packet it is in */
    bool report = false;  /* that one is a TX-free report */
    std::deque<Bytes> pieces; /* what is left of a report */
    bool several = false;     /* it came in more than one */
    Bytes packet;         /* so far */
    bool too_long = false;
    struct Due { Bytes b; bool joined; };
    std::deque<Due> due;
  } rx[3];

  struct Sent { uint32_t tag; Bytes frame; };
  std::vector<Sent> sent;     /* by slot */
  std::vector<bool> flying;
  std::deque<Sent> queued; /* handed over, not read by the chip yet; without the bytes */
  std::map<uint32_t, uint32_t> reports_due; /* tag -> the report's word */
  uint32_t tx_at = 0, next_tag = 1;
  size_t in_flight = 0;
  /* counted, to show that every case came up */
  uint64_t whole = 0, joined = 0, dropped = 0, freed = 0, wrong = 0, full = 0, max_len = 0,
           early = 0, checked = 0, ring_full = 0, joined_freed = 0;

  explicit Mt7921BusTest(uint32_t seed) : rnd(seed) {
    bus._mmio_len = 1 << 20;
    void *m = mmap(nullptr, bus._mmio_len, PROT_READ | PROT_WRITE,
                   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (m == MAP_FAILED || !bus.rings(-1, 0)) {
      printf("FAIL no memory\n");
      exit(1);
    }
    bus._mmio = static_cast<uint8_t *>(m);
    bus.program(bus._tx, false);
    rx[0].ring = &bus._rx_event;
    rx[1].ring = &bus._rx_wa;
    rx[2].ring = &bus._rx_data;
    for (RxModel &r : rx)
      bus.program(*r.ring, true);
    bus._busy.assign(bus._slots, false);
    bus._tag.assign(bus._slots, 0);
    bus._free.clear();
    for (size_t i = 0; i < bus._slots; i++)
      bus._free.push_back(static_cast<uint16_t>(i));
    sent.resize(bus._slots);
    flying.assign(bus._slots, false);
    bus.on_tx_done = [this](const TxDone &d) {
      const auto it = reports_due.find(d.tag); /* each once, and none unasked */
      CHECK(it != reports_due.end());
      if (it == reports_due.end()) return;
      CHECK(d.attempts == (it->second & 0x1fff) && d.status == (it->second >> 13 & 3));
      reports_due.erase(it);
      freed++;
    };
  }

  /* ---- the chip ---- */

  Bytes tx_free_report() {
    const uint32_t entries = one_in(4) ? n(200) : n(6);
    Bytes b(8 + entries * 4);
    for (uint8_t &x : b) x = static_cast<uint8_t>(rnd());
    const uint32_t rxd0 = PREP(RXD0_PKT_TYPE, PKT_TXRX_NOTIFY) | n(65536);
    memcpy(b.data(), &rxd0, 4);
    /* the count it claims: right, or anything */
    const uint32_t count = one_in(3) ? n(1024) : entries;
    const uint16_t ctrl = static_cast<uint16_t>(count | n(64) << 10);
    memcpy(b.data() + 2, &ctrl, 2);
    b[3] = static_cast<uint8_t>((b[3] & 7) | PKT_TXRX_NOTIFY << 3);
    for (uint32_t i = 0; i < entries; i++) {
      const uint32_t id = n(4) ? n(static_cast<uint32_t>(bus._slots)) : n(1u << 15);
      const uint32_t low = n(1u << 15);
      const uint32_t w = (one_in(5) ? BIT(31) : 0) | id << 16 | low;
      memcpy(b.data() + 8 + i * 4, &w, 4);
    }
    b.resize(b.size() - (one_in(4) ? n(9) : 0)); /* cut short */
    return b;
  }

  /* The same report, read by the simplest rule that fits its format. */
  void expect_free(const Bytes &b, bool joined_report) {
    if (b.size() < 8) return;
    const uint32_t count = (b[2] | b[3] << 8) & 0x3ff;
    uint32_t frames = 0;
    for (size_t o = 8; o + 4 <= b.size() && frames < count; o += 4) {
      const uint32_t w = b[o] | b[o + 1] << 8 | b[o + 2] << 16 |
                         static_cast<uint32_t>(b[o + 3]) << 24;
      if (w >> 31) continue;
      frames++;
      const uint32_t id = w >> 16;
      if (id < flying.size() && flying[id]) {
        flying[id] = false;
        in_flight--;
        CHECK(reports_due.emplace(sent[id].tag, w).second);
        joined_freed += joined_report;
      } else {
        wrong++;
      }
    }
  }

  /* Fill one descriptor, if the driver has given it back. False: ring full. */
  bool chip_writes(RxModel &m, const uint8_t *data, uint32_t len, bool last,
                   uint32_t claimed) {
    PcieBus::Ring &r = *m.ring;
    if (bus.rr(r.regs + REG_CPU) == m.at)
      return false;
    PcieBus::Desc &d = r.desc[m.at];
    CHECK(!(d.ctrl & CTL_DMA_DONE) && d.buf0 == r.buf_iova + m.at * r.buf_size);
    if (len) memcpy(r.buf + static_cast<size_t>(m.at) * r.buf_size, data, len);
    d.info = static_cast<uint32_t>(rnd());
    const uint32_t second = n(1u << 16); /* the low half is the second buffer's */
    d.ctrl = CTL_DMA_DONE | PREP(CTL_SD_LEN0, claimed) | (last ? CTL_LAST_SEC0 : 0) | second;
    m.at = (m.at + 1) % r.n;
    bus.wr(r.regs + REG_DMA, m.at);
    return true;
  }

  void chip_receives(RxModel &m) {
    if (!m.left) {
      m.report = one_in(3);
      m.left = one_in(3) ? 1 + n(one_in(8) ? 60 : 4) : 1;
      m.packet.clear();
      m.too_long = false;
      if (m.report) {
        const Bytes b = tx_free_report();
        m.left = std::min(m.left, 4u);
        size_t from = 0;
        for (uint32_t k = m.left; k; k--) {
          const size_t to = k == 1 ? b.size() : from + n(static_cast<uint32_t>(b.size() - from) + 1);
          m.pieces.emplace_back(b.begin() + static_cast<long>(from), b.begin() + static_cast<long>(to));
          from = to;
        }
        m.several = m.left > 1;
      }
    }
    if (m.report) {
      const Bytes &b = m.pieces.front();
      const uint32_t len = static_cast<uint32_t>(b.size());
      if (!chip_writes(m, b.data(), len, m.left == 1, len))
        return;
      m.packet.insert(m.packet.end(), b.begin(), b.end());
      m.pieces.pop_front();
      if (!--m.left) {
        m.due.push_back({m.packet, m.several});
        m.packet.clear();
      }
      return;
    }
    Bytes b(one_in(6) ? 0 : one_in(2) ? m.ring->buf_size : n(m.ring->buf_size + 1));
    for (uint8_t &x : b) x = static_cast<uint8_t>(rnd());
    uint32_t claimed = static_cast<uint32_t>(b.size());
    if (b.size() == m.ring->buf_size && one_in(3))
      claimed += n(8192); /* more than the buffer holds */
    if (b.size() > 3 && m.packet.empty()) /* not by chance a report: those come above */
      b[3] = static_cast<uint8_t>((b[3] & 7) | PKT_RX_EVENT << 3);
    if (!chip_writes(m, b.data(), static_cast<uint32_t>(b.size()), m.left == 1, claimed))
      return;
    m.left--;
    m.packet.insert(m.packet.end(), b.begin(), b.end());
    if (m.packet.size() > kMax)
      m.too_long = true;
    if (m.left)
      return;
    if (m.too_long)
      dropped++;
    else
      m.due.push_back({m.packet, m.packet.size() > m.ring->buf_size});
    if (m.packet.size() > m.ring->buf_size) joined++;
    m.packet.clear();
  }

  /* The entries the driver has announced since the last look. */
  void chip_sends() {
    PcieBus::Ring &r = bus._tx;
    const uint32_t cpu = bus.rr(r.regs + REG_CPU);
    for (uint32_t k = n(300); k && tx_at != cpu; k--) {
      PcieBus::Desc &d = r.desc[tx_at];
      CHECK(d.ctrl == (PREP(CTL_SD_LEN0, PcieBus::kSlotHead) | CTL_LAST_SEC0));
      const uint32_t at = d.buf0 - bus._slot_iova;
      CHECK(at % PcieBus::kSlotSize == 0 && at / PcieBus::kSlotSize < bus._slots);
      const uint8_t *s = bus._slot + at;
      uint16_t id, l;
      uint32_t payload, t0, t2, t7;
      memcpy(&t0, s, 4);
      memcpy(&t2, s + 8, 4);
      memcpy(&t7, s + 28, 4);
      CHECK(GET(TXD0_PKT_FMT, t0) == TX_TYPE_CT);
      CHECK(GET(TXD7_TYPE, t7) == GET(TXD2_FRAME_TYPE, t2) &&
            GET(TXD7_SUB_TYPE, t7) == GET(TXD2_SUB_TYPE, t2));
      memcpy(&id, s + 32, 2);
      memcpy(&payload, s + 40, 4);
      memcpy(&l, s + 44, 2);
      const uint32_t slot = id & 0x7fff;
      CHECK((id >> 15) && slot == at / PcieBus::kSlotSize && !queued.empty());
      if (slot >= bus._slots || queued.empty()) return;
      const uint32_t tag = queued.front().tag;
      queued.pop_front();
      const bool stale = !flying[slot] || sent[slot].tag != tag;
      if (stale) early++; /* it said it was done with this one before it read it */
      const Bytes &want = sent[slot].frame;
      if (!stale) checked++;
      CHECK(stale || ((l & 0x7fff) == want.size() &&
                      GET(TXD0_TX_BYTES, t0) == want.size() + 32));
      CHECK(payload == d.buf0 + PcieBus::kSlotHead);
      CHECK(stale || want.empty() ||
            !memcmp(s + PcieBus::kSlotHead, want.data(), want.size()));
      if (n(4)) d.ctrl = d.ctrl | CTL_DMA_DONE; /* its index alone has to do as well */
      tx_at = (tx_at + 1) % r.n;
      bus.wr(r.regs + REG_DMA, tx_at);
    }
  }

  /* ---- the driver ---- */

  void driver_sends() {
    Bytes f(one_in(20) ? 1 + n(9000) : 24 + n(PcieBus::kSlotSize - PcieBus::kSlotHead - 23));
    for (uint8_t &x : f) x = static_cast<uint8_t>(rnd());
    uint32_t txd[8] = {};
    txd[2] = PREP(TXD2_FRAME_TYPE, n(4));
    txd[2] |= PREP(TXD2_SUB_TYPE, n(16));
    const std::vector<bool> before = bus._busy;
    const bool room = in_flight < bus._slots;
    const uint32_t next = (bus._tx.idx + 1) % bus._tx.n;
    const bool ok = bus.send_frame(txd, f.data(), f.size(), next_tag);
    CHECK(ok == (room && f.size() <= PcieBus::kSlotSize - PcieBus::kSlotHead &&
                 next != tx_at));
    if (!ok) {
      full += !room || next == tx_at;
      CHECK(bus._busy == before);
      return;
    }
    size_t id = 0, taken = 0;
    for (size_t i = 0; i < before.size(); i++)
      if (bus._busy[i] != before[i]) id = i, taken++;
    CHECK(taken == 1 && !flying[id]); /* never one that is still in flight */
    flying[id] = true;
    queued.push_back({next_tag, {}});
    in_flight++;
    sent[id] = {next_tag++, f};
  }

  void driver_polls(RxModel &m) {
    PcieBus::Ring &r = *m.ring;
    const auto kept = [](const RxModel::Due &d) { /* those the driver keeps to itself */
      return d.b.size() >= 4 && d.b[3] >> 3 == PKT_TXRX_NOTIFY;
    };
    for (const RxModel::Due &d : m.due)
      if (kept(d)) expect_free(d.b, d.joined);
    size_t want = m.due.size();
    int calls = 0;
    const int got = bus.poll_ring(r, [&](const uint8_t *p, size_t len) {
      while (!m.due.empty() && kept(m.due.front())) m.due.pop_front();
      CHECK(!m.due.empty());
      if (m.due.empty()) return;
      CHECK(len == m.due.front().b.size() && (!len || !memcmp(p, m.due.front().b.data(), len)));
      max_len = std::max<uint64_t>(max_len, len);
      m.due.pop_front();
      calls++;
      whole++;
    });
    while (!m.due.empty() && kept(m.due.front())) m.due.pop_front();
    CHECK(m.due.empty() && static_cast<size_t>(got) == want && calls <= got);
    CHECK(reports_due.empty());
    /* All of it given back to the chip, but for the one it stops at. */
    CHECK(r.idx == m.at && bus.rr(r.regs + REG_CPU) == (m.at + r.n - 1) % r.n);
    CHECK(r.part.size() <= kMax);
  }

  /* There are more ring entries than slots, so only a chip that gives frames back and
   * doesn't read the ring can fill it. Then the driver has to stop. */
  void full_ring() {
    for (int k = 0; k < 8 && (bus._tx.idx + 1) % bus._tx.n != tx_at; k++) {
      while (in_flight < bus._slots && (bus._tx.idx + 1) % bus._tx.n != tx_at) driver_sends();
      driver_polls(rx[1]);
      Bytes b(8);
      for (size_t i = 0; i < bus._slots; i++)
        if (flying[i])
          b.insert(b.end(), {0, 0, static_cast<uint8_t>(i), static_cast<uint8_t>(i >> 8)});
      b[2] = static_cast<uint8_t>((b.size() - 8) / 4);
      b[3] = static_cast<uint8_t>(((b.size() - 8) / 4) >> 8 | PKT_TXRX_NOTIFY << 3);
      if (rx[1].left) return; /* in the middle of a packet */
      const uint32_t len = static_cast<uint32_t>(b.size());
      CHECK(chip_writes(rx[1], b.data(), len, true, len));
      rx[1].due.push_back({b, false});
      driver_polls(rx[1]);
    }
    CHECK((bus._tx.idx + 1) % bus._tx.n == tx_at && in_flight < bus._slots);
    for (int k = 0; k < 5; k++) driver_sends(); /* refused, and nothing is overwritten */
    ring_full++;
  }

  void invariants() {
    CHECK(bus.frames_in_flight() == in_flight && bus._free.size() == bus._slots - in_flight);
    std::vector<bool> seen(bus._slots, false);
    for (uint16_t id : bus._free) {
      CHECK(id < bus._slots && !seen[id] && !bus._busy[id]);
      if (id < bus._slots) seen[id] = true;
    }
    for (size_t i = 0; i < bus._slots; i++)
      CHECK(bus._busy[i] == flying[i]);
  }

  /* The longest frame a slot holds is taken, one a byte longer isn't. The longest packet
   * there may be arrives, one a byte longer doesn't, the next does. */
  void limits() {
    const uint32_t txd[8] = {};
    const Bytes frame(PcieBus::kSlotSize - PcieBus::kSlotHead + 1, 0x55);
    CHECK(!bus.send_frame(txd, frame.data(), frame.size(), 1) && !bus.frames_in_flight());
    CHECK(bus.send_frame(txd, frame.data(), frame.size() - 1, 1) && bus.frames_in_flight() == 1);
    RxModel &m = rx[2];
    const Bytes full(m.ring->buf_size, 0x55); /* type 10: not a report */
    const uint32_t size = m.ring->buf_size;
    for (int extra = 0; extra < 2; extra++) {
      for (size_t k = 0; k < kMax / size; k++)
        CHECK(chip_writes(m, full.data(), size, !extra && (k + 1) * size == kMax, size));
      if (extra) CHECK(chip_writes(m, full.data(), 1, true, 1));
      size_t got = 0;
      bus.poll_ring(*m.ring, [&](const uint8_t *, size_t len) { got = len; });
      CHECK(got == (extra ? 0 : kMax));
    }
    size_t got = 0;
    CHECK(chip_writes(m, full.data(), 24, true, 24));
    CHECK(bus.poll_ring(*m.ring, [&](const uint8_t *, size_t len) { got = len; }) == 1 && got == 24);
  }

  /* A chip that is never done: poll() returns after one round of the ring all the same. */
  void endless() {
    RxModel &m = rx[0];
    const Bytes b(24, 0x55);
    uint32_t left = 5 * m.ring->n;
    CHECK(chip_writes(m, b.data(), 24, true, 24));
    const int got = bus.poll_ring(*m.ring, [&](const uint8_t *, size_t) {
      if (left && left--) chip_writes(m, b.data(), 24, true, 24);
    });
    CHECK(got == static_cast<int>(m.ring->n));
  }

  void run(uint32_t rounds) {
    for (uint32_t i = 0; i < rounds && !g_fail; i++) {
      RxModel &m = rx[n(3)];
      for (uint32_t k = n(one_in(6) ? 40 : 6); k; k--) driver_sends();
      if (n(3)) chip_sends();
      for (uint32_t k = n(one_in(20) ? 700 : 12); k; k--) chip_receives(m);
      if (n(4)) driver_polls(m);
      if (one_in(200)) full_ring();
      invariants();
    }
    /* Whatever happened before, the rings still work. */
    for (RxModel &m : rx) driver_polls(m);
    CHECK(rounds < 4000 || (whole > rounds / 4 && joined_freed > 0 && joined > 0 && dropped > 0 && freed > 0 && wrong > 0 &&
          full > 0 && max_len > 32768 &&
          early > 0 && checked > rounds / 4 && ring_full > 0));
    printf("%u rounds: %llu packets (%llu over several descriptors, longest %llu, %llu too "
           "long), %llu frames given back, %llu wrong reports, %llu times full, "
           "%llu frames checked in the ring, %llu given back before they were read, "
           "ring full %llu times, %llu given back by a report in pieces\n", rounds,
           (unsigned long long)whole, (unsigned long long)joined, (unsigned long long)max_len,
           (unsigned long long)dropped, (unsigned long long)freed, (unsigned long long)wrong,
           (unsigned long long)full, (unsigned long long)checked, (unsigned long long)early, (unsigned long long)ring_full,
           (unsigned long long)joined_freed);
  }
};
} /* namespace mt7921 */

/* What the rings deliver goes to Chip: nonsense there must stay inside the packet. Each
 * one is a heap block of its own, so that AddressSanitizer sees a read behind its end. */
struct Junk final : Bus {
  std::deque<Bytes> due;
  uint32_t rr(uint32_t) override { return 0; }
  void wr(uint32_t, uint32_t) override {}
  bool start() override { return true; }
  bool before_firmware() override { return true; }
  void after_firmware() override {}
  void stop() override {}
  bool send_command(const uint8_t *, size_t) override { return true; }
  bool send_firmware(const uint8_t *, size_t) override { return true; }
  bool send_frame(const uint32_t *, const uint8_t *, size_t, uint32_t) override { return false; }
  size_t frames_in_flight() const override { return 0; }
  int poll(const RxFn &fn) override {
    const int k = static_cast<int>(due.size());
    for (; !due.empty(); due.pop_front()) fn(due.front().data(), due.front().size());
    return k;
  }
};

static void packets(uint32_t seed, uint32_t rounds) {
  std::mt19937 rnd(seed);
  Junk bus;
  Chip chip(bus);
  const Bytes *now = nullptr;
  uint64_t frames = 0, status = 0;
  chip.on_frame = [&](const RxFrame &f) {
    frames++;
    CHECK(f.data >= now->data() && f.len <= now->size() &&
          f.data + f.len <= now->data() + now->size());
  };
  chip.on_tx_status = [&](const TxStatus &) { status++; };
  for (uint32_t i = 0; i < rounds; i++) {
    Bytes b(rnd() % (i % 4 ? 200 : 4000));
    for (uint8_t &x : b) x = static_cast<uint8_t>(rnd());
    if (b.size() >= 8) {
      static constexpr uint32_t types[] = {PKT_NORMAL, PKT_NORMAL, PKT_NORMAL_MCU, PKT_TXS, PKT_RX_EVENT};
      const bool honest = rnd() % 3;
      const uint32_t claimed = honest ? static_cast<uint32_t>(b.size()) : rnd() & 0xffff;
      const uint32_t type = types[rnd() % 5], flag = static_cast<uint32_t>(rnd() % 2) << 16;
      const uint32_t t0 = PREP(RXD0_PKT_TYPE, type) | flag | claimed;
      memcpy(b.data(), &t0, 4);
      /* mostly without the flags that make a frame be refused */
      if (rnd() % 4) {
        memset(b.data() + 8, 0, std::min<size_t>(b.size() - 8, 16));
        b[7] = static_cast<uint8_t>(rnd() & 0xf8); /* which groups there are */
      }
    }
    bus.due.push_back(std::move(b));
    now = &bus.due.front();
    chip.pump();
  }
  CHECK(frames > rounds / 50 && status > 0);
  printf("%u packets of nonsense: %llu frames, %llu statuses\n", rounds,
         (unsigned long long)frames, (unsigned long long)status);
}

int main(int argc, char **argv) {
  set_log([](char, const char *) {}); /* thousands of wrong reports */
  Mt7921BusTest(1).limits();
  Mt7921BusTest(1).endless();
  if (argc > 1) {
    const uint32_t seed = static_cast<uint32_t>(strtoul(argv[1], nullptr, 0));
    const uint32_t rounds = argc > 2 ? static_cast<uint32_t>(strtoul(argv[2], nullptr, 0)) : 5000;
    Mt7921BusTest(seed).run(rounds);
    packets(seed, rounds);
  } else {
    for (uint32_t seed = 1; seed <= 4; seed++) {
      Mt7921BusTest(seed).run(4000);
      packets(seed, 20000);
    }
  }
  printf(g_fail ? "FAILED\n" : "ok\n");
  return g_fail != 0;
}
