/* Mt7921Radio on a modelled chip: what it does with frames, peers, addresses and
 * reports when the chip is slow, silent or gone. No hardware. The model keeps the
 * address and the station table the driver gives it, and hands frames back one at
 * a time, so that it can tell a frame that left under the wrong one. */
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <thread>
#include <vector>

#include <sys/mman.h>

#include "mt7921/Mt7921Mapping.h"
#include "mt7921/Mt7921Radio.h"
#include "mt7921/PcieBus.h"
#include "mt7921/regs.h"

using namespace mt7921;

static std::atomic<int> g_fail{0};
#define CHECK(x) \
  do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); g_fail++; } } while (0)

struct Model final : Bus {
  struct Frame { uint32_t tag, entry, tries; bool ack; uint8_t ra[6], ta[6]; };
  std::atomic<uint32_t> queue_id{99}; /* of the last frame */
  std::deque<Frame> queue;
  std::deque<std::vector<uint8_t>> events;
  std::atomic<int64_t> air_us{20};
  std::atomic<bool> stuck{false};  /* no frame leaves */
  bool full = false;               /* no frame is taken */
  std::atomic<bool> silent{false}; /* no command is answered */
  std::atomic<int> mute_address{0}; /* so many addresses are taken, not answered */
  size_t lost_slots = 0;
  int lose = 0;            /* so many of the next frames are never given back */
  std::vector<Frame> lost; /* those */
  uint8_t own[6] = {}, table[16][6] = {};
  int64_t last = 0;
  std::atomic<uint64_t> wrong_peer{0}, wrong_own{0}, done{0};
  std::atomic<uint32_t> asked{0}; /* tries of the last frame with an ACK, 0 without */

  uint32_t rr(uint32_t a) override { return a == MT_HW_CHIPID ? 0x7922 : 0; }
  void wr(uint32_t, uint32_t) override {}
  bool start() override { return true; }
  bool before_firmware() override { return true; }
  void after_firmware() override {}
  void stop() override {}
  bool send_firmware(const uint8_t *, size_t) override { return true; }
  bool send_command(const uint8_t *p, size_t) override {
    if (silent)
      return true;
    const bool unified = p[43] == 7;
    if (unified && p[34] == 0x01) { /* device info */
      memcpy(own, p + 48 + 10, 6);
      if (mute_address > 0) {
        mute_address--;
        return true;
      }
    }
    if (unified && p[34] == 0x03) /* station record */
      memcpy(table[p[49] & 15], p + 48 + 8 + 12, 6);
    std::vector<uint8_t> r(48, 0);
    const uint32_t rxd0 = PREP(RXD0_PKT_TYPE, PKT_RX_EVENT) | 48;
    memcpy(r.data(), &rxd0, 4);
    r[29] = p[39];
    if (unified)
      r[36] = p[34];
    events.push_back(r);
    return true;
  }
  bool send_frame(const uint32_t t[8], const uint8_t *f, size_t, uint32_t tag) override {
    if (full || frames_in_flight() >= 256)
      return false;
    Frame x{tag, GET(TXD1_WLAN_IDX, t[1]), GET(TXD3_REM_TX_COUNT, t[3]),
            !(t[3] & TXD3_NO_ACK), {}, {}};
    memcpy(x.ra, f + 4, 6);
    memcpy(x.ta, f + 10, 6);
    if (lose > 0) {
      lose--;
      lost_slots++;
      lost.push_back(x);
      return true;
    }
    if (queue.empty())
      last = now_us();
    queue.push_back(x);
    asked = x.ack ? x.tries : 0;
    queue_id = GET(TXD0_Q_IDX, t[0]);
    return true;
  }
  size_t frames_in_flight() const override { return queue.size() + lost_slots; }
  int poll(const RxFn &fn) override {
    int n = 0;
    for (; !events.empty(); n++) {
      const auto p = events.front();
      events.pop_front();
      fn(p.data(), p.size());
    }
    for (; !stuck && !queue.empty() && now_us() - last >= air_us; n++) {
      last += air_us;
      give_back(1);
    }
    return n;
  }
  void give_back(size_t n) {
    while (n--) {
      const Frame x = queue.front();
      queue.pop_front();
      uint32_t status = 0;
      if (x.ack && memcmp(table[x.entry & 15], x.ra, 6))
        wrong_peer++, status = 1;
      if (x.ack && memcmp(own, x.ta, 6))
        wrong_own++, status = 1;
      done++;
      if (on_tx_done)
        on_tx_done({x.tag, status, 1});
    }
  }
};

static const devourer::MacAddr kOwn{2, 0, 0, 0, 0, 1}, kNew{2, 0, 0, 0, 0, 0x55};

/* Reaches Mt7921Radio's private attach(). */
struct Mt7921RadioTest {
  std::unique_ptr<Mt7921Radio> r;
  Model *m;
  explicit Mt7921RadioTest(int report = 0, int retries = 7, bool be = false) {
    devourer::DeviceConfig cfg;
    cfg.tx.report = report;
    cfg.tx.retry_limit = retries;
    cfg.tx.data_on_be = be;
    cfg.rx.ack_responder = kOwn;
    r = std::make_unique<Mt7921Radio>("model", PciChip::Mt7922,
                                      std::make_shared<Logger>(), cfg);
    auto bus = std::make_unique<Model>();
    m = bus.get();
    auto chip = std::make_unique<Chip>(*bus);
    auto lock = r->lock_chip();
    r->attach(std::move(bus), std::move(chip), channel(149));
  }
  static SelectedChannel channel(int n) {
    SelectedChannel c{};
    c.Channel = static_cast<uint8_t>(n);
    c.Band = 5;
    c.ChannelWidth = CHANNEL_WIDTH_20;
    return c;
  }
  std::vector<uint8_t> frame(uint8_t peer, const devourer::MacAddr &from = kOwn,
                             uint8_t fc = 0x08) {
    std::vector<uint8_t> v = {0, 0, 9, 0, 4, 0, 0, 0, 12}; /* RATE 6M, no TX_FLAGS */
    v.resize(9 + 100);
    v[9] = fc;
    v[13] = 2, v[18] = peer;
    std::memcpy(&v[19], from.data(), 6);
    return v;
  }
  bool send(const std::vector<uint8_t> &f) { return r->send_packet(f.data(), f.size()); }
  template <class F> void locked(F f) {
    auto lock = r->lock_chip();
    f(*r->_chip);
  }
  bool lost_one_slot() {
    auto lock = r->lock_chip();
    m->lost_slots = 1;
    return true;
  }
};
using Rig = Mt7921RadioTest;

/* Until it is so, however slow the machine; the limit is for a broken driver. */
template <class F> static bool soon(F so) {
  for (int i = 0; i < 20000 && !so(); i++)
    sleep_us(1000);
  return so();
}
static double ms_since(int64_t t) { return static_cast<double>(now_us() - t) / 1000; }

/* An ACK counts only to the address a frame was sent from: a change waits. */
static void address_change() {
  std::atomic<int> good{0}, bad{0};
  Rig g(1);
  g.m->air_us = 300;
  g.r->SetTxReportSink([&](const devourer::TxReport &r) { (r.state ? bad : good)++; });
  for (int i = 0; i < 100; i++)
    CHECK(g.send(g.frame(1)));
  CHECK(g.r->SetAckResponder(kNew));
  CHECK(g.send(g.frame(1, kNew)) && g.m->asked == 8);
  CHECK(g.send(g.frame(1)) && g.m->asked == 0); /* foreign now: no ACK, no report */
  g.r->ClearAckResponder();
  CHECK(soon([&] { return good + bad >= 101; }));
  g.r->Stop(); /* the model is gone: only the counters are left */
  CHECK(good == 101 && bad == 0);
}

/* The chip takes the address, its answer is lost: the old one is set again. If that
 * isn't answered either, no frame asks for an ACK until an address is known. */
static void address_answer_lost() {
  Rig g;
  g.m->mute_address = 1;
  CHECK(!g.r->SetAckResponder(kNew));
  CHECK(!memcmp(g.m->own, kOwn.data(), 6) && g.send(g.frame(1)) && g.m->asked == 8);
  g.m->mute_address = 2;
  CHECK(!g.r->SetAckResponder(kNew));
  CHECK(g.send(g.frame(1)) && g.m->asked == 0);
  g.m->mute_address = 1; /* back to the last one that was sure */
  CHECK(!g.r->SetAckResponder(kNew));
  CHECK(!memcmp(g.m->own, kOwn.data(), 6) && g.send(g.frame(1)) && g.m->asked == 8);
  CHECK(g.r->SetAckResponder(kNew));
  CHECK(g.send(g.frame(1, kNew)) && g.m->asked == 8);
  CHECK(soon([&] { return !g.r->GetTxStats().inflight; }));
  CHECK(g.m->wrong_own == 0);
}

/* A slot the chip never gives back must not keep new peers out, nor a queue that is
 * long but moves. */
static void many_peers() {
  Rig g;
  g.lost_one_slot();
  for (int round = 0; round < 3; round++)
    for (uint8_t p = 1; p <= 12; p++)
      CHECK(g.send(g.frame(p)));
  for (uint8_t p = 1; p <= 8; p++)
    CHECK(g.send(g.frame(p)));
  g.m->air_us = 2000;
  for (int i = 0; i < 200; i++)
    CHECK(g.send(g.frame(1)));
  CHECK(g.send(g.frame(9)));
  g.m->air_us = 20;
  CHECK(soon([&] { return g.r->GetTxStats().inflight <= 1; }));
  CHECK(g.m->wrong_peer == 0 && g.r->GetTxStats().failed == 0);
}

/* The chip alone, step by step: the pump stands still, and frames come back only when
 * the test says so. */
struct Steps {
  Chip &c;
  Model &m;
  Rig &g;
  bool ready(uint8_t peer) {
    const auto f = g.frame(peer);
    return c.add_peer(&f[9 + 4]) == Chip::PeerState::Ready;
  }
  bool send(uint8_t peer, uint32_t queue = LMAC_ALTX0) {
    const auto f = g.frame(peer);
    TxOptions o;
    o.ack = true;
    o.queue = queue;
    return ready(peer) && c.send(&f[9], f.size() - 9, o);
  }
  /* Each of these hands a frame over before the last ones come back. */
  void round(uint8_t from, uint8_t to, int sent[]) {
    const size_t before = m.queue.size();
    for (uint8_t p = to; p >= from; p--)
      sent[p] += send(p);
    m.give_back(before);
  }
};
static constexpr int64_t kNever = INT64_MAX;
template <class F> static void steps(F f) {
  Rig g;
  g.locked([&](Chip &c) {
    g.m->stuck = true;
    c.peer_lost_us = c.peer_silent_us = kNever;
    Steps s{c, *g.m, g};
    f(s);
    g.m->give_back(g.m->queue.size());
    CHECK(g.m->wrong_peer == 0);
  });
}
static void a_while() { /* so that an age is above 0 */
  for (const int64_t t = now_us(); now_us() <= t;) {
  }
}

/* Ten peers that never pause share eight places. */
static void ten_peers() {
  steps([](Steps &s) {
    int sent[11] = {};
    for (int i = 0; i < 100; i++)
      s.round(1, 10, sent);
    for (int p = 1; p <= 10; p++)
      CHECK(sent[p] >= 20);
  });
}

/* A new peer that no longer asks gives the place it waited for back. */
static void gives_up() {
  steps([](Steps &s) {
    for (uint8_t p = 1; p <= 8; p++)
      CHECK(s.send(p));
    CHECK(!s.ready(9) && s.ready(2));
    CHECK(soon([&] { return s.ready(1); }));
  });
}

/* Frames the bus has no room for leave nothing behind, nor does one that the chip
 * gives back twice or that never was. */
static void no_room() {
  steps([](Steps &s) {
    CHECK(s.send(1) && s.send(1));
    const auto twice = s.m.queue;
    s.m.give_back(2);
    for (const auto &x : twice)
      s.m.on_tx_done({x.tag, 0, 1});
    s.m.on_tx_done({256, 0, 1});
    s.m.on_tx_done({UINT32_MAX, 0, 1});
    s.m.full = true;
    for (int i = 0; i < 300; i++)
      CHECK(!s.send(1));
    s.m.full = false;
    for (uint8_t p = 11; p <= 18; p++)
      CHECK(s.send(p));
    for (int i = 8; i < 256; i++)
      CHECK(s.send(11));
    CHECK(!s.send(11));
  });
}

/* One frame to each of eight peers is kept by the chip, and all eight stay in use. */
static void frames_lost() {
  steps([](Steps &s) {
    int sent[10] = {};
    s.m.lose = 8;
    for (uint8_t p = 1; p <= 8; p++)
      CHECK(s.send(p));
    for (int i = 0; i < 20; i++)
      s.round(1, 9, sent);
    CHECK(sent[9] == 0); /* not old enough */
    s.c.peer_lost_us = 0;
    a_while();
    s.round(1, 9, sent);
    s.round(1, 9, sent);
    CHECK(sent[9] >= 1);
    s.c.peer_lost_us = kNever;
    /* They come back after all, and are not taken for later ones: with a frame to
     * each of eight in flight there is no place. */
    s.m.give_back(s.m.queue.size());
    for (uint8_t p = 11; p <= 18; p++) /* one place may be promised for a while */
      CHECK(soon([&] { return s.ready(p); }) && s.send(p));
    for (const auto &x : s.m.lost)
      s.m.on_tx_done({x.tag, 0, 1});
    CHECK(!s.ready(19) && !s.ready(19));
  });
}

/* A channel too busy to send on is not a chip that keeps frames: old ones hold their
 * place while no later one of the same queue has come back, or for much longer. */
static void busy_channel() {
  steps([](Steps &s) {
    for (uint8_t p = 1; p <= 8; p++)
      CHECK(s.send(p, LMAC_BE));
    const auto f = s.g.frame(0);
    TxOptions o; /* no ACK, on the queue that overtakes */
    CHECK(s.c.send(&f[9], f.size() - 9, o));
    s.m.queue.push_front(s.m.queue.back());
    s.m.queue.pop_back();
    s.m.give_back(1);
    s.c.peer_lost_us = 0;
    a_while();
    for (int i = 0; i < 3; i++)
      CHECK(!s.ready(9));
    s.m.give_back(1); /* the first of them: a place, and it proves nothing */
    CHECK(s.send(9, LMAC_BE) && !s.ready(10) && !s.ready(10));
  });
  steps([](Steps &s) {
    s.m.lose = 8;
    for (uint8_t p = 1; p <= 8; p++)
      CHECK(s.send(p));
    CHECK(!s.ready(9) && !s.ready(9));
    s.c.peer_silent_us = 0;
    a_while();
    CHECK(soon([&] { return s.ready(9); }));
  });
}

/* A firmware that stops answering costs one short wait, not one for every frame; one
 * that only missed an answer gets new peers again. */
static void silent_firmware() {
  Rig g;
  CHECK(g.send(g.frame(1)));
  g.m->silent = true;
  const int64_t t = now_us();
  for (int i = 0; i < 20; i++)
    CHECK(!g.send(g.frame(2)));
  CHECK(ms_since(t) < 4000); /* 20 waits would be 6 s */
  CHECK(g.send(g.frame(1))); /* a known peer needs no command */
  g.m->silent = false;
  CHECK(soon([&] { return g.send(g.frame(2)); }));
}

/* With retries a frame may take longer than 100 ms, and still leaves first. */
static void slow_frames() {
  Rig g(0, 29);
  g.m->air_us = 150000;
  CHECK(g.send(g.frame(1)) && g.send(g.frame(1)));
  g.r->SetMonitorChannel(Rig::channel(153));
  CHECK(g.m->done == 2);
}

/* Neither a sink that sends, nor one that starts the radio, nor one that throws may
 * hold Stop() up or end the process. */
static void sinks() {
  {
    std::atomic<bool> hold{true};
    std::atomic<int> ran{0};
    Rig g(1);
    g.r->SetTxReportSink([&](const devourer::TxReport &) {
      ran++;
      while (hold)
        sleep_us(100);
      g.send(g.frame(1));
    });
    g.m->stuck = true;
    g.m->air_us = 1;
    for (int i = 0; i < 100; i++)
      CHECK(g.send(g.frame(1)));
    sleep_us(5000); /* at least: then all 100 are due, and come back in one go */
    g.m->stuck = false;
    CHECK(soon([&] { return ran == 1 && g.m->done == 100; })); /* the sink has the first */
    g.m->stuck = true;
    while (g.send(g.frame(1))) {
    }
    const int64_t t = now_us();
    hold = false;
    g.r->Stop();
    CHECK(ms_since(t) < 8000); /* 99 sends that wait would be 20 s */
  }
  {
    std::atomic<int> thrown{0}, stops{0}, odd{0}, rx{0};
    Rig g(1);
    g.r->SetTxReportSink([&](const devourer::TxReport &) {
      try {
        g.r->StartRxLoop([](const Packet &) {});
      } catch (const std::exception &) {
        rx++;
      }
      try {
        g.r->InitWrite(Rig::channel(149));
      } catch (const std::exception &) {
        thrown++;
        throw;
      }
    });
    for (int i = 0; i < 3; i++)
      CHECK(g.send(g.frame(1)));
    CHECK(soon([&] { return thrown == 3; }));
    g.r->SetTxReportSink([&](const devourer::TxReport &) { g.r->Stop(); stops++; });
    CHECK(g.send(g.frame(1)));
    CHECK(soon([&] { return stops == 1; }));
    g.r->SetTxReportSink([&](const devourer::TxReport &) { odd++; throw 1; });
    CHECK(g.send(g.frame(1)));
    CHECK(soon([&] { return odd == 1; }));
    g.r->Stop();
    CHECK(thrown == 3 && rx == 3 && stops == 1 && odd == 1);
  }
}

/* tx.report = N counts the frames a report can tell of. */
static void sampling() {
  std::atomic<int> n{0};
  Rig g(2);
  g.r->SetTxReportSink([&](const devourer::TxReport &) { n++; });
  for (int i = 0; i < 100; i++)
    CHECK(g.send(g.frame(1, i & 1 ? kOwn : kNew)));
  CHECK(soon([&] { return n >= 25; }));
  g.r->Stop();
  CHECK(n == 25);
}

static void no_ack_wanted() {
  Rig g;
  auto f = g.frame(1, kOwn, 0x88);
  CHECK(g.send(f) && g.m->asked == 8);
  f[9 + 24] = 0x20; /* QoS ack policy No Ack */
  CHECK(g.send(f) && g.m->asked == 0);
  /* TX_FLAGS with and without NOACK, no rate. */
  f = g.frame(1);
  f.erase(f.begin(), f.begin() + 9);
  const uint8_t flags[10] = {0, 0, 10, 0, 0, 0x80, 0, 0, 8, 0};
  f.insert(f.begin(), flags, flags + 10);
  CHECK(g.send(f) && g.m->asked == 0);
  f[8] = 0;
  CHECK(g.send(f) && g.m->asked == 8);
  f[14] = 1; /* a group address */
  CHECK(g.send(f) && g.m->asked == 0);
}

/* The configuration's way to the chip. */
static void settings() {
  Rig most(0, 63), once(0, 0), be(0, 0, true);
  CHECK(most.send(most.frame(1)) && most.m->asked == 30 && most.m->queue_id == 0x10);
  CHECK(once.send(once.frame(1)) && once.m->asked == 1);
  CHECK(be.send(be.frame(1)) && be.m->queue_id == 1);
  CHECK(be.send(be.frame(1, kOwn, 0x80)) && be.m->queue_id == 0x10); /* a beacon */
  CHECK(!be.r->SetAckResponder({1, 0, 0, 0, 0, 1}));
  CHECK(be.send(be.frame(1)) && be.m->asked == 1); /* the old address stands */
  be.r->ClearAckResponder();
  CHECK(be.send(be.frame(1)) && be.m->asked == 0);
}

/* What the chip says of its frames, as PcieBus reads it. */
namespace mt7921 {
struct Mt7921BusTest {
  static void tx_free() {
    PcieBus bus("model"); /* on plain memory */
    std::vector<uint8_t> slots(8 * PcieBus::kSlotSize);
    std::vector<uint32_t> ring(4 * 16, 0xffffffff); /* every entry marked done */
    bus._mmio_len = 1 << 20;
    bus._mmio = static_cast<uint8_t *>(mmap(nullptr, bus._mmio_len, PROT_READ | PROT_WRITE,
                                            MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    bus._slot = slots.data();
    bus._slots = 8;
    bus._busy.assign(8, false);
    bus._tag.assign(8, 0);
    bus._free = {5, 3};
    bus._tx.regs = MT_WFDMA0_TX_RING(0);
    bus._tx.desc = reinterpret_cast<PcieBus::Desc *>(ring.data());
    bus._tx.n = 16;
    const uint32_t txd[8] = {};
    const uint8_t frame[24] = {8};
    CHECK(bus.send_frame(txd, frame, sizeof frame, 0x33)); /* slot 3 */
    CHECK(bus.send_frame(txd, frame, sizeof frame, 0x55)); /* slot 5 */
    CHECK(!bus.send_frame(txd, frame, sizeof frame, 0));
    std::vector<TxDone> got;
    bus.on_tx_done = [&](const TxDone &d) { got.push_back(d); };
    /* A station's word, slot 3 sent once, slot 5 given up after 8, slot 5 again. */
    const uint32_t w[] = {3u << 16, 0, 1u << 31 | 7, 3u << 16 | 1, 5u << 16 | 1 << 13 | 8,
                          5u << 16 | 1};
    bus.tx_free(reinterpret_cast<const uint8_t *>(w), sizeof w);
    CHECK(got.size() == 2 && bus._free.size() == 2);
    if (got.size() == 2) {
      CHECK(got[0].tag == 0x33 && got[0].status == 0 && got[0].attempts == 1);
      CHECK(got[1].tag == 0x55 && got[1].status == 1 && got[1].attempts == 8);
      const devourer::TxReport r = to_report(got[1]);
      CHECK(r.valid && r.state == 1 && r.data_retries == 7 && !r.bmc);
    }
  }
};
} // namespace mt7921

/* Everything at once, for the thread sanitizer. */
static void together() {
  std::atomic<bool> end{false};
  std::atomic<uint64_t> n{0};
  Rig g(1);
  const auto sink = [&](const devourer::TxReport &) {
    if (n++ % 16 == 0)
      g.send(g.frame(3));
    if (n % 700 == 0)
      g.r->Stop(); /* refused */
  };
  g.r->SetTxReportSink(sink);
  std::vector<std::thread> t;
  for (int k = 0; k < 3; k++)
    t.emplace_back([&, k] {
      for (int i = 0; !end; i++)
        g.send(g.frame(static_cast<uint8_t>(1 + (i / 50 + k * 4) % 12)));
    });
  t.emplace_back([&] {
    while (!end) {
      g.r->SetAckResponder(kNew);
      sleep_us(3000);
      g.r->SetAckResponder(kOwn);
      sleep_us(3000);
    }
  });
  t.emplace_back([&] {
    for (int c = 149; !end; c ^= 149 ^ 153) {
      try {
        g.r->SetMonitorChannel(Rig::channel(c));
      } catch (const std::exception &) { /* stopped */
      }
      sleep_us(20000);
    }
  });
  t.emplace_back([&] {
    while (!end) {
      g.r->SetTxReportSink(nullptr);
      sleep_us(2000);
      g.r->SetTxReportSink(sink);
      sleep_us(5000);
    }
  });
  sleep_us(500000);
  CHECK(soon([&] { return g.m->done > 1000 && n > 1000; }));
  {
    const uint64_t peer = g.m->wrong_peer, own = g.m->wrong_own;
    CHECK(peer == 0 && own == 0);
  }
  std::thread second([&] { g.r->Stop(); });
  g.r->Stop();
  second.join();
  end = true;
  for (auto &x : t)
    x.join();
}

int main() {
  address_change();
  address_answer_lost();
  many_peers();
  ten_peers();
  gives_up();
  no_room();
  frames_lost();
  busy_channel();
  silent_firmware();
  slow_frames();
  sinks();
  sampling();
  no_ack_wanted();
  settings();
  Mt7921BusTest::tx_free();
  together();
  if (!g_fail)
    printf("mt7921 radio: ok\n");
  return g_fail != 0;
}
