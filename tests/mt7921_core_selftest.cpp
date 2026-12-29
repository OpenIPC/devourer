/* Headless checks of the MT7921 core: rate and radiotap parsing, the transmit
 * descriptor it builds, received frames, and BAR0's register windows. */

#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "RadiotapBuilder.h"
#include "mt7921/Chip.h"
#include "mt7921/Mt7921Mapping.h"
#include "mt7921/Mt7921PciIds.h"
#include "mt7921/Mt7921Radio.h"
#include "mt7921/PcieBus.h"
#include "mt7921/regs.h"

using namespace mt7921;

static int g_fail = 0;
#define CHECK(x) \
  do { if (!(x)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #x); g_fail++; } } while (0)

/* Records what the core sends and answers every command. */
struct FakeBus final : Bus {
  uint32_t txd[8] = {};
  int left = 0;
  uint8_t temp = 0;   /* in every answer that isn't unified */
  bool twice = false; /* each answer again at once, with another value */
  std::vector<uint8_t> rx;
  std::vector<std::vector<uint8_t>> sent;
  uint8_t eid = 0; /* of the answers */
  uint8_t fail = 0; /* the unified command that gets a status of 1 */
  int refuse = -1;  /* the EXT command the queue doesn't take */
  std::vector<uint8_t> nic; /* what it answers when asked for its capabilities */
  int strays = 0;   /* 3: before each answer, three events that are not it */
  uint32_t rr(uint32_t) override { return 0; }
  void wr(uint32_t, uint32_t) override {}
  bool start() override { return true; }
  bool before_firmware() override { return true; }
  void after_firmware() override {}
  void stop() override {}
  bool send_command(const uint8_t *p, size_t n) override {
    if (p[43] != 7 && p[36] == 0xed && p[41] == refuse)
      return false;
    sent.emplace_back(p, p + n);
    rx.assign(48, 0);
    const uint32_t rxd0 = PREP(RXD0_PKT_TYPE, PKT_RX_EVENT) | 48;
    memcpy(rx.data(), &rxd0, 4);
    rx[28] = eid;
    rx[29] = p[39];
    if (p[43] != 7) rx[40] = temp;
    if (p[43] == 7) { /* unified: its id, then a status */
      rx[36] = p[34];
      rx[40] = p[34] == fail;
    }
    if (p[43] != 7 && p[36] == 0x8a /* GET_NIC_CAPAB */ && !nic.empty()) {
      rx.resize(36);
      rx.insert(rx.end(), nic.begin(), nic.end());
    }
    left = strays;
    return true;
  }
  bool send_firmware(const uint8_t *, size_t) override { return true; }
  bool send_frame(const uint32_t t[8], const uint8_t *, size_t, uint32_t g) override {
    memcpy(txd, t, 32);
    if (hold)
      held.push_back(g);
    else if (on_tx_done)
      on_tx_done({g, 0, 1});
    return true;
  }
  bool hold = false;          /* frames stay in flight */
  std::vector<uint32_t> held; /* their tags */
  size_t frames_in_flight() const override { return held.size(); }
  int poll(const RxFn &fn) override {
    if (rx.empty()) return 0;
    std::vector<uint8_t> p = rx;
    if (left) {
      left--;
      p[40] = 1; /* taken for the answer, any of them would fail the command */
      if (left == 2) p[36] ^= 0x55; /* names another command */
      if (left == 1) p.resize(40);  /* too short for a status */
      if (left == 0) p[29] ^= 0x01; /* another number */
    } else {
      rx.clear();
    }
    fn(p.data(), p.size());
    if (twice) {
      p[40] ^= 0x7f;
      fn(p.data(), p.size());
    }
    return 1;
  }
};

static void put32(std::vector<uint8_t> &v, size_t o, uint32_t x) {
  memcpy(&v[o], &x, 4);
}

static bool same(const Rate &a, const Rate &b) {
  return a.mode == b.mode && a.idx == b.idx && a.nss == b.nss && a.bw == b.bw &&
         a.gi == b.gi && a.ltf == b.ltf && a.ldpc == b.ldpc && a.stbc == b.stbc;
}

/* One spec through both ways a rate reaches the chip: the default TX mode, and
 * the radiotap header the demos build from the same mode. */
static void translations() {
  static const struct { const char *spec, *want; } ok[] = {
      {"6M", "6M"}, {"54M", "54M"}, {"MCS7", "MCS7"},
      {"MCS15/40/SGI", "MCS15/40/SGI"}, {"MCS0/STBC", "MCS0/STBC"},
      {"VHT2SS_MCS8/80/LDPC", "VHT8x2/80/LDPC"}, {"VHT1SS_MCS0", "VHT0x1"},
      {"VHT1SS_MCS3/40/SGI", "VHT3x1/40/SGI"},
      {"HE1SS_MCS0/LDPC", "HE0x1/LDPC"}, {"HE2SS_MCS7", "HE7x2"},
      {"HE1SS_MCS11", "HE11x1/LDPC"}, {"HE1SS_MCS7/80", "HE7x1/80/LDPC"}};
  for (const auto &c : ok) {
    Rate want, mode;
    TxRequest rq;
    const devourer::TxMode m = devourer::parse_tx_mode_str(c.spec);
    CHECK(parse_rate(c.want, want));
    const bool good = rate_from_tx_mode(m, mode) && same(mode, want);
    std::vector<uint8_t> p = devourer::build_stream_radiotap(m);
    const size_t hdr = p.size();
    p.resize(hdr + 24);
    const bool good2 = parse_radiotap(p.data(), p.size(), rq) == hdr &&
                       rq.has_rate && same(rq.rate, want);
    if (!good || !good2)
      printf("  %s: mode %d radiotap %d\n", c.spec, good, good2);
    CHECK(good && good2);
    /* Cut short: refused, and never read past the end. */
    for (size_t n = 0; n <= hdr; n++) {
      const std::vector<uint8_t> q(p.begin(), p.begin() + n);
      CHECK(parse_radiotap(q.data(), q.size(), rq) == 0);
    }
  }
  /* What a 2x2 card can't send is refused, not sent as something else. */
  for (const char *bad : {"MCS16", "VHT3SS_MCS0", "VHT1SS_MCS0/160",
                          "HE1SS_MCS0/ER", "HE1SS_MCS0/DCM", "MCS8/STBC"}) {
    Rate r;
    TxRequest rq;
    const devourer::TxMode m = devourer::parse_tx_mode_str(bad);
    CHECK(!rate_from_tx_mode(m, r));
    std::vector<uint8_t> p = devourer::build_stream_radiotap(m);
    p.resize(p.size() + 24);
    CHECK(parse_radiotap(p.data(), p.size(), rq) == 0);
  }
  /* No rate: the header is fine and the caller's default applies. Power. */
  const uint8_t plain[8 + 24] = {0, 0, 8, 0};
  TxRequest rq;
  CHECK(parse_radiotap(plain, sizeof plain, rq) == 8 && !rq.has_rate);
  uint8_t pw[9 + 24] = {0, 0, 9, 0, 0, 4, 0, 0, 0xfa}; /* bit 10: -6 dB */
  CHECK(parse_radiotap(pw, sizeof pw, rq) == 9 && rq.power_db == -6);
  CHECK(power_steps(-4, -6) == -16 && power_steps(0, 5) == 0 &&
        power_steps(-20, -20) == -32);

  /* Received rates in the shared numbering. */
  RxFrame f{};
  static const struct { uint32_t mode, idx, nss; uint16_t want; } rx[] = {
      {PHY_CCK, 3, 1, 3}, {PHY_OFDM, 11, 1, DESC_RATE6M},
      {PHY_OFDM, 12, 1, DESC_RATE6M + 7}, {PHY_OFDM, 10, 1, DESC_RATE6M + 2},
      {PHY_HT, 15, 2, DESC_RATEMCS0 + 15},
      {PHY_VHT, 8, 2, DESC_RATEVHTSS1MCS0 + 18}, {PHY_HE_SU, 7, 2, 0x197},
      {PHY_OFDM, 3, 1, 0}, {PHY_HT, 40, 1, 0}, {PHY_VHT, 10, 1, 0}};
  for (const auto &x : rx) {
    f.mode = x.mode; f.idx = x.idx; f.nss = x.nss;
    CHECK(desc_rate(f) == x.want);
  }
  Rate r;
  for (const auto &x : {std::pair<uint8_t, uint32_t>{2, 0}, {4, 1}, {11, 2}, {22, 3},
                        {12, 11}, {18, 15}, {24, 10}, {36, 14}, {48, 9}, {72, 13},
                        {96, 8}, {108, 12}}) {
    CHECK(legacy_rate(x.first, r) && r.idx == x.second &&
          r.mode == (x.first < 12 || x.first == 22 ? PHY_CCK : PHY_OFDM));
  }
  /* TxMode's six guard interval / training field codes; 4 is not an HE SU pair. */
  static const struct { bool ok; uint32_t gi, ltf; } gl[] = {
      {true, 2, 2}, {true, 0, 2}, {true, 1, 1}, {true, 0, 1}, {false, 0, 0}, {true, 0, 0}};
  for (uint8_t i = 0; i < 6; i++) {
    devourer::TxMode m = devourer::parse_tx_mode_str("HE1SS_MCS0");
    m.he_gi_ltf = i;
    const bool good = rate_from_tx_mode(m, r);
    CHECK(good == gl[i].ok && (!good || (r.gi == gl[i].gi && r.ltf == gl[i].ltf)));
  }
  /* VHT bandwidth codes: a part of a channel is as wide as the part. */
  static const uint8_t wide[] = {0, 1, 0, 0, 2, 1, 1, 0, 0, 0, 0};
  std::vector<uint8_t> v =
      devourer::build_stream_radiotap(devourer::parse_tx_mode_str("VHT1SS_MCS0"));
  v.resize(v.size() + 24);
  for (uint8_t i = 0; i < 12; i++) {
    v[13] = i;
    CHECK((parse_radiotap(v.data(), v.size(), rq) != 0) == (i < 11));
    CHECK(i > 10 || rq.rate.bw == wide[i]);
  }
  /* CHANNEL is read, and a field the iterator can't step over is refused. */
  uint8_t ch[12 + 24] = {0, 0, 12, 0, 8, 0, 0, 0, 0x71, 0x16, 0, 0};
  CHECK(parse_radiotap(ch, sizeof ch, rq) == 12 && rq.mhz == 5745);
  uint8_t b18[12 + 24] = {0, 0, 12, 0, 0, 0, 0x0c, 0};
  CHECK(parse_radiotap(b18, sizeof b18, rq) == 0);

  uint8_t d[32] = {0x88};
  d[1] = 0x03; d[22] = 0x35; d[23] = 0x12; d[30] = 0x06; /* four addresses */
  f.data = d; f.len = sizeof d; f.has_rate = true;
  f.rssi[0] = -49; f.rssi[1] = -120;
  rx_pkt_attrib a = to_attrib(f);
  CHECK(a.seq_num == 0x123 && a.frag_num == 5 && a.qos && a.priority == 6);
  CHECK(a.rssi[0] == 61 && a.rssi[1] == 0 && a.rssi[2] == 0 && !a.fcs_present);
  f.fcs_err = true; f.tsf = 77; f.bw = 2; f.ldpc = f.stbc = true; f.gi = 1;
  f.mode = PHY_VHT; f.idx = 3; f.nss = 1;
  a = to_attrib(f);
  CHECK(a.crc_err && a.tsfl == 77 && a.bw == 2 && a.ldpc && a.stbc && a.sgi);
  CHECK(a.ppdu_type == 5 && a.pkt_len == 32);
  f.mode = PHY_HE_SU;
  CHECK(!to_attrib(f).sgi && to_attrib(f).ppdu_type == 7);
  CHECK(ppdu_type(PHY_HE_EXT_SU) == 8 && ppdu_type(PHY_HE_MU) == 9 &&
        ppdu_type(PHY_HE_TB) == 10 && ppdu_type(PHY_HT) == 3 &&
        ppdu_type(PHY_OFDM) == 2 && ppdu_type(PHY_CCK) == 0);
  d[0] = 0x94; /* a BlockAck: longer than a header, but it has no sequence */
  CHECK(to_attrib(f).seq_num == 0 && !to_attrib(f).qos);
  f.len = 10; /* an ACK */
  a = to_attrib(f);
  CHECK(a.seq_num == 0 && !a.qos && a.pkt_len == 10);

  CHECK(pci_chip(0x14c3, 0x7961) == PciChip::Mt7921);
  CHECK(pci_chip(0x14c3, 0x0616) == PciChip::Mt7922);
  CHECK(pci_chip(0x0b48, 0x7922) == PciChip::Mt7922); /* another vendor's id */
  CHECK(pci_chip(0x14c3, 0x7920) == PciChip::None); /* its own firmware */
  CHECK(pci_chip(0x10ec, 0xc822) == PciChip::None);
}

static std::string hex(const uint8_t *p, size_t n) {
  std::string s;
  char b[3];
  for (size_t i = 0; i < n; i++) {
    snprintf(b, sizeof b, "%02x", p[i]);
    s += b;
  }
  return s;
}
/* Command number `i`: its kind and id, and its payload. */
static std::string cmd(const FakeBus &b, size_t i, bool uni) {
  if (i >= b.sent.size()) return "none";
  const std::vector<uint8_t> &m = b.sent[i];
  const size_t head = uni ? 48 : 64;
  return hex(&m[uni ? 34 : 36], 1) + (uni ? "" : hex(&m[41], 1)) + ":" +
         hex(m.data() + head, m.size() - head);
}
#define SAME(got, want) \
  do { const std::string g_ = (got), w_ = (want); if (g_ != w_) { \
    printf("FAIL %s:%d\n  got  %s\n  want %s\n", __FILE__, __LINE__, g_.c_str(), \
           w_.c_str()); g_fail++; } } while (0)
static std::string zeros(size_t n) { return std::string(2 * n, '0'); }

/* The commands behind monitor(), byte for byte. */
static void commands() {
  FakeBus bus;
  Chip chip(bus);
  CHECK(!chip.is_own(chip.mac()));
  CHECK(chip.monitor(149, 80, false) && chip.is_own(chip.mac()));
  CHECK(bus.sent.size() == 9);
  SAME(cmd(bus, 0, false), "ed4e:9595000203000000000001" + zeros(65));
  SAME(cmd(bus, 1, true), "01:00000000" "00000c00" "01" "00" + zeros(6));
  SAME(cmd(bus, 2, true), "02:00000000" "00002000" "01000000" "02000100"
                          "01" + zeros(19));
  /* Station record: broadcast peer, HE, packet extension 2 (16 us). */
  SAME(cmd(bus, 3, true),
       "03:00000200010e0000"
       "00001400" "20000100" "0200" "0000" "ffffffffffff" "0300"
       "19001c00" "000000000000" "0420000000000000008000" "02"
       "faffffffffff");
  SAME(cmd(bus, 4, true), "24:000000000000080001000000");
  CHECK(bus.sent[6][36] == 0x0a && hex(&bus.sent[6][72], 4) == "60000080");
  SAME(cmd(bus, 7, false), "ed08:959b020202000000000001" + zeros(65));
  SAME(cmd(bus, 8, true), "24:00000000" "01001000" "00000201" "9501" "9b00"
                          "01000000");
  bus.sent.clear();
  chip.keep_bad_fcs = true;
  CHECK(chip.monitor(36, 20, false));
  CHECK(hex(&bus.sent[6][72], 4) == "64000080"); /* both switches */
  CHECK(bus.sent[8][48 + 16] == 0);
  CHECK(bus.sent[0][41] == 0x4e && bus.sent[0][64 + 2] == 0); /* not the last one's 80 MHz */

  /* Events with an answer's number that name no or another command are passed
   * over; a status in the answer fails the command. */
  bus.strays = 3;
  CHECK(chip.monitor(149, 80, false) && chip.tuned());
  bus.strays = 0;
  /* A channel that doesn't exist changes nothing. One the firmware only half took
   * leaves the chip on an unknown one, until a change works. */
  CHECK(!chip.retune(150, 20, false) && chip.tuned());
  bus.fail = 0x24;
  CHECK(!chip.retune(36, 20, false) && !chip.tuned());
  CHECK(!chip.retune(150, 20, false) && !chip.tuned());
  bus.fail = 0;
  CHECK(chip.retune(36, 20, false) && chip.tuned());
  bus.refuse = 0x08; /* the switch itself */
  CHECK(!chip.retune(149, 20, false) && !chip.tuned());
  CHECK(chip.retune_sniffer() && !chip.tuned()); /* not enough */
  bus.refuse = -1;
  CHECK(chip.retune(36, 20, false) && chip.tuned());
  bus.fail = 0x03;
  CHECK(!chip.monitor(149, 80, false) && !chip.tuned());
  bus.fail = 0;
  /* The first answer counts. */
  bus.temp = 55;
  CHECK(chip.temperature() == 55);
  bus.twice = true;
  CHECK(chip.temperature() == 55);
  bus.twice = false;

  /* An event of another kind does not answer, whatever its number. */
  bus.eid = 0x0d;
  CHECK(chip.temperature() < -1000);

  static const struct { uint32_t ch, bw; bool g6; int ht40; uint32_t want; } c[] = {
      {1, 0, false, 0, 1},     {14, 0, false, 0, 14},   {1, 1, false, 0, 3},
      {1, 1, false, -1, 0},    {5, 1, false, -1, 3},    {5, 1, false, 1, 7},
      {13, 1, false, 0, 11},   {13, 1, false, 1, 0},    {14, 1, false, 0, 0},
      {6, 2, false, 0, 0},     {0, 0, false, 0, 0},     {36, 1, false, 0, 38},
      {40, 1, false, 0, 38},   {48, 2, false, 0, 42},   {100, 2, false, 0, 106},
      {144, 2, false, 0, 138}, {149, 1, false, 0, 151}, {161, 2, false, 0, 155},
      {165, 2, false, 0, 171}, {177, 1, false, 0, 175}, {16, 1, false, 0, 0},
      {34, 2, false, 0, 0},    {68, 0, false, 0, 0},    {200, 0, false, 0, 0},
      {1, 1, true, 0, 3},      {37, 2, true, 0, 39},    {229, 1, true, 0, 227},
      {233, 0, true, 0, 233},  {233, 1, true, 0, 0},    {225, 2, true, 0, 0}};
  for (const auto &x : c) {
    const uint32_t got = Chip::center_channel(x.ch, x.bw, x.g6, x.ht40);
    if (got != x.want) printf("  ch %u bw %u: %u\n", x.ch, x.bw, got);
    CHECK(got == x.want);
  }
  CHECK(channel_mhz(6, false) == 2437 && channel_mhz(14, false) == 2484 &&
        channel_mhz(149, false) == 5745 && channel_mhz(37, true) == 6135);
}

/* Whole descriptors: any field that moves shows. */
static void descriptors() {
  FakeBus bus;
  Chip chip(bus);
  std::vector<uint8_t> f(60, 0);
  f[0] = 0x08; f[4] = 0xff; f[22] = 0x10; f[23] = 0x00;
  static const struct { const char *rate, *want; } d[] = {
      {"6M", "04004b00"}, {"MCS0/STBC/SGI", "04408024"},
      {"HE7x2/LDPC", "04180706"}, {"HE0x1/LTF4/GI32", "04a00002"}};
  for (const auto &x : d) {
    TxOptions o;
    CHECK(parse_rate(x.rate, o.rate));
    CHECK(chip.send(f.data(), f.size(), o));
    SAME(hex(reinterpret_cast<const uint8_t *>(bus.txd), 32),
         "00000020" "00600280" "20240080" "01080190" "00000000" "00000000" +
             std::string(x.want) + "00c00000");
  }
  const uint32_t *t = bus.txd;
  TxOptions o;
  /* First, middle and last fragment. */
  static const struct { uint8_t fc1, frag; uint32_t want; } g[] = {
      {0x04, 0, 1}, {0x04, 1, 2}, {0x00, 2, 3}, {0x00, 0, 0}};
  for (const auto &x : g) {
    f[1] = x.fc1; f[22] = static_cast<uint8_t>(0x10 | x.frag);
    CHECK(chip.send(f.data(), f.size(), o) && GET(TXD2_FRAG, t[2]) == x.want);
  }
  f[0] = 0x88; f[1] = 0x80; /* QoS data with HT Control */
  CHECK(chip.send(f.data(), f.size(), o) && GET(TXD1_HDR_INFO, t[1]) == 15);
}

/* What isn't supported is refused before a card or its firmware is looked for. */
static void refusals() {
  devourer::DeviceConfig cfg;
  cfg.mt7921.firmware_dir = "/nonexistent";
  static const struct {
    PciChip chip; uint8_t band; ChannelWidth_t bw; const char *want;
  } x[] = {{PciChip::Mt7921, 6, CHANNEL_WIDTH_20, "no 6 GHz"},
           {PciChip::Mt7922, 6, CHANNEL_WIDTH_160, "20, 40 and 80"},
           {PciChip::Mt7922, 0, CHANNEL_WIDTH_160, "20, 40 and 80"}};
  for (const auto &c : x) {
    Mt7921Radio r("ffff:ff:1f.7", c.chip, std::make_shared<Logger>(), cfg);
    SelectedChannel ch{};
    ch.Channel = 37;
    ch.Band = c.band;
    ch.ChannelWidth = c.bw;
    std::string why;
    try {
      r.InitWrite(ch);
    } catch (const std::exception &e) {
      why = e.what();
    }
    CHECK(why.find(c.want) != std::string::npos);
  }
}

/* Frames that want an ACK: the descriptor, and the peer's table entry before it. */
static void acknowledged() {
  static constexpr uint8_t STA_REC = 0x03, DEV_INFO = 0x01;
  FakeBus bus;
  Chip chip(bus);
  std::vector<uint8_t> f(100, 0);
  f[0] = 0x08;
  f[4] = 0x02; f[9] = 0x11; /* unicast, to ...:11 */
  TxOptions o;
  const uint32_t *t = bus.txd;
  const auto entry = [&] { return GET(TXD1_WLAN_IDX, t[1]); };

  /* Without: nothing sent to the firmware, and the bit that stops RTS and retries. */
  CHECK(chip.send(f.data(), f.size(), o) && bus.sent.empty() && entry() == 0);
  CHECK((t[2] & TXD2_MULTICAST) && (t[3] & TXD3_NO_ACK) &&
        GET(TXD3_REM_TX_COUNT, t[3]) == 1);

  o.ack = true;
  o.tries = 8;
  o.tag = 77;
  uint32_t back = 0;
  chip.on_tx_done = [&](const TxDone &d) { back = d.tag; };
  CHECK(chip.send(f.data(), f.size(), o) && back == 77);
  chip.on_tx_done = nullptr;
  CHECK(!(t[2] & TXD2_MULTICAST) && !(t[3] & TXD3_NO_ACK) && (t[2] & TXD2_FIX_RATE) &&
        GET(TXD3_REM_TX_COUNT, t[3]) == 8 && entry() == 1);
  CHECK(bus.sent.size() == 1 && bus.sent[0][34] == STA_REC);
  /* The peer's address, in the station record and in the table entry inside it. */
  if (!bus.sent.empty() && bus.sent[0].size() == 48 + 108) {
    const uint8_t *q = &bus.sent[0][48];
    CHECK(q[1] == 1 && q[2] == 3 && !memcmp(q + 8 + 12, &f[4], 6));
    CHECK(q[8 + 20] == 0x19 && q[8 + 20 + 21] == 2); /* HE, 16 us extension */
    CHECK(q[56] == 0x0d && q[58] == 52 && q[60] == 1 && q[61] == 1 && q[62] == 3);
    CHECK(q[68] == 0 && q[70] == 20 && !memcmp(q + 72, &f[4], 6) && q[78] == 0);
  } else {
    CHECK(!"the peer record has another size");
  }
  /* mt76's sta_req_hdr, sta_rec_basic, sta_rec_he_v2 and sta_rec_wtbl with
   * wtbl_generic, wtbl_rx and wtbl_hdr_trans in it. */
  SAME(cmd(bus, 0, true),
       "03:0001030001000000"
       "0000140001000100" "02010100" "020000000011" "0300"
       "19001c00" "000000000000" "0420000000000000008000" "02" "faffffffffff"
       "0d003400" "01010300" "00000000"
       "00001400" "020000000011" "000000010000" "0100" "0000"
       "01000c00" "0000010100000000"
       "06000800" "00010100");
  CHECK(chip.send(f.data(), f.size(), o) && bus.sent.size() == 1); /* known now */
  f[4] = 0x01; /* a group address is never acknowledged */
  CHECK(chip.send(f.data(), f.size(), o) && bus.sent.size() == 1 && entry() == 0);
  CHECK((t[2] & TXD2_MULTICAST) && (t[3] & TXD3_NO_ACK));
  f[4] = 0x02;
  /* Eight peers fit; the ninth takes the place of the one unused the longest. */
  for (uint8_t i = 2; i <= 8; i++) {
    f[9] = i;
    CHECK(chip.send(f.data(), f.size(), o) && entry() == i);
  }
  f[9] = 0x11;
  CHECK(chip.send(f.data(), f.size(), o) && entry() == 1 && bus.sent.size() == 8);
  f[9] = 0x99;
  CHECK(chip.send(f.data(), f.size(), o) && entry() == 2 && bus.sent.size() == 9);
  f[9] = 3;
  CHECK(chip.send(f.data(), f.size(), o) && entry() == 3 && bus.sent.size() == 9);
  /* An entry that frames in flight name is not replaced: 4, the longest unused, is
   * passed over for 5. */
  using P = Chip::PeerState;
  uint32_t told = 0;
  chip.on_tx_done = [&](const TxDone &d) { told = d.tag; };
  bus.hold = true;
  f[9] = 4;
  CHECK(chip.send(f.data(), f.size(), o) && entry() == 4);
  for (uint8_t i : {5, 6, 7, 8, 0x11, 0x99, 3}) {
    f[9] = i;
    CHECK(chip.add_peer(&f[4]) == P::Ready);
  }
  f[9] = 0x77;
  CHECK(chip.add_peer(&f[4]) == P::Ready && bus.sent.size() == 10);
  CHECK(chip.send(f.data(), f.size(), o) && entry() == 5);
  /* All eight in flight: a ninth waits, a known one goes on. */
  for (uint8_t i : {6, 7, 8, 0x11, 0x99, 3}) {
    f[9] = i;
    CHECK(chip.send(f.data(), f.size(), o));
  }
  f[9] = 0x66;
  CHECK(chip.add_peer(&f[4]) == P::Busy && !chip.send(f.data(), f.size(), o));
  CHECK(bus.sent.size() == 10);
  f[9] = 3;
  CHECK(chip.send(f.data(), f.size(), o) && entry() == 3);
  bus.on_tx_done({bus.held[1], 0, 1}); /* the one to 0x77 */
  CHECK(told == 77);                   /* the caller's tag */
  f[9] = 0x66;
  CHECK(chip.add_peer(&f[4]) == P::Ready && chip.send(f.data(), f.size(), o) &&
        entry() == 5);
  for (uint32_t g : std::vector<uint32_t>(bus.held.begin() + 2, bus.held.end()))
    bus.on_tx_done({g, 0, 1});
  bus.on_tx_done({bus.held[0], 0, 1});
  bus.held.clear();
  bus.hold = false;
  /* A refused one is not remembered. */
  bus.fail = STA_REC;
  f[9] = 0x55;
  CHECK(chip.add_peer(&f[4]) == P::Refused && !chip.send(f.data(), f.size(), o));
  bus.fail = 0;
  CHECK(chip.add_peer(&f[4]) == P::Ready && chip.send(f.data(), f.size(), o));

  /* The address the chip answers for; a refusal keeps the old one. */
  const uint8_t a[6] = {2, 1, 2, 3, 4, 5}, b[6] = {2, 9, 9, 9, 9, 9};
  bus.sent.clear();
  CHECK(chip.set_address(a) && chip.is_own(a));
  CHECK(bus.sent.size() == 1 && bus.sent[0][34] == DEV_INFO &&
        !memcmp(&bus.sent[0][48 + 10], a, 6));
  /* A bring-up goes back to the card's own, none on this one. */
  CHECK(chip.monitor(149, 20, false) && chip.is_own(chip.mac()) && !chip.is_own(a));
  CHECK(chip.set_address(a));
  bus.fail = DEV_INFO;
  CHECK(!chip.set_address(b) && chip.is_own(a));
  bus.fail = 0;

  /* Which headers want one. */
  uint8_t h[32] = {0x08, 0, 0, 0, 2};
  CHECK(header_wants_ack(h));
  h[0] = 0x88; /* QoS data, ack policy Normal, then No Ack */
  CHECK(header_wants_ack(h));
  h[24] = 0x20;
  CHECK(!header_wants_ack(h));
  h[1] = 3; /* four addresses: the QoS field is six bytes further on */
  CHECK(header_wants_ack(h));
  h[30] = 0x20;
  CHECK(!header_wants_ack(h));
  h[0] = 0xd0, h[1] = 0; /* Action, Action No Ack */
  CHECK(header_wants_ack(h));
  h[0] = 0xe0;
  CHECK(!header_wants_ack(h));
  h[0] = 0x08, h[4] = 1;
  CHECK(!header_wants_ack(h));

  /* BE is entry 0 of four, in slots. */
  bus.sent.clear();
  CHECK(chip.set_be_access(5, 15, 15) && bus.sent.size() == 1);
  if (bus.sent.size() == 1 && bus.sent[0].size() == 64 + 44) {
    const uint8_t *q = &bus.sent[0][64];
    CHECK(q[0] == 15 && q[2] == 15 && q[4] == 0 && q[6] == 5);
    SAME(cmd(bus, 0, false), "1d00:"
         "0f000f00000005000000" "0f00ff03000007000000"
         "07000f005e0002000000" "030007002f0002000000" "00010000");
  } else {
    CHECK(!"the access command has another size");
  }

  static const struct { int us; uint32_t n; } fs[] = {
      {0, 0}, {16, 0}, {17, 1}, {25, 1}, {26, 2}, {43, 3}, {61, 5}, {151, 15}, {255, 15}};
  for (const auto &x : fs)
    CHECK(be_aifsn(x.us) == x.n);
  static const struct { int cw; uint32_t w; } ws[] = {
      {0, 0}, {1, 1}, {2, 1}, {3, 3}, {14, 7}, {15, 15}, {1023, 1023}, {5000, 1023}};
  for (const auto &x : ws)
    CHECK(be_window(x.cw) == x.w);

  devourer::TxReport r = to_report({0x0f23, 0, 1});
  CHECK(r.valid && r.state == 0 && !r.bmc && r.data_retries == 0 &&
        r.final_rate == 0x0f && r.sw_define == 0x23);
  r = to_report({kTagGroup | kTagReport, 1, 8});
  CHECK(r.state == 1 && r.bmc && r.data_retries == 7);
  CHECK(to_report({0, 0, 0}).data_retries == 0 &&
        to_report({0, 1, 0x1fff}).data_retries == 255);

  /* The NOACK flag, as build_stream_radiotap sets it. */
  for (bool no_ack : {false, true}) {
    std::vector<uint8_t> p = devourer::build_stream_radiotap(
        devourer::parse_tx_mode_str("MCS3"), no_ack);
    p.resize(p.size() + 24);
    TxRequest q;
    CHECK(parse_radiotap(p.data(), p.size(), q) && q.no_ack == no_ack);
  }
}

namespace mt7921 {
struct Mt7921ChipTest {
  static bool capabilities(Chip &c) { return c.capabilities(); }
};
} /* namespace mt7921 */

/* Every command of a bring-up and of a monitor on these channels, a line each: what for,
 * kind, number, bytes behind the header. For tests/mt7921_payloads_vs_mt76.py. */
static int payloads() {
  FakeBus bus;
  Chip chip(bus);
  const auto print = [&](const char *what) {
    for (const auto &m : bus.sent) {
      const bool uni = m[43] == 7, ext = !uni && m[36] == 0xed;
      printf("%s %s 0x%02x %s\n", what, uni ? "UNI" : ext ? "EXT" : m[38] == 3 ? "CMD" : "CE",
             uni ? m[34] : ext ? m[41] : m[36],
             hex(m.data() + (uni ? 48 : 64), m.size() - (uni ? 48 : 64)).c_str());
    }
    bus.sent.clear();
  };
  bool ok = chip.init_mac();
  print("init");
  bus.nic = {1, 0, 0, 0, 0x18, 0, 0, 0, 1, 0, 0, 0, 1}; /* one entry: it has 6 GHz */
  ok = ok && Mt7921ChipTest::capabilities(chip) && chip.has_6ghz();
  bus.sent.clear();
  ok = ok && chip.init_mac();
  print("init-6g");
  static constexpr struct { uint32_t ch, mhz, center; bool g6; } on[] = {
      {1, 20, 1, false},     {13, 20, 13, false},   {14, 20, 14, false},
      {6, 40, 8, false},     {11, 40, 9, false},    {36, 20, 36, false},
      {36, 40, 38, false},   {40, 40, 38, false},   {44, 80, 42, false},
      {149, 20, 149, false}, {149, 80, 155, false}, {161, 80, 155, false},
      {64, 160, 50, false},  {100, 160, 114, false}, {177, 20, 177, false},
      {1, 20, 1, true},      {5, 40, 3, true},      {37, 80, 39, true},
      {37, 160, 47, true},   {233, 20, 233, true}};
  for (const auto &t : on) { /* on one chip, so that nothing of the last one stays */
    ok = ok && chip.monitor(t.ch, t.mhz, t.g6);
    char what[48];
    snprintf(what, sizeof what, "%s%u/%u@%u", t.g6 ? "6g-" : "", t.ch, t.mhz, t.center);
    print(what);
  }
  chip.temperature();
  print("temperature");
  return ok ? 0 : 1;
}

int main(int argc, char **argv) {
  if (argc > 1 && !strcmp(argv[1], "--payloads"))
    return payloads();
  refusals();
  commands();
  descriptors();
  acknowledged();
  translations();
  Rate r;
  CHECK(parse_rate("6M", r) && r.mode == PHY_OFDM && r.idx == 11);
  CHECK(parse_rate("54M", r) && r.idx == 12);
  CHECK(parse_rate("MCS15/40/SGI", r) && r.mode == PHY_HT && r.idx == 15 &&
        r.nss == 2 && r.bw == 1 && r.gi == 1);
  CHECK(parse_rate("VHT9x2/80/LDPC", r) && r.mode == PHY_VHT && r.nss == 2 &&
        r.bw == 2 && r.ldpc);
  CHECK(parse_rate("HE7x1", r) && r.mode == PHY_HE_SU && !r.ldpc);
  CHECK(parse_rate("HE7x1/80", r) && r.ldpc); /* mandatory above 20 MHz */
  CHECK(parse_rate("HE11x1", r) && r.ldpc);   /* and at MCS 10/11 */
  for (const char *bad : {"", "MCS16", "VHT9", "VHT12x1", "HE1x3", "7M",
                          "MCS7/25", "MCS8/STBC", "MCS7x"})
    CHECK(!parse_rate(bad, r));

  FakeBus bus;
  Chip chip(bus);
  std::vector<uint8_t> f(100, 0);
  f[0] = 0x08;
  f[4] = 0xff;
  f[22] = 0x30; f[23] = 0x12; /* sequence 0x123 */
  TxOptions o;
  CHECK(parse_rate("VHT8x2/80/LDPC", o.rate));
  o.power_offset = -4;
  o.pid = 5;
  CHECK(chip.send(f.data(), f.size(), o));
  const uint32_t *t = bus.txd;
  CHECK(GET(TXD0_Q_IDX, t[0]) == LMAC_ALTX0);
  CHECK(GET(TXD1_HDR_INFO, t[1]) == 12 && (t[1] & TXD1_LONG_FORMAT));
  CHECK((t[2] & TXD2_FIX_RATE) && (t[2] & TXD2_MULTICAST));
  CHECK(GET(TXD2_FRAME_TYPE, t[2]) == 2 && GET(TXD2_SUB_TYPE, t[2]) == 0);
  CHECK(GET(TXD2_POWER_OFFSET, t[2]) == 0x3c);
  CHECK(GET(TXD3_SEQ, t[3]) == 0x123 && (t[3] & TXD3_SN_VALID));
  CHECK((t[5] & 0xff) == 5 && (t[5] & TXD5_TX_STATUS_HOST));
  const uint32_t rate = GET(TXD6_TX_RATE, t[6]);
  CHECK(GET(RATE_MODE, rate) == PHY_VHT && GET(RATE_IDX, rate) == 8 &&
        GET(RATE_NSS, rate) == 1);
  CHECK(GET(TXD6_BW, t[6]) == 2 && (t[6] & TXD6_FIXED_BW) && (t[6] & TXD6_LDPC));
  CHECK(GET(TXD7_SPE_IDX, t[7]) == 24);
  CHECK(!chip.send(f.data(), 23, o));
  f[0] = 0x88; f[1] = 0x03; /* QoS data, four addresses: a 32-byte header */
  CHECK(chip.send(f.data(), f.size(), o) && GET(TXD1_HDR_INFO, t[1]) == 16);
  CHECK(!chip.send(f.data(), 31, o));
  /* What send_packet refuses at once, not after the wait for a free slot. */
  CHECK(Chip::header_len(f.data(), 32) == 32 && !Chip::header_len(f.data(), 31));
  f[1] = 0x80; /* QoS data with HT Control: 30 bytes */
  CHECK(Chip::header_len(f.data(), 30) == 30 && !Chip::header_len(f.data(), 26));
  f[0] = 0xd4; /* a control frame */
  CHECK(!chip.send(f.data(), f.size(), o));

  /* A received frame: groups 2 and 3, HT MCS 7, then 30 bytes. */
  std::vector<uint8_t> p(24 + 8 + 8 + 30, 0);
  put32(p, 0, PREP(RXD0_PKT_TYPE, PKT_NORMAL) | static_cast<uint32_t>(p.size()));
  put32(p, 4, RXD1_GROUP_2 | RXD1_GROUP_3);
  put32(p, 24, 0x12345678);
  put32(p, 32, PREP(PRXV_TX_MODE, PHY_HT) | 7);
  put32(p, 36, 0x0000787a); /* RCPI 122, 120 -> -49, -50 dBm */
  p[40] = 0x80;
  int got = 0;
  chip.on_frame = [&](const RxFrame &x) {
    got++;
    CHECK(x.len == 30 && x.data[0] == 0x80 && x.tsf == 0x12345678);
    CHECK(x.has_rate && x.mode == PHY_HT && x.idx == 7 && x.nss == 1);
    CHECK(x.rssi[0] == -49 && x.rssi[1] == -50);
  };
  bus.rx = p;
  chip.pump();
  CHECK(got == 1);
  /* All groups, padding, a bad FCS, STBC on two space-time streams; then
   * extended range in half the channel. */
  std::vector<uint8_t> q(24 + 16 + 16 + 8 + 8 + 72 + 2 + 30, 0);
  put32(q, 0, PREP(RXD0_PKT_TYPE, PKT_NORMAL) | static_cast<uint32_t>(q.size()));
  put32(q, 4, RXD1_GROUP_1 | RXD1_GROUP_2 | RXD1_GROUP_3 | RXD1_GROUP_4 |
                  RXD1_GROUP_5 | RXD1_FCS_ERR);
  put32(q, 8, PREP(RXD2_HDR_OFFSET, 1));
  put32(q, 24 + 32, 99);
  put32(q, 24 + 40, PREP(PRXV_TX_MODE, PHY_HT) | PREP(PRXV_NSTS, 1) |
                        PREP(PRXV_HT_STBC, 1) | PRXV_HT_AD_CODE);
  q[24 + 48 + 24] = 0x7a;
  q[q.size() - 30] = 0x80;
  chip.on_frame = [&](const RxFrame &x) {
    got++;
    CHECK(x.len == 30 && x.data[0] == 0x80 && x.tsf == 99 && x.fcs_err);
    CHECK(x.nss == 1 && x.stbc && x.ldpc && x.rssi[0] == -49);
  };
  bus.rx = q;
  chip.pump();
  put32(q, 24 + 40, PREP(PRXV_TX_MODE, PHY_HE_EXT_SU) | PREP(PRXV_FRAME_MODE, 1) | 0x20);
  chip.on_frame = [&](const RxFrame &x) { got++; CHECK(x.bw == 0 && x.idx == 0); };
  bus.rx = q;
  chip.pump();
  CHECK(got == 3);
  /* Cut anywhere, it must be refused or shortened, never read past. */
  for (size_t n = 0; n < p.size(); n++) {
    chip.on_frame = [&](const RxFrame &x) { CHECK(x.len <= n); };
    bus.rx.assign(p.begin(), p.begin() + n);
    chip.pump();
  }

  uint32_t off = 0;
  CHECK(PcieBus::map_fixed(0x7c024208, off) && off == 0xd4208);
  CHECK(PcieBus::map_fixed(0x7c0600f0, off) && off == 0xe00f0);
  CHECK(PcieBus::map_fixed(0x0041f23c, off) && off == 0x9f23c);
  CHECK(PcieBus::map_fixed(0x74030188, off) && off == 0x10188);
  CHECK(PcieBus::map_fixed(0x820d4230, off) && off == 0x34230);
  CHECK(!PcieBus::map_fixed(0x820e4400, off)); /* one past the window */
  CHECK(!PcieBus::map_fixed(0x00000000, off));

  printf(g_fail ? "%d check(s) failed\n" : "mt7921 core: ok\n", g_fail);
  return g_fail ? 1 : 0;
}
