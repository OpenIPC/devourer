/* SPDX-License-Identifier: BSD-3-Clause-Clear */
/* Command formats, sequences and descriptors from the kernel's mt76:
 * mt7921/{init,main,mcu,mac}.c, mt792x_{core,mac}.c,
 * mt76_connac_{mcu,mac}.c. Copyright (C) 2020, 2023 MediaTek Inc.
 * Licence text: LICENSE-mt76. */

#include "Chip.h"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <utility>

#include <time.h>

#include "regs.h"

namespace mt7921 {

/* ---- small things ------------------------------------------------------ */

namespace {
std::mutex g_log_mu;
std::function<void(char, const char *)> g_log;
} /* namespace */

int64_t now_us() {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return int64_t{t.tv_sec} * 1000000 + t.tv_nsec / 1000;
}
void sleep_us(int64_t us) {
  /* To its end, whatever signals come: a reset that is cut short can cost the card. */
  const int64_t end = now_us() + us;
  const struct timespec t = {static_cast<time_t>(end / 1000000),
                             static_cast<long>(end % 1000000) * 1000};
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, nullptr) == EINTR) {
  }
}
void log(char level, const char *fmt, ...) {
  char line[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof line, fmt, ap);
  va_end(ap);
  std::lock_guard<std::mutex> lock(g_log_mu);
  if (g_log)
    g_log(level, line);
  else
    fprintf(stderr, "mt7921 [%c] %s\n", level, line);
}
void set_log(std::function<void(char, const char *)> fn) {
  std::lock_guard<std::mutex> lock(g_log_mu);
  g_log = std::move(fn);
}
bool Bus::wait(uint32_t addr, uint32_t mask, uint32_t want, int timeout_ms) {
  const int64_t end = now_us() + int64_t{timeout_ms} * 1000;
  for (;;) {
    const bool late = now_us() > end; /* before the look: this thread may have slept */
    if ((rr(addr) & mask) == want)
      return true;
    if (late)
      return false;
    sleep_us(500);
  }
}

namespace {
uint32_t le32(const uint8_t *p) {
  uint32_t v;
  memcpy(&v, p, 4);
  return v;
}
uint32_t be32(const uint8_t *p) { return __builtin_bswap32(le32(p)); }

bool read_file(const std::string &path, std::vector<uint8_t> &out) {
  FILE *f = fopen(path.c_str(), "rb");
  if (!f) {
    log('E', "cannot open %s (linux-firmware, decompressed?)", path.c_str());
    return false;
  }
  uint8_t buf[65536];
  size_t n;
  while ((n = fread(buf, 1, sizeof buf, f)) > 0)
    out.insert(out.end(), buf, buf + n);
  fclose(f);
  return !out.empty();
}

/* Text from a firmware file, fit for a terminal. */
std::string printable(const uint8_t *p, size_t n) {
  std::string s;
  for (size_t i = 0; i < n && p[i]; i++)
    if (p[i] >= 0x20 && p[i] < 0x7f)
      s += static_cast<char>(p[i]);
  return s;
}

constexpr size_t kReplyHead = 36; /* mt76_connac2_mcu_rxd */
constexpr uint8_t CMD_NIC_POWER_CTRL = 0x04, CMD_PATCH_START = 0x05,
                  CMD_PATCH_FINISH = 0x07, CMD_PATCH_SEM = 0x10;
constexpr uint8_t EXT_CHANNEL_SWITCH = 0x08, EXT_EFUSE_BUFFER_MODE = 0x21,
                  EXT_THERMAL_CTRL = 0x2c, EXT_PROTECT_CTRL = 0x3e,
                  EXT_MAC_INIT_CTRL = 0x46, EXT_SET_RX_PATH = 0x4e;
constexpr uint8_t CE_SET_RX_FILTER = 0x0a, CE_SET_CHAN_DOMAIN = 0x0f, CE_SET_EDCA = 0x1d,
                  CE_GET_NIC_CAPAB = 0x8a, CE_CHIP_CONFIG = 0xca;
constexpr uint8_t UNI_DEV_INFO = 0x01, UNI_BSS_INFO = 0x02, UNI_STA_REC = 0x03, UNI_SNIFFER = 0x24;
constexpr uint16_t STA_REC_WTBL = 0x0d, STA_REC_HE_V2 = 0x19;
constexpr uint16_t WTBL_GENERIC = 0, WTBL_RX = 1, WTBL_HDR_TRANS = 6;
constexpr uint32_t DL_ENCRYPT = BIT(0), DL_KEY_IDX = GENMASK(2, 1),
                   DL_RESET_SEC_IV = BIT(3), DL_NEED_RSP = BIT(31),
                   DL_ENCRY_MODE_SEL = BIT(6);
} /* namespace */

/* ---- rates ------------------------------------------------------------- */

bool parse_rate(const std::string &s, Rate &r) {
  r = Rate{};
  std::vector<std::string> part;
  for (size_t a = 0; a <= s.size();) {
    const size_t b = std::min(s.find('/', a), s.size());
    part.push_back(s.substr(a, b - a));
    a = b + 1;
  }
  static const struct { const char *n; uint32_t mode, idx; } legacy[] = {
      {"1M", PHY_CCK, 0},   {"2M", PHY_CCK, 1},   {"5.5M", PHY_CCK, 2},
      {"11M", PHY_CCK, 3},  {"6M", PHY_OFDM, 11}, {"9M", PHY_OFDM, 15},
      {"12M", PHY_OFDM, 10}, {"18M", PHY_OFDM, 14}, {"24M", PHY_OFDM, 9},
      {"36M", PHY_OFDM, 13}, {"48M", PHY_OFDM, 8}, {"54M", PHY_OFDM, 12}};
  bool ok = false;
  for (const auto &l : legacy)
    if (part[0] == l.n) {
      r.mode = l.mode;
      r.idx = l.idx;
      ok = true;
    }
  unsigned mcs = 0, nss = 1;
  char end = 0;
  const char *p = part[0].c_str();
  if (!ok && (sscanf(p, "HT%u%c", &mcs, &end) == 1 ||
              sscanf(p, "MCS%u%c", &mcs, &end) == 1) && mcs < 16) {
    r.mode = PHY_HT;
    r.idx = mcs;
    r.nss = 1 + mcs / 8;
    ok = true;
  }
  if (!ok && sscanf(p, "VHT%ux%u%c", &mcs, &nss, &end) == 2 && mcs < 12 &&
      nss >= 1 && nss <= 2) {
    r.mode = PHY_VHT;
    r.idx = mcs;
    r.nss = nss;
    ok = true;
  }
  if (!ok && sscanf(p, "HE%ux%u%c", &mcs, &nss, &end) == 2 && mcs < 12 &&
      nss >= 1 && nss <= 2) {
    r.mode = PHY_HE_SU;
    r.idx = mcs;
    r.nss = nss;
    r.ltf = 1; /* 2x LTF, 0.8 us */
    ok = true;
  }
  for (size_t i = 1; ok && i < part.size(); i++) {
    if (part[i] == "20") r.bw = 0;
    else if (part[i] == "40") r.bw = 1;
    else if (part[i] == "80") r.bw = 2;
    else if (part[i] == "160") r.bw = 3;
    else if (part[i] == "SGI" && r.mode != PHY_HE_SU) r.gi = 1;
    else if (part[i] == "LDPC") r.ldpc = true;
    else if (part[i] == "GI16" && r.mode == PHY_HE_SU) r.gi = 1;
    else if (part[i] == "GI32" && r.mode == PHY_HE_SU) r.gi = r.ltf = 2;
    else if (part[i] == "LTF1" && r.mode == PHY_HE_SU) r.ltf = 0;
    else if (part[i] == "LTF4" && r.mode == PHY_HE_SU) r.ltf = 2;
    else if (part[i] == "STBC") r.stbc = true;
    else ok = false;
  }
  /* HE is LDPC-only above 20 MHz and at MCS 10/11. */
  if (r.mode == PHY_HE_SU && (r.bw || r.idx >= 10))
    r.ldpc = true;
  if (r.stbc && r.nss != 1)
    ok = false;
  if (r.mode == PHY_HE_SU && !he_gi_ltf_valid(r.gi, r.ltf))
    ok = false;
  return ok;
}

std::string rate_name(uint32_t mode, uint32_t idx, uint32_t nss) {
  char b[32];
  switch (mode) {
  case PHY_CCK: {
    static const char *n[] = {"1M", "2M", "5.5M", "11M"};
    return n[idx & 3];
  }
  case PHY_OFDM: {
    static const char *n[] = {"48M", "24M", "12M", "6M",
                              "54M", "36M", "18M", "9M"};
    return idx >= 8 && idx < 16 ? n[idx - 8] : "OFDM?";
  }
  case PHY_HT:
  case PHY_HT_GF:
    snprintf(b, sizeof b, "HT%u", idx);
    return b;
  case PHY_VHT:
    snprintf(b, sizeof b, "VHT%ux%u", idx & 15, nss);
    return b;
  case PHY_HE_SU:
  case PHY_HE_EXT_SU:
  case PHY_HE_TB:
  case PHY_HE_MU:
    snprintf(b, sizeof b, "%s%ux%u",
             mode == PHY_HE_SU ? "HE" : mode == PHY_HE_EXT_SU ? "HEER"
             : mode == PHY_HE_TB ? "HETB" : "HEMU", idx & 15, nss);
    return b;
  }
  snprintf(b, sizeof b, "mode%u/%u", mode, idx);
  return b;
}

/* ---- commands ---------------------------------------------------------- */

bool Chip::command(Kind kind, uint8_t cid, const void *data, size_t len,
                   bool wait, std::vector<uint8_t> *reply, bool query,
                   int wait_ms) {
  const size_t head = kind == UNI ? 48 : 64;
  std::vector<uint8_t> m(head + len, 0);
  if (len)
    memcpy(&m[head], data, len);
  _seq = _seq % 15 + 1; /* 1..15; 0 marks an event nobody asked for */

  const uint32_t txd0 = PREP(TXD0_TX_BYTES, static_cast<uint32_t>(m.size())) |
                        PREP(TXD0_PKT_FMT, TX_TYPE_CMD) |
                        PREP(TXD0_Q_IDX, MCU_PORT_RX_Q0);
  const uint32_t txd1 = TXD1_LONG_FORMAT | PREP(TXD1_HDR_FORMAT, HDR_FORMAT_CMD);
  memcpy(&m[0], &txd0, 4);
  memcpy(&m[4], &txd1, 4);
  const uint16_t body = static_cast<uint16_t>(m.size() - 32);
  memcpy(&m[32], &body, 2);
  if (kind == UNI) {
    m[34] = cid;
    m[37] = 0xa0;
    m[39] = _seq;
    m[43] = 0x07; /* ack | unified | set */
  } else {
    const uint16_t pq = 0x8000 | (MCU_PORT_RX_Q0 << 10 & 0x7c00);
    memcpy(&m[34], &pq, 2);
    m[36] = kind == EXT ? 0xed : cid;
    m[37] = 0xa0;
    m[38] = kind == CMD ? 3 : query ? 0 : 1; /* n/a, query, set */
    m[39] = _seq;
    m[41] = kind == EXT ? cid : 0;
    m[43] = kind == EXT ? 1 : 0;
  }

  _want_seq = wait ? _seq : -1;
  _want_cid = kind == UNI ? cid : -1;
  _reply.clear();
  if (!_bus.send_command(m.data(), m.size())) {
    log('E', "command 0x%02x: the queue does not move", cid);
    return false;
  }
  if (!wait)
    return true;
  const int64_t end = now_us() + wait_ms * int64_t{1000};
  while (_reply.empty()) {
    const bool late = now_us() >= end; /* one more look: this thread may have slept */
    if (!pump()) {
      if (late)
        break;
      sleep_us(50);
    } else if (late && _reply.empty()) {
      break;
    }
  }
  _want_seq = -1;
  if (_reply.empty()) {
    log('E', "command kind %d 0x%02x: no reply in %d ms", kind, cid, wait_ms);
    _bus.dump();
    return false;
  }
  if (reply)
    *reply = _reply;
  return true;
}

bool Chip::uni(uint8_t cid, const void *data, size_t len, const char *what,
               int wait_ms) {
  std::vector<uint8_t> r;
  if (!command(UNI, cid, data, len, true, &r, false, wait_ms))
    return false;
  const uint32_t status = le32(&r[kReplyHead + 4]); /* packet() saw to the size */
  if (status)
    log('E', "%s: firmware status 0x%x", what, status);
  return !status;
}
bool Chip::ext(uint8_t cid, const void *data, size_t len, const char *what) {
  if (command(EXT, cid, data, len, true))
    return true;
  log('E', "%s failed", what);
  return false;
}

/* ---- receive ----------------------------------------------------------- */

/* Events that answer no command whatever their sequence number, as in
 * mt7921_mcu_rx_event: LP info, scan done, TX done, beacon loss, scheduled scan
 * done, debug text, RSSI, core dump. */
static bool unsolicited(uint8_t eid) {
  for (uint8_t e : {0x07, 0x0d, 0x0f, 0x13, 0x23, 0x27, 0x96, 0xf0})
    if (eid == e)
      return true;
  return false;
}

int Chip::pump() {
  return _bus.poll([this](const uint8_t *p, size_t n) { packet(p, n); });
}

void Chip::packet(const uint8_t *p, size_t len) {
  if (len < 24)
    return;
  const uint32_t rxd0 = le32(p);
  uint32_t type = GET(RXD0_PKT_TYPE, rxd0);
  if (type == PKT_RX_EVENT && GET(RXD0_PKT_FLAG, rxd0) == 1)
    type = PKT_NORMAL_MCU;
  packet_types[type]++;
  switch (type) {
  case PKT_NORMAL:
  case PKT_NORMAL_MCU:
    frame(p, len);
    break;
  case PKT_RX_EVENT:
    if (len >= 33 && _want_seq >= 0 && _reply.empty() && p[29] == _want_seq &&
        !(p[30] & BIT(2)) && !unsolicited(p[28]) &&
        /* A unified command's answer names it; what doesn't is another event
         * with the same number, and the answer is still to come. mt76 checks the
         * same for all but the sniffer commands; both chips name those too. */
        (_want_cid < 0 || (len >= kReplyHead + 8 && p[kReplyHead] == _want_cid)))
      _reply.assign(p, p + len);
    break;
  case PKT_TXS:
    for (size_t o = 8; on_tx_status && o + 32 <= len; o += 32) {
      const uint32_t t0 = le32(p + o), rate = t0 & 0x3fff;
      TxStatus s{};
      s.pid = le32(p + o + 12) >> 24;
      s.mode = GET(RATE_MODE, rate);
      s.idx = GET(RATE_IDX, rate);
      s.nss = GET(RATE_NSS, rate) + 1;
      s.bw = GET(GENMASK(30, 29), t0);
      s.errors = GET(GENMASK(22, 16), t0);
      s.power = static_cast<int8_t>(le32(p + o + 4) & 0xff);
      on_tx_status(s);
    }
    break;
  }
}

void Chip::frame(const uint8_t *p, size_t len) {
  const uint32_t rxd1 = le32(p + 4), rxd2 = le32(p + 8), rxd3 = le32(p + 12);
  if ((rxd1 & RXD1_BAND_IDX) || (rxd2 & (RXD2_HDR_TRANS | RXD2_MAX_LEN_ERROR))) {
    rx_rejected++;
    return;
  }
  RxFrame f{};
  f.fcs_err = rxd1 & RXD1_FCS_ERR;
  f.ch = GET(RXD3_CH_FREQ, rxd3);
  size_t o = 24;
  if (rxd1 & RXD1_GROUP_4)
    o += 16;
  if (rxd1 & RXD1_GROUP_1)
    o += 16;
  if (rxd1 & RXD1_GROUP_2) {
    if (o + 4 <= len)
      f.tsf = le32(p + o);
    o += 8;
  }
  if ((rxd1 & RXD1_GROUP_3) && o + 8 <= len) {
    const uint32_t v0 = le32(p + o);
    uint32_t rcpi = le32(p + o + 4);
    f.has_rate = true;
    f.mode = GET(PRXV_TX_MODE, v0);
    f.idx = GET(PRXV_TX_RATE, v0);
    f.nss = GET(PRXV_NSTS, v0) + 1;
    f.bw = GET(PRXV_FRAME_MODE, v0);
    f.gi = GET(PRXV_HT_SGI, v0);
    f.ldpc = v0 & PRXV_HT_AD_CODE;
    f.stbc = GET(PRXV_HT_STBC, v0);
    if (f.stbc && f.nss > 1)
      f.nss /= 2;
    if (f.mode == PHY_HE_EXT_SU && f.bw == 1 && (f.idx & 0x20))
      f.bw = 0; /* extended range in half the channel, not 40 MHz */
    if (f.mode >= PHY_HE_SU)
      f.idx &= 15;
    o += 8;
    if (rxd1 & RXD1_GROUP_5) {
      o += 24;
      if (o + 4 <= len)
        rcpi = le32(p + o);
      o += 48;
    }
    f.rssi[0] = (static_cast<int>(rcpi & 0xff) - 220) / 2;
    f.rssi[1] = (static_cast<int>(rcpi >> 8 & 0xff) - 220) / 2;
  }
  o += 2 * GET(RXD2_HDR_OFFSET, rxd2);
  const size_t total = std::min<size_t>(GET(RXD0_LENGTH, le32(p)), len);
  if (o >= total) {
    rx_rejected++;
    return;
  }
  f.data = p + o;
  f.len = total - o;
  if (on_frame)
    on_frame(f);
}

/* ---- firmware ---------------------------------------------------------- */

bool Chip::identify() {
  _id = _bus.rr(MT_HW_CHIPID) & 0xffff;
  _rev = _bus.rr(MT_HW_REV) & 0xff;
  if (_id == 0x7961 && (_bus.rr(MT_HW_BOUND) & BIT(7)))
    _id = 0x7920;
  return _id == 0x7961 || _id == 0x7922;
}

bool Chip::download(uint32_t addr, uint32_t len, uint32_t mode,
                    const uint8_t *p) {
  const uint32_t req[3] = {addr, len, mode};
  if (!command(CMD, addr == 0x200000 || addr == 0x900000 ? CMD_PATCH_START
                                                         : CMD_TARGET_ADDRESS_LEN,
               req, sizeof req, true))
    return false;
  for (uint32_t o = 0; o < len; o += 4096)
    if (!_bus.send_firmware(p + o, std::min(4096u, len - o))) {
      log('E', "firmware chunk at 0x%x of 0x%x not taken", o, len);
      return false;
    }
  return true;
}

bool Chip::load_patch(const std::string &path) {
  std::vector<uint8_t> fw, r;
  if (!read_file(path, fw))
    return false;
  uint32_t op = 1;
  if (!command(CMD, CMD_PATCH_SEM, &op, 4, true, &r))
    return false;
  if (r[32] == 1) {
    log('I', "ROM patch is already loaded");
    return true;
  }
  if (r[32] != 2) {
    log('E', "patch semaphore: %u", r[32]);
    return false;
  }
  bool ok = fw.size() >= 96;
  const uint32_t n = ok ? be32(&fw[44]) : 0;
  if (ok)
    log('I', "ROM patch %s, %u section(s)", printable(&fw[0], 15).c_str(), n);
  for (uint32_t i = 0; ok && i < n; i++) {
    const size_t s = 96 + size_t{i} * 64;
    if (s + 64 > fw.size() || (be32(&fw[s]) & 0xffff) != 2) {
      ok = false;
      break;
    }
    const uint32_t offs = be32(&fw[s + 4]), addr = be32(&fw[s + 12]),
                   len = be32(&fw[s + 16]), sec = be32(&fw[s + 20]);
    uint32_t mode = DL_NEED_RSP;
    if (sec != 0xffffffff) {
      if (sec >> 24 == 1)
        mode |= DL_ENCRYPT | DL_RESET_SEC_IV | PREP(DL_KEY_IDX, sec & 3);
      else if (sec >> 24 == 2)
        mode |= DL_ENCRYPT | DL_RESET_SEC_IV | DL_ENCRY_MODE_SEL;
    }
    ok = uint64_t{offs} + len <= fw.size() &&
         download(addr, len, mode, fw.data() + offs);
  }
  if (ok) {
    const uint32_t crc = 0;
    ok = command(CMD, CMD_PATCH_FINISH, &crc, 4, true, &r);
  }
  op = 0;
  if (!command(CMD, CMD_PATCH_SEM, &op, 4, true, &r) || r[32] != 3) {
    log('E', "patch semaphore not released");
    return false;
  }
  if (!ok)
    log('E', "ROM patch failed");
  return ok;
}

bool Chip::load_ram(const std::string &path) {
  std::vector<uint8_t> fw;
  if (!read_file(path, fw) || fw.size() < 36)
    return false;
  const size_t trailer = fw.size() - 36;
  const uint32_t n = fw[trailer + 2];
  if (size_t{n} * 40 > trailer)
    return false;
  log('I', "RAM firmware %.10s built %.15s",
      printable(&fw[trailer + 7], 10).c_str(),
      printable(&fw[trailer + 17], 15).c_str());
  uint32_t override_addr = 0;
  size_t off = 0;
  for (uint32_t i = 0; i < n; i++) {
    const uint8_t *r = &fw[trailer - (n - i) * 40];
    const uint32_t addr = le32(r + 16), len = le32(r + 20);
    const uint8_t feat = r[24];
    if (len > trailer - off)
      return false;
    if (!(feat & BIT(6))) { /* else: data for the host, not for the chip */
      if (feat & BIT(5))
        override_addr = addr;
      uint32_t mode = DL_NEED_RSP | PREP(DL_KEY_IDX, feat >> 1 & 3);
      if (feat & BIT(0))
        mode |= DL_ENCRYPT | DL_RESET_SEC_IV;
      if (feat & BIT(4))
        mode |= DL_ENCRY_MODE_SEL;
      if (!download(addr, len, mode, fw.data() + off))
        return false;
    }
    off += len;
  }
  const uint32_t req[2] = {override_addr ? 1u : 0u, override_addr};
  if (!command(CMD, CMD_FW_START, req, sizeof req, true))
    return false;
  if (!_bus.wait(MT_CONN_ON_MISC, MT_TOP_MISC2_FW_N9_RDY, MT_TOP_MISC2_FW_N9_RDY,
                 1500)) {
    log('E', "firmware did not report ready (0x%08x)", _bus.rr(MT_CONN_ON_MISC));
    return false;
  }
  return true;
}

bool Chip::load_firmware(const std::string &dir) {
  _bus.wr(MT_SWDEF_MODE, 0);
  if (!_bus.before_firmware())
    return false;
  const bool k22 = _id == 0x7922;
  if (!load_patch(dir + (k22 ? "/WIFI_MT7922_patch_mcu_1_1_hdr.bin"
                             : "/WIFI_MT7961_patch_mcu_1_2_hdr.bin")) ||
      !load_ram(dir + (k22 ? "/WIFI_RAM_CODE_MT7922_1.bin"
                           : "/WIFI_RAM_CODE_MT7961_1.bin")))
    return false;
  _bus.after_firmware();
  /* mt76's thermal protection, with its low and high thresholds (105, 115 C): the
   * firmware then reduces the TX streams by itself. The only temperature limit here. */
  return capabilities() && chip_config("DowngradeTxStreamTemp 105 115");
}

bool Chip::rom_ready() {
  _bus.wr(MT_SWDEF_MODE, 0);
  if (!_bus.before_firmware())
    return false;
  const uint8_t restart[4] = {1, 0, 0, 0}; /* mt76_connac_mcu_restart */
  if (!command(CMD, CMD_NIC_POWER_CTRL, restart, sizeof restart, false))
    return false;
  if (!_bus.wait(MT_CONN_ON_MISC, MT_TOP_MISC_FW_STATE, MT_TOP_MISC2_FW_PWR_ON,
                 1000)) {
    log('E', "the boot ROM is not ready (0x%08x)", _bus.rr(MT_CONN_ON_MISC));
    return false;
  }
  /* The vendor's ROM patch would still hook ROM functions the program calls. */
  std::vector<uint8_t> r;
  uint32_t op = 1;
  for (int i = 0; i < 10; i++) { /* 0: taken, by nobody we know of; ask again */
    if (i) sleep_us(10000);
    if (!command(CMD, CMD_PATCH_SEM, &op, 4, true, &r))
      return false;
    if (r[32])
      break;
  }
  if (r[32] != 2) {
    log('E', r[32] == 1 ? "a ROM patch is loaded" : "the patch semaphore is not given (%u)",
        r[32]);
    return false;
  }
  op = 0;
  if (!command(CMD, CMD_PATCH_SEM, &op, 4, true, &r) || r[32] != 3) {
    log('E', "patch semaphore not released");
    return false;
  }
  return true;
}

bool Chip::load_program(uint32_t entry, const uint8_t *image, size_t size) {
  /* (At two addresses download() sends the vendor's ROM patch.) */
  if (!image || !size || size % 4 || size > 1u << 20 || entry == 0x200000 ||
      entry == 0x900000) {
    log('E', "program: %zu bytes at 0x%x are not an image", size, entry);
    return false;
  }
  _bus.wr(MT_PDA_STATUS, BIT(31));
  if (!download(entry, static_cast<uint32_t>(size), DL_NEED_RSP, image))
    return false;
  if (_bus.wait(MT_PDA_STATUS, ~0u, MT_PDA_STATUS_DONE, 100) &&
      !_bus.rr(MT_PDA_ERROR))
    return true;
  log('E', "program download: status %08x error %08x", _bus.rr(MT_PDA_STATUS),
      _bus.rr(MT_PDA_ERROR));
  return false;
}

bool Chip::start_program(uint32_t entry) {
  const uint32_t req[2] = {1, entry};
  return command(CMD, CMD_FW_START, req, sizeof req, false);
}

bool Chip::chip_config(const char *text) {
  uint8_t q[328] = {};
  snprintf(reinterpret_cast<char *>(q + 8), sizeof q - 8, "%s", text);
  return command(CE, CE_CHIP_CONFIG, q, sizeof q, false);
}

bool Chip::capabilities() {
  std::vector<uint8_t> r;
  if (!command(CE, CE_GET_NIC_CAPAB, nullptr, 0, true, &r) ||
      r.size() < kReplyHead + 4)
    return false;
  const uint32_t n = r[kReplyHead] | r[kReplyHead + 1] << 8;
  size_t o = kReplyHead + 4;
  for (uint32_t i = 0; i < n && o + 8 <= r.size(); i++) {
    const uint32_t type = le32(&r[o]), len = le32(&r[o + 4]);
    o += 8;
    if (len > r.size() - o)
      break;
    if (type == 7 && len >= 6)
      memcpy(_mac, &r[o], 6);
    if (type == 0x18 && len)
      _has_6g = r[o];
    o += len;
  }
  return true;
}

/* ---- MAC, channel, monitor --------------------------------------------- */

bool Chip::init_mac() {
  struct { uint8_t mode, format; uint16_t len; } ee = {0, 1, 0};
  if (!ext(EXT_EFUSE_BUFFER_MODE, &ee, sizeof ee, "calibration from efuse"))
    return false;

  _bus.rmw(MT_MDP_DCR1, MT_MDP_DCR1_MAX_RX_LEN, PREP(MT_MDP_DCR1_MAX_RX_LEN, 1536));
  /* The kernel turns these on; a monitor wants the frame as it was sent. */
  _bus.clear(MT_MDP_DCR0, MT_MDP_DCR0_DAMSDU_EN | MT_MDP_DCR0_RX_HDR_TRANS_EN);
  for (uint32_t i = 0; i < 20; i++) {
    _bus.rmw(MT_WTBL_UPDATE, MT_WTBL_UPDATE_WLAN_IDX,
             i | MT_WTBL_UPDATE_ADM_COUNT_CLEAR);
    if (!_bus.wait(MT_WTBL_UPDATE, MT_WTBL_UPDATE_BUSY, 0, 5)) {
      log('E', "station table entry %u stays busy", i);
      return false;
    }
  }
  _bus.rmw(MT_TMAC_CTCR0, 0x3f, 0x3f);
  _bus.set(MT_TMAC_CTCR0, BIT(17) | BIT(18));
  _bus.set(MT_MIB_SCR1, BIT(8) | BIT(9));
  _bus.rmw(MT_DMA_DCR0, MT_DMA_DCR0_MAX_RX_LEN, PREP(MT_DMA_DCR0_MAX_RX_LEN, 1536));
  _bus.clear(MT_DMA_DCR0, MT_DMA_DCR0_RXD_G5_EN);
  _bus.rmw(MT_WTBLOFF_TOP_RSCR, GENMASK(31, 30) | GENMASK(25, 24),
           PREP(GENMASK(25, 24), 3));

  struct { uint8_t prot, band, rsv[2]; uint32_t len, pkt; } rts = {1, 0, {}, 0x92b, 2};
  if (!ext(EXT_PROTECT_CTRL, &rts, sizeof rts, "RTS threshold"))
    return false;
  uint8_t on[4] = {1, 0, 0, 0};
  if (!ext(EXT_MAC_INIT_CTRL, on, sizeof on, "MAC enable"))
    return false;

  /* Channel list: everything the chip might be tuned to, no flags. */
  std::vector<uint8_t> dom = {'0', '0', 0, 0, 0, 3, 3, 0, 0, 0, 0, 0};
  auto add = [&dom](int count_at, uint32_t ch) {
    const uint8_t e[8] = {static_cast<uint8_t>(ch)};
    dom.insert(dom.end(), e, e + 8);
    dom[count_at]++;
  };
  for (uint32_t c = 1; c <= 14; c++) add(8, c);
  for (uint32_t c = 36; c <= 64; c += 4) add(9, c);
  for (uint32_t c = 100; c <= 144; c += 4) add(9, c);
  for (uint32_t c = 149; c <= 177; c += 4) add(9, c);
  if (_has_6g)
    for (uint32_t c = 1; c <= 233; c += 4) add(10, c);
  return command(CE, CE_SET_CHAN_DOMAIN, dom.data(), dom.size(), false);
}

bool Chip::channel_command(uint8_t cid) {
  uint8_t q[76] = {};
  q[0] = static_cast<uint8_t>(_ch);
  q[1] = static_cast<uint8_t>(_center);
  q[2] = static_cast<uint8_t>(_bw);
  q[3] = 2;                                /* TX streams */
  q[4] = cid == EXT_SET_RX_PATH ? 3 : 2;   /* mask there, count here */
  q[10] = _band6 ? 2 : _ch > 14 ? 1 : 0;
  return ext(cid, q, sizeof q,
             cid == EXT_SET_RX_PATH ? "RX path" : "channel switch");
}

bool Chip::sniffer_channel() {
  uint8_t q[20] = {};
  q[4] = 1; /* tag: channel */
  q[6] = 16;
  q[10] = _band6 ? 3 : _ch > 14 ? 2 : 1;
  q[11] = static_cast<uint8_t>(_bw ? _bw - 1 : 0); /* 20/40, 80, 160 */
  q[12] = static_cast<uint8_t>(_ch);
  q[13] = _ch < _center ? 1 : _ch > _center ? 3 : 0;
  q[14] = static_cast<uint8_t>(_center);
  q[16] = keep_bad_fcs ? 0 : 1; /* drop frames with a bad FCS */
  return uni(UNI_SNIFFER, q, sizeof q, "sniffer channel");
}

/* The centre channel, or 0 for a channel or width that does not exist: the
 * firmware reports no error for one. */
uint32_t Chip::center_channel(uint32_t ch, uint32_t bw, bool band6, int ht40) {
  if (!band6 && ch <= 14) {
    if (ch < 1 || bw > 1 || (bw && ch > 13))
      return 0;
    if (!bw)
      return ch;
    const uint32_t c = (ht40 ? ht40 > 0 : ch <= 7) ? ch + 2 : ch - 2;
    return c >= 3 && c <= 11 ? c : 0;
  }
  static constexpr struct { bool g6; uint32_t first, last; } part[] = {
      {false, 36, 64}, {false, 100, 144}, {false, 149, 177}, {true, 1, 233}};
  for (const auto &p : part) {
    if (p.g6 != band6 || ch < p.first || ch > p.last || (ch - p.first) % 4)
      continue;
    const uint32_t span = 4u << bw; /* channel numbers per block */
    const uint32_t lo = p.first + (ch - p.first) / span * span;
    return lo + span - 4 <= p.last ? lo + span / 2 - 2 : 0;
  }
  return 0;
}

bool Chip::set_channel(uint32_t ch, uint32_t mhz, bool band6, int ht40) {
  const uint32_t bw = mhz == 40 ? 1 : mhz == 80 ? 2 : mhz == 160 ? 3 : 0;
  const uint32_t center = center_channel(ch, bw, band6, ht40);
  if (!center) {
    log('E', "there is no channel %u with %u MHz", ch, mhz);
    return false;
  }
  _tuned = false;
  _ch = ch;
  _bw = bw;
  _center = center;
  _band6 = band6;
  if (!channel_command(EXT_CHANNEL_SWITCH))
    return false;
  const bool g2 = !band6 && ch <= 14;
  _bus.set(MT_ARB_SCR, MT_ARB_SCR_TX_RX_DISABLE);
  sleep_us(1);
  _bus.wr(MT_TMAC_CDTR, 48u << 16 | 231);
  _bus.wr(MT_TMAC_ODTR, 28u << 16 | 60);
  _bus.wr(MT_TMAC_ICR0, 9u << 24 | (g2 ? 10u : 16u) << 16 | 2u << 10 | 360);
  _bus.clear(MT_ARB_SCR, MT_ARB_SCR_TX_RX_DISABLE);
  return true;
}

namespace {
struct __attribute__((packed)) StaBasic {
  uint16_t tag, len;
  uint32_t conn_type;
  uint8_t conn_state, qos;
  uint16_t aid;
  uint8_t peer[6];
  uint16_t extra;
};
struct __attribute__((packed)) StaHe {
  uint16_t tag, len;
  uint8_t mac_cap[6], phy_cap[11], pkt_ext;
  uint16_t mcs[3]; /* 80, 160, 80+80 MHz */
};
StaBasic sta_basic(uint32_t conn_type, const uint8_t peer[6]) {
  StaBasic b{};
  b.len = sizeof b;
  b.conn_type = conn_type;
  b.conn_state = 2;
  memcpy(b.peer, peer, 6);
  b.extra = 3; /* version, new */
  return b;
}
/* What matters is pkt_ext, the packet extension at the end of an HE frame: 2 =
 * 16 us, mt76's value for every peer. Without this record an MT7921 sends none, and
 * an MT7922 then loses most HE rates at many frame lengths (docs/mt7921.md). */
StaHe sta_he() {
  StaHe h{};
  h.tag = STA_REC_HE_V2;
  h.len = sizeof h;
  h.phy_cap[0] = 0x04; /* 40 and 80 MHz */
  h.phy_cap[1] = 0x20; /* LDPC */
  h.phy_cap[9] = 0x80; /* nominal padding 16 us */
  h.pkt_ext = 2;
  h.mcs[0] = 0xfffa; /* MCS 0-11 on two streams */
  h.mcs[1] = h.mcs[2] = 0xffff;
  return h;
}
} /* namespace */

/* Station-table entry 0, for every frame that waits for no ACK: a broadcast peer
 * that takes HE. */
bool Chip::injection_peer() {
  struct __attribute__((packed)) {
    uint8_t bss, wlan_lo;
    uint16_t tlvs;
    uint8_t append, muar, wlan_hi, rsv;
    StaBasic basic;
    StaHe he;
  } q{};
  static_assert(sizeof q == 8 + 20 + 28, "sta_rec_basic, sta_rec_he_v2");
  static constexpr uint8_t all[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
  q.tlvs = 2;
  q.append = 1;
  q.muar = 0x0e; /* no address of its own */
  q.basic = sta_basic(BIT(5) | BIT(16), all); /* broadcast, infrastructure */
  q.he = sta_he();
  return uni(UNI_STA_REC, &q, sizeof q, "station record");
}

/* The chip gives back every frame, sent or not, and those of one queue in order
 * (docs/mt7921.md; measured on the MT7921, one peer at a time). On a channel that stays
 * busy they may wait for long, so age alone says little: after peer_silent_us a frame
 * that is still queued may go out with its RTS to the address of the peer that has
 * the place then. */
bool Chip::overdue(const Flight &f) const {
  const int64_t age = now_us() - f.at;
  return f.out && f.peer &&
         ((age > peer_lost_us && _back[f.queue & 31] > f.nth) || age > peer_silent_us);
}

/* Such frames no longer hold their peer's place. Their slots stay taken. */
size_t Chip::drop_overdue() {
  size_t n = 0;
  for (Flight &f : _flights)
    if (overdue(f)) {
      f.peer->flying--;
      f.peer = nullptr;
      n++;
    }
  if (n)
    log('W', "%zu frame(s) not given back by the chip no longer hold a peer's place", n);
  return n;
}

/* A unicast peer that is to acknowledge: a station record and, inside it, the
 * chip's own table entry, as mt76_connac_mcu_sta_cmd sends for every station. The
 * MT7922 opens each such frame with RTS and takes its address from that entry;
 * without one the RTS goes to 00:00:00:00:00:00, up to 29 times per frame. */
int Chip::peer_entry(const uint8_t mac[6]) {
  if (_next.place && now_us() > _next.until)
    _next.place = nullptr;
  const bool next = _next.place && !memcmp(_next.mac, mac, 6);
  Peer *p = nullptr, *oldest = _peers;
  for (Peer &x : _peers) {
    const bool kept = &x == _next.place && !next;
    if (x.used && !memcmp(x.mac, mac, 6)) {
      if (kept)
        return 0;
      x.used = ++_peer_clock;
      return static_cast<int>(&x - _peers) + 1;
    }
    if (x.used < oldest->used)
      oldest = &x;
    /* Frames in flight name an entry by number: it can't change under them. */
    if (!kept && !x.flying && (!p || x.used < p->used))
      p = &x;
  }
  if (!p) {
    if (next) {
      /* Only now: since it first asked, the chip was asked what it has sent. */
      if (drop_overdue())
        return peer_entry(mac);
    } else if (!_next.place) {
      _next.place = oldest;
      memcpy(_next.mac, mac, 6);
    } else {
      return 0;
    }
    _next.until = now_us() + 100000;
    return 0;
  }
  if (now_us() < _peer_hold)
    return -1;
  const uint8_t wlan = static_cast<uint8_t>(p - _peers + 1); /* 0: broadcast */
  struct __attribute__((packed)) {
    uint8_t bss, wlan_lo;
    uint16_t tlvs;
    uint8_t append, muar, wlan_hi, rsv;
    StaBasic basic;
    StaHe he;
    struct __attribute__((packed)) {
      uint16_t tag, len;
      uint8_t wlan_lo, operation;
      uint16_t tlvs;
      uint8_t wlan_hi, rsv[3];
      struct __attribute__((packed)) {
        uint16_t tag, len;
        uint8_t peer[6], muar, skip_tx, cf_ack, qos, mesh, adm;
        uint16_t partial_aid;
        uint8_t baf, aad_om;
      } generic;
      struct __attribute__((packed)) {
        uint16_t tag, len;
        uint8_t rcid, rca1, rca2, rv, rsv[4];
      } rx;
      struct __attribute__((packed)) {
        uint16_t tag, len;
        uint8_t to_ds, from_ds, no_rx_trans, rsv;
      } trans;
    } wtbl;
  } q{};
  static_assert(sizeof q == 8 + 20 + 28 + 12 + 20 + 12 + 8, "sta_rec_wtbl");
  q.wlan_lo = q.wtbl.wlan_lo = wlan;
  q.tlvs = 3;
  q.append = 1;
  q.basic = sta_basic(BIT(0) | BIT(16), mac); /* station, infrastructure */
  q.basic.qos = 1;
  q.basic.aid = wlan;
  q.he = sta_he();
  q.wtbl.tag = STA_REC_WTBL;
  q.wtbl.len = sizeof q.wtbl;
  q.wtbl.operation = 1; /* reset and set */
  q.wtbl.tlvs = 3;
  q.wtbl.generic.tag = WTBL_GENERIC;
  q.wtbl.generic.len = sizeof q.wtbl.generic;
  memcpy(q.wtbl.generic.peer, mac, 6);
  q.wtbl.generic.qos = 1;
  q.wtbl.generic.partial_aid = wlan;
  q.wtbl.rx.tag = WTBL_RX;
  q.wtbl.rx.len = sizeof q.wtbl.rx;
  q.wtbl.rx.rca2 = q.wtbl.rx.rv = 1;
  q.wtbl.trans.tag = WTBL_HDR_TRANS;
  q.wtbl.trans.len = sizeof q.wtbl.trans;
  q.wtbl.trans.from_ds = q.wtbl.trans.no_rx_trans = 1;
  p->used = 0;
  if (!uni(UNI_STA_REC, &q, sizeof q, "peer record", kQuickReplyMs)) {
    if (_reply.empty()) /* silent, once or for good: not this wait for every frame */
      _peer_hold = now_us() + (++_peer_silent > 1 ? 5000000 : 500000);
    return -1;
  }
  _peer_silent = 0;
  if (next)
    _next.place = nullptr;
  memcpy(p->mac, mac, 6);
  p->used = ++_peer_clock;
  return wlan;
}

bool Chip::device_info(const uint8_t mac[6], int wait_ms) {
  struct __attribute__((packed)) {
    uint8_t omac, band; uint16_t pad;
    uint16_t tag, len; uint8_t active, link, addr[6];
  } dev = {0, 0, 0, 0, 12, 1, 0, {}};
  memcpy(dev.addr, mac, 6);
  return uni(UNI_DEV_INFO, &dev, sizeof dev, "device info", wait_ms);
}

bool Chip::set_address(const uint8_t mac[6], int wait_ms) {
  if (device_info(mac, wait_ms)) {
    memcpy(_own, mac, 6);
    return _own_known = true;
  }
  /* No answer: the chip may have taken it all the same. */
  if (_reply.empty()) {
    _own_known = device_info(_own, wait_ms);
    if (!_own_known)
      log('E', "the address the chip acknowledges is not known");
  }
  return false;
}

void Chip::tx_done(const TxDone &d) {
  if (d.tag >= kFlights || !_flights[d.tag].out)
    return;
  Flight &f = _flights[d.tag];
  f.out = false;
  _open[_opens++] = static_cast<uint16_t>(d.tag);
  if (f.peer)
    f.peer->flying--;
  _back[f.queue & 31] = f.nth;
  if (on_tx_done)
    on_tx_done({f.tag, d.status, d.attempts});
}

bool Chip::set_be_access(uint32_t aifsn, uint32_t cw_min, uint32_t cw_max) {
  struct __attribute__((packed)) Edca {
    uint16_t cw_min, cw_max, txop, aifs; /* the windows in slots */
    uint8_t guard, acm;
  };
  struct __attribute__((packed)) {
    Edca ac[4]; /* BE, BK, VI, VO */
    uint8_t bss, qos, wmm, pad;
  } q = {{{15, 1023, 0, 3, 0, 0}, {15, 1023, 0, 7, 0, 0},
          {7, 15, 94, 2, 0, 0}, {3, 7, 47, 2, 0, 0}}, 0, 1, 0, 0};
  static_assert(sizeof q == 44, "mt7921_mcu_tx");
  q.ac[0].aifs = static_cast<uint16_t>(aifsn);
  q.ac[0].cw_min = static_cast<uint16_t>(cw_min);
  q.ac[0].cw_max = static_cast<uint16_t>(cw_max);
  return command(CE, CE_SET_EDCA, &q, sizeof q, false);
}

bool Chip::monitor(uint32_t ch, uint32_t mhz, bool band6, int ht40) {
  _tuned = false;
  _ch = _center = ch;
  _bw = 0; /* 20 MHz until retune(), as the centre says */
  _band6 = band6;
  if (!channel_command(EXT_SET_RX_PATH))
    return false;

  /* An interface: the firmware only transmits for one that is active. */
  memcpy(_own, _mac, 6);
  if (!set_address(_mac, kReplyMs))
    return false;
  struct __attribute__((packed)) {
    uint8_t bss, pad[3];
    uint16_t tag, len;
    uint8_t active, omac, hw_bss, band;
    uint32_t conn_type;
    uint8_t conn_state, wmm, bssid[6];
    uint16_t bmc_wlan, bcn_interval;
    uint8_t dtim, phymode;
    uint16_t sta_idx, nonht;
    uint8_t phymode_ext, link;
  } bss{};
  static_assert(sizeof bss == 4 + 32, "mt76_connac_bss_basic_tlv");
  bss.len = 32;
  bss.active = 1;
  bss.conn_type = BIT(1) | BIT(16); /* AP, infrastructure */
  bss.conn_state = 1;
  if (!uni(UNI_BSS_INFO, &bss, sizeof bss, "BSS info"))
    return false;
  if (!injection_peer())
    return false;

  uint8_t sniff[12] = {0, 0, 0, 0, 0, 0, 8, 0, 1};
  if (!uni(UNI_SNIFFER, sniff, sizeof sniff, "sniffer on"))
    return false;
  chip_config("KeepFullPwr 1"); /* no sleeping between frames */
  uint8_t filt[68] = {};
  filt[4] = 1;
  const uint32_t fif = BIT(31) | BIT(6) | BIT(5) | /* on, other BSS, control */
                       (keep_bad_fcs ? BIT(2) : 0);
  memcpy(filt + 8, &fif, 4);
  command(CE, CE_SET_RX_FILTER, filt, sizeof filt, false);

  return retune(ch, mhz, band6, ht40);
}

int Chip::temperature() {
  const uint8_t q[8] = {};
  std::vector<uint8_t> r;
  if (!command(EXT, EXT_THERMAL_CTRL, q, sizeof q, true, &r) ||
      r.size() < kReplyHead + 8)
    return INT_MIN;
  return static_cast<int32_t>(le32(&r[kReplyHead + 4]));
}

/* ---- transmit ---------------------------------------------------------- */

uint32_t Chip::header_len(const uint8_t *f, size_t len) {
  if (len < 24)
    return 0;
  const uint32_t fc = f[0] | f[1] << 8, type = fc >> 2 & 3, sub = fc >> 4 & 15;
  if (type == 1)
    return 0; /* control frames have shorter headers; not ported */
  const uint32_t hdr = 24u + (type == 2 && (fc & 0x300) == 0x300 ? 6u : 0u) +
                       (type == 2 && (sub & 8) ? 2u : 0u) +
                       /* +HTC: the Order bit on management and QoS data */
                       ((fc & 0x8000) && (type == 0 || (sub & 8)) ? 4u : 0u);
  return len < hdr ? 0 : hdr;
}

bool Chip::send(const uint8_t *f, size_t len, const TxOptions &o) {
  const uint32_t hdr = header_len(f, len);
  if (!hdr)
    return false;
  const uint32_t fc = f[0] | f[1] << 8, type = fc >> 2 & 3, sub = fc >> 4 & 15;
  const uint32_t sc = f[22] | f[23] << 8, seq = sc >> 4;
  const bool more = fc & 0x0400, later = sc & 15; /* fragments */
  uint32_t rate = PREP(RATE_IDX, o.rate.idx) | PREP(RATE_MODE, o.rate.mode) |
                  PREP(RATE_NSS, o.rate.stbc ? 1 : o.rate.nss - 1);
  if (o.rate.stbc)
    rate |= RATE_STBC;

  const bool ack = o.ack && !(f[4] & 1);
  int entry = 0;
  if (ack && (entry = peer_entry(f + 4)) <= 0)
    return false;

  uint32_t t[8] = {};
  t[0] = PREP(TXD0_Q_IDX, o.queue);
  t[1] = TXD1_LONG_FORMAT | PREP(TXD1_HDR_FORMAT, HDR_FORMAT_802_11) |
         PREP(TXD1_HDR_INFO, hdr / 2) |
         PREP(TXD1_WLAN_IDX, static_cast<uint32_t>(entry));
  t[2] = PREP(TXD2_FRAME_TYPE, type) | PREP(TXD2_SUB_TYPE, sub) |
         PREP(TXD2_FRAG, more ? (later ? 2 : 1) : later ? 3 : 0) |
         /* Unicast without an ACK too: it stops the RTS and the retries. With an
          * ACK it must not be set: the chip would not wait, and report success. */
         (ack ? 0 : TXD2_MULTICAST) | TXD2_FIX_RATE | TXD2_HTC_VLD |
         PREP(TXD2_POWER_OFFSET, static_cast<uint32_t>(o.power_offset) & 0x3f);
  t[3] = PREP(TXD3_REM_TX_COUNT, ack ? o.tries : 1) |
         (ack ? 0 : TXD3_NO_ACK) | TXD3_BA_DISABLE | TXD3_SN_VALID |
         PREP(TXD3_SEQ, seq);
  t[5] = PREP(TXD5_PID, o.pid) | (o.pid >= 3 ? TXD5_TX_STATUS_HOST : 0);
  t[6] = TXD6_FIXED_BW | PREP(TXD6_BW, o.rate.bw) | PREP(TXD6_TX_RATE, rate) |
         PREP(TXD6_SGI, o.rate.gi) | PREP(TXD6_HELTF, o.rate.ltf) |
         (o.rate.ldpc ? TXD6_LDPC : 0);
  t[7] = PREP(TXD7_SPE_IDX, o.spe);
  if (!_opens)
    return false;
  const uint16_t place = _open[--_opens];
  Peer *peer = entry ? &_peers[entry - 1] : nullptr;
  _flights[place] = {o.tag, o.queue, peer, now_us(), ++_sent, true};
  if (peer)
    peer->flying++;
  if (_bus.send_frame(t, f, len, place))
    return true;
  _flights[place].out = false;
  _open[_opens++] = place;
  if (peer)
    peer->flying--;
  return false;
}

} /* namespace mt7921 */
