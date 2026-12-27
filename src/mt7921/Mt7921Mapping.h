#ifndef MT7921_MAPPING_H
#define MT7921_MAPPING_H

/* Pure translations between devourer's vocabulary (radiotap, TxMode,
 * rx_pkt_attrib) and the chip's. Pinned by tests/mt7921_core_selftest.cpp. */

#include <cerrno>
#include <cstddef>
#include <cstdint>

#include "RadiotapTxFlags.h" /* pulls ieee80211_radiotap.h in as C */
#include "RxPacket.h"
#include "TxMode.h"
#include "TxReport.h"
#include "mt7921/Chip.h"
#include "mt7921/regs.h"

namespace mt7921 {

/* 500 kbit/s units (radiotap RATE) -> the hardware's rate index. */
inline bool legacy_rate(uint8_t r500, Rate &r) {
  static constexpr struct { uint8_t r500, mode, idx; } map[] = {
      {2, PHY_CCK, 0},    {4, PHY_CCK, 1},    {11, PHY_CCK, 2},
      {22, PHY_CCK, 3},   {12, PHY_OFDM, 11}, {18, PHY_OFDM, 15},
      {24, PHY_OFDM, 10}, {36, PHY_OFDM, 14}, {48, PHY_OFDM, 9},
      {72, PHY_OFDM, 13}, {96, PHY_OFDM, 8},  {108, PHY_OFDM, 12}};
  for (const auto &m : map)
    if (m.r500 == r500) {
      r = Rate{};
      r.mode = m.mode;
      r.idx = m.idx;
      return true;
    }
  return false;
}

/* Whether the format can be sent at all: 2x2, up to 80 MHz here. */
inline bool rate_valid(const Rate &r) {
  if (r.nss < 1 || r.nss > 2 || r.bw > 2 || (r.stbc && r.nss != 1))
    return false;
  switch (r.mode) {
  case PHY_CCK:
  case PHY_OFDM:
    return r.bw == 0 && !r.ldpc && !r.stbc;
  case PHY_HT:
    return r.idx <= 15 && r.bw <= 1 && r.nss == r.idx / 8 + 1;
  case PHY_VHT:
    return r.idx <= 9;
  case PHY_HE_SU:
    return r.idx <= 11 && he_gi_ltf_valid(r.gi, r.ltf);
  }
  return false;
}

/* HE has no BCC above 20 MHz and at MCS 10/11. */
inline void force_he_ldpc(Rate &r) {
  if (r.mode == PHY_HE_SU && (r.bw || r.idx >= 10))
    r.ldpc = true;
}

inline bool rate_from_tx_mode(const devourer::TxMode &m, Rate &r) {
  using Mode = devourer::TxMode::Mode;
  if (m.mode == Mode::Legacy)
    return legacy_rate(m.legacy_rate_500kbps, r);
  r = Rate{};
  r.bw = m.bw_mhz >= 160 ? 3 : m.bw_mhz >= 80 ? 2 : m.bw_mhz >= 40 ? 1 : 0;
  r.ldpc = m.ldpc;
  r.stbc = m.stbc;
  r.gi = m.sgi ? 1 : 0;
  switch (m.mode) {
  case Mode::HT:
    r.mode = PHY_HT;
    r.idx = m.ht_mcs;
    r.nss = m.ht_mcs / 8 + 1u;
    break;
  case Mode::VHT:
    r.mode = PHY_VHT;
    r.idx = m.vht_mcs;
    r.nss = m.vht_nss;
    break;
  default: {
    if (m.he_er || m.he_dcm)
      return false;
    /* TxMode::he_gi_ltf, the six codes documented there. */
    static constexpr struct { uint8_t gi, ltf; } code[] = {
        {2, 2}, {0, 2}, {1, 1}, {0, 1}, {1, 0}, {0, 0}};
    if (m.he_gi_ltf > 5)
      return false;
    r.mode = PHY_HE_SU;
    r.idx = m.he_mcs;
    r.nss = m.he_nss;
    r.gi = code[m.he_gi_ltf].gi;
    r.ltf = code[m.he_gi_ltf].ltf;
    force_he_ldpc(r);
  }
  }
  return rate_valid(r);
}

/* TxOptions::tag: a counter in the low byte, then the rate, then these. */
constexpr uint32_t kTagGroup = BIT(16), kTagReport = BIT(17);

/* What the 802.11 header itself says about an ACK: none is sent for a group
 * address, for QoS data with another ack policy than Normal, or for Action No Ack.
 * `f`: a frame that Chip::header_len takes. */
inline bool header_wants_ack(const uint8_t *f) {
  const uint32_t type = f[0] >> 2 & 3, sub = f[0] >> 4;
  if (f[4] & 1)
    return false;
  if (type == 2 && (sub & 8))
    return !(f[(f[1] & 3) == 3 ? 30 : 24] & 0x60);
  return !(type == 0 && sub == 14);
}

struct TxRequest {
  Rate rate;             /* valid when has_rate */
  bool has_rate = false; /* false: the caller's default applies */
  int power_db = 0;      /* DBM_TX_POWER: a delta, 0 when absent */
  uint32_t mhz = 0;      /* CHANNEL's frequency, 0 when absent */
  bool no_ack = false;   /* TX_FLAGS: don't wait for one */
};

/* The radiotap header in front of an injected frame. Returns its length, or 0
 * for a header that is malformed or asks for something this chip can't send:
 * such a frame is refused, never sent at some other rate. */
inline size_t parse_radiotap(const uint8_t *p, size_t len, TxRequest &out) {
  out = TxRequest{};
  if (len < 8 || p[0] != 0)
    return 0;
  const size_t hdr = p[2] | static_cast<size_t>(p[3]) << 8;
  if (hdr < 8 || hdr >= len)
    return 0;
  if (p[6] & 0x04)
    return 0; /* bit 18: the iterator doesn't know it and would skip the rest */
  struct ieee80211_radiotap_iterator it{};
  if (ieee80211_radiotap_iterator_init(
          &it,
          reinterpret_cast<struct ieee80211_radiotap_header *>(
              const_cast<uint8_t *>(p)),
          static_cast<int>(hdr), nullptr))
    return 0;
  int end;
  while ((end = ieee80211_radiotap_iterator_next(&it)) == 0) {
    const uint8_t *a = it.this_arg;
    Rate r;
    switch (it.this_arg_index) {
    case IEEE80211_RADIOTAP_RATE:
      if (!legacy_rate(a[0], r))
        return 0;
      break;
    case IEEE80211_RADIOTAP_CHANNEL:
      out.mhz = a[0] | a[1] << 8;
      continue;
    case IEEE80211_RADIOTAP_DBM_TX_POWER:
      out.power_db = static_cast<int8_t>(a[0]);
      continue;
    case IEEE80211_RADIOTAP_TX_FLAGS:
      out.no_ack = a[0] & IEEE80211_RADIOTAP_F_TX_NOACK;
      continue;
    case IEEE80211_RADIOTAP_MCS: {
      const devourer::RadiotapMcsField f = devourer::decode_radiotap_mcs_field(a);
      if (!f.have_mcs)
        return 0;
      r.mode = PHY_HT;
      r.idx = f.mcs;
      r.nss = f.mcs / 8 + 1u;
      r.bw = f.bw40 ? 1 : 0;
      r.gi = f.sgi;
      r.ldpc = f.ldpc;
      r.stbc = f.stbc != 0;
      break;
    }
    case IEEE80211_RADIOTAP_VHT: {
      /* Codes above 0 name a channel width and a part of it: 2 is a 20 MHz
       * frame in a 40 MHz channel. 11 and up are 160 MHz. */
      static constexpr uint8_t width[] = {0, 1, 0, 0, 2, 1, 1, 0, 0, 0, 0};
      const uint16_t known = static_cast<uint16_t>(a[0] | a[1] << 8);
      const uint8_t bw = (known & 0x40) ? a[3] & 0x1f : 0;
      if (bw >= sizeof width)
        return 0;
      r.mode = PHY_VHT;
      r.idx = a[4] >> 4;
      r.nss = a[4] & 15;
      r.bw = width[bw];
      r.stbc = (known & 0x01) && (a[2] & 0x01);
      r.gi = (known & 0x04) && (a[2] & 0x04) ? 1 : 0;
      r.ldpc = a[8] & 0x01;
      break;
    }
    case IEEE80211_RADIOTAP_HE: {
      const auto w = [a](int i) {
        return static_cast<unsigned>(a[i * 2] | a[i * 2 + 1] << 8);
      };
      const unsigned d3 = w(2), d5 = w(4);
      if ((w(0) & IEEE80211_RADIOTAP_HE_DATA1_FORMAT_MASK) ||
          (d3 & IEEE80211_RADIOTAP_HE_DATA3_DATA_DCM))
        return 0; /* HE SU only: no extended range, no DCM */
      const unsigned ltf = (d5 & IEEE80211_RADIOTAP_HE_DATA5_LTF_SIZE) >>
                           IEEE80211_RADIOTAP_HE_DATA5_LTF_SIZE_SHIFT;
      r.mode = PHY_HE_SU;
      r.idx = (d3 & IEEE80211_RADIOTAP_HE_DATA3_DATA_MCS) >> 8;
      r.nss = w(5) & IEEE80211_RADIOTAP_HE_DATA6_NSTS;
      if (!r.nss)
        r.nss = 1;
      r.bw = d5 & IEEE80211_RADIOTAP_HE_DATA5_DATA_BW_RU_ALLOC;
      r.gi = (d5 & IEEE80211_RADIOTAP_HE_DATA5_GI) >>
             IEEE80211_RADIOTAP_HE_DATA5_GI_SHIFT;
      r.ltf = ltf ? ltf - 1 : r.gi == 2 ? 2 : 1; /* 0 = not given */
      r.ldpc = d3 & IEEE80211_RADIOTAP_HE_DATA3_CODING;
      r.stbc = d3 & IEEE80211_RADIOTAP_HE_DATA3_STBC;
      force_he_ldpc(r);
      break;
    }
    default:
      continue;
    }
    if (!rate_valid(r))
      return 0;
    out.rate = r;
    out.has_rate = true;
  }
  return end == -EINVAL ? 0 : hdr;
}

inline uint32_t channel_mhz(uint32_t ch, bool band6) {
  return band6 ? 5950 + 5 * ch : ch == 14 ? 2484 : ch < 14 ? 2407 + 5 * ch
                                                 : 5000 + 5 * ch;
}

/* The session offset plus the frame's own, in the descriptor's half-dB steps.
 * Never above what the firmware's calibration gives. */
constexpr int kPowerStepsMin = -32;
inline int power_steps(int session_steps, int frame_db) {
  const int s = session_steps + 2 * frame_db;
  return s > 0 ? 0 : s < kPowerStepsMin ? kPowerStepsMin : s;
}

/* tx.be_aifs_us in whole slots, rounded up: 16 us + 0..15 x 9, 151 us at most. */
constexpr uint32_t be_aifsn(int us) {
  const int n = us <= 16 ? 0 : (us - 16 + 8) / 9;
  return static_cast<uint32_t>(n > 15 ? 15 : n);
}
/* tx.be_cw as a window that exists (2^n - 1), rounded down. */
constexpr uint32_t be_window(int cw) {
  uint32_t w = 0;
  while (w < 1023 && 2 * w + 1 <= static_cast<uint32_t>(cw))
    w = 2 * w + 1;
  return w;
}

/* What the chip says of a frame it gives back. The frame's DESC_RATE is the final
 * rate too: a retry goes out at the frame's own. */
inline devourer::TxReport to_report(const TxDone &d) {
  devourer::TxReport r;
  r.valid = true;
  r.bmc = d.tag & kTagGroup;
  r.state = d.status ? 1 : 0;
  const uint32_t again = d.attempts ? d.attempts - 1 : 0;
  r.data_retries = static_cast<uint8_t>(again > 255 ? 255 : again);
  r.final_rate = static_cast<uint8_t>(d.tag >> 8);
  r.sw_define = static_cast<uint8_t>(d.tag);
  return r;
}

/* ---- receive ----------------------------------------------------------- */

inline uint8_t rssi_to_raw(int dbm) { /* rx_pkt_attrib: dBm + 110 */
  const int v = dbm + 110;
  return static_cast<uint8_t>(v < 0 ? 0 : v > 255 ? 255 : v);
}

/* DESC_RATE numbering up to VHT; HE as the 9-bit AX code Kestrel reports
 * (0x180 | (nss-1) << 4 | mcs). 0 for what names no rate. */
template <class F> uint16_t desc_rate(const F &f) { /* RxFrame or Rate */
  switch (f.mode) {
  case PHY_CCK:
    return static_cast<uint16_t>(f.idx & 3);
  case PHY_OFDM: {
    static constexpr uint8_t n[] = {6, 4, 2, 0, 7, 5, 3, 1}; /* idx 8..15 */
    return f.idx >= 8 && f.idx < 16
               ? static_cast<uint16_t>(DESC_RATE6M + n[f.idx - 8])
               : uint16_t{0};
  }
  case PHY_HT:
  case PHY_HT_GF:
    return f.idx <= 31 ? static_cast<uint16_t>(DESC_RATEMCS0 + f.idx)
                       : uint16_t{0};
  case PHY_VHT:
    return (f.idx & 15) <= 9 && f.nss >= 1 && f.nss <= 4
               ? static_cast<uint16_t>(DESC_RATEVHTSS1MCS0 +
                                       (f.nss - 1) * 10 + (f.idx & 15))
               : uint16_t{0};
  case PHY_HE_SU:
  case PHY_HE_EXT_SU:
  case PHY_HE_TB:
  case PHY_HE_MU:
    return f.nss >= 1 && f.nss <= 4
               ? static_cast<uint16_t>(0x180 | (f.nss - 1) << 4 | (f.idx & 15))
               : uint16_t{0};
  }
  return 0;
}

/* rx_pkt_attrib::ppdu_type, the AX nibble. */
inline uint8_t ppdu_type(uint32_t mode) {
  switch (mode) {
  case PHY_CCK: return 0;
  case PHY_OFDM: return 2;
  case PHY_HT:
  case PHY_HT_GF: return 3;
  case PHY_VHT: return 5;
  case PHY_HE_SU: return 7;
  case PHY_HE_EXT_SU: return 8;
  case PHY_HE_MU: return 9;
  case PHY_HE_TB: return 10;
  }
  return 0xff;
}

/* No SNR and no EVM: the chip reports them in a block this port doesn't read. */
inline rx_pkt_attrib to_attrib(const RxFrame &f) {
  rx_pkt_attrib a{};
  a.pkt_len = static_cast<uint16_t>(f.len);
  a.crc_err = f.fcs_err;
  a.tsfl = f.tsf;
  a.fcs_present = false;
  a.pkt_rpt_type = RX_PACKET_TYPE::NORMAL_RX;
  if (f.has_rate) {
    a.data_rate = desc_rate(f);
    a.bw = static_cast<uint8_t>(f.bw);
    a.sgi = f.mode < PHY_HE_SU && f.gi; /* HE has three, none "short" */
    a.ldpc = f.ldpc;
    a.stbc = f.stbc;
    a.ppdu_type = ppdu_type(f.mode);
    a.rssi[0] = rssi_to_raw(f.rssi[0]);
    a.rssi[1] = rssi_to_raw(f.rssi[1]);
  }
  if (f.len < 24 || (f.data[0] & 0x0c) == 0x04)
    return a; /* a control frame: no sequence number */
  const unsigned fc = f.data[0] | f.data[1] << 8;
  const unsigned sc = f.data[22] | f.data[23] << 8;
  a.seq_num = static_cast<uint16_t>(sc >> 4);
  a.frag_num = sc & 15;
  a.mfrag = fc & 0x0400;
  a.mdata = fc & 0x2000;
  if ((fc & 0x0c) == 0x08 && (fc & 0x80)) {
    const size_t q = (fc & 0x300) == 0x300 ? 30 : 24; /* four addresses */
    if (f.len > q) {
      a.qos = true;
      a.priority = f.data[q] & 15;
    }
  }
  return a;
}

} // namespace mt7921

#endif /* MT7921_MAPPING_H */
