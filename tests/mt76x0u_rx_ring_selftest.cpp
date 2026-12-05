/* Headless guard for the MT76x0U receive path below the radio class: the RX
 * parser (src/mt76x0u/rx.cpp) and the ring's completion callback
 * (the shared ring in src/mt76usb/ring.cpp with this backend's parser plugged
 * in, through mt76usb_ring_rx_done_for_test).
 *
 * Parser:
 *  - the kernel's drops: a DMA length word that is zero, not a multiple of 4,
 *    or runs past the transfer (mt76u_get_rx_entry_len), and an MPDU length
 *    longer than the DMA length leaves (mt76x02_mac_process_rx);
 *  - legacy rate indices mapped as mt76x02_mac_process_rate maps them;
 *  - the L2 pad folded out by moving the REAL header length (a QoS frame's
 *    26 bytes, so the QoS Control bytes survive - the MT7612U bug);
 *  - RSSI = raw + rssi_offset[0] - lna_gain from the published word;
 *  - a rate word naming PHY 5-7 is MT_RX_PARSE_INVALID, as mt76's -EINVAL.
 * Ring:
 *  - the callback runs OUTSIDE the ring lock (one that reads the stats
 *    would otherwise self-deadlock), invalid/short frames are counted and not
 *    delivered, errors and cancellations are told apart, and a stranded slot
 *    touches nothing.
 * rx_active stays 0, so nothing is resubmitted: no context, no device. */
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "internal.h"

namespace {

int fails;
int cb_calls;
size_t cb_len;
struct mt76x0u_rx_info cb_info;
uint8_t cb_first[32];
struct mt76x0u_dev *g_dev;

void expect(const char *what, bool ok) {
  if (!ok) {
    std::fprintf(stderr, "mt76x0u_rx_ring: FAIL %s\n", what);
    fails++;
  }
}

void on_frame(void *, const void *frame, size_t len, const struct mt76x0u_rx_info *info) {
  struct mt76x0u_stats st;
  mt76x0u_get_stats(g_dev, &st); /* takes the ring lock */
  cb_calls++;
  cb_len = len;
  cb_info = *info;
  std::memcpy(cb_first, frame, len < sizeof cb_first ? len : sizeof cb_first);
}

void put32(uint8_t *p, uint32_t v) {
  for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

/* [DMA hdr 4][RXWI 32][frame, padded to 4][FCE info 4], frame bytes taken
 * from `f`. The DMA length word covers RXWI + frame (+ L2 pad), rounded up
 * to a word, as the hardware writes it. Returns the transfer length. */
int fill(uint8_t *buf, size_t size, unsigned phy, const uint8_t *f, int flen,
         int l2pad, int8_t rssi, unsigned rate_idx = 7) {
  std::memset(buf, 0, size);
  const int dma_len = (MT_RXWI_LEN + flen + (l2pad ? 2 : 0) + 3) & ~3;
  buf[0] = (uint8_t)dma_len;
  buf[1] = (uint8_t)(dma_len >> 8);
  uint8_t *rxwi = buf + MT_DMA_HDR_LEN;
  put32(rxwi, l2pad ? MT_RXINFO_L2PAD : 0);
  put32(rxwi + 4, FIELD_PREP(MT_RXWI_CTL_MPDU_LEN, (uint32_t)flen));
  const uint16_t rate = (uint16_t)(FIELD_PREP(MT_RATE_PHY, phy) |
                                   FIELD_PREP(MT_RATE_INDEX, rate_idx));
  rxwi[10] = (uint8_t)rate;
  rxwi[11] = (uint8_t)(rate >> 8);
  rxwi[12] = (uint8_t)rssi;
  uint8_t *body = rxwi + MT_RXWI_LEN;
  if (!l2pad) {
    std::memcpy(body, f, (size_t)flen);
    return MT_DMA_HDR_LEN + dma_len + 4;
  }
  /* hardware layout: header, 2 pad bytes, body */
  const int hdr = mt0_hdrlen_from_fc(f);
  std::memcpy(body, f, (size_t)hdr);
  body[hdr] = 0xee;
  body[hdr + 1] = 0xee;
  std::memcpy(body + hdr + 2, f + hdr, (size_t)(flen - hdr));
  return MT_DMA_HDR_LEN + dma_len + 4;
}

void put16(uint8_t *p, unsigned v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}

void complete(struct libusb_transfer *t, const char *what) {
  std::atomic<bool> done{false};
  std::thread th([&] {
    mt76usb_ring_rx_done_for_test(t);
    done = true;
  });
  const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!done && std::chrono::steady_clock::now() < until)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  if (!done) {
    std::fprintf(stderr, "mt76x0u_rx_ring: FAIL %s: rx_done did not return "
                 "within 2 s (callback run under the ring lock?)\n", what);
    std::fflush(stderr);
    std::_Exit(1);
  }
  th.join();
}

} // namespace

int main() {
  struct mt76x0u_dev d{};
  struct libusb_transfer *t = libusb_alloc_transfer(0);
  static uint8_t buf[512];
  uint8_t frame[64];
  const uint8_t *out = nullptr;
  struct mt76x0u_rx_info info;

  if (!t) {
    std::fprintf(stderr, "mt76x0u_rx_ring: libusb_alloc_transfer failed\n");
    return 1;
  }

  /* --- parser ------------------------------------------------------------ */
  /* A QoS data frame: FC 0x0088 (type data, QoS subtype), 26-byte header,
   * QoS Control = TID 5 at bytes 24-25, then a 10-byte body. */
  std::memset(frame, 0, sizeof frame);
  frame[0] = 0x88;
  for (int i = 2; i < 24; i++) frame[i] = (uint8_t)i;
  frame[24] = 0x05;
  frame[25] = 0x00;
  for (int i = 26; i < 36; i++) frame[i] = (uint8_t)(0xa0 + i);
  /* lna_gain 4, rssi_offset[0] -2 -> rssi = raw - 2 - 4 */
  d.rx_corr.store((4u << 8) | (uint8_t)(int8_t)-2);

  int n = fill(buf, sizeof buf, MT76X0U_PHY_HT, frame, 36, 1, -50);
  int len = mt0_rx_parse(&d, buf, n, &out, &info);
  expect("L2PAD QoS frame: MPDU length 36", len == 36);
  expect("L2PAD fold keeps the QoS Control bytes",
         out && std::memcmp(out, frame, 36) == 0);
  expect("RSSI corrected: -50 + (-2) - 4", info.rssi_raw == -50 && info.rssi_dbm == -56);
  expect("rate decoded: HT MCS 7, 1 stream",
         info.phy == MT76X0U_PHY_HT && info.mcs == 7 && info.nss == 1);

  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 0, -40);
  len = mt0_rx_parse(&d, buf, n, &out, &info);
  expect("unpadded frame delivered as is", len == 36 && std::memcmp(out, frame, 36) == 0);

  n = fill(buf, sizeof buf, 5, frame, 36, 0, -40);
  expect("PHY 5 is invalid", mt0_rx_parse(&d, buf, n, &out, &info) == MT_RX_PARSE_INVALID);

  /* The kernel's drops, one per condition. Each starts from a good frame
   * (36-byte MPDU, DMA length 68, transfer 76) and breaks one thing. */
  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 0, -40);
  expect("good frame parses", mt0_rx_parse(&d, buf, n, &out, &info) == 36);
  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 0, -40);
  expect("transfer shorter than DMA hdr + RXWI + FCE info: dropped",
         mt0_rx_parse(&d, buf, MT_DMA_HDR_LEN + MT_RXWI_LEN + 3, &out, &info) == 0);
  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 0, -40);
  put16(buf, 0);
  expect("DMA length 0: dropped", mt0_rx_parse(&d, buf, n, &out, &info) == 0);
  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 0, -40);
  expect("DMA length past the transfer (truncated completion): dropped, not clamped",
         mt0_rx_parse(&d, buf, MT_DMA_HDR_LEN + MT_RXWI_LEN + 20, &out, &info) == 0);
  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 0, -40);
  put16(buf, 66);
  expect("DMA length not a multiple of 4: dropped",
         mt0_rx_parse(&d, buf, n, &out, &info) == 0);
  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 0, -40);
  put32(buf + MT_DMA_HDR_LEN + 4, FIELD_PREP(MT_RXWI_CTL_MPDU_LEN, 40u));
  expect("MPDU length beyond the DMA length: dropped, not clamped",
         mt0_rx_parse(&d, buf, n, &out, &info) == 0);
  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 0, -40);
  put32(buf + MT_DMA_HDR_LEN + 4, FIELD_PREP(MT_RXWI_CTL_MPDU_LEN, 33u));
  expect("MPDU length inside the DMA length but into its word padding: kept",
         mt0_rx_parse(&d, buf, n, &out, &info) == 33);
  n = fill(buf, sizeof buf, MT76X0U_PHY_OFDM, frame, 36, 1, -40);
  /* DMA length 72: 40 bytes after the RXWI, 2 of them pad, so 38 at most. */
  put32(buf + MT_DMA_HDR_LEN + 4, FIELD_PREP(MT_RXWI_CTL_MPDU_LEN, 39u));
  expect("L2PAD: the pad bytes are not frame (MPDU 39 > 40 - 2): dropped",
         mt0_rx_parse(&d, buf, n, &out, &info) == 0);
  expect("short transfer unusable", mt0_rx_parse(&d, buf, 30, &out, &info) == 0);

  /* Legacy rates, as mt76x02_mac_process_rate maps them. */
  struct { unsigned phy, idx, mcs, short_pre; const char *what; } rates[] = {
      {MT76X0U_PHY_CCK, 3, 3, 0, "CCK 3 = 11 Mb/s long preamble"},
      {MT76X0U_PHY_CCK, 9, 1, 1, "CCK 9 = 2 Mb/s short preamble"},
      {MT76X0U_PHY_CCK, 5, 0, 0, "CCK 5 names no rate: index 0"},
      {MT76X0U_PHY_CCK, 13, 0, 1, "CCK 13 (short, 5) names no rate: index 0"},
      {MT76X0U_PHY_OFDM, 7, 7, 0, "OFDM 7 = 54 Mb/s"},
      {MT76X0U_PHY_OFDM, 9, 0, 0, "OFDM 9 names no rate: index 0"},
  };
  for (const auto &r : rates) {
    n = fill(buf, sizeof buf, r.phy, frame, 36, 0, -40, r.idx);
    /* SGI, LDPC, STBC and BW 40 set: a legacy frame reports none of them. */
    buf[MT_DMA_HDR_LEN + 11] |= (uint8_t)((MT_RATE_SGI | MT_RATE_LDPC |
                                           MT_RATE_STBC |
                                           FIELD_PREP(MT_RATE_BW, 1u)) >> 8);
    buf[MT_DMA_HDR_LEN + 10] |= (uint8_t)((MT_RATE_SGI | MT_RATE_LDPC |
                                           MT_RATE_STBC |
                                           FIELD_PREP(MT_RATE_BW, 1u)) & 0xff);
    len = mt0_rx_parse(&d, buf, n, &out, &info);
    expect(r.what, len == 36 && info.mcs == r.mcs && info.short_pre == r.short_pre);
    expect("legacy: no SGI/LDPC/STBC, 20 MHz",
           !info.sgi && !info.ldpc && !info.stbc && info.bw == MT76X0U_BW_20);
  }
  n = fill(buf, sizeof buf, MT76X0U_PHY_HT, frame, 36, 0, -40, 7);
  buf[MT_DMA_HDR_LEN + 10] |= (uint8_t)(MT_RATE_SGI & 0xff);
  buf[MT_DMA_HDR_LEN + 11] |= (uint8_t)(MT_RATE_SGI >> 8);
  len = mt0_rx_parse(&d, buf, n, &out, &info);
  expect("HT keeps SGI", len == 36 && info.sgi);

  /* --- ring --------------------------------------------------------------- */
  g_dev = &d;
  struct mt76usb_ring *a = mt76usb_ring_new_for_test(
      &mt0_rx_ops, reinterpret_cast<mt76usb_fn>(on_frame), nullptr);
  d.a = a;
  a->rx_slot[0].d = &d;
  a->rx_slot[0].a = a;
  t->user_data = &a->rx_slot[0];
  t->buffer = buf;

  t->status = LIBUSB_TRANSFER_COMPLETED;
  t->actual_length = fill(buf, sizeof buf, MT76X0U_PHY_HT, frame, 36, 1, -50);
  a->rx_inflight = 1;
  complete(t, "valid");
  expect("valid: delivered once at 36 bytes", cb_calls == 1 && cb_len == 36);
  expect("valid: delivered frame is unpadded", std::memcmp(cb_first, frame, 32) == 0);
  expect("valid: rx_frames == 1", a->rx_frames == 1);
  expect("valid: transfer given back", a->rx_inflight == 0);

  t->actual_length = fill(buf, sizeof buf, 6, frame, 36, 0, -50);
  a->rx_inflight = 1;
  complete(t, "invalid PHY");
  expect("invalid PHY: counted invalid and dropped, not delivered",
         a->rx_invalid == 1 && a->rx_dropped == 1 && cb_calls == 1);

  t->actual_length = 10;
  a->rx_inflight = 1;
  complete(t, "short");
  expect("short: dropped, not invalid", a->rx_dropped == 2 && a->rx_invalid == 1);

  t->status = LIBUSB_TRANSFER_ERROR;
  a->rx_inflight = 1;
  complete(t, "error");
  expect("error: rx_err == 1", a->rx_err == 1);
  t->status = LIBUSB_TRANSFER_CANCELLED;
  a->rx_inflight = 1;
  complete(t, "cancelled");
  expect("cancelled: nothing counted", a->rx_err == 1 && a->rx_frames == 1);

  a->rx_slot[0].d = NULL;
  t->status = LIBUSB_TRANSFER_COMPLETED;
  t->actual_length = fill(buf, sizeof buf, MT76X0U_PHY_HT, frame, 36, 0, -50);
  a->rx_inflight = 1;
  complete(t, "stranded");
  expect("stranded: not delivered, not counted", cb_calls == 1 && a->rx_frames == 1);
  expect("stranded: transfer given back", a->rx_inflight == 0);

  libusb_free_transfer(t);
  d.a = NULL;
  mt76usb_ring_free_for_test(a);
  if (fails) return 1;
  std::printf("mt76x0u_rx_ring: ok\n");
  return 0;
}
