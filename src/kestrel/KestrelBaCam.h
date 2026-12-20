#pragma once

/* The receive Block Ack scoreboard (BA CAM) entry as two dwords. One encoder
 * for both ways an entry reaches the hardware: the BA_CAM H2C
 * (KestrelFw::fw_ba_cam), which the 8852C firmware commits, and the host's
 * own write into the BA CAM SRAM (MacRegAx.h BA_CAM_MEM_BASE) when it does
 * not. Pure, so tests/kestrel_ba_cam_selftest.cpp pins it, and the read-back
 * masks below, headless. */

#include <cstdint>

namespace kestrel {

struct BaCamWords {
  uint32_t w0 = 0;
  uint32_t w1 = 0;
};

/* Vendor fwcmd_intf.h FWCMD_H2C_BA_CAM_*, as mac_bacam_info (tblupd.c) fills
 * them: w0 = VALID bit 0 | INIT_REQ bit 1 | ENTRY_IDX [3:2] |
 * TID [7:4] | MACID [15:8] | BMAP_SIZE [19:16] (0 = 64) | SSN [31:20];
 * `v0_ext` (8852C) moves ENTRY_IDX to w1 [31:28] (ENTRY_IDX_V1) and sets
 * STD_ENTRY_EN (w1 bit 8, band 0). An invalid entry (the teardown) carries
 * only MACID and ENTRY_IDX. */
inline BaCamWords ba_cam_words(bool valid, uint8_t entry_idx, uint8_t tid,
                               uint8_t macid, uint16_t ssn, bool v0_ext) {
  BaCamWords w;
  w.w0 = uint32_t{macid} << 8;
  if (v0_ext)
    w.w1 = (uint32_t{entry_idx} & 0xf) << 28;
  else
    w.w0 |= (uint32_t{entry_idx} & 0x3) << 2;
  if (!valid)
    return w;
  w.w0 |= 1u | 1u << 1 | (uint32_t{tid} & 0xf) << 4 |
          (uint32_t{ssn} & 0xfff) << 20;
  if (v0_ext)
    w.w1 |= 1u << 8;
  return w;
}

/* What a read-back of an armed entry can be compared on. Word 0: VALID,
 * TID and MACID. Not INIT_REQ (the firmware clears it once it takes the SSN),
 * not the SSN (the hardware's from then on), not bits [3:2]. Word 1 on the
 * 8852C: STD_ENTRY_EN only; the 8852B has nothing in word 1. Why not more:
 * the one firmware-committed entry read back (one 8832CU, 2026-10-16) had bit 2 set
 * where the host wrote 0, INIT_REQ clear, and word 1 0x00000100 with no
 * index. */
constexpr uint32_t kBaCamW0Match = 0x0000fff1u;
inline uint32_t ba_cam_w1_match(bool v0_ext) { return v0_ext ? 1u << 8 : 0u; }

inline bool ba_cam_holds(const BaCamWords &want, uint32_t got_w0,
                         uint32_t got_w1, bool v0_ext) {
  const uint32_t m1 = ba_cam_w1_match(v0_ext);
  return (got_w0 & kBaCamW0Match) == (want.w0 & kBaCamW0Match) &&
         (got_w1 & m1) == (want.w1 & m1);
}

} // namespace kestrel
