/* RTL8822C: the TXAGC reference the EFUSE's power-by-group (PG) table gives a
 * 5 GHz channel. Pure, for the selftest; the map comes from HalJaguar3. */
#ifndef DEVOURER_JAGUAR3_TXPWRPG8822C_H
#define DEVOURER_JAGUAR3_TXPWRPG8822C_H

#include <cstddef>
#include <cstdint>

namespace jaguar3 {

/* 5G channel -> efuse channel-group index (0..13), port of rtw_get_ch_group's 5G
 * branch (hal_com_phycfg.c). The efuse stores one BW40 base index per group. */
inline int chnl_group_5g(uint8_t ch) {
  constexpr uint8_t hi[14] = {42, 48, 58, 64, 106, 114, 122, 130,
                              138, 144, 155, 161, 171, 177};
  for (int g = 0; g < 14; ++g)
    if (ch <= hi[g])
      return g;
  return 13;
}

constexpr uint8_t kTxPwrUnprogrammed = 0xFF;
/* The 5G section of path A and B in the logical map (rtw_txpwr_idx at 0x10,
 * 42 bytes a path, the 5G part 18 bytes into it). */
constexpr size_t kPg5gA = 0x22, kPg5gB = 0x4C;

/* The MCS7 HT20 index before regulatory limits, as the vendor driver computes it
 * (reference/rtl88x2cu): the group's BW40 base plus the BW20 difference. That is
 * the HIGH nibble of byte 14, signed (hal/hal_com_phycfg.c,
 * PG_TXPWR_MSB_DIFF_TO_S8BIT; the low one is OFDM's), times pg_txgi_diff_factor,
 * 2 on this die, with txgi_max 127 (hal/rtl8822c/rtl8822c_halinit.c). rtw88 agrees
 * (rtw_phy_get_5g_tx_power_index) and takes this index for the OFDM reference
 * (rtw8822c_set_tx_power_index). An unprogrammed difference (0xFF) reads as -1, as
 * in the vendor driver. kTxPwrUnprogrammed for a base over txgi_max or a 2.4 GHz
 * channel. */
inline uint8_t pg_ref_5g_8822c(const uint8_t *map, size_t path_off,
                               uint8_t channel) {
  if (channel <= 14)
    return kTxPwrUnprogrammed;
  const uint8_t base = map[path_off + chnl_group_5g(channel)];
  if (base > 0x7f)
    return kTxPwrUnprogrammed;
  int diff = map[path_off + 14] >> 4;
  if (diff & 0x8)
    diff -= 16;
  const int ref = base + 2 * diff;
  return static_cast<uint8_t>(ref < 0 ? 0 : ref > 0x7f ? 0x7f : ref);
}

} /* namespace jaguar3 */

#endif /* DEVOURER_JAGUAR3_TXPWRPG8822C_H */
