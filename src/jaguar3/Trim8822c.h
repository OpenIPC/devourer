/* RTL8822C: the TX trims of one chip, from the end of its physical EFUSE (the
 * packed logical map does not hold them). Pure, for the selftest; HalJaguar3
 * reads the bytes and writes the result to the RF. Layout and rules as in rtw88
 * (rtw8822c_power_trim, rtw8822c_pa_bias) and the vendor driver
 * (halrf_kfree.c, phydm_get_set_{power_trim,pa_bias}_offset_8822c). */
#ifndef DEVOURER_JAGUAR3_TRIM8822C_H
#define DEVOURER_JAGUAR3_TRIM8822C_H

#include <cstdint>

namespace jaguar3 {

struct Trim8822c {
  /* Gain trim per path: 2.4 GHz low, mid, high, then the five 5 GHz groups
   * (L1, L2, M1, M2, H1). */
  bool has_gain = false;
  uint8_t gain[2][8] = {};
  /* PA bias per path, RF 0x60[15:12] (2.4 GHz) and [19:16] (5 GHz). */
  bool has_bias_2g[2] = {}, has_bias_5g[2] = {};
  uint8_t bias_2g[2] = {}, bias_5g[2] = {};
};

/* The gain group of each of the 15 entries of the RF gain-trim table. */
constexpr uint8_t kTrimGroup8822c[15] = {0, 1, 2, 2, 3, 4, 5, 6,
                                         7, 3, 4, 5, 6, 7, 7};

/* `rd(addr)` gives a physical EFUSE byte, 0xFF for one that is not programmed
 * or could not be read. A gain byte like that trims by 0; with none programmed
 * there is no gain trim. No bias at all without path A's 2.4 GHz one, as in
 * both drivers, and no bias from any other byte that is not programmed, where
 * they would write 0xF. */
template <typename Read> Trim8822c read_trim_8822c(Read rd) {
  constexpr uint16_t k2g[3] = {0x1d4, 0x1ee, 0x1d2}; /* A [3:0], B [7:4] */
  constexpr uint16_t k5g[2][5] = {{0x1ec, 0x1e8, 0x1e4, 0x1e0, 0x1dc},
                                  {0x1eb, 0x1e7, 0x1e3, 0x1df, 0x1db}};
  constexpr uint16_t kBias2g[2] = {0x1d6, 0x1d5}, kBias5g[2] = {0x1d8, 0x1d7};
  Trim8822c t;
  for (int i = 0; i < 3; ++i) {
    const uint8_t v = rd(k2g[i]);
    if (v == 0xFF)
      continue;
    t.has_gain = true;
    t.gain[0][i] = v & 0xF;
    t.gain[1][i] = v >> 4;
  }
  for (int p = 0; p < 2; ++p)
    for (int i = 0; i < 5; ++i) {
      const uint8_t v = rd(k5g[p][i]);
      if (v == 0xFF)
        continue;
      t.has_gain = true;
      t.gain[p][3 + i] = v & 0x1F;
    }
  const uint8_t first = rd(kBias2g[0]);
  if (first == 0xFF)
    return t;
  for (int p = 0; p < 2; ++p) {
    const uint8_t g2 = p ? rd(kBias2g[p]) : first, g5 = rd(kBias5g[p]);
    t.has_bias_2g[p] = g2 != 0xFF;
    t.has_bias_5g[p] = g5 != 0xFF;
    t.bias_2g[p] = g2 & 0xF;
    t.bias_5g[p] = g5 & 0xF;
  }
  return t;
}

} /* namespace jaguar3 */

#endif /* DEVOURER_JAGUAR3_TRIM8822C_H */
