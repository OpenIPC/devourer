#ifndef DEVOURER_JAGUAR1_CCK_RSSI_H
#define DEVOURER_JAGUAR1_CCK_RSSI_H

#include <cstdint>

namespace devourer::jaguar1 {

/* RX-descriptor rate codes 0..3 are the CCK rates (1 / 2 / 5.5 / 11 Mbps). */
constexpr bool is_cck_desc_rate(unsigned desc_rate) { return desc_rate <= 3; }

/* Received power of a CCK frame, in dBm, from the Jaguar1 PHY-status CCK AGC
 * report: byte 5 of the report (the slot OFDM frames use for the path-A short
 * CFO), {lna_idx[7:5], vga_idx[4:0]}.
 *
 * A CCK frame has no per-path power: the gain_trsw bytes OFDM frames carry it
 * in are not written by the CCK receiver and read the same value at any signal
 * level. The vendor phydm takes the power from this report instead
 * (phydm_rx_physts_1st_type -> phydm_get_cck_rssi), through a per-LNA-step
 * table that is the same function body for the 8812A, 8821A and 8814A
 * (phydm_cck_rssi_8812a / _8821a / _8814a), so one table serves the
 * generation. Each LNA step is a fixed gain; the VGA index walks down from it
 * in 2 dB steps. */
constexpr int cck_rx_power_dbm(uint8_t agc_rpt) {
  const int lna = (agc_rpt >> 5) & 0x7;
  const int vga = agc_rpt & 0x1f;
  switch (lna) {
  case 7:
    return vga <= 27 ? -94 + 2 * (27 - vga) : -94;
  case 6:
    return -42 + 2 * (2 - vga);
  case 5:
    return -36 + 2 * (7 - vga);
  case 4:
    return -30 + 2 * (7 - vga);
  case 3:
    return -18 + 2 * (7 - vga);
  case 2:
    return 2 * (5 - vga);
  case 1:
    return 14 - 2 * vga;
  default:
    return 20 - 2 * vga;
  }
}

/* The same power in rx_pkt_attrib::rssi units (dBm + 110), the encoding the
 * OFDM per-path bytes already use. Floored at 1: 0 is "no PHY status" to
 * every consumer of that field. */
constexpr uint8_t cck_rssi_raw(uint8_t agc_rpt) {
  const int raw = cck_rx_power_dbm(agc_rpt) + 110;
  return static_cast<uint8_t>(raw < 1 ? 1 : raw > 255 ? 255 : raw);
}

} // namespace devourer::jaguar1

#endif
