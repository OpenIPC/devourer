/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#ifndef MT7921_PCI_IDS_H
#define MT7921_PCI_IDS_H

/* The PCI ids of the Connac2 parts this backend drives, from mt76's
 * mt7921/pci.c. Which firmware a card takes comes from its chip-id register,
 * not from here (Chip::identify). */

#include <cstdint>
#include <cstdio>
#include <string>

namespace mt7921 {

enum class PciChip { None, Mt7921, Mt7922 };

constexpr PciChip pci_chip(uint16_t vid, uint16_t did) {
  if (vid == 0x14c3)
    switch (did) {
    case 0x7961:
    case 0x0608:
      return PciChip::Mt7921;
    case 0x7922:
    case 0x0616:
      return PciChip::Mt7922;
    }
  if (vid == 0x0b48 && did == 0x7922)
    return PciChip::Mt7922;
  return PciChip::None;
}

/* The same question for a card by address ("0000:02:00.0"), from sysfs: it
 * works whatever driver the card is bound to and touches nothing. */
inline PciChip pci_chip_at(const std::string &bdf) {
  unsigned id[2] = {0, 0};
  const char *name[2] = {"vendor", "device"};
  for (int i = 0; i < 2; i++) {
    const std::string p = "/sys/bus/pci/devices/" + bdf + "/" + name[i];
    std::FILE *f = std::fopen(p.c_str(), "r");
    if (!f)
      return PciChip::None;
    const int n = std::fscanf(f, "%x", &id[i]);
    std::fclose(f);
    if (n != 1)
      return PciChip::None;
  }
  return pci_chip(static_cast<uint16_t>(id[0]), static_cast<uint16_t>(id[1]));
}

} // namespace mt7921

#endif /* MT7921_PCI_IDS_H */
