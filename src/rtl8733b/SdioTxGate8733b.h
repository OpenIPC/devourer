#ifndef SDIO_TX_GATE_8733B_H
#define SDIO_TX_GATE_8733B_H

#include <cstddef>
#include <cstdint>

/* RTL8733BS host-side TX flow control (tx_allowed_sdio_8733b and friends).
 *
 * USB back-pressures a full TX FIFO with a NAK; SDIO has nothing of the kind —
 * a write the chip has no pages for is simply lost. The host therefore keeps
 * a shadow of the chip's free-page and output-queue-table (OQT) counters,
 * debits it per frame, and refreshes it from REG_SDIO_FREE_TXPG when the
 * shadow says there is no room. Pure accounting: the register read is the
 * caller's, so the selftest drives it with canned snapshots. */

namespace rtl8733b {

inline constexpr unsigned kTxPageBytes8733b = 128;
inline constexpr uint8_t kOqtEntriesAc8733b = 32;

/* TX FIFO device ids (HALMAC_SDIO_CMD_ADDR_TXFF_*), also the transport's
 * tx_sync `ep` values. */
enum class SdioTxFifo : uint8_t { High = 4, Normal = 5, Low = 6, Extra = 7 };

/* The SDIO normal-mode queue map (HALMAC_RQPN_SDIO_8733B): VO/VI -> NORMAL,
 * BE/BK -> LOW, MGNT -> EXTRA, HIGH/BCN/CMD -> HIGH. `ok` is false for a
 * QSEL the vendor rejects. */
inline SdioTxFifo sdio_fifo_for_qsel_8733b(uint8_t qsel, bool &ok) {
  ok = true;
  switch (qsel) {
  case 0: case 3: case 1: case 2:
    return SdioTxFifo::Low;
  case 4: case 5: case 6: case 7:
    return SdioTxFifo::Normal;
  case 0x12: /* MGNT */
    return SdioTxFifo::Extra;
  case 0x10: case 0x11: case 0x13: /* BCN, HIGH, CMD */
    return SdioTxFifo::High;
  default:
    ok = false;
    return SdioTxFifo::High;
  }
}

inline bool sdio_qsel_is_ac_8733b(uint8_t qsel) { return qsel <= 7; }
/* Beacon- and command-queue writes land in reserved pages and bypass the
 * accounting altogether. */
inline bool sdio_qsel_is_exempt_8733b(uint8_t qsel) {
  return qsel == 0x10 || qsel == 0x13;
}

struct SdioFreeSpace8733b {
  uint16_t high = 0, normal = 0, low = 0, extra = 0, pub = 0;
  uint8_t ac_oqt = 0, non_ac_oqt = 0;
  uint8_t ac_empty = 0;

  /* The 13 bytes at REG_SDIO_FREE_TXPG (update_sdio_free_page_8733b). */
  void load_free_pages(const uint8_t *d) {
    auto le32 = [](const uint8_t *p) {
      return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
             (static_cast<uint32_t>(p[2]) << 16) |
             (static_cast<uint32_t>(p[3]) << 24);
    };
    const uint32_t a = le32(d), b = le32(d + 4), c = le32(d + 8);
    high = static_cast<uint16_t>(a & 0xfff);
    normal = static_cast<uint16_t>((a >> 16) & 0xfff);
    low = static_cast<uint16_t>(b & 0xfff);
    pub = static_cast<uint16_t>((b >> 16) & 0xfff);
    extra = static_cast<uint16_t>(c & 0xfff);
    ac_oqt = static_cast<uint8_t>((c >> 16) & 0xff);
    non_ac_oqt = static_cast<uint8_t>((c >> 24) & 0xff);
    /* The vendor accumulates ac_empty here without clearing it; it is only
     * ever compared against a count of 1, so the popcount alone is the
     * meaningful value. */
    ac_empty = 0;
    add_ac_empty(d[12]);
  }

  uint16_t &queue(SdioTxFifo f) {
    switch (f) {
    case SdioTxFifo::High: return high;
    case SdioTxFifo::Normal: return normal;
    case SdioTxFifo::Low: return low;
    default: return extra;
    }
  }

  /* Strictly-greater, as the vendor has it: one page of headroom is always
   * left in the dedicated + public pool. */
  bool pages_fit(SdioTxFifo f, uint32_t pages) {
    return static_cast<uint32_t>(queue(f)) + pub > pages;
  }

  /* One OQT entry for a single frame to one station. */
  bool oqt_take(uint8_t qsel) {
    if (sdio_qsel_is_ac_8733b(qsel)) {
      if (ac_empty >= 1) {
        ac_empty -= 1;
        return true;
      }
      if (ac_oqt >= 1) {
        ac_empty = 0;
        ac_oqt -= 1;
        return true;
      }
      return false;
    }
    if (non_ac_oqt >= 1) {
      non_ac_oqt -= 1;
      return true;
    }
    return false;
  }

  void debit(SdioTxFifo f, uint32_t pages) {
    uint16_t &q = queue(f);
    if (q >= pages) {
      q = static_cast<uint16_t>(q - pages);
    } else {
      pub = static_cast<uint16_t>(pub - (pages - q));
      q = 0;
    }
  }

private:
  void add_ac_empty(uint8_t bitmap) {
    if (ac_oqt != kOqtEntriesAc8733b)
      return;
    for (; bitmap != 0; bitmap = static_cast<uint8_t>(bitmap & (bitmap - 1)))
      ++ac_empty;
  }
};

/* Pages one descriptor + frame occupies (chk_rqd_page_num_8733b: TXPKTSIZE +
 * OFFSET, rounded up to a page). */
inline constexpr uint32_t sdio_tx_pages_8733b(size_t desc_and_frame_bytes) {
  return static_cast<uint32_t>((desc_and_frame_bytes + kTxPageBytes8733b - 1) /
                               kTxPageBytes8733b);
}

} // namespace rtl8733b

#endif
