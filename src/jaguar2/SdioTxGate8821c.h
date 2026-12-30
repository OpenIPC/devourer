#ifndef SDIO_TX_GATE_8821C_H
#define SDIO_TX_GATE_8821C_H

#include <cstddef>
#include <cstdint>

/* RTL8821CS host-side TX flow control (tx_allowed_sdio_8821c and friends).
 *
 * SDIO has no NAK: a write the chip has no pages for is lost, so the host
 * keeps a shadow of the chip's free-page and output-queue-table (OQT)
 * counters, debits it per frame and refreshes it from the chip when the
 * shadow says there is no room. Pure accounting — the register reads are the
 * caller's. Same idea as the RTL8733BS gate, with this chip's OQT rule: an
 * AC frame that cannot ride an empty queue spends the whole AC count, so the
 * next one asks the chip again. */

namespace jaguar2 {

inline constexpr unsigned kTxPageBytes8821c = 128;
inline constexpr uint8_t kOqtEntriesAc8821c = 32;

/* TX FIFO device ids (HALMAC_SDIO_CMD_ADDR_TXFF_*), the transport's tx_sync
 * `ep` values. */
enum class SdioTxFifo8821c : uint8_t { High = 4, Normal = 5, Low = 6, Extra = 7 };

/* The SDIO normal-mode queue map (HALMAC_RQPN_SDIO_8821C): VO/VI -> NORMAL,
 * BE/BK -> LOW, MGNT -> EXTRA, HIGH/BCN/CMD -> HIGH. `ok` is false for a
 * QSEL the vendor rejects. */
inline SdioTxFifo8821c sdio_fifo_for_qsel_8821c(uint8_t qsel, bool &ok) {
  ok = true;
  switch (qsel) {
  case 0: case 3: case 1: case 2:
    return SdioTxFifo8821c::Low;
  case 4: case 5: case 6: case 7:
    return SdioTxFifo8821c::Normal;
  case 0x12: /* MGNT */
    return SdioTxFifo8821c::Extra;
  case 0x10: case 0x11: case 0x13: /* BCN, HIGH, CMD */
    return SdioTxFifo8821c::High;
  default:
    ok = false;
    return SdioTxFifo8821c::High;
  }
}

inline bool sdio_qsel_is_ac_8821c(uint8_t qsel) { return qsel <= 7; }
/* Beacon- and command-queue writes land in reserved pages and bypass the
 * accounting. */
inline bool sdio_qsel_is_exempt_8821c(uint8_t qsel) {
  return qsel == 0x10 || qsel == 0x13;
}

struct SdioFreeSpace8821c {
  uint16_t high = 0, normal = 0, low = 0, extra = 0, pub = 0;
  uint8_t ac_oqt = 0, non_ac_oqt = 0;
  uint8_t ac_empty = 0;

  /* The 12 bytes at REG_SDIO_FREE_TXPG (update_sdio_free_page_8821c). */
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
  }

  /* update_oqt_free_space_8821c: the OQT dword, and — only with every AC
   * entry free — the number of empty AC queues from REG_TXPKT_EMPTY. */
  void load_oqt(uint32_t oqt_dword, uint8_t txpkt_empty) {
    ac_oqt = static_cast<uint8_t>((oqt_dword >> 16) & 0xff);
    non_ac_oqt = static_cast<uint8_t>((oqt_dword >> 24) & 0xff);
    ac_empty = 0;
    if (ac_oqt != kOqtEntriesAc8821c)
      return;
    for (; txpkt_empty != 0;
         txpkt_empty = static_cast<uint8_t>(txpkt_empty & (txpkt_empty - 1)))
      ++ac_empty;
  }
  /* Whether load_oqt wants REG_TXPKT_EMPTY read for this OQT dword. */
  static bool oqt_wants_empty(uint32_t oqt_dword) {
    return static_cast<uint8_t>((oqt_dword >> 16) & 0xff) == kOqtEntriesAc8821c;
  }

  uint16_t &queue(SdioTxFifo8821c f) {
    switch (f) {
    case SdioTxFifo8821c::High: return high;
    case SdioTxFifo8821c::Normal: return normal;
    case SdioTxFifo8821c::Low: return low;
    default: return extra;
    }
  }

  /* Strictly-greater, as the vendor has it. */
  bool pages_fit(SdioTxFifo8821c f, uint32_t pages) {
    return static_cast<uint32_t>(queue(f)) + pub > pages;
  }

  /* chk_oqt_8821c for one frame to one station. */
  bool oqt_take(uint8_t qsel) {
    if (sdio_qsel_is_ac_8821c(qsel)) {
      if (ac_oqt == kOqtEntriesAc8821c && ac_empty >= 1) {
        ac_empty -= 1;
        return true;
      }
      if (ac_oqt >= 2) {
        ac_empty = 0;
        ac_oqt = 0;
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

  void debit(SdioTxFifo8821c f, uint32_t pages) {
    uint16_t &q = queue(f);
    if (q >= pages) {
      q = static_cast<uint16_t>(q - pages);
    } else {
      pub = static_cast<uint16_t>(pub - (pages - q));
      q = 0;
    }
  }
};

/* Pages one descriptor + frame occupies (chk_rqd_page_num_8821c). */
inline constexpr uint32_t sdio_tx_pages_8821c(size_t desc_and_frame_bytes) {
  return static_cast<uint32_t>((desc_and_frame_bytes + kTxPageBytes8821c - 1) /
                               kTxPageBytes8821c);
}

} // namespace jaguar2

#endif
