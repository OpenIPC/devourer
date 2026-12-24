#pragma once

/* PcieDma88xx — the HalMAC-generation (11ac, rtw88) PCIe DMA plane: 88xx
 * buffer-descriptor rings, ported from rtw88 pci.{c,h} (v6.12). 8-byte BD
 * entries, 16-byte TX BD slots (entry0 = 48-byte tx desc, entry1 = payload),
 * ring base/num/idx registers at 0x300..0x3B8 + the H2C ring at 0x1320. RX
 * completion is the hardware write index in RTK_PCI_RXBD_IDX_MPDUQ (0x3B4),
 * polled or MSI-woken. First (and so far only) chip: the RTL8821CE. */

#include <atomic>
#include <cstdint>
#include <functional>

#include "PcieDmaPlane.h"
#include "logger.h"

namespace devourer {

class PcieTransport;

class PcieDma88xx final : public IPcieDmaPlane {
public:
  /* TX queues, indexing _tx. Order is fixed (ring register map). */
  enum Queue : int {
    Q_BCN = 0, /* beacon / reserved-page (the DLFW path) */
    Q_MGMT,
    Q_VO,
    Q_VI,
    Q_BE,
    Q_BK,
    Q_HI0,
    Q_H2C,
    Q_MAX
  };

  /* The largest RX buffer the BD can name. Measured on one RTL8822CE: 16256
   * works; with 16384 the chip runs through the ring and fills nothing. That
   * fits the 14-bit length of the vendor's 8814A BD (rtl8814a_recv.h, bit 14
   * is LS). Not measured on the 8821CE or 8822BE. */
  static constexpr uint32_t kRxBufMax = 0x3FF8;

  PcieDma88xx(PcieTransport &t, Logger_t logger, uint32_t rx_ring_len,
              uint32_t rx_buf_size, int rx_poll_us);

  const char *name() const override { return "88xx-bd"; }
  size_t slab_bytes() const override;
  bool rings_within(uint64_t lo, size_t len) override;
  /* The ring bases and lengths, 0x308..0x38F and the H2C ring's. */
  bool aims_dma(uint32_t reg, size_t n) const override {
    const auto in = [&](uint32_t lo, uint32_t hi) { return reg < hi && reg + n > lo; };
    return in(0x308, 0x390) || in(0x1320, 0x132C);
  }
  bool attach(uint8_t *slab_va, uint64_t slab_iova) override;
  void setup_rings() override;
  int tx_submit(uint8_t hint, uint8_t *buf, size_t len,
                int timeout_ms) override;
  void rx_loop(const std::function<void(const uint8_t *, int)> &on_data,
               const std::function<bool()> &should_stop) override;
  /* The RX ring at the caller's own pace, instead of rx_loop: it asks for
   * the next buffer when it wants one and says when the chip may have it back,
   * and it sees every buffer, also those rx_loop drops (length 0 or too long).
   * rx_peek returns the oldest filled one, the transport's config().rx_buf_size
   * bytes with the RX descriptor first (its length: see rx_loop; bound it), or
   * null: nothing there, or the chip does not answer, or a DMA fault
   * (dma_fault() says). It is the caller's until rx_release.
   *
   * From one thread, never beside rx_loop. Release only what a peek returned.
   * Not after Stop() until the next bring-up, and no buffer from before one:
   * the chip's index starts at 0 again, and old buffers would pass for new.
   * Polled: no interrupt is unmasked. For the 88xx plane only: a caller that
   * comes from dma_plane() has to know its card is no RTL8852BE/CE. */
  const uint8_t *rx_peek();
  void rx_release();
  bool uses_msi() const override { return true; }
  void irq_mask() override;
  /* 0xFE00..0xFEFF is USB-only register space — undefined over MMIO. The
   * jaguar users (0xFE5B/0xFE10/0xFE11) are is_usb()-gated; catch stragglers
   * instead of poking a hole in the BAR. */
  bool reg_allowed(uint32_t reg) const override { return reg < 0xFE00; }

  /* Synchronous TX submit on `queue`: copy into the queue's bounce buffer,
   * fill the BD slot, kick the doorbell. Non-BCN queues first wait for the
   * hardware read pointer to pass the frame before (<0 if it does not: this
   * frame was not queued) and then for it to consume the slot, both within
   * timeout_ms. A frame not consumed by then stays queued and normally still
   * airs, so it counts as submitted; only an H2C command returns <0 there. One
   * sender per queue: there is no lock. The BCN queue
   * returns after the kick — its completion signal is the caller-polled
   * bcn-valid latch (same contract as the USB DLFW path). Returns bytes
   * submitted or <0. */
  int tx_submit_sync(int queue, const uint8_t *buf, size_t len, int timeout_ms);

private:
  struct TxRing {
    volatile uint8_t *bd = nullptr; /* BD slots (16 B each) in the DMA slab */
    uint64_t bd_iova = 0;
    uint8_t *bounce = nullptr; /* one in-flight frame per queue (sync TX) */
    uint64_t bounce_iova = 0;
    uint32_t bounce_len = 0;
    uint32_t len = 0; /* slots */
    uint32_t wp = 0;
    uint16_t reg_desa = 0, reg_num = 0, reg_idx = 0;
  };
  struct RxRing {
    volatile uint8_t *bd = nullptr; /* 8-byte BDs */
    uint64_t bd_iova = 0;
    uint8_t *bufs = nullptr; /* rx_ring_len × rx_buf_size */
    uint64_t bufs_iova = 0;
    uint32_t len = 0;
    uint32_t rp = 0;
    uint32_t hw = 0; /* rx_peek: the chip's index as last read */
  };

  void arm_rx_bd(uint32_t idx);
  /* RX descriptors in the slab. In direct mode as many as the length register
   * can say, those past the ring at the same buffers again: a wrong length then
   * still names no other memory. */
  uint32_t rx_bds() const;

  PcieTransport &_t;
  Logger_t _logger;
  uint32_t _rx_ring_len;
  uint32_t _rx_buf_size;
  int _rx_poll_us;
  TxRing _tx[Q_MAX];
  RxRing _rx;
};

} /* namespace devourer */
