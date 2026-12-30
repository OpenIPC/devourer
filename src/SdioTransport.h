#pragma once

/* SdioTransport — userspace transport for Realtek HALMAC parts on SDIO
 * (RTL8733BS on the RTL8733B HAL, RTL8821CS on the Jaguar2 HAL).
 *
 * The caller owns the SDIO function, mirroring "the caller owns libusb / vfio":
 * Linux has no generic userspace SDIO interface, so the function must be bound
 * to the devourer_sdio pass-through shim (kmod/devourer_sdio/), and
 * SdioTransport::Open("/dev/devourer_sdio0") opens its misc device. The shim
 * forwards CMD52, CMD53 and the card interrupt; everything Realtek-specific
 * lives here.
 *
 * Address model (halmac_sdio_reg.h): a 17-bit CMD address is
 * (device_id << 13) | offset — device 0 the SDIO-local register block, 8 the
 * MAC register space, 4/5/6/7 the HIGH/NORMAL/LOW/EXTRA TX FIFOs, 7 also the
 * RX FIFO on read.
 *
 * Registers: the 16-bit plane follows the vendor's reg_{r,w}{8,16,32}_sdio —
 * with the MAC powered, CMD53 reads and CMD53/CMD52 writes straight at the MAC
 * device id; with it off, byte-wise through the SDIO-local indirect window
 * (REG_SDIO_INDIRECT_REG_CFG/DATA) using CMD52 only. The HAL says which via
 * set_mac_power(); the transport starts in the off mode, which is correct in
 * both states and merely slow.
 *
 * Frames: tx_sync writes one buffer to a TX FIFO; `ep` is the FIFO's device
 * id (4..7), which the HAL picks from its queue map. Free-page accounting is
 * the HAL's job (it depends on the descriptor), not the transport's. rx_loop
 * waits on the card interrupt, reads HISR + RX_REQ_LEN in one CMD53 and
 * drains the RX FIFO while the chip reports a pending length. */

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "Transport.h"
#include "logger.h"

namespace devourer {

/* TX FIFO device ids — the `ep` argument of tx_sync on this transport. */
constexpr uint8_t kSdioTxFifoHigh = 4;
constexpr uint8_t kSdioTxFifoNormal = 5;
constexpr uint8_t kSdioTxFifoLow = 6;
constexpr uint8_t kSdioTxFifoExtra = 7;

/* Vendor address domains accepted by the *_wide accessors. */
constexpr uint32_t kSdioLocalBase = 0x10250000;
constexpr uint32_t kSdioIoregBase = 0x10260000;

/* Pure address arithmetic, shared with the headless selftest. */
namespace sdio_addr {
/* 17-bit CMD address of a MAC register / an SDIO-local register. */
constexpr uint32_t mac_reg(uint16_t reg) { return (8u << 13) | reg; }
constexpr uint32_t local_reg(uint32_t reg) { return reg & 0x0fffu; }
/* Vendor-domain address -> 17-bit CMD address; false for an unknown domain
 * (cnv_to_sdio_bus_offset_87xx). Addresses below 0x10000 are MAC registers. */
constexpr bool from_domain(uint32_t addr, uint32_t &out) {
  const uint32_t base = addr & 0xffff0000u;
  if (base == 0 || base == kSdioIoregBase) {
    out = mac_reg(static_cast<uint16_t>(addr));
    return true;
  }
  if (base == kSdioLocalBase) {
    out = local_reg(addr);
    return true;
  }
  return false;
}
/* TX FIFO address in the vendor's aggregation format: the FIFO's device id
 * and the transfer length in 4-byte units (get_sdio_tx_addr_8733b). */
constexpr uint32_t tx_fifo(uint8_t fifo_id, size_t len) {
  return (static_cast<uint32_t>(fifo_id) << 13) |
         (static_cast<uint32_t>((len + 3) >> 2) & 0x1fffu);
}
/* RX FIFO read address; the low two bits are a rolling sequence
 * (rtw_halmac_sdio_get_rx_addr). */
constexpr uint32_t rx_fifo(uint8_t seq) { return 0x0e000u | (seq & 0x3u); }
/* A CMD53 longer than one block must be a whole number of blocks so the host
 * issues it as a single command (rtw_sdio_cmd53_align_size). */
constexpr size_t align_cmd53(size_t len, size_t block) {
  return (len <= block || block == 0) ? len
                                      : ((len + block - 1) / block) * block;
}
} /* namespace sdio_addr */

class SdioTransport final : public ITransport {
public:
  /* Open the shim's misc device ("/dev/devourer_sdio0"). Returns null and
   * logs on failure (no such device, ABI mismatch, busy). */
  static std::shared_ptr<SdioTransport> Open(const std::string &path,
                                             Logger_t logger);
  ~SdioTransport() override;
  SdioTransport(const SdioTransport &) = delete;
  SdioTransport &operator=(const SdioTransport &) = delete;

  bool is_usb() const override { return false; }
  bool is_sdio() const override { return true; }
  const char *bus_name() const override { return "sdio"; }

  /* ---- register plane ---- */
  uint8_t read8(uint16_t reg) override;
  uint16_t read16(uint16_t reg) override;
  uint32_t read32(uint16_t reg) override;
  bool write8(uint16_t reg, uint8_t v) override;
  bool write16(uint16_t reg, uint16_t v) override;
  bool write32(uint16_t reg, uint32_t v) override;
  bool write_bytes(uint16_t reg, const uint8_t *p, size_t n) override;
  bool write32_wide(uint32_t addr, uint32_t v) override;
  uint32_t read32_wide(uint32_t addr) override;
  uint8_t read8_wide(uint32_t addr) override;
  bool write8_wide(uint32_t addr, uint8_t v) override;
  bool read_bytes_wide(uint32_t addr, uint8_t *p, size_t n) override;
  void set_mac_power(bool on) override { _mac_on.store(on); }
  /* MAC registers through the indirect window in both power states, as the
   * 88xx parts want them (reg_{r,w}*_sdio_8821c with io_indir_flag set, the
   * vendor's default): CMD52 with the MAC off, CMD53 with it on. The factory
   * sets it from the chip-id; off is the 87xx shape (direct CMD53 once the
   * MAC is on). */
  void set_mac_reg_indirect(bool on) { _indir_always.store(on); }
  uint64_t ctrl_xfers() const override { return _xfers.load(); }
  uint64_t io_errors() const override { return _io_errors.load(); }
  uint64_t io_errors_thread() const override;

  /* ---- frame plane ---- */
  bool tx_async(uint8_t ep, uint8_t *buf, size_t len,
                unsigned timeout_ms) override {
    return tx_sync(ep, buf, len, static_cast<int>(timeout_ms)) ==
           static_cast<int>(len);
  }
  int tx_sync(uint8_t ep, uint8_t *buf, size_t len, int timeout_ms) override;
  void rx_loop(int buf_size, int n_xfers,
               const std::function<void(const uint8_t *, int)> &on_data,
               const std::function<bool()> &should_stop) override;
  void set_rx_max_wait_us(unsigned us) override { _rx_max_wait_us = us; }

  SdioLinkInfo sdio_info() const override { return _info; }
  TxStats tx_stats() const override;

  const std::string &path() const { return _path; }

private:
  SdioTransport(int fd, std::string path, Logger_t logger);

  bool cmd52(uint32_t addr, bool write, uint8_t &val);
  bool cmd53(uint32_t addr, bool write, uint8_t *buf, size_t len);
  uint8_t cmd52_r(uint32_t addr);
  bool cmd52_w(uint32_t addr, uint8_t v);

  /* SDIO-local indirect window, CMD52 only (r_indir_cmd52_87xx /
   * w_indir_cmd52_87xx). `size` is 1, 2 or 4 for the write. */
  uint8_t indir_r8(uint16_t reg);
  bool indir_w(uint16_t reg, uint32_t val, unsigned size);
  /* The same window by CMD53 (r_indir_cmd53_88xx / w_indir_cmd53_88xx):
   * the read returns the dword at `reg`, the write takes 1, 2 or 4 bytes. */
  uint32_t indir53_r(uint16_t reg);
  bool indir53_w(uint16_t reg, uint32_t val, unsigned size);

  int _fd;
  std::string _path;
  Logger_t _logger;
  SdioLinkInfo _info;
  std::atomic<bool> _mac_on{false};
  std::atomic<bool> _indir_always{false};
  std::atomic<uint64_t> _xfers{0};
  std::mutex _indir_mu; /* the indirect window is a multi-step sequence */
  unsigned _rx_max_wait_us = 0;
  uint8_t _rx_seq = 0;
  std::atomic<uint64_t> _tx_submitted{0}, _tx_failed{0};
  std::atomic<int> _tx_last_rc{0};
  std::atomic<unsigned> _io_errors{0};
  /* Count one failed transfer; the count before it (for the log limit). */
  unsigned note_io_error();
  std::atomic<int> _last_errno{0}; /* of the most recent failed CMD53 */
};

} /* namespace devourer */
