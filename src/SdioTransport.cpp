#include "SdioTransport.h"

#include <cerrno>
#include <cstring>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "../kmod/devourer_sdio/devourer_sdio_uapi.h"

namespace devourer {
namespace {

/* SDIO-local registers (halmac_reg2.h), as local offsets. */
constexpr uint32_t kLocalHimr = 0x0014;
constexpr uint32_t kLocalHisr = 0x0018; /* + RX_REQ_LEN at 0x001c */
constexpr uint32_t kLocalIndirCfg = 0x0040;
constexpr uint32_t kLocalIndirData = 0x0044;

constexpr uint32_t kHisrRxRequest = 1u << 0;

/* The vendor's largest single TX write (SDIO_TX_MAX_SIZE_87XX) and RX read
 * (MAX_RECVBUF_SZ = the 16 KiB RX FIFO). */
constexpr size_t kTxMaxBytes = 31744;
constexpr size_t kRxMaxBytes = 16384;

/* MMC_TIMING_UHS_SDR12..MMC_TIMING_UHS_DDR50 (include/linux/mmc/host.h): the
 * range the vendor driver calls sd3_bus_mode. */
constexpr uint32_t kTimingUhsFirst = 3, kTimingUhsLast = 7;

} /* namespace */

namespace {
thread_local uint64_t t_io_errors = 0;
}

unsigned SdioTransport::note_io_error() {
  ++t_io_errors;
  return _io_errors.fetch_add(1);
}

uint64_t SdioTransport::io_errors_thread() const { return t_io_errors; }

std::shared_ptr<SdioTransport> SdioTransport::Open(const std::string &path,
                                                   Logger_t logger) {
  const int fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
  if (fd < 0) {
    logger->error("SDIO: cannot open {}: {} (is the devourer_sdio shim loaded "
                  "and bound to the function?)",
                  path, std::strerror(errno));
    return nullptr;
  }
  dvr_sdio_info info{};
  if (::ioctl(fd, DVR_SDIO_IOC_INFO, &info) != 0) {
    logger->error("SDIO: {} is not a devourer_sdio device: {}", path,
                  std::strerror(errno));
    ::close(fd);
    return nullptr;
  }
  if (info.abi_version != DVR_SDIO_ABI_VERSION) {
    logger->error("SDIO: shim ABI {} != library ABI {} — rebuild the module",
                  info.abi_version, DVR_SDIO_ABI_VERSION);
    ::close(fd);
    return nullptr;
  }
  auto t = std::shared_ptr<SdioTransport>(
      new SdioTransport(fd, path, std::move(logger)));
  t->_info.valid = true;
  t->_info.vendor = info.vendor;
  t->_info.device = info.device;
  t->_info.block_size = info.cur_blksize;
  t->_info.clock_hz = info.clock_hz;
  t->_info.uhs = info.timing >= kTimingUhsFirst && info.timing <= kTimingUhsLast;
  t->_logger->info("SDIO: {} {:04x}:{:04x} fn{} block {} clock {} Hz timing {}",
                   path, info.vendor, info.device, info.func_num,
                   info.cur_blksize, info.clock_hz, info.timing);
  return t;
}

SdioTransport::SdioTransport(int fd, std::string path, Logger_t logger)
    : _fd(fd), _path(std::move(path)), _logger(std::move(logger)) {}

SdioTransport::~SdioTransport() {
  if (_fd >= 0)
    ::close(_fd);
}

bool SdioTransport::cmd52(uint32_t addr, bool write, uint8_t &val) {
  dvr_sdio_cmd52 c{};
  c.addr = addr;
  c.fn = 1;
  c.write = write ? 1 : 0;
  c.val = val;
  ++_xfers;
  if (::ioctl(_fd, DVR_SDIO_IOC_CMD52, &c) != 0) {
    if (note_io_error() < 16)
      _logger->error("SDIO: CMD52 {} 0x{:05x} failed: {}",
                     write ? "write" : "read", addr, std::strerror(errno));
    return false;
  }
  if (!write)
    val = c.val;
  return true;
}

bool SdioTransport::cmd53(uint32_t addr, bool write, uint8_t *buf, size_t len) {
  dvr_sdio_cmd53 c{};
  c.addr = addr;
  c.len = static_cast<uint32_t>(len);
  c.flags = write ? DVR_SDIO_F_WRITE : 0;
  c.buf = reinterpret_cast<uintptr_t>(buf);
  ++_xfers;
  if (::ioctl(_fd, DVR_SDIO_IOC_CMD53, &c) != 0) {
    _last_errno.store(errno);
    if (note_io_error() < 16)
      _logger->error("SDIO: CMD53 {} 0x{:05x} len {} failed: {}",
                     write ? "write" : "read", addr, len,
                     std::strerror(_last_errno.load()));
    return false;
  }
  return true;
}

uint8_t SdioTransport::cmd52_r(uint32_t addr) {
  uint8_t v = 0;
  cmd52(addr, false, v);
  return v;
}

bool SdioTransport::cmd52_w(uint32_t addr, uint8_t v) {
  return cmd52(addr, true, v);
}

uint8_t SdioTransport::indir_r8(uint16_t reg) {
  std::lock_guard<std::mutex> lock(_indir_mu);
  /* 0x10250040[15:0] address, [17:16] size, [18] write, [19] read, [20]
   * ready. The size bits are forced to 3 for the read and restored after, as
   * the vendor does to keep a concurrent chip-side page-0 write from turning
   * the read into a write. */
  cmd52_w(kLocalIndirCfg, static_cast<uint8_t>(reg));
  cmd52_w(kLocalIndirCfg + 1, static_cast<uint8_t>(reg >> 8));
  const uint8_t saved = cmd52_r(kLocalIndirCfg + 2);
  cmd52_w(kLocalIndirCfg + 2, 0x03);
  cmd52_w(kLocalIndirCfg + 2, 0x03 | (1u << 3) | (1u << 4));
  uint8_t st = 0;
  for (unsigned n = 50; n != 0; --n) {
    st = cmd52_r(kLocalIndirCfg + 2);
    if (st & (1u << 4))
      break;
  }
  if (!(st & (1u << 4)) && note_io_error() < 16)
    _logger->error("SDIO: indirect read of 0x{:04x} never became ready", reg);
  const uint8_t value = cmd52_r(kLocalIndirData);
  const uint8_t now = cmd52_r(kLocalIndirCfg + 2);
  cmd52_w(kLocalIndirCfg + 2,
          static_cast<uint8_t>((now & 0xfc) | (saved & 0x03)));
  return value;
}

bool SdioTransport::indir_w(uint16_t reg, uint32_t val, unsigned size) {
  std::lock_guard<std::mutex> lock(_indir_mu);
  bool ok = cmd52_w(kLocalIndirCfg, static_cast<uint8_t>(reg));
  ok &= cmd52_w(kLocalIndirCfg + 1, static_cast<uint8_t>(reg >> 8));
  for (unsigned i = 0; i < size; ++i)
    ok &= cmd52_w(kLocalIndirData + i, static_cast<uint8_t>(val >> (8 * i)));
  const uint8_t size_bits = size == 1 ? 0 : (size == 2 ? 0x01 : 0x02);
  ok &= cmd52_w(kLocalIndirCfg + 2,
                static_cast<uint8_t>(size_bits | (1u << 2) | (1u << 4)));
  uint8_t st = 0;
  for (unsigned n = 50; n != 0; --n) {
    st = cmd52_r(kLocalIndirCfg + 2);
    if (st & (1u << 4))
      break;
  }
  if (!(st & (1u << 4))) {
    if (note_io_error() < 16)
      _logger->error("SDIO: indirect write of 0x{:04x} never became ready",
                     reg);
    return false;
  }
  return ok;
}

uint32_t SdioTransport::indir53_r(uint16_t reg) {
  std::lock_guard<std::mutex> lock(_indir_mu);
  uint8_t cfg[4] = {static_cast<uint8_t>(reg), static_cast<uint8_t>(reg >> 8),
                    static_cast<uint8_t>((1u << 3) | (1u << 4)), 0};
  if (!cmd53(kLocalIndirCfg, true, cfg, sizeof(cfg)))
    return 0;
  /* One read covers the status byte (cfg + 2) and the data dword (cfg + 4). */
  uint8_t st[8] = {};
  for (unsigned n = 50; n != 0; --n) {
    if (!cmd53(kLocalIndirCfg + 2, false, st, sizeof(st)))
      return 0;
    if (st[0] & (1u << 4))
      break;
  }
  if (!(st[0] & (1u << 4))) {
    /* The window holds whatever the access before left there: 0, as for a
     * failed transfer, not that. */
    if (note_io_error() < 16)
      _logger->error("SDIO: indirect read of 0x{:04x} never became ready",
                     reg);
    return 0;
  }
  return static_cast<uint32_t>(st[2]) | (static_cast<uint32_t>(st[3]) << 8) |
         (static_cast<uint32_t>(st[4]) << 16) |
         (static_cast<uint32_t>(st[5]) << 24);
}

bool SdioTransport::indir53_w(uint16_t reg, uint32_t val, unsigned size) {
  std::lock_guard<std::mutex> lock(_indir_mu);
  uint8_t data[4] = {static_cast<uint8_t>(val), static_cast<uint8_t>(val >> 8),
                     static_cast<uint8_t>(val >> 16),
                     static_cast<uint8_t>(val >> 24)};
  const uint8_t size_bits = size == 1 ? 0 : (size == 2 ? 0x01 : 0x02);
  uint8_t cfg[4] = {static_cast<uint8_t>(reg), static_cast<uint8_t>(reg >> 8),
                    static_cast<uint8_t>(size_bits | (1u << 2) | (1u << 4)), 0};
  /* The cfg write is what commits the data window to the register: not
   * after a data transfer that failed. */
  if (!cmd53(kLocalIndirData, true, data, sizeof(data)))
    return false;
  if (!cmd53(kLocalIndirCfg, true, cfg, sizeof(cfg)))
    return false;
  uint8_t st = 0;
  for (unsigned n = 50; n != 0; --n) {
    st = cmd52_r(kLocalIndirCfg + 2);
    if (st & (1u << 4))
      break;
  }
  if (!(st & (1u << 4))) {
    if (note_io_error() < 16)
      _logger->error("SDIO: indirect write of 0x{:04x} never became ready",
                     reg);
    return false;
  }
  return true;
}

/* ---- 16-bit register plane (reg_{r,w}{8,16,32}_sdio_8733b; with
 * set_mac_reg_indirect, reg_{r,w}{8,16,32}_sdio_8821c) ---- */

uint8_t SdioTransport::read8(uint16_t reg) {
  if (!_mac_on.load())
    return indir_r8(reg);
  if (_indir_always.load())
    return static_cast<uint8_t>(indir53_r(reg));
  uint8_t v = 0;
  cmd53(sdio_addr::mac_reg(reg), false, &v, 1);
  return v;
}

bool SdioTransport::write8(uint16_t reg, uint8_t v) {
  if (!_mac_on.load())
    return indir_w(reg, v, 1);
  if (_indir_always.load())
    return indir53_w(reg, v, 1);
  return cmd52_w(sdio_addr::mac_reg(reg), v);
}

uint16_t SdioTransport::read16(uint16_t reg) {
  uint8_t b[2] = {0, 0};
  if (!_mac_on.load()) {
    b[0] = indir_r8(reg);
    b[1] = indir_r8(static_cast<uint16_t>(reg + 1));
  } else if (_indir_always.load()) {
    if (reg & 1u)
      return static_cast<uint16_t>(
          (indir53_r(reg) & 0xffu) |
          ((indir53_r(static_cast<uint16_t>(reg + 1)) & 0xffu) << 8));
    return static_cast<uint16_t>(indir53_r(reg));
  } else if (reg & 1u) {
    cmd53(sdio_addr::mac_reg(reg), false, &b[0], 1);
    cmd53(sdio_addr::mac_reg(static_cast<uint16_t>(reg + 1)), false, &b[1], 1);
  } else {
    cmd53(sdio_addr::mac_reg(reg), false, b, 2);
  }
  return static_cast<uint16_t>(b[0] | (b[1] << 8));
}

bool SdioTransport::write16(uint16_t reg, uint16_t v) {
  if (_indir_always.load()) {
    const bool on = _mac_on.load();
    if (!(reg & 1u))
      return on ? indir53_w(reg, v, 2) : indir_w(reg, v, 2);
    bool ok = true;
    for (unsigned i = 0; i < 2; ++i) {
      const uint16_t r = static_cast<uint16_t>(reg + i);
      const uint8_t b = static_cast<uint8_t>(v >> (8 * i));
      ok &= on ? indir53_w(r, b, 1) : indir_w(r, b, 1);
    }
    return ok;
  }
  if (reg & 1u) {
    /* Unaligned: two direct CMD52 writes in either power state. */
    bool ok = cmd52_w(sdio_addr::mac_reg(reg), static_cast<uint8_t>(v));
    ok &= cmd52_w(sdio_addr::mac_reg(static_cast<uint16_t>(reg + 1)),
                  static_cast<uint8_t>(v >> 8));
    return ok;
  }
  if (!_mac_on.load())
    return indir_w(reg, v, 2);
  uint8_t b[2] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8)};
  return cmd53(sdio_addr::mac_reg(reg), true, b, 2);
}

uint32_t SdioTransport::read32(uint16_t reg) {
  uint8_t b[4] = {0, 0, 0, 0};
  if (!_mac_on.load()) {
    for (unsigned i = 0; i < 4; ++i)
      b[i] = indir_r8(static_cast<uint16_t>(reg + i));
  } else if (_indir_always.load()) {
    if (!(reg & 3u))
      return indir53_r(reg);
    uint32_t v = 0;
    for (unsigned i = 0; i < 4; ++i)
      v |= (indir53_r(static_cast<uint16_t>(reg + i)) & 0xffu) << (8 * i);
    return v;
  } else if (reg & 3u) {
    for (unsigned i = 0; i < 4; ++i)
      cmd53(sdio_addr::mac_reg(static_cast<uint16_t>(reg + i)), false, &b[i],
            1);
  } else {
    cmd53(sdio_addr::mac_reg(reg), false, b, 4);
  }
  return static_cast<uint32_t>(b[0]) | (static_cast<uint32_t>(b[1]) << 8) |
         (static_cast<uint32_t>(b[2]) << 16) |
         (static_cast<uint32_t>(b[3]) << 24);
}

bool SdioTransport::write32(uint16_t reg, uint32_t v) {
  if (_indir_always.load()) {
    const bool on = _mac_on.load();
    if (!(reg & 3u))
      return on ? indir53_w(reg, v, 4) : indir_w(reg, v, 4);
    bool ok = true;
    for (unsigned i = 0; i < 4; ++i) {
      const uint16_t r = static_cast<uint16_t>(reg + i);
      const uint8_t b = static_cast<uint8_t>(v >> (8 * i));
      ok &= on ? indir53_w(r, b, 1) : indir_w(r, b, 1);
    }
    return ok;
  }
  if (reg & 3u) {
    bool ok = true;
    for (unsigned i = 0; i < 4; ++i)
      ok &= cmd52_w(sdio_addr::mac_reg(static_cast<uint16_t>(reg + i)),
                    static_cast<uint8_t>(v >> (8 * i)));
    return ok;
  }
  if (!_mac_on.load())
    return indir_w(reg, v, 4);
  uint8_t b[4] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8),
                  static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 24)};
  return cmd53(sdio_addr::mac_reg(reg), true, b, 4);
}

bool SdioTransport::write_bytes(uint16_t reg, const uint8_t *p, size_t n) {
  if (_indir_always.load()) {
    bool ok = true;
    for (size_t i = 0; i < n; ++i)
      ok &= write8(static_cast<uint16_t>(reg + i), p[i]);
    return ok;
  }
  if (!_mac_on.load()) {
    bool ok = true;
    for (size_t i = 0; i < n; ++i)
      ok &= indir_w(static_cast<uint16_t>(reg + i), p[i], 1);
    return ok;
  }
  std::vector<uint8_t> copy(p, p + n);
  return cmd53(sdio_addr::mac_reg(reg), true, copy.data(), n);
}

/* ---- vendor-domain (wide) accessors ---- */

uint8_t SdioTransport::read8_wide(uint32_t addr) {
  if ((addr & 0xffff0000u) == 0)
    return read8(static_cast<uint16_t>(addr));
  uint32_t a = 0;
  if (!sdio_addr::from_domain(addr, a))
    return 0xff;
  return cmd52_r(a);
}

bool SdioTransport::write8_wide(uint32_t addr, uint8_t v) {
  if ((addr & 0xffff0000u) == 0)
    return write8(static_cast<uint16_t>(addr), v);
  uint32_t a = 0;
  if (!sdio_addr::from_domain(addr, a))
    return false;
  return cmd52_w(a, v);
}

uint32_t SdioTransport::read32_wide(uint32_t addr) {
  if ((addr & 0xffff0000u) != kSdioLocalBase)
    return read32(static_cast<uint16_t>(addr));
  const uint32_t a = sdio_addr::local_reg(addr);
  uint8_t b[4] = {0, 0, 0, 0};
  if (!_mac_on.load() || (a & 3u)) {
    for (unsigned i = 0; i < 4; ++i)
      b[i] = cmd52_r(a + i);
  } else {
    cmd53(a, false, b, 4);
  }
  return static_cast<uint32_t>(b[0]) | (static_cast<uint32_t>(b[1]) << 8) |
         (static_cast<uint32_t>(b[2]) << 16) |
         (static_cast<uint32_t>(b[3]) << 24);
}

bool SdioTransport::write32_wide(uint32_t addr, uint32_t v) {
  if ((addr & 0xffff0000u) != kSdioLocalBase)
    return write32(static_cast<uint16_t>(addr), v);
  const uint32_t a = sdio_addr::local_reg(addr);
  uint8_t b[4] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8),
                  static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 24)};
  if (!_mac_on.load() || (a & 3u)) {
    bool ok = true;
    for (unsigned i = 0; i < 4; ++i)
      ok &= cmd52_w(a + i, b[i]);
    return ok;
  }
  return cmd53(a, true, b, 4);
}

bool SdioTransport::read_bytes_wide(uint32_t addr, uint8_t *p, size_t n) {
  uint32_t a = 0;
  if (!sdio_addr::from_domain(addr, a) || n == 0)
    return false;
  if (!_mac_on.load()) {
    /* CMD53 is not available with the MAC off (sdio_reg_rn_87xx refuses);
     * the local block still answers CMD52. */
    if ((addr & 0xffff0000u) != kSdioLocalBase)
      return false;
    bool ok = true;
    for (size_t i = 0; i < n; ++i)
      ok &= cmd52(a + static_cast<uint32_t>(i), false, p[i]);
    return ok;
  }
  return cmd53(a, false, p, n);
}

/* ---- frame plane ---- */

int SdioTransport::tx_sync(uint8_t ep, uint8_t *buf, size_t len,
                           int /*timeout_ms*/) {
  if (ep < kSdioTxFifoHigh || ep > kSdioTxFifoExtra || len == 0 ||
      len > kTxMaxBytes) {
    _tx_failed.fetch_add(1);
    _tx_last_rc.store(-EINVAL);
    return -EINVAL;
  }
  /* The length the chip is told is the 4-byte-rounded frame; the bytes put
   * on the bus are that, padded to whole blocks when longer than one
   * (rtl8733bs_write_port). */
  const size_t len4 = (len + 3) & ~static_cast<size_t>(3);
  const size_t wire = sdio_addr::align_cmd53(len4, _info.block_size);
  _tx_submitted.fetch_add(1);
  bool ok;
  if (wire == len) {
    ok = cmd53(sdio_addr::tx_fifo(ep, len), true, buf, len);
  } else {
    std::vector<uint8_t> padded(wire, 0);
    std::memcpy(padded.data(), buf, len);
    ok = cmd53(sdio_addr::tx_fifo(ep, len), true, padded.data(), wire);
  }
  if (!ok) {
    _tx_failed.fetch_add(1);
    _tx_last_rc.store(-_last_errno.load());
    return -EIO;
  }
  return static_cast<int>(len);
}

TxStats SdioTransport::tx_stats() const {
  TxStats s;
  s.submitted = _tx_submitted.load();
  s.failed = _tx_failed.load();
  s.last_error_rc = _tx_last_rc.load();
  return s;
}

void SdioTransport::rx_loop(
    int /*buf_size*/, int /*n_xfers*/,
    const std::function<void(const uint8_t *, int)> &on_data,
    const std::function<bool()> &should_stop) {
  /* The interrupt handler in the shim quenches the card by zeroing HIMR
   * (the SDIO interrupt is level-triggered); this loop services the cause
   * and writes the mask back. */
  dvr_sdio_irq_cfg cfg{};
  cfg.addr = kLocalHimr;
  cfg.len = 4;
  const bool have_irq = ::ioctl(_fd, DVR_SDIO_IOC_IRQ_CFG, &cfg) == 0;
  if (!have_irq)
    _logger->warn("SDIO: card interrupt unavailable ({}); polling",
                  std::strerror(errno));

  const uint32_t himr = kHisrRxRequest;
  write32_wide(kSdioLocalBase | kLocalHimr, have_irq ? himr : 0);

  /* Upper bound on one wait: the interrupt normally ends it early. Without
   * the interrupt this is the poll period. */
  unsigned wait_ms = have_irq ? 20 : 1;
  if (_rx_max_wait_us != 0 && _rx_max_wait_us / 1000 < wait_ms)
    wait_ms = _rx_max_wait_us / 1000 ? _rx_max_wait_us / 1000 : 1;

  std::vector<uint8_t> buf(
      sdio_addr::align_cmd53(kRxMaxBytes, _info.block_size));
  uint64_t oversize = 0;

  while (!should_stop()) {
    bool fired = false;
    if (have_irq) {
      dvr_sdio_irq_wait w{};
      w.timeout_ms = wait_ms;
      if (::ioctl(_fd, DVR_SDIO_IOC_IRQ_WAIT, &w) != 0) {
        if (errno == EINTR)
          continue;
        _logger->error("SDIO: interrupt wait failed: {}", std::strerror(errno));
        break;
      }
      fired = w.fired != 0;
    } else {
      ::usleep(wait_ms * 1000);
    }

    /* Drain: HISR (4) + RX_REQ_LEN (4) in one read, then the FIFO, until the
     * chip reports nothing pending (sd_int_dpc). */
    for (;;) {
      uint8_t st[8] = {};
      if (!cmd53(kLocalHisr, false, st, sizeof(st)))
        break;
      const uint32_t hisr = static_cast<uint32_t>(st[0]) |
                            (static_cast<uint32_t>(st[1]) << 8) |
                            (static_cast<uint32_t>(st[2]) << 16) |
                            (static_cast<uint32_t>(st[3]) << 24);
      const size_t rx_len = static_cast<size_t>(st[4]) |
                            (static_cast<size_t>(st[5]) << 8);
      if (!(hisr & kHisrRxRequest) || rx_len == 0)
        break;
      if (rx_len > kRxMaxBytes) {
        if (oversize++ < 4)
          _logger->error("SDIO RX: chip reports {} bytes pending, above the "
                         "{}-byte FIFO — dropping the read",
                         rx_len, kRxMaxBytes);
        break;
      }
      const size_t read_len = sdio_addr::align_cmd53(
          (rx_len + 3) & ~static_cast<size_t>(3), _info.block_size);
      if (!cmd53(sdio_addr::rx_fifo(_rx_seq++), false, buf.data(), read_len))
        break;
      on_data(buf.data(), static_cast<int>(rx_len));
      if (should_stop())
        break;
    }
    if (fired)
      write32_wide(kSdioLocalBase | kLocalHimr, himr);
  }

  write32_wide(kSdioLocalBase | kLocalHimr, 0);
  if (have_irq) {
    dvr_sdio_irq_cfg off{};
    ::ioctl(_fd, DVR_SDIO_IOC_IRQ_CFG, &off);
  }
}

} /* namespace devourer */
