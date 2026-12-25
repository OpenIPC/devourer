#include "Jaguar2Usb3Switch.h"

#include "AdapterHealth.h"
#include "HalJaguar2.h"
#include "RtlAdapter.h"
#include "Usb3Switch.h"

#if defined(__ANDROID__) || defined(_MSC_VER) || defined(__APPLE__)
#include <libusb.h>
#else
#include <libusb-1.0/libusb.h>
#endif

#include <chrono>
#include <cstdint>
#include <exception>
#include <thread>

namespace devourer {

namespace {

/* As the vendor's halmac_reg2.h and halmac_bit2.h; its mode mask is unshifted. */
constexpr uint16_t REG_SYS_PW_CTRL = 0x0004;
constexpr uint32_t BIT_APFM_OFFMAC = 1u << 9;
constexpr uint16_t REG_EEPROM_CTRL_8822B = 0x000A;
constexpr uint32_t BIT_AUTOLOAD_SUS_8822B = 1u << 5;
constexpr uint16_t REG_PAD_CTRL2 = 0x00C4;
constexpr uint32_t BIT_RSM_EN_V1 = 1u << 16;
constexpr uint32_t BIT_NO_PDN_CHIPOFF_V1 = 1u << 17;
constexpr uint32_t BIT_MASK_USB23_SW_MODE_V1 = 3u << 18;
constexpr uint32_t BIT_USB_MODE_U3 = 2u << 18;
constexpr uint32_t BIT_USB3_USB2_TRANSITION = 1u << 20;
constexpr uint16_t REG_SYS_CFG2 = 0x00FC;
constexpr uint16_t REG_SW_MDIO = 0x10C0;
constexpr uint8_t kSwitchDelay = 4;

/* 0, or a libusb error. `n` is 1, 2 or 4 bytes, little-endian. */
int xfer(libusb_device_handle *h, bool in, uint16_t reg, uint32_t &v, uint16_t n) {
  uint8_t b[4] = {static_cast<uint8_t>(v), static_cast<uint8_t>(v >> 8),
                  static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 24)};
  const int rc = libusb_control_transfer(h, in ? 0xC0 : 0x40, 5, reg, 0, b, n, 500);
  if (rc != n)
    return rc < 0 ? rc : LIBUSB_ERROR_IO;
  if (in) {
    v = 0;
    for (int i = n - 1; i >= 0; --i)
      v = v << 8 | b[i];
  }
  return 0;
}
int rd(libusb_device_handle *h, uint16_t reg, uint32_t &v, uint16_t n) {
  return xfer(h, true, reg, v, n);
}
int wr(libusb_device_handle *h, uint16_t reg, uint32_t v, uint16_t n) {
  return xfer(h, false, reg, v, n);
}

/* The registers, values and order of set_usb_mode_88xx (reference/rtl88x2bu,
 * hal/halmac/halmac_88xx/halmac_usb_88xx.c), from "Enable IO wrapper timeout" on.
 * Every write but the last leaves the device on the bus. If one of those fails,
 * PAD_CTRL2 is put back as it was: with the mode left at USB 3 the next call would
 * take the switch for tried. */
usb3_switch::WriteResult write_switch(libusb_device_handle *h) {
  uint32_t mdio3 = 0, pad = 0, pw = 0, pad_was = 0;
  bool pad_changed = false;
  int rc = rd(h, REG_SW_MDIO + 3, mdio3, 1);
  if (rc == 0)
    rc = wr(h, REG_SW_MDIO + 3, mdio3 & ~1u, 1);
  if (rc == 0)
    rc = rd(h, REG_PAD_CTRL2, pad, 4);
  if (rc == 0) {
    pad_was = pad;
    pad_changed = true;
    rc = wr(h, REG_PAD_CTRL2,
            (pad & ~BIT_MASK_USB23_SW_MODE_V1) | BIT_USB_MODE_U3 | BIT_RSM_EN_V1, 4);
  }
  if (rc == 0)
    rc = wr(h, REG_PAD_CTRL2 + 1, kSwitchDelay, 1);
  if (rc == 0)
    rc = rd(h, REG_SYS_PW_CTRL, pw, 2);
  if (rc == 0)
    rc = wr(h, REG_SYS_PW_CTRL, pw | BIT_APFM_OFFMAC, 2);
  if (rc == 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    rc = rd(h, REG_PAD_CTRL2, pad, 4);
  }
  if (rc != 0) {
    if (pad_changed)
      (void)wr(h, REG_PAD_CTRL2, pad_was, 4);
    return {false, rc};
  }
  return {true, wr(h, REG_PAD_CTRL2, pad | BIT_NO_PDN_CHIPOFF_V1, 4)};
}

/* Hal_ReadUsbModeSwitch (rtl8822b_ops.c): the board allows the switch if logical
 * 0x06 bit 7 is set in a valid map, one that starts with the id 0x8129. So a blank
 * EFUSE, which reads 0xff all over, does not. Neither does one the chip did not load
 * at power-on: rtl8822b_read_efuse leaves the map blank then. */
bool board_allows(libusb_device_handle *h, const Logger_t &logger) {
  uint32_t ctrl = 0;
  if (rd(h, REG_EEPROM_CTRL_8822B, ctrl, 1) != 0 || (ctrl & BIT_AUTOLOAD_SUS_8822B) == 0) {
    logger->warn("Jaguar2 USB3 switch: not switching, the chip does not report its "
                 "EFUSE as loaded");
    return false;
  }
  try {
    jaguar2::HalJaguar2 hal(RtlAdapter(h, logger), logger);
    const unsigned id =
        hal.efuse_logical_byte(0x00) | hal.efuse_logical_byte(0x01) << 8;
    const uint8_t v = hal.efuse_logical_byte(0x06);
    const bool valid = id == kRtlEepromId;
    if (hal.efuse_complete() && valid && (v & 0x80) != 0)
      return true;
    logger->warn("Jaguar2 USB3 switch: not switching, the board's EFUSE {}",
                 !hal.efuse_complete() ? "does not answer"
                 : !valid              ? "is blank or not valid"
                                       : "does not allow it");
  } catch (const std::exception &e) {
    logger->warn("Jaguar2 USB3 switch: not switching, the EFUSE could not be "
                 "read ({})", e.what());
  }
  return false;
}

/* The 8822B's chip-id is 0x0a, and 0x50 for a moment after power-on; an 8852A
 * reads 0x50 for good (WiFiDriver.cpp), so that has to pass first. */
bool is_8822b(libusb_device_handle *h) {
  for (int i = 0; i < 20; ++i) {
    uint32_t id = 0;
    if (rd(h, REG_SYS_CFG2, id, 1) != 0)
      return false;
    if (id != 0x50)
      return id == 0x0a;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return false;
}

} // namespace

int jaguar2_usb3_switch_reopen(libusb_context *ctx,
                               libusb_device_handle *&handle,
                               const Logger_t &logger,
                               std::shared_ptr<UsbDeviceLock> &out_lock,
                               const std::string &lock_dir,
                               unsigned reopen_timeout_ms) {
  if (handle == nullptr)
    return LIBUSB_ERROR_NO_DEVICE;
  if (!is_8822b(handle))
    return 0;
  uint32_t mode = 0, pad = 0;
  if (rd(handle, REG_SYS_CFG2 + 3, mode, 1) != 0 ||
      rd(handle, REG_PAD_CTRL2, pad, 4) != 0)
    return 0;
  if (mode == 0x20) /* runs at USB 3 */
    return 0;
  if ((pad & (BIT_MASK_USB23_SW_MODE_V1 | BIT_USB3_USB2_TRANSITION)) == 0) {
    logger->info("Jaguar2 USB3 switch: the chip does not offer it");
    return 0;
  }
  /* Not in the vendor's driver, which compares the running mode only: a switch
   * that did not take would be tried again at every start. */
  if ((pad & BIT_MASK_USB23_SW_MODE_V1) == BIT_USB_MODE_U3) {
    logger->warn("Jaguar2 USB3 switch: the chip reads as if it had been asked "
                 "already (no USB 3 on this port or cable? some come up so); "
                 "staying at USB 2. Plugging it in again may clear it");
    return 0;
  }
  return usb3_switch::switch_reopen(ctx, handle, logger, out_lock, lock_dir,
                                    reopen_timeout_ms,
                                    {"Jaguar2", kSwitchDelay, write_switch, board_allows});
}

} // namespace devourer
