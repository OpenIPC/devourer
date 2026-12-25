#ifndef DEVOURER_USB3_SWITCH_H
#define DEVOURER_USB3_SWITCH_H

#include <cstdint>
#include <memory>
#include <string>

#include "logger.h"

struct libusb_device_handle;
struct libusb_context;

namespace devourer {

class UsbDeviceLock;

/* What the USB 2 -> USB 3 switches of the 8852C and the 8822B share: the
 * checks before it, the wait for the device to leave, and finding, claiming and
 * proving it once it is back. Callers use the per-chip functions
 * (kestrel/KestrelUsb3Switch.h, jaguar2/Jaguar2Usb3Switch.h), whose headers have
 * the contract; those check that the chip is theirs and bring its writes. */
namespace usb3_switch {

struct WriteResult {
  bool switched; /* the write that makes the device leave was sent */
  int rc;        /* 0, or a libusb error: of that write if `switched` (it can fail
                  * just because the device is leaving), else of what stopped it */
};

struct Chip {
  const char *name;                             /* for the log */
  uint8_t delay;                                /* what `write` puts in PAD_CTRL2[15:8]; read back
                                                 * to tell the switched chip from another one */
  WriteResult (*write)(libusb_device_handle *); /* the chip's register writes */
  /* Asked last before `write`: false = leave the chip alone (it logs why).
   * nullptr = nothing to ask. */
  bool (*allowed)(libusb_device_handle *, const Logger_t &) = nullptr;
};

/* Where Linux lists the USB devices; only the self-test points it elsewhere. */
extern const char *g_sysfs_usb_devices;

int switch_reopen(libusb_context *ctx, libusb_device_handle *&handle,
                  const Logger_t &logger,
                  std::shared_ptr<UsbDeviceLock> &out_lock,
                  const std::string &lock_dir, unsigned reopen_timeout_ms,
                  const Chip &chip);

} // namespace usb3_switch
} // namespace devourer

#endif /* DEVOURER_USB3_SWITCH_H */
