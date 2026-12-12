#ifndef DEVOURER_KESTREL_USB3_SWITCH_H
#define DEVOURER_KESTREL_USB3_SWITCH_H

#include <memory>
#include <string>

#include "logger.h"

struct libusb_device_handle;
struct libusb_context;

namespace devourer {

class UsbDeviceLock;

/* Opt-in: move a Kestrel 8852C (RTL8852CU / RTL8832CU) that enumerated at USB
 * 2.0 high speed onto USB 3. On the adapter measured, the chip came up at
 * USB 2 in a USB 3 port and stayed there until a driver asked it to switch
 * (the vendor driver does, behind its rtw_switch_usb_mode option, default
 * off). At USB 2 each register access cost ~375 us against ~28 us at USB 3
 * (docs/8852c-quirks.md has the measurement and its limits).
 *
 * Call it on a handle claim_interface_reset_reopen() has just claimed, before
 * CreateRadio. In order:
 *  - Returns 0, handle untouched, unless the device is an 8852C at high
 *    speed with a port path, and the bus could be listed.
 *  - Writes the vendor's switch bytes (R_AX_PAD_CTRL2, no firmware needed)
 *    and waits for the device to drop off the bus. A write that fails without
 *    the device leaving returns that error, handle and lock untouched; a
 *    switch the chip does not act on returns 0 the same way.
 *  - Releases the interface, the handle and `out_lock`, then waits for a
 *    device it can prove is this one: the same VID:PID at a bus+port path no
 *    device held before the switch (or the old path, once it emptied), the
 *    same serial string, and the switch delay just written still in
 *    PAD_CTRL2 — a chip that was not switched reads its power-on value
 *    there. Two such candidates at once fail closed.
 *  - Claims the proven device without a reset; a claim that fails because
 *    the device is still settling is retried inside the timeout.
 *
 * On success `handle` and `out_lock` hold the new handle and lock. Returns a
 * libusb error otherwise; after the device left, `handle` is then nullptr. A
 * device that comes back at USB 2 (no SuperSpeed lines on that port or
 * cable) is taken, with a warning. Know before turning it on: the vendor
 * driver switches back DOWN to USB 2 while it scans 2.4 GHz or runs
 * Bluetooth, because a USB 3 link radiates in that band. */
int kestrel_usb3_switch_reopen(libusb_context *ctx,
                               libusb_device_handle *&handle,
                               const Logger_t &logger,
                               std::shared_ptr<UsbDeviceLock> &out_lock,
                               const std::string &lock_dir = {},
                               unsigned reopen_timeout_ms = 10000);

} // namespace devourer

#endif /* DEVOURER_KESTREL_USB3_SWITCH_H */
