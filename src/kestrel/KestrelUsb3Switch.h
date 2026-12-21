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
 *    speed with a port path, and the bus could be listed. On Linux the
 *    kernel must also pair the port with a SuperSpeed one (the sysfs `peer`
 *    link); no link, or no readable sysfs, means no switch.
 *  - Writes the vendor's switch bytes (R_AX_PAD_CTRL2, no firmware needed)
 *    and waits for the device to drop off the bus. A write that fails without
 *    the device leaving returns that error, handle and lock untouched; a
 *    switch the chip does not act on returns 0 the same way.
 *  - Releases the interface, the handle and `out_lock`, then waits for a
 *    device that matches this one: the same VID:PID at a bus+port path no
 *    device held before the switch (or the old path, once it emptied), the
 *    same serial string, and the switch delay just written still in
 *    PAD_CTRL2 — a chip that was not switched reads its power-on value
 *    there. Two such candidates at once fail closed.
 *  - Claims the matching device without a reset; a claim that fails because
 *    the device is still settling is retried inside the timeout.
 *
 * On success `handle` and `out_lock` hold the new handle and lock. Returns a
 * libusb error otherwise; after the device left, `handle` is then nullptr.
 *
 * Know before turning it on:
 *  - A failed switch can lose the adapter until it loses power. On one Linux
 *    host whose SuperSpeed hub above the adapter was unusable, a TX50UH left
 *    the bus and never came back: this call timed out, cycling hub port power
 *    with uhubctl did not recover it, and it needs a physical replug.
 *    In one test on that same port after replugging, the Linux check found
 *    no SuperSpeed peer and refused the switch. The adapter kept receiving
 *    at USB 2. On Linux, allowing a switch on a paired port and returning
 *    at SuperSpeed remain untested (docs/8852c-quirks.md). The check cannot
 *    detect a bad cable or a later link failure. Other platforms lack it.
 *  - A device that comes back at USB 2 is taken, with a warning, but that
 *    comeback has not been observed on any port. Do not rely on it as a
 *    fallback.
 *  - Do not switch two adapters of the same model at the same time, from one
 *    process or several. The delay byte is the same on every switched chip
 *    and serials can repeat (two TX50UHs both read 00e04c000001), so neither
 *    check separates them: a call can fail as ambiguous or claim the other
 *    adapter.
 *  - The vendor driver switches back DOWN to USB 2 while it scans 2.4 GHz or
 *    runs Bluetooth, because a USB 3 link radiates in that band. */
int kestrel_usb3_switch_reopen(libusb_context *ctx,
                               libusb_device_handle *&handle,
                               const Logger_t &logger,
                               std::shared_ptr<UsbDeviceLock> &out_lock,
                               const std::string &lock_dir = {},
                               unsigned reopen_timeout_ms = 10000);

} // namespace devourer

#endif /* DEVOURER_KESTREL_USB3_SWITCH_H */
