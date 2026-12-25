#ifndef DEVOURER_JAGUAR2_USB3_SWITCH_H
#define DEVOURER_JAGUAR2_USB3_SWITCH_H

#include <memory>
#include <string>

#include "logger.h"

struct libusb_device_handle;
struct libusb_context;

namespace devourer {

class UsbDeviceLock;

/* Opt-in: move an RTL8822B (RTL8812BU / RTL8822BU) that enumerated at USB 2.0
 * high speed onto USB 3. The adapters seen come up at USB 2 after a plug-in, in a
 * USB 3 port too, and stay there until a driver asks them to switch, as rtw88 does
 * at probe (rtw_usb_switch_mode_new, v6.12). The register sequence is that
 * function's, without two things around it in rtw88: a write to 0x4E0 after each
 * access, and the chip set-up before it. Once switched, the chip stays at USB 3
 * until it loses power or is switched back.
 *
 * Called and behaving as kestrel_usb3_switch_reopen() (KestrelUsb3Switch.h has
 * the steps): on a handle claim_interface_reset_reopen() has just claimed, before
 * CreateRadio; returns 0 with the handle untouched when there is nothing to
 * switch, a libusb error otherwise, and `handle` is nullptr if the device left
 * and was not found again. What differs:
 *  - The chip is told by its chip-id, not by VID:PID: many brands sell it under
 *    their own ids. So another vendor's device gets a Realtek register read.
 *  - The chip says whether it can switch, and whether it was asked to already
 *    (PAD_CTRL2 USB23_SW_MODE = USB 3 while it runs at USB 2). It is left alone
 *    then, as rtw88 does. That can mean a port or cable without USB 3 lines, but a
 *    chip can also read so after a power-on (seen once, on a Mac).
 *  - The board's EFUSE has to allow it (logical 0x06 bit 7), as in rtw88. Reading
 *    that takes ~0.6 s at USB 2.
 *
 * Know before turning it on:
 *  - A failed switch may lose the adapter until it is plugged in again, as seen on
 *    the 8852C. On Linux a port without a SuperSpeed side is refused; a cable
 *    without USB 3 lines cannot be seen, and what the chip does there is not
 *    tested.
 *  - Do not switch while another of these adapters is being plugged in or
 *    switched: serials repeat (123456 on every one seen), and the delay byte that
 *    marks the switched chip is the one rtw88 writes too. So one can be taken for
 *    the other.
 *  - The adapter comes back at another bus and port. A program that selects it by
 *    those (DEVOURER_USB_BUS / DEVOURER_USB_PORT) has to use the new ones.
 *  - A USB 3 link radiates in the 2.4 GHz band.
 *
 * Tested on one 8812BU on one Linux host, straight after a plug-in too. Not
 * tested: two adapters, Windows, macOS. */
int jaguar2_usb3_switch_reopen(libusb_context *ctx,
                               libusb_device_handle *&handle,
                               const Logger_t &logger,
                               std::shared_ptr<UsbDeviceLock> &out_lock,
                               const std::string &lock_dir = {},
                               unsigned reopen_timeout_ms = 10000);

} // namespace devourer

#endif /* DEVOURER_JAGUAR2_USB3_SWITCH_H */
