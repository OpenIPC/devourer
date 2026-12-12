#ifndef DEVOURER_USB_OPEN_H
#define DEVOURER_USB_OPEN_H

#include <memory>
#include <string>

#include "logger.h"

struct libusb_device_handle;
struct libusb_context;

namespace devourer {

class UsbDeviceLock;

/* Return the vendor Wi-Fi interface that owns bulk IN and OUT endpoints. This
 * must run before claim_interface_then_reset(): composite RTL8822BU adapters
 * expose Bluetooth on interfaces 0/1 and Wi-Fi on interface 2. Fall back to
 * interface 0 for legacy single-interface adapters whose descriptor does not
 * identify a vendor bulk interface. */
int find_wifi_interface(libusb_device_handle *handle);

/* Prepare an already-opened USB handle for use with the OS-friendly ordering —
 * *lock and claim before reset*:
 *
 *   1. take the advisory exclusive UsbDeviceLock (see UsbDeviceLock.h) FIRST,
 *      before touching the device. This is the cross-platform gate: on Windows
 *      (WinUSB) libusb_claim_interface is not a kernel arbitration point and
 *      does not report BUSY, so the lock — not the claim — is what turns a
 *      second devourer away there, and taking it up front means that second
 *      process resets nothing. `out_lock` receives it; the caller must keep it
 *      alive for as long as it drives the adapter (hand it to CreateRadio,
 *      which then does NOT re-acquire);
 *   2. detach an attached kernel driver on `iface`;
 *   3. set configuration 1 (a cold, never-kernel-configured chip sits in config
 *      0, where claim / bulk I/O fail with ESRCH); no-op if already set;
 *   4. libusb_claim_interface(iface) — the kernel's exclusive per-interface lock
 *      (this reports BUSY on Linux usbfs, a redundant second gate);
 *   5. only now, holding both the lock and the interface, and only if `do_reset`,
 *      libusb_reset_device() — safe, since we are the sole owner — then re-claim.
 *
 * Returns 0 on success; a libusb error code otherwise (already logged via
 * `logger`). LIBUSB_ERROR_BUSY means "adapter in use by another process" (from
 * either the lock or the claim) — the caller should close the handle and exit
 * without touching the device. On success `out_lock` holds the exclusive lock
 * (or is null if the lock could only degrade to a warning — e.g. a read-only
 * tmpdir — in which case the kernel claim still guards). `lock_dir` is the
 * lock-file directory (empty = "/tmp"; see UsbDeviceLock::try_acquire).
 *
 * `ctx` is the context `handle` was opened on. Only a MediaTek id that both
 * the MT76x0U and MT7612U tables list needs it: the reset decision for that
 * id reads MT_ASIC_VERSION (MediatekProbe.h), which pumps the context's
 * events. Without it (the default, nullptr) such an id keeps the reset, as the
 * MT7612U was validated with - and an MT76x0U behind it then gets the reset it
 * must not have: its warm bring-ups alternate fail/ok (UsbOpen.cpp). So a
 * caller that may open 7392:b711 passes `ctx`. Every in-tree caller does
 * (claim_interface_reset_reopen(), examples/, tests/), except
 * examples/chipstate, which never resets. */
int claim_interface_then_reset(libusb_device_handle *handle, int iface,
                               const Logger_t &logger, bool do_reset,
                               std::shared_ptr<UsbDeviceLock> &out_lock,
                               const std::string &lock_dir = {},
                               libusb_context *ctx = nullptr);

/* claim_interface_then_reset plus transparent recovery from the reset
 * re-enumeration: on some chips (Kestrel 35bc:xxxx) libusb_reset_device on a
 * warm adapter drops the firmware back to ROM and the device re-enumerates —
 * the handle goes stale (LIBUSB_ERROR_NOT_FOUND) and, on the way through ROM,
 * the dongle can transiently surface as its ZeroCD id (0bda:1a2b DISK). This
 * wrapper closes the stale handle, waits (bounded) for the SAME physical
 * device — bus + port path — to come back under its original VID:PID, then
 * re-opens and re-claims WITHOUT a second reset: the re-enumeration itself
 * reloaded the firmware, so its state is fresh. `handle` is replaced in place
 * on that path (the old handle is closed); `iface` is re-resolved on the new
 * handle via find_wifi_interface(). All other outcomes are exactly
 * claim_interface_then_reset() — including NOT_FOUND when `do_reset` is
 * false, which then can only be a claim failure, not a re-enumeration. `ctx`
 * must be the context `handle` was opened on. */
int claim_interface_reset_reopen(libusb_context *ctx,
                                 libusb_device_handle *&handle,
                                 const Logger_t &logger, bool do_reset,
                                 std::shared_ptr<UsbDeviceLock> &out_lock,
                                 const std::string &lock_dir = {},
                                 unsigned reopen_timeout_ms = 30000);

/* Opt-in: move a Kestrel 8852C (RTL8852CU / RTL8832CU) that enumerated at USB
 * 2.0 high speed onto USB 3. The chip comes up at USB 2 after a cold plug and
 * stays there until a driver asks it to switch (the vendor driver does,
 * behind its rtw_switch_usb_mode option); devourer otherwise never does, and
 * at USB 2 every register access is a ~375 us control transfer instead of
 * ~25 us (docs/8852c-quirks.md has the cost).
 *
 * Call it on a handle claim_interface_reset_reopen() has just claimed, before
 * CreateRadio. It writes the vendor's switch bytes (R_AX_PAD_CTRL2, no
 * firmware needed), releases the interface, the handle and `out_lock`, and
 * waits for the device to come back: the same VID:PID at a bus+port path that
 * no other adapter of that id held before the switch (a SuperSpeed link is
 * a different port, and on Linux a different bus, from its USB 2 one). The
 * new handle is claimed without a reset and replaces `handle` in place, with
 * its lock in `out_lock`. A device that returns at high speed on its old path
 * (a host or cable with no SuperSpeed lines) is taken back after a grace
 * period, with a warning.
 *
 * Returns 0 with the handle untouched when there is nothing to do: not an
 * 8852C, or a link that is not high speed (already SuperSpeed, or full speed,
 * where the vendor does not switch either). Returns a libusb error otherwise;
 * after the switch was written `handle` may then be nullptr.
 * A stance to know before turning it on: the vendor driver also switches back
 * DOWN to USB 2 while it scans 2.4 GHz or runs Bluetooth, because a USB 3 link
 * radiates in that band. */
int kestrel_usb3_switch_reopen(libusb_context *ctx,
                               libusb_device_handle *&handle,
                               const Logger_t &logger,
                               std::shared_ptr<UsbDeviceLock> &out_lock,
                               const std::string &lock_dir = {},
                               unsigned reopen_timeout_ms = 10000);

} // namespace devourer

#endif /* DEVOURER_USB_OPEN_H */
