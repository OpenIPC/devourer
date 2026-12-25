#include "KestrelUsb3Switch.h"

#include "KestrelUsbIds.h"
#include "MacRegAx.h"
#include "Usb3Switch.h"

#if defined(__ANDROID__) || defined(_MSC_VER) || defined(__APPLE__)
#include <libusb.h>
#else
#include <libusb-1.0/libusb.h>
#endif

namespace devourer {

namespace {

namespace r = kestrel::reg;

int write8(libusb_device_handle *h, uint16_t reg, uint8_t v) {
  const int rc = libusb_control_transfer(h, 0x40 /* REALTEK_USB_VENQT_WRITE */, 5,
                                         reg, 0, &v, 1, 500);
  return rc == 1 ? 0 : rc < 0 ? rc : LIBUSB_ERROR_IO;
}

usb3_switch::WriteResult write_switch(libusb_device_handle *h) {
  if (const int rc = write8(h, r::R_AX_PAD_CTRL2 + 1, r::USB_SWITCH_DELAY))
    return {false, rc};
  return {true, write8(h, r::R_AX_PAD_CTRL2 + 2, r::U2SWITCHU3)};
}

} // namespace

int kestrel_usb3_switch_reopen(libusb_context *ctx,
                               libusb_device_handle *&handle,
                               const Logger_t &logger,
                               std::shared_ptr<UsbDeviceLock> &out_lock,
                               const std::string &lock_dir,
                               unsigned reopen_timeout_ms) {
  if (handle == nullptr)
    return LIBUSB_ERROR_NO_DEVICE;
  libusb_device_descriptor d{};
  if (libusb_get_device_descriptor(libusb_get_device(handle), &d) != 0)
    return 0;
  const auto variant = kestrel::variant_for_usb_id(d.idVendor, d.idProduct);
  if (!variant || *variant != kestrel::ChipVariant::C8852C)
    return 0;
  return usb3_switch::switch_reopen(ctx, handle, logger, out_lock, lock_dir,
                                    reopen_timeout_ms,
                                    {"Kestrel", r::USB_SWITCH_DELAY, write_switch});
}

} // namespace devourer
