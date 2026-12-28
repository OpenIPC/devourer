#ifndef WIFI_DRIVER_H
#define WIFI_DRIVER_H

#include <memory>
#include <string>

#include "DeviceConfig.h"
#include "IRadio.h"
#include "logger.h"

struct libusb_device_handle;
struct libusb_context;

namespace devourer {
class UsbDeviceLock;
class PcieTransport;
class SdioTransport;
}

class WiFiDriver {
  Logger_t _logger;

public:
  explicit WiFiDriver(Logger_t logger);

  /* Constructs the right device for the chip behind `dev_handle`:
   * RtlJaguarDevice for Jaguar wave-1 (8812/8811/8821/8814AU), the later
   * Jaguar/Kestrel backends, or the dedicated RTL8733B backend. Returns the
   * common IRadio interface. See CreateRadio() for dispatch rules.
   *
   * `usb_lock` is the exclusive per-adapter lock. Pass the one returned by
   * devourer::claim_interface_then_reset (the recommended open path) so it is
   * held for the device lifetime and not re-acquired. When null (a caller that
   * opened/claimed the handle itself), CreateRadio acquires its own as a
   * best-effort second gate, and returns nullptr if the adapter is already in
   * use.
   *
   * `cfg` is the construction-time configuration (see DeviceConfig.h); the
   * default gives stock behaviour. Fixed for the device's lifetime. */
  std::unique_ptr<IRadio>
  CreateRadio(libusb_device_handle *dev_handle,
                  libusb_context *ctx = nullptr,
                  std::shared_ptr<devourer::UsbDeviceLock> usb_lock = nullptr,
                  const devourer::DeviceConfig &cfg = {});

#if defined(DEVOURER_HAVE_PCIE)
  /* PCIe counterpart (DEVOURER_PCIE=ON, Linux/vfio only). The caller owns
   * vfio, mirroring the USB doctrine: open the transport first —
   * devourer::PcieTransport::Open("0000:01:00.0", logger) is the recommended
   * path (the device must be bound to vfio-pci, see tests/pcie_vfio_bind.sh) —
   * then hand it in here. Dispatch: the PCI device id first (10ec:c852 =
   * RTL8852CE on the Kestrel HAL), then SYS_CFG2 over MMIO (chip-id 0x09 =
   * RTL8821CE on the Jaguar2 HAL); anything else logs and returns nullptr
   * (same contract as an unsupported chip on USB). No UsbDeviceLock: a vfio
   * device fd is exclusive by construction (a second open fails). */
  std::unique_ptr<IRadio>
  CreateRadioPcie(std::shared_ptr<devourer::PcieTransport> transport,
                      const devourer::DeviceConfig &cfg = {});
#endif

#if defined(DEVOURER_HAVE_MT7921)
  /* MediaTek MT7921 / MT7922 over PCIe (DEVOURER_MT7921=ON, Linux/vfio only).
   * By address, not by transport: PcieTransport is the Realtek one (BAR2, a
   * Realtek ring engine), so this backend opens vfio itself, at Init/InitWrite,
   * and lets go of it at Stop. The card must be bound to vfio-pci by then
   * (tests/pcie_vfio_bind.sh). nullptr when the card at `bdf` is something else:
   * a caller asks here first and then goes to CreateRadioPcie. */
  std::unique_ptr<IRadio>
  CreateRadioMt7921(const std::string &bdf,
                    const devourer::DeviceConfig &cfg = {});
#endif

#if defined(DEVOURER_HAVE_SDIO)
  /* SDIO counterpart (DEVOURER_SDIO=ON, Linux only). The caller owns the SDIO
   * function the same way it owns libusb or vfio: bind it to the
   * devourer_sdio shim (kmod/devourer_sdio/, tests/sdio_shim_bind.sh), open
   * devourer::SdioTransport::Open("/dev/devourer_sdio0", logger), and hand
   * the transport in. Dispatch is on SYS_CFG2 (chip-id 0x16 = RTL8733BS on
   * the RTL8733B HAL); anything else logs and returns nullptr. The shim
   * allows one opener, so no advisory lock is needed. */
  std::unique_ptr<IRadio>
  CreateRadioSdio(std::shared_ptr<devourer::SdioTransport> transport,
                  const devourer::DeviceConfig &cfg = {});
#endif
};

#endif /* WIFI_DRIVER_H */
