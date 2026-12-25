#include "Usb3Switch.h"

#include "UsbDeviceLock.h"
#include "UsbOpen.h"
#include "UsbReenum.h"

#if defined(__ANDROID__) || defined(_MSC_VER) || defined(__APPLE__)
#include <libusb.h>
#else
#include <libusb-1.0/libusb.h>
#endif

#include <chrono>
#include <filesystem>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

namespace devourer::usb3_switch {

const char *g_sysfs_usb_devices = "/sys/bus/usb/devices";

namespace {

using usb_reenum::UsbNode;

constexpr uint8_t kVendorRead = 0xC0;  /* REALTEK_USB_VENQT_READ */
constexpr uint8_t kVendorReq = 5;      /* the vendor register request */
constexpr unsigned kXferMs = 500;
/* The same register on both chips that switch: R_AX_PAD_CTRL2 on the 8852C,
 * REG_PAD_CTRL2 on the 8822B. Bits [15:8] are the switch delay. */
constexpr uint16_t kPadCtrl2 = 0x00C4;

UsbNode node_of(libusb_device *dev) {
  UsbNode n;
  n.bus = libusb_get_bus_number(dev);
  const int np = libusb_get_port_numbers(dev, n.ports, sizeof(n.ports));
  n.nports = np > 0 ? np : 0;
  libusb_device_descriptor d{};
  if (libusb_get_device_descriptor(dev, &d) == 0) {
    n.desc_ok = true;
    n.vid = d.idVendor;
    n.pid = d.idProduct;
  }
  return n;
}

/* The device list as nodes, index-aligned with `list`; the caller frees
 * `list`. Returns false when the bus could not be listed. */
bool list_nodes(libusb_context *ctx, libusb_device **&list,
                std::vector<UsbNode> &nodes) {
  list = nullptr;
  nodes.clear();
  const ssize_t n = libusb_get_device_list(ctx, &list);
  if (n < 0) {
    list = nullptr;
    return false;
  }
  for (ssize_t i = 0; i < n; ++i)
    nodes.push_back(node_of(list[i]));
  return true;
}

/* Linux only: whether the kernel pairs this device's USB 2 port with a
 * SuperSpeed one. The kernel links the two (`peer`) only while the hub above is
 * configured on both its USB 2 and its SuperSpeed side (drivers/usb/core/port.c,
 * find_and_link_peer). It says nothing about the cable or about whether the
 * SuperSpeed link will train. A missing or unreadable link reads as "no". */
bool linux_port_has_superspeed_peer(const UsbNode &n) {
  std::string name = std::to_string(n.bus);
  for (int i = 0; i < n.nports; ++i)
    name += (i == 0 ? "-" : ".") + std::to_string(n.ports[i]);
  std::error_code ec;
  return std::filesystem::exists(
      std::string(g_sysfs_usb_devices) + "/" + name + "/port/peer", ec);
}

std::string serial_of(libusb_device_handle *h) {
  libusb_device_descriptor d{};
  if (libusb_get_device_descriptor(libusb_get_device(h), &d) != 0 ||
      d.iSerialNumber == 0)
    return {};
  unsigned char buf[128] = {};
  const int n = libusb_get_string_descriptor_ascii(h, d.iSerialNumber, buf,
                                                   sizeof(buf));
  return n > 0 ? std::string(reinterpret_cast<char *>(buf),
                             static_cast<size_t>(n))
               : std::string();
}

int read_pad_ctrl2(libusb_device_handle *h, uint32_t &v) {
  uint8_t b[4] = {};
  const int rc = libusb_control_transfer(h, kVendorRead, kVendorReq,
                                         kPadCtrl2, 0, b, 4, kXferMs);
  v = static_cast<uint32_t>(b[0]) | static_cast<uint32_t>(b[1]) << 8 |
      static_cast<uint32_t>(b[2]) << 16 | static_cast<uint32_t>(b[3]) << 24;
  return rc;
}

/* A claim that fails like this is the device still settling: retry. */
bool transient(int rc) {
  return rc == LIBUSB_ERROR_NO_DEVICE || rc == LIBUSB_ERROR_NOT_FOUND ||
         rc == LIBUSB_ERROR_IO || rc == LIBUSB_ERROR_PIPE ||
         rc == LIBUSB_ERROR_TIMEOUT;
}

void drop(libusb_device_handle *&h, std::shared_ptr<UsbDeviceLock> &lock) {
  if (h != nullptr) {
    libusb_release_interface(h, find_wifi_interface(h));
    libusb_close(h);
  }
  h = nullptr;
  lock.reset();
}

} // namespace

int switch_reopen(libusb_context *ctx, libusb_device_handle *&handle,
                  const Logger_t &logger,
                  std::shared_ptr<UsbDeviceLock> &out_lock,
                  const std::string &lock_dir, unsigned reopen_timeout_ms,
                  const Chip &chip) {
  if (handle == nullptr)
    return LIBUSB_ERROR_NO_DEVICE;
  libusb_device *dev = libusb_get_device(handle);
  const UsbNode self = node_of(dev);
  if (!self.desc_ok)
    return 0;
  const int speed = libusb_get_device_speed(dev);
  if (speed != LIBUSB_SPEED_HIGH) {
    logger->info("{} USB3 switch: link speed {} is not USB 2.0 high "
                 "speed, nothing to switch", chip.name,
                 speed);
    return 0;
  }

  /* Everything that must hold to find the device again is checked before
   * anything is written, so a refusal leaves the adapter as it was. */
  std::vector<UsbNode> before;
  libusb_device **list = nullptr;
  const bool listed = list_nodes(ctx, list, before);
  if (list != nullptr)
    libusb_free_device_list(list, 1);
  usb_reenum::ComebackTracker tracker(self, before);
  if (!listed || !tracker.ok()) {
    logger->warn("{} USB3 switch: not switching, {}", chip.name,
                 listed ? "the adapter has no USB port path to find it by"
                        : "the USB bus could not be listed");
    return 0;
  }
#if defined(__linux__)
  constexpr bool check_peer = true;
#else
  constexpr bool check_peer = false;
#endif
  /* Without a working SuperSpeed side the chip can leave USB 2 and never be
   * enumerated again, so do not start. */
  if (check_peer && !linux_port_has_superspeed_peer(self)) {
    logger->warn("{} USB3 switch: not switching, the kernel shows no "
                 "SuperSpeed side for this port; staying at USB 2", chip.name);
    return 0;
  }
  const std::string serial = serial_of(handle);

  if (chip.allowed != nullptr && !chip.allowed(handle, logger))
    return 0;

  const WriteResult w = chip.write(handle);
  if (!w.switched) {
    logger->error("{} USB3 switch: a register access before the switch itself "
                  "failed ({}); not switched", chip.name,
                  libusb_error_name(w.rc));
    return w.rc;
  }

  /* Wait for the device to leave. The last write itself can fail because the
   * device starts leaving during it, so its result alone decides nothing. */
  bool left = false;
  const auto t_write = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - t_write <
         std::chrono::milliseconds(2000)) {
    uint32_t v = 0;
    if (read_pad_ctrl2(handle, v) == LIBUSB_ERROR_NO_DEVICE) {
      left = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!left) {
    if (w.rc != 0) {
      logger->error("{} USB3 switch: the switch write failed ({}) and the "
                    "device stayed",
                    chip.name, libusb_error_name(w.rc));
      return w.rc;
    }
    logger->warn("{} USB3 switch: written but the device did not leave "
                 "the bus; staying at USB 2", chip.name);
    return 0;
  }
  drop(handle, out_lock);
  logger->info("{} USB3 switch: device left the bus; waiting up to {} "
               "ms for {:04x}:{:04x} to come back", chip.name,
               reopen_timeout_ms, self.vid, self.pid);

  const auto deadline = t_write + std::chrono::milliseconds(reopen_timeout_ms);
  int last_rc = LIBUSB_ERROR_NOT_FOUND;
  bool seen = false; /* a candidate came back but could not be opened or claimed */
  while (std::chrono::steady_clock::now() < deadline) {
    std::vector<UsbNode> now;
    if (list_nodes(ctx, list, now)) {
      const auto pick = tracker.feed(now);
      if (pick.kind == usb_reenum::Pick::Ambiguous) {
        libusb_free_device_list(list, 1);
        logger->error("{} USB3 switch: two {:04x}:{:04x} candidates "
                      "appeared; refusing to guess which one is this adapter", chip.name,
                      self.vid, self.pid);
        return LIBUSB_ERROR_OTHER;
      }
      if (pick.kind == usb_reenum::Pick::Found) {
        const int rc = libusb_open(list[pick.index], &handle);
        if (rc != 0) {
          last_rc = rc;
          seen = true;
          handle = nullptr;
        }
      }
      const UsbNode cand = pick.kind == usb_reenum::Pick::Found
                               ? now[pick.index]
                               : UsbNode{};
      libusb_free_device_list(list, 1);

      if (handle != nullptr) {
        const int rc = claim_interface_then_reset(handle, find_wifi_interface(handle),
                                        logger, /*do_reset=*/false, out_lock,
                                        lock_dir, ctx);
        if (rc != 0) {
          last_rc = rc;
          seen = true;
          libusb_close(handle);
          handle = nullptr;
          out_lock.reset();
          if (!transient(rc))
            return rc;
        } else {
          /* Check it is this chip: the delay byte just written survives the
           * re-enumeration, a chip that was not switched reads its power-on
           * value there (0 on the 8852C and the 8822B measured). Another
           * chip that was switched, in the same window or earlier by another
           * driver with the same delay, passes too (see the headers). */
          uint32_t pad = 0;
          const int prc = read_pad_ctrl2(handle, pad);
          const bool readable = prc == 4;
          const bool marked = readable && ((pad >> 8) & 0xFF) == chip.delay;
          const std::string cand_serial = serial_of(handle);
          const bool serial_differs =
              !serial.empty() && !cand_serial.empty() && cand_serial != serial;
          if (marked && !serial_differs &&
              (serial.empty() || !cand_serial.empty())) {
            const int s = libusb_get_device_speed(libusb_get_device(handle));
            const auto ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - t_write)
                    .count();
            if (s >= LIBUSB_SPEED_SUPER)
              logger->info("{} USB3 switch: back at SuperSpeed after "
                           "{} ms", chip.name,
                           ms);
            else
              logger->warn("{} USB3 switch: back after {} ms but still "
                           "at speed {} (no SuperSpeed path on this port or "
                           "cable?)", chip.name,
                           ms, s);
            return 0;
          }
          drop(handle, out_lock);
          /* Disproved: another adapter, keep waiting for this one. A read
           * that failed proves nothing, so that candidate is tried again. */
          if ((readable && !marked) || serial_differs) {
            logger->warn("{} USB3 switch: a {:04x}:{:04x} that is not "
                         "this adapter appeared; ignoring it", chip.name,
                         self.vid, self.pid);
            tracker.exclude(cand);
          }
        }
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (seen)
    logger->error("{} USB3 switch: a {:04x}:{:04x} came back but could not be "
                  "taken ({})", chip.name, self.vid, self.pid,
                  libusb_error_name(last_rc));
  else
    logger->error("{} USB3 switch: {:04x}:{:04x} did not come back within "
                "{} ms; it may stay off the bus until it is physically "
                "unplugged and plugged back in", chip.name,
                self.vid, self.pid, reopen_timeout_ms);
  return last_rc;
}

} // namespace devourer::usb3_switch
