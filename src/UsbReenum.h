#ifndef DEVOURER_USB_REENUM_H
#define DEVOURER_USB_REENUM_H

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>

/* Finding a USB device again after it re-enumerated at a different port, such
 * as a chip told to switch from USB 2 to USB 3. Pure bookkeeping over device
 * lists, with no libusb calls and no chip knowledge, so the rule is testable
 * headless (tests/usb_reenum_selftest.cpp). A caller lists the bus, takes a
 * UsbNode for each device, and feeds every new listing to a ComebackTracker.
 *
 * There is no portable link between a port's USB 2 and SuperSpeed sides, so
 * the tracker only narrows the field. It reports a candidate of the same
 * VID:PID that sits at a path no device held before the switch, or at the
 * device's own old path once that path was seen empty. It reports more than
 * one as ambiguous and never picks between them. The caller still has to
 * prove the candidate is its device, for example from state the chip kept
 * across the re-enumeration, and exclude() it if not. */

namespace devourer::usb_reenum {

struct UsbNode {
  uint8_t bus = 0;
  int nports = 0; /* 0 = the platform gave no port path */
  uint8_t ports[8] = {};
  bool desc_ok = false; /* the device descriptor was readable */
  uint16_t vid = 0, pid = 0;
};

/* Two nodes share a path only if both have a port path: a device without one
 * cannot be told apart from another on the same bus, so it never matches. */
inline bool same_path(const UsbNode &a, const UsbNode &b) {
  return a.nports > 0 && a.nports == b.nports && a.bus == b.bus &&
         std::memcmp(a.ports, b.ports, static_cast<size_t>(a.nports)) == 0;
}

enum class Pick { None, Found, Ambiguous };

struct PickResult {
  Pick kind = Pick::None;
  size_t index = 0; /* into the listing fed to feed(), when Found */
};

class ComebackTracker {
public:
  /* `self` is the device about to re-enumerate; `before` is every device on
   * the bus at that moment, of any id, self included. Refuses (ok() false)
   * when self has no port path: nothing could tell its comeback apart. */
  ComebackTracker(const UsbNode &self, std::vector<UsbNode> before)
      : _self(self), _before(std::move(before)) {}

  bool ok() const { return _self.nports > 0; }

  /* Never report this path again (a candidate the caller disproved). */
  void exclude(const UsbNode &n) { _excluded.push_back(n); }

  PickResult feed(const std::vector<UsbNode> &now) {
    PickResult r;
    if (!ok())
      return r;
    bool own_present = false;
    for (const auto &n : now)
      own_present = own_present || same_path(n, _self);
    if (!own_present)
      _own_gone = true;

    size_t found = 0;
    for (size_t i = 0; i < now.size(); ++i) {
      const UsbNode &n = now[i];
      if (!n.desc_ok || n.nports == 0 || n.vid != _self.vid ||
          n.pid != _self.pid)
        continue;
      bool skip = false;
      for (const auto &x : _excluded)
        skip = skip || same_path(n, x);
      if (skip)
        continue;
      bool held_before = false;
      for (const auto &b : _before)
        held_before = held_before || same_path(n, b);
      const bool own = same_path(n, _self);
      /* A new path, or the old one after it emptied: anything else is a
       * device that was there all along (or the stale entry of this one). */
      if ((own && _own_gone) || (!own && !held_before)) {
        ++found;
        r.index = i;
      }
    }
    r.kind = found == 0 ? Pick::None
             : found == 1 ? Pick::Found
                          : Pick::Ambiguous;
    return r;
  }

  bool own_path_gone() const { return _own_gone; }

private:
  UsbNode _self;
  std::vector<UsbNode> _before;
  std::vector<UsbNode> _excluded;
  bool _own_gone = false;
};

} // namespace devourer::usb_reenum

#endif /* DEVOURER_USB_REENUM_H */
