// Headless guard for devourer::usb_reenum::ComebackTracker (src/UsbReenum.h),
// the rule the USB 3 switches (src/Usb3Switch.h) use to find an adapter again after it
// re-enumerated at another port. The listings are synthetic; the shapes are
// the ones seen on hardware (a USB 3 comeback at a new port of the same root
// hub, a comeback at the old port, a second adapter of the same id).
#include <cstdio>
#include <initializer_list>
#include <vector>

#include "UsbReenum.h"

using devourer::usb_reenum::ComebackTracker;
using devourer::usb_reenum::Pick;
using devourer::usb_reenum::UsbNode;

namespace {

int failures = 0;

void expect(const char *what, bool ok) {
  if (!ok) {
    std::printf("FAIL %s\n", what);
    ++failures;
  }
}

UsbNode node(uint8_t bus, std::initializer_list<uint8_t> ports,
             uint16_t vid = 0x35bc, uint16_t pid = 0x0101) {
  UsbNode n;
  n.bus = bus;
  for (uint8_t p : ports)
    n.ports[n.nports++] = p;
  n.desc_ok = true;
  n.vid = vid;
  n.pid = pid;
  return n;
}

} // namespace

int main() {
  const UsbNode self = node(3, {1});
  const UsbNode twin = node(3, {2}); /* same VID:PID, there all along */
  const UsbNode other = node(3, {4}, 0x046d, 0xc077);
  const std::vector<UsbNode> before = {self, twin, other};

  // The USB 3 comeback: same id at a port nobody held.
  {
    ComebackTracker t(self, before);
    expect("tracker ok", t.ok());
    expect("still there: nothing yet", t.feed(before).kind == Pick::None);
    expect("gone: nothing yet", t.feed({twin, other}).kind == Pick::None);
    const auto r = t.feed({twin, other, node(3, {3})});
    expect("new port found", r.kind == Pick::Found && r.index == 2);
  }

  // The comeback on another bus (Linux puts SuperSpeed on its own bus).
  {
    ComebackTracker t(self, before);
    const auto r = t.feed({twin, node(4, {1})});
    expect("other bus found", r.kind == Pick::Found && r.index == 1);
  }

  // A comeback at the old port only counts once the old port emptied: until
  // then the entry is this device, not yet gone or stale.
  {
    ComebackTracker t(self, before);
    expect("old port, never gone", t.feed(before).kind == Pick::None);
    expect("old port, gone", t.feed({twin, other}).kind == Pick::None);
    expect("gone seen", t.own_path_gone());
    const auto r = t.feed(before);
    expect("old port after gone", r.kind == Pick::Found && r.index == 0);
  }

  // A second identical adapter appearing during the wait: two candidates,
  // so no pick.
  {
    ComebackTracker t(self, before);
    t.feed({twin});
    const auto r = t.feed({twin, node(3, {3}), node(3, {5})});
    expect("two new ports ambiguous", r.kind == Pick::Ambiguous);
  }

  // The old port back and a new identical adapter at once: ambiguous too.
  {
    ComebackTracker t(self, before);
    t.feed({twin});
    expect("old + new ambiguous",
           t.feed({self, twin, node(3, {3})}).kind == Pick::Ambiguous);
  }

  // A candidate the caller disproved is never reported again.
  {
    ComebackTracker t(self, before);
    const UsbNode stranger = node(3, {5});
    t.feed({twin, stranger});
    t.exclude(stranger);
    expect("excluded gone", t.feed({twin, stranger}).kind == Pick::None);
    const auto r = t.feed({twin, stranger, node(3, {3})});
    expect("found past excluded", r.kind == Pick::Found && r.index == 2);
  }

  // The adapter that was there all along is never the comeback, and other
  // ids and unreadable descriptors are ignored.
  {
    ComebackTracker t(self, before);
    UsbNode unreadable = node(3, {6});
    unreadable.desc_ok = false;
    expect("twin, other id, unreadable ignored",
           t.feed({twin, node(3, {3}, 0x046d, 0xc077), unreadable}).kind ==
               Pick::None);
  }

  // Missing port paths: a device without one never matches anything. Self
  // without one cannot be tracked at all, so the switch must be declined.
  {
    UsbNode nopath = self;
    nopath.nports = 0;
    ComebackTracker t(nopath, before);
    expect("self without path refused", !t.ok());
    expect("refused tracker picks nothing",
           t.feed({node(3, {3})}).kind == Pick::None);

    UsbNode a = node(3, {}), b = node(3, {});
    expect("two path-less nodes differ", !devourer::usb_reenum::same_path(a, b));
    ComebackTracker t2(self, {self, a});
    expect("path-less candidate ignored", t2.feed({b}).kind == Pick::None);
  }

  // A device that held a path before the switch, of any id, rules that path
  // out: a new adapter cannot be told from it.
  {
    ComebackTracker t(self, {self, node(3, {3}, 0x046d, 0xc077)});
    expect("path held before by another id",
           t.feed({node(3, {3})}).kind == Pick::None);
  }

  if (failures == 0)
    std::printf("usb_reenum selftest: OK\n");
  return failures == 0 ? 0 : 1;
}
