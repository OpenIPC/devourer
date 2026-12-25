/* The USB 2 -> USB 3 switches of the 8822B (jaguar2/Jaguar2Usb3Switch.h) and the
 * 8852C (kestrel/KestrelUsb3Switch.h), called as an application does, on a simulated
 * bus. The libusb_* functions below take the place of libusb's.
 *
 * What it holds: which registers are written, in which order; when nothing is
 * written at all; and that in every ending the caller's handle, the interface
 * claim, the lock and the device references are what the headers promise.
 * How the chips behave is modelled from one 8812BU, not covered here. */
#if defined(__APPLE__)
#include <libusb.h>
#else
#include <libusb-1.0/libusb.h>
#endif

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "Usb3Switch.h"
#include "UsbDeviceLock.h"
#include "UsbOpen.h"
#include "logger.h"
#if defined(DEVOURER_HAVE_JAGUAR2_8822B)
#include "jaguar2/Jaguar2Usb3Switch.h"
#endif
#if defined(DEVOURER_HAVE_KESTREL)
#include "kestrel/KestrelUsb3Switch.h"
#endif

using Clock = std::chrono::steady_clock;
using Bytes = std::vector<uint8_t>;

struct libusb_device {
  uint8_t bus, port;
  int speed;
  uint16_t vid, pid;
  std::string serial;
  Bytes *reg; /* the chip's registers: they survive the switch */
  bool present = true;
  bool can_open = true;
  int refs = 0;
};
struct libusb_device_handle {
  libusb_device *dev;
  std::set<int> claims;
  bool closed = false;
};

namespace {

/* What the chip does once it has been told to switch. */
enum class After {
  ComesBack, Stays, NeverBack, OnlyAnother, AnotherFirst, BackAtUsb2, CannotOpen, CannotClaim
};

struct Bus {
  std::vector<std::unique_ptr<libusb_device>> devs;
  std::vector<std::unique_ptr<libusb_device_handle>> handles;
  Bytes reg = Bytes(65536 + 8, 0), other_reg;
  libusb_device *self = nullptr;
  bool is_8852c = false;
  After after = After::ComesBack;
  bool twin_appears = false; /* a second adapter of the kind, at the same time */
  /* efuse: the physical bytes; 0xff after them */
  Bytes efuse;
  int efuse_dies_at = 1 << 20; /* no answer from this address on */
  bool efuse_read_fails = false;
  int fail_write = -1, fail_rc = 0; /* the n-th register write returns this */
  bool leaves_on_failed_write = false;
  int cold_reads = 0;    /* the chip-id reads 0x50 this often first */
  int broken_reads = 0;  /* reads that fail after the switch, on a chip still there */
  int claims_after = 0;  /* interface claims tried after it */
  std::string other_serial = "123456";
  std::vector<std::pair<int, uint32_t>> writes; /* register, value; without the efuse's */
  std::vector<std::string> wrong;               /* misuse of the API */
  bool switching = false, back = false, another_there = false;
  Clock::time_point t0;

  libusb_device *add(uint8_t bus, uint8_t port, int speed, Bytes *r) {
    auto d = std::make_unique<libusb_device>(libusb_device{
        bus, port, speed, static_cast<uint16_t>(is_8852c ? 0x35bc : 0x0bda),
        static_cast<uint16_t>(is_8852c ? 0x0101 : 0xb812), "123456", r});
    devs.push_back(std::move(d));
    return devs.back().get();
  }
  void go() {
    switching = true;
    t0 = Clock::now();
  }
  void tick() {
    if (!switching || after == After::Stays)
      return;
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        Clock::now() - t0).count();
    if (ms >= 20)
      self->present = false;
    if (ms < 150 || back || after == After::NeverBack)
      return;
    const bool another = after == After::OnlyAnother || after == After::AnotherFirst;
    if (another && !another_there) {
      add(2, 9, LIBUSB_SPEED_SUPER, &other_reg)->serial = other_serial;
      another_there = true;
    }
    if (after == After::OnlyAnother || (after == After::AnotherFirst && ms < 500))
      return;
    back = true;
    libusb_device *n = after == After::BackAtUsb2
                           ? add(1, 2, LIBUSB_SPEED_HIGH, &reg)
                           : add(2, 2, LIBUSB_SPEED_SUPER, &reg);
    n->can_open = after != After::CannotOpen;
    if (twin_appears)
      add(2, 9, LIBUSB_SPEED_SUPER, &other_reg);
  }
};

/* Each scenario has a thread and a bus of its own. */
thread_local Bus *g = nullptr;

Bus &bus() { return *g; }

} // namespace

extern "C" {
uint8_t LIBUSB_CALL libusb_get_bus_number(libusb_device *d) { return d->bus; }
uint8_t LIBUSB_CALL libusb_get_device_address(libusb_device *) { return 5; }
int LIBUSB_CALL libusb_get_port_numbers(libusb_device *d, uint8_t *p, int) {
  p[0] = d->port;
  return d->port != 0 ? 1 : 0;
}
int LIBUSB_CALL libusb_get_device_speed(libusb_device *d) { return d->speed; }
int LIBUSB_CALL libusb_get_device_descriptor(libusb_device *d,
                                             struct libusb_device_descriptor *o) {
  *o = {};
  o->idVendor = d->vid;
  o->idProduct = d->pid;
  o->iSerialNumber = 3;
  return 0;
}
int LIBUSB_CALL libusb_get_config_descriptor(libusb_device *, uint8_t,
                                             struct libusb_config_descriptor **) {
  return LIBUSB_ERROR_NOT_FOUND;
}
void LIBUSB_CALL libusb_free_config_descriptor(struct libusb_config_descriptor *) {}
libusb_device *LIBUSB_CALL libusb_get_device(libusb_device_handle *h) {
  return h->dev;
}
ssize_t LIBUSB_CALL libusb_get_device_list(libusb_context *, libusb_device ***out) {
  bus().tick();
  std::vector<libusb_device *> v;
  for (auto &d : bus().devs)
    if (d->present)
      v.push_back(d.get());
  auto **l = static_cast<libusb_device **>(
      std::calloc(v.size() + 1, sizeof(libusb_device *)));
  for (size_t i = 0; i < v.size(); i++) {
    l[i] = v[i];
    v[i]->refs++;
  }
  *out = l;
  return static_cast<ssize_t>(v.size());
}
void LIBUSB_CALL libusb_free_device_list(libusb_device **l, int unref) {
  for (int i = 0; unref && l != nullptr && l[i] != nullptr; i++)
    l[i]->refs--;
  std::free(l);
}
int LIBUSB_CALL libusb_open(libusb_device *d, libusb_device_handle **h) {
  if (!d->can_open)
    return LIBUSB_ERROR_ACCESS;
  d->refs++;
  bus().handles.push_back(std::make_unique<libusb_device_handle>(libusb_device_handle{d, {}}));
  *h = bus().handles.back().get();
  return 0;
}
void LIBUSB_CALL libusb_close(libusb_device_handle *h) {
  if (h == nullptr)
    return;
  if (h->closed)
    bus().wrong.push_back("closed twice");
  else
    h->dev->refs--;
  h->closed = true;
}
int LIBUSB_CALL libusb_claim_interface(libusb_device_handle *h, int i) {
  if (bus().switching) {
    bus().claims_after++;
    if (bus().after == After::CannotClaim)
      return LIBUSB_ERROR_ACCESS;
  }
  h->claims.insert(i);
  return 0;
}
int LIBUSB_CALL libusb_release_interface(libusb_device_handle *h, int i) {
  h->claims.erase(i);
  return 0;
}
int LIBUSB_CALL libusb_kernel_driver_active(libusb_device_handle *, int) { return 0; }
int LIBUSB_CALL libusb_detach_kernel_driver(libusb_device_handle *, int) { return 0; }
int LIBUSB_CALL libusb_get_configuration(libusb_device_handle *, int *c) {
  *c = 1;
  return 0;
}
int LIBUSB_CALL libusb_set_configuration(libusb_device_handle *, int) { return 0; }
int LIBUSB_CALL libusb_reset_device(libusb_device_handle *) {
  bus().wrong.push_back("reset");
  return 0;
}
const char *LIBUSB_CALL libusb_error_name(int) { return "simulated"; }
int LIBUSB_CALL libusb_get_string_descriptor_ascii(libusb_device_handle *h, uint8_t,
                                                   unsigned char *b, int n) {
  if (!h->dev->present)
    return LIBUSB_ERROR_NO_DEVICE;
  std::snprintf(reinterpret_cast<char *>(b), static_cast<size_t>(n), "%s",
                h->dev->serial.c_str());
  return static_cast<int>(h->dev->serial.size());
}
int LIBUSB_CALL libusb_control_transfer(libusb_device_handle *h, uint8_t type,
                                        uint8_t request, uint16_t a, uint16_t index,
                                        unsigned char *b, uint16_t n, unsigned) {
  Bus &s = bus();
  s.tick();
  if (h->closed) {
    s.wrong.push_back("used after close");
    return LIBUSB_ERROR_NO_DEVICE;
  }
  if (request != 5 || index != 0 || (type != 0xC0 && type != 0x40))
    s.wrong.push_back("not a register request");
  if (!h->dev->present)
    return LIBUSB_ERROR_NO_DEVICE;
  Bytes &r = *h->dev->reg;
  const bool efuse = a >= 0x30 && a <= 0x33;
  if (type == 0xC0) {
    if (efuse && s.efuse_read_fails)
      return LIBUSB_ERROR_TIMEOUT;
    if (s.switching && s.broken_reads > 0) {
      s.broken_reads--;
      return LIBUSB_ERROR_IO;
    }
    if (a == 0x00fc && s.cold_reads > 0) {
      s.cold_reads--;
      b[0] = 0x50;
      return n;
    }
    if (efuse) { /* 0x30 data, 0x31 and 0x32[1:0] address, 0x33[7] done */
      const int at = r[0x31] | (r[0x32] & 3) << 8;
      r[0x30] = at < static_cast<int>(s.efuse.size()) ? s.efuse[at] : 0xff;
      r[0x33] = at < s.efuse_dies_at ? 0x80 : 0;
    }
    std::memcpy(b, &r[a], n);
    return n;
  }
  if (!efuse) {
    uint32_t v = 0;
    for (int i = n - 1; i >= 0; i--)
      v = v << 8 | b[i];
    s.writes.emplace_back(a, v);
    if (static_cast<int>(s.writes.size()) - 1 == s.fail_write) {
      if (s.leaves_on_failed_write)
        s.go();
      return s.fail_rc;
    }
  }
  std::memcpy(&r[a], b, n);
  /* what makes each chip leave */
  if (s.is_8852c ? a == 0x00c6 : a == 0x00c4 && (r[0xc6] & 0x02))
    s.go();
  return n;
}
} /* extern "C" */

namespace {

std::mutex out;
int failures = 0;

struct Result {
  int rc;
  bool same;  /* the handle passed in is still the caller's */
  bool fresh; /* another one, open and claimed */
  bool lock;  /* one is held: with `same`, the very one the caller had */
};

constexpr uint8_t kPad = 0x14;

/* A fresh bus with the adapter at 1-2, USB 2, in a port with a SuperSpeed side. */
void adapter(Bus &s, bool is_8852c) {
  s.is_8852c = is_8852c;
  s.reg[0x00fc] = 0x0a;
  s.reg[0x000a] = 0x20; /* the EFUSE was loaded */
  /* PAD_CTRL2 as an 8812BU has it once it was put back to USB 2 (0x10 after a
   * plug-in), and other bits of the registers written that must stay */
  s.reg[0x00c6] = kPad;
  s.reg[0x10c3] = 0x81;
  s.reg[0x0004] = 0x12;
  /* logical 00..01 = 29 81, 06..07 = 80 00: one block with words 0 and 3 */
  s.efuse = {0x06, 0x29, 0x81, 0x80, 0x00};
  s.other_reg = s.reg;
  s.self = s.add(1, 2, LIBUSB_SPEED_HIGH, &s.reg);
}

const std::string &tmp() {
  static const std::string d = [] {
    const auto p = std::filesystem::temp_directory_path() /
                   ("devourer-usb3-" + std::to_string(Clock::now().time_since_epoch().count()));
    /* port 1-2 with a SuperSpeed side, 1-5 without; "1" is what a device without a
     * port path would be looked for as */
    std::filesystem::create_directories(p / "sys/1-2/port/peer");
    std::filesystem::create_directories(p / "sys/1/port/peer");
    std::filesystem::create_directories(p / "sys/1-5/port");
    return p.string();
  }();
  return d;
}

struct Case {
  const char *name;
  bool is_8852c;
  std::function<void(Bus &)> set;
  std::function<bool(const Bus &, const Result &)> want;
};

/* Far more than the 150 ms the simulated adapter is away, for a busy machine. */
constexpr unsigned kReopenMs = 1900;

void run(const Case &c, int number) {
  Bus s;
  g = &s;
  adapter(s, c.is_8852c);
  c.set(s);
  libusb_device_handle *h = nullptr, *mine = nullptr;
  libusb_open(s.self, &h);
  mine = h;
  auto log = std::make_shared<Logger>();
  log->set_level(Logger::Level::Silent);
  const std::string locks = tmp() + "/" + std::to_string(number);
  std::filesystem::create_directories(locks);
  Result r{0, false, false, false};
  {
    std::shared_ptr<devourer::UsbDeviceLock> lock;
    const int claimed = devourer::claim_interface_then_reset(
        h, 0, log, /*do_reset=*/false, lock, locks, nullptr);
    const auto *had = lock.get();
    if (claimed != 0 || had == nullptr)
      s.wrong.push_back("the caller got no lock");
#if defined(DEVOURER_HAVE_KESTREL)
    if (c.is_8852c)
      r.rc = devourer::kestrel_usb3_switch_reopen(nullptr, h, log, lock, locks, kReopenMs);
#endif
#if defined(DEVOURER_HAVE_JAGUAR2_8822B)
    if (!c.is_8852c)
      r.rc = devourer::jaguar2_usb3_switch_reopen(nullptr, h, log, lock, locks, kReopenMs);
#endif
    r.lock = lock != nullptr && (h != mine || lock.get() == had);
  }
  r.same = h == mine && !mine->closed && mine->claims.count(0) == 1;
  r.fresh = h != nullptr && h != mine && !h->closed && h->claims.count(0) == 1;
  bool ok = c.want(s, r) && s.wrong.empty() && (h == nullptr || r.same || r.fresh);
  /* nothing left open but the caller's handle, no device reference left behind */
  int open = 0;
  for (auto &x : s.handles)
    open += !x->closed;
  ok = ok && open == (h != nullptr ? 1 : 0);
  for (auto &d : s.devs)
    ok = ok && d->refs == (h != nullptr && h->dev == d.get() ? 1 : 0);
  std::lock_guard<std::mutex> lk(out);
  if (!ok) {
    failures++;
    std::fprintf(stderr, "FAIL %s %s: rc %d, handle %s, lock %d, open %d, writes %zu%s%s\n",
                 c.is_8852c ? "8852C" : "8822B", c.name, r.rc,
                 r.same ? "same" : r.fresh ? "new" : h == nullptr ? "null" : "bad",
                 r.lock, open, s.writes.size(), s.wrong.empty() ? "" : ", ",
                 s.wrong.empty() ? "" : s.wrong[0].c_str());
  }
}

/* The endings. */
bool untouched(const Bus &s, const Result &r) {
  return r.rc == 0 && r.same && r.lock && s.writes.empty();
}
bool switched(const Bus &s, const Result &r) {
  return r.rc == 0 && r.fresh && r.lock && s.handles.back()->dev->reg == &s.reg;
}
bool lost(const Bus &, const Result &r) {
  return r.rc != 0 && !r.same && !r.fresh && !r.lock;
}

/* The vendor's writes: set_usb_mode_88xx (halmac_usb_88xx.c) from "Enable IO
 * wrapper timeout" on, for registers that read as in adapter(). */
const std::vector<std::pair<int, uint32_t>> k8822b = {
    {0x10c3, 0x80}, {0x00c4, 0x00190000}, {0x00c5, 0x04},
    {0x0004, 0x0212}, {0x00c4, 0x001b0400}};
const std::vector<std::pair<int, uint32_t>> k8852c = {{0x00c5, 0x0f}, {0x00c6, 0x0b}};

std::vector<Case> cases() {
  std::vector<Case> v;
  const auto none = [](Bus &) {};
  for (bool ax : {false, true}) {
#if !defined(DEVOURER_HAVE_KESTREL)
    if (ax)
      continue;
#endif
#if !defined(DEVOURER_HAVE_JAGUAR2_8822B)
    if (!ax)
      continue;
#endif
    const auto &seq = ax ? k8852c : k8822b;
    const int last = static_cast<int>(seq.size()) - 1;
    v.push_back({"switches", ax, none, [&seq](const Bus &s, const Result &r) {
                   return switched(s, r) && s.writes == seq &&
                          s.handles.back()->dev->speed == LIBUSB_SPEED_SUPER;
                 }});
    v.push_back({"at USB 3 already", ax,
                 [](Bus &s) { s.self->speed = LIBUSB_SPEED_SUPER; }, untouched});
    v.push_back({"no port path", ax, [](Bus &s) { s.self->port = 0; }, untouched});
#if defined(__linux__)
    v.push_back({"a port without a SuperSpeed side", ax,
                 [](Bus &s) { s.self->port = 5; }, untouched});
#endif
    v.push_back({"does not leave", ax, [](Bus &s) { s.after = After::Stays; },
                 [&seq](const Bus &s, const Result &r) {
                   return r.rc == 0 && r.same && r.lock && s.writes == seq;
                 }});
    v.push_back({"does not leave, reads fail for a while", ax, [](Bus &s) {
                   s.after = After::Stays;
                   s.broken_reads = 3;
                 },
                 [](const Bus &, const Result &r) {
                   return r.rc == 0 && r.same && r.lock;
                 }});
    v.push_back({"never comes back", ax,
                 [](Bus &s) { s.after = After::NeverBack; }, lost});
    v.push_back({"back but not to be opened", ax,
                 [](Bus &s) { s.after = After::CannotOpen; },
                 [](const Bus &s, const Result &r) {
                   return lost(s, r) && r.rc == LIBUSB_ERROR_ACCESS;
                 }});
    v.push_back({"back but not to be claimed", ax, /* told at once */
                 [](Bus &s) { s.after = After::CannotClaim; },
                 [](const Bus &s, const Result &r) {
                   return lost(s, r) && r.rc == LIBUSB_ERROR_ACCESS &&
                          s.claims_after == 1;
                 }});
    v.push_back({"back at USB 2", ax,
                 [](Bus &s) { s.after = After::BackAtUsb2; },
                 [](const Bus &s, const Result &r) {
                   return switched(s, r) &&
                          s.handles.back()->dev->speed == LIBUSB_SPEED_HIGH;
                 }});
    v.push_back({"two come back", ax, [](Bus &s) { s.twin_appears = true; },
                 [](const Bus &s, const Result &r) { /* and it does not guess */
                   return lost(s, r) && r.rc == LIBUSB_ERROR_OTHER;
                 }});
    v.push_back({"another one was there before", ax,
                 [](Bus &s) { s.add(1, 7, LIBUSB_SPEED_HIGH, &s.other_reg); },
                 switched});
    /* one that was not switched is not taken for the adapter */
    v.push_back({"only another one appears", ax,
                 [](Bus &s) { s.after = After::OnlyAnother; }, lost});
    v.push_back({"another one appears first", ax,
                 [](Bus &s) { s.after = After::AnotherFirst; }, switched});
    v.push_back({"only one with another serial, switched too", ax, [](Bus &s) {
                   s.after = After::OnlyAnother;
                   s.other_serial = "654321";
                   s.other_reg[0xc5] = s.is_8852c ? 0x0f : 0x04;
                 },
                 lost});
    for (int k = 0; k < last; k++) /* a write before the last fails: as before it */
      v.push_back({"an early write fails", ax, [k](Bus &s) {
                     s.fail_write = k;
                     s.fail_rc = LIBUSB_ERROR_TIMEOUT;
                   },
                   [](const Bus &s, const Result &r) {
                     return r.rc == LIBUSB_ERROR_TIMEOUT && r.same && r.lock &&
                            s.self->present && !s.switching &&
                            (s.is_8852c || s.reg[0xc6] == kPad);
                   }});
    v.push_back({"the last write fails, it leaves", ax, [last](Bus &s) {
                   s.fail_write = last;
                   s.fail_rc = LIBUSB_ERROR_NO_DEVICE;
                   s.leaves_on_failed_write = true;
                 },
                 switched});
    v.push_back({"the last write fails, it stays", ax, [last](Bus &s) {
                   s.fail_write = last;
                   s.fail_rc = LIBUSB_ERROR_TIMEOUT;
                 },
                 [](const Bus &, const Result &r) {
                   return r.rc == LIBUSB_ERROR_TIMEOUT && r.same && r.lock;
                 }});
  }
#if defined(DEVOURER_HAVE_JAGUAR2_8822B)
  const auto reg = [](int a, uint8_t x) {
    return [a, x](Bus &s) { s.reg[a] = x; };
  };
  v.push_back({"another chip", false, reg(0xfc, 0x09), untouched});
  v.push_back({"an 8852A", false, reg(0xfc, 0x50), untouched});
  v.push_back({"just powered on", false, [](Bus &s) { s.cold_reads = 3; }, switched});
  v.push_back({"runs at USB 3", false, reg(0xff, 0x20), untouched});
  v.push_back({"does not offer it", false, reg(0xc6, 0x00), untouched});
  v.push_back({"asked already", false, reg(0xc6, 0x18), untouched});
  /* the EFUSE */
  const auto efuse = [](Bytes b) { return [b](Bus &s) { s.efuse = b; }; };
  v.push_back({"the board forbids it", false, efuse({0x06, 0x29, 0x81, 0x7f, 0xff}), untouched});
  v.push_back({"an EFUSE that was not loaded", false, reg(0x0a, 0x00), untouched});
  v.push_back({"a blank EFUSE", false, efuse({}), untouched});
  v.push_back({"an EFUSE without the id", false, efuse({0x07, 0x80, 0x00}), untouched});
  v.push_back({"an EFUSE with another id", false, efuse({0x06, 0x29, 0x80, 0x80, 0x00}), untouched});
  v.push_back({"an EFUSE that stops answering", false,
               [](Bus &s) { s.efuse_dies_at = 5; }, untouched});
  v.push_back({"an EFUSE whose reads fail", false,
               [](Bus &s) { s.efuse_read_fails = true; }, untouched});
#endif
  return v;
}

} // namespace

int main() {
  const std::string sys = tmp() + "/sys";
  devourer::usb3_switch::g_sysfs_usb_devices = sys.c_str();
  const auto all = cases();
  std::vector<std::thread> t; /* they are mostly waiting */
  for (size_t i = 0; i < all.size(); i++)
    t.emplace_back(run, std::cref(all[i]), static_cast<int>(i));
  for (auto &x : t)
    x.join();
  std::error_code ec;
  std::filesystem::remove_all(tmp(), ec);
  std::printf("usb3_switch: %zu cases, %s\n", all.size(), failures ? "FAILED" : "ok");
  return failures ? 1 : 0;
}
