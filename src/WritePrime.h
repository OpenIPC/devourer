#pragma once

/* Register writes on a chip that sometimes stores the wrong data.
 *
 * An RTL8812BU (RTL8822B) with traffic now and then takes the data of the
 * control transfer BEFORE a register write - a read's answer or another
 * write's value - in place of the write's own, and reports no error. So the
 * value goes to a scratch register first: a write that goes wrong then stores
 * what it was sent anyway. That holds only while nothing else gets in between,
 * so every control transfer of the transport goes through here, under one lock.
 *
 * Another program reading the same adapter is outside that lock.
 *
 * Off (scratch 0) it adds no lock and no transfer. No libusb here: the caller
 * passes the transfer, so tests/write_prime_selftest.cpp runs it headless. */

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>

namespace devourer {

class WritePrime {
public:
  /* 0 = off. Set it only while no other thread uses the transport. */
  void set_scratch(uint16_t reg) { _scratch.store(reg); }

  /* In a libusb transfer callback: libusb refuses a synchronous transfer there
   * (LIBUSB_ERROR_BUSY), so there is nothing to protect, and waiting for a turn
   * would hang: whoever has it needs this very thread to handle its events. */
  class InCallback {
  public:
    InCallback() : _was(in_callback()) { in_callback() = true; }
    ~InCallback() { in_callback() = _was; }
    InCallback(const InCallback &) = delete;
    InCallback &operator=(const InCallback &) = delete;

  private:
    bool _was;
  };

  /* `xfer(value, index, data, n)` issues one transfer and returns the bytes
   * moved or a negative error. The scratch write's own result is ignored: the
   * write behind it reports what matters. */
  template <typename Xfer>
  int write(uint16_t value, uint16_t index, void *data, size_t n, Xfer &&xfer) {
    const uint16_t scratch = _scratch.load();
    if (!scratch || in_callback())
      return xfer(value, index, data, n);
    Turn turn(*this);
    if (n <= 4) /* a register; a longer block has no scratch to go to */
      xfer(scratch, 0, data, n);
    return xfer(value, index, data, n);
  }

  template <typename Xfer>
  int read(uint16_t value, uint16_t index, void *data, size_t n, Xfer &&xfer) {
    if (!_scratch.load() || in_callback())
      return xfer(value, index, data, n);
    Turn turn(*this);
    return xfer(value, index, data, n);
  }

private:
  static bool &in_callback() {
    static thread_local bool in = false;
    return in;
  }

  /* First come, first served. Under a plain mutex, with three threads reading
   * registers without a pause, an 8812BU's link dropped and frames were lost;
   * with this it did not. Which thread was kept waiting was not traced. */
  class Turn {
  public:
    explicit Turn(WritePrime &p) : _p(p) {
      std::unique_lock<std::mutex> lk(_p._mu);
      const uint64_t mine = _p._next++;
      _p._cv.wait(lk, [&] { return _p._serving == mine; });
    }
    ~Turn() {
      {
        std::lock_guard<std::mutex> lk(_p._mu);
        _p._serving++;
      }
      _p._cv.notify_all();
    }
    Turn(const Turn &) = delete;
    Turn &operator=(const Turn &) = delete;

  private:
    WritePrime &_p;
  };

  std::atomic<uint16_t> _scratch{0};
  std::mutex _mu;
  std::condition_variable _cv;
  uint64_t _next = 0, _serving = 0;
};

} /* namespace devourer */
