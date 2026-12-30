#ifndef DEVOURER_CFO_TRACKER_H
#define DEVOURER_CFO_TRACKER_H

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

#include "SelectedChannel.h"

namespace devourer {

struct CfoTuning {
  int cap_max = 0x3f;
  /* How far one crystal code moves the tail at 5 MHz, rounded UP: too large
   * makes the loop slower (and a die of the other polarity harder to turn
   * round), below half the true value it diverges. 0 = not measured on this
   * die: one code a step. */
  double raw_per_code_5mhz = 0;
  /* Look for the sender around the start value while nothing is heard. */
  bool search = false;
};

/* Closed-loop carrier-frequency-offset tracker (issue #217): trims the
 * receiver's own crystal (IRtlRadio::SetXtalCap's register) until the offset
 * it measures against the transmitter is gone. The idea is the vendor's
 * phydm_cfo_tracking; the steps are not, because at 5 MHz a pair can be far
 * enough apart to hear nothing at all.
 *
 * The control law only. It owns no register and no thread: the RX path calls
 * add(), a CfoTrackThread calls tick() every kTickMs and writes what it
 * returns. add() and tick() may run on different threads.
 *
 * Units are the phy-status CFO tail as it comes, a signed byte. The vendor
 * calls it 2.5 kHz a code, which holds on the 20 MHz grid; it scales with the
 * re-clock (a quarter of that at 5 MHz). It wraps: an offset past +127 reads
 * negative, and is not told apart. */
class CfoTracker {
 public:
  static constexpr int kTickMs = 100;

  explicit CfoTracker(CfoTuning t = {}) : _t(t) {}

  /* One OFDM frame with a good FCS. RX thread. */
  void add(int8_t cfo_tail) {
    std::lock_guard<std::mutex> lk(_mu);
    _sum += cfo_tail;
    ++_cnt;
  }

  /* `cap` is the code in the register now, `ch` what the radio is tuned to.
   * Returns the code to write, or -1. The caller reports with applied()
   * whether the write took. */
  int tick(int cap, SelectedChannel ch) {
    /* The tail's grid: 40 and 80 MHz have the 20 MHz spacing. */
    const int bw_mhz = ch.ChannelWidth == CHANNEL_WIDTH_5    ? 5
                       : ch.ChannelWidth == CHANNEL_WIDTH_10 ? 10
                                                             : 20;
    long sum = 0;
    int cnt = 0;
    const bool narrow = bw_mhz <= 10;
    ++_age;
    const bool moved = bw_mhz != _bw || ch.Channel != _ch;
    if (moved) { /* another scale, perhaps another sender: start over, but from
                  * the last good code */
      _bw = bw_mhz;
      _ch = ch.Channel;
      _band = kEnable;
      _step = _good = _looks = _rest = _quiet = 0;
      _tracked = false;
      _rest_next = kRestTicks;
    }
    {
      std::lock_guard<std::mutex> lk(_mu);
      _settle = _settle || moved;
      if (_settle) { /* these frames are from before the last write, or both */
        _settle = false;
        _sum = 0;
        _cnt = _cnt_seen = _age = _quiet = 0;
        _measured = false;
        _heard = _tracked; /* a code that was worked out is given time */
        return -1;
      }
      _quiet = _cnt == _cnt_seen ? _quiet + 1 : 0;
      _heard = _heard || _cnt > 0;
      _cnt_seen = _cnt;
      if (_cnt == 0)
        _age = 0;
      /* On 20 MHz and up nothing is urgent and the frames come from every
       * network around, so average over the vendor's 2 s. */
      if (_cnt >= kMinFrames && (narrow || _age >= kWideTicks)) {
        sum = _sum;
        cnt = _cnt;
        _sum = 0;
        _cnt = _cnt_seen = _age = 0;
      }
    }
    _measured = cnt > 0;
    if (!_measured)
      return narrow && _t.search ? look(cap) : -1;
    return correct(cap, bw_mhz, static_cast<double>(sum) / cnt);
  }

  /* The write of the last tick()'s code: did it take? */
  void applied(bool ok) {
    _settle = ok;
    if (!ok)
      _step = 0; /* nothing moved: do not judge the direction by it */
  }

  /* The last average, in tail codes. */
  double offset() const { return _avg; }
  bool searching() const { return _looks > 0 || _rest > 0; }
  /* The code to leave behind when the loop ends: in the middle of a search the
   * one it started from, else -1 for the one that is there. */
  int parting() const { return _looks > 0 ? _home : -1; }
  /* The last tick() had an average to judge. */
  bool measured() const { return _measured; }

 private:
  static constexpr int kMinFrames = 5;
  static constexpr int kWideTicks = 2000 / kTickMs;
  static constexpr int kMaxStep = 12;
  static constexpr double kEnable = 4.4, kStop = 4.0; /* the vendor's 11, 10 */
  /* Silence before a look: short where nothing at all was heard, longer after
   * a single frame (a slow sender is a sender), longest once it was measured
   * in place twice (once can be frames left over from before the tune). */
  static constexpr int kLookTicks = 400 / kTickMs;
  static constexpr int kHeardTicks = 3000 / kTickMs;
  static constexpr int kLostTicks = 10000 / kTickMs;
  static constexpr int kRestTicks = 5000 / kTickMs;
  static constexpr int kRestMaxTicks = 60000 / kTickMs;

  int correct(int cap, int bw_mhz, double avg) {
    _looks = _rest = 0;
    _rest_next = kRestTicks;
    _tracked = true;
    const double prev = _avg;
    _avg = avg;
    const double mag = std::fabs(avg);
    const double per_code = _t.raw_per_code_5mhz * 5.0 / (std::max)(bw_mhz, 5);

    if (_step != 0) {
      /* The sign that lowers a positive offset is the same on every die
       * measured, but the vendor does not promise it: a step that made things
       * clearly worse turns it round. One code moves the tail by less than 1
       * from 20 MHz up on some, so clearly is less there. */
      const double worse = bw_mhz < 20 ? 1.0 : 0.4;
      if (mag > std::fabs(prev) + (std::max)(worse, per_code * std::abs(_step) / 2))
        _invert = !_invert;
      /* One code crossed zero: this is as near as the crystal gets. */
      else if (std::abs(_step) == 1 && (avg > 0) != (prev > 0))
        _band = (std::max)(kEnable, (std::max)(mag, std::fabs(prev)) + 1);
      _step = 0;
    }
    _adjust = mag > (_adjust ? (std::min)(kStop, _band) : _band);
    if (_band > kEnable && mag <= _band)
      _adjust = false;
    if (!_adjust) {
      _good = (std::min)(_good + 1, 2);
      _home = cap;
      return -1;
    }
    _good = 0;
    /* On 20 MHz and up one code a step, like the vendor: the average there is
     * over whoever was on the air, and a crystal is close enough anyway. */
    int d = 1;
    if (per_code > 0 && bw_mhz < 20)
      d = std::clamp(static_cast<int>(std::lround(mag / per_code)), 1, kMaxStep);
    if ((avg < 0) != _invert)
      d = -d;
    const int nc = std::clamp(cap + d, 0, _t.cap_max);
    if (nc == cap)
      return -1; /* at the rail: the best this crystal can do */
    _step = nc - cap;
    _home = nc;
    return nc;
  }

  /* Nothing to measure. One round over the range around the last good code,
   * nearest first, back to that code, then a rest that doubles: a sender that
   * is off must not keep the crystal moving for ever. */
  int look(int cap) {
    static constexpr int kAt[] = {12, -12, 24, -24, 36, -36, 0};
    static constexpr int kN = sizeof(kAt) / sizeof(kAt[0]);
    if (_home < 0)
      _home = cap;
    if (_quiet < (std::max)(_rest, _good == 2 ? kLostTicks
                                 : _heard   ? kHeardTicks
                                            : kLookTicks))
      return -1;
    _step = 0;
    while (_looks < kN) {
      const int nc = std::clamp(_home + kAt[_looks++], 0, _t.cap_max);
      if (_looks == kN) { /* back home */
        _looks = 0;
        _rest = _rest_next;
        _rest_next = (std::min)(_rest_next * 2, kRestMaxTicks);
        _quiet = 0;
        return nc == cap ? -1 : nc;
      }
      if (nc == cap)
        continue;
      _rest = _quiet = _good = 0;
      _tracked = false;
      return nc;
    }
    return -1;
  }

  const CfoTuning _t;
  std::mutex _mu; /* _sum, _cnt */
  long _sum = 0;
  int _cnt = 0;

  /* The tick's own. */
  int _cnt_seen = 0, _age = 0, _quiet = 0;
  bool _measured = false, _heard = false, _tracked = false;
  bool _settle = false, _adjust = false, _invert = false;
  double _avg = 0, _band = kEnable;
  int _bw = 0, _ch = 0, _step = 0, _good = 0;
  int _home = -1, _looks = 0, _rest = 0, _rest_next = kRestTicks;
};

/* Runs `tick` every CfoTracker::kTickMs until destroyed, on a thread of its
 * own. Not on the RX thread: that one drives libusb's events, and libusb
 * refuses a synchronous transfer from there (LIBUSB_ERROR_BUSY), so a register
 * write from an RX completion never reaches the chip. */
class CfoTrackThread {
 public:
  explicit CfoTrackThread(std::function<void()> tick)
      : _tick(std::move(tick)), _thread([this] { run(); }) {}
  ~CfoTrackThread() {
    {
      std::lock_guard<std::mutex> lk(_mu);
      _stop = true;
    }
    _cv.notify_all();
    _thread.join();
  }
  CfoTrackThread(const CfoTrackThread &) = delete;
  CfoTrackThread &operator=(const CfoTrackThread &) = delete;

 private:
  void run() {
    std::unique_lock<std::mutex> lk(_mu);
    while (!_cv.wait_for(lk, std::chrono::milliseconds(CfoTracker::kTickMs),
                         [this] { return _stop; })) {
      lk.unlock();
      _tick();
      lk.lock();
    }
  }

  std::function<void()> _tick;
  std::mutex _mu;
  std::condition_variable _cv;
  bool _stop = false;
  std::thread _thread; /* last: it uses all of the above */
};

} /* namespace devourer */

#endif /* DEVOURER_CFO_TRACKER_H */
