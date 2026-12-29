/* The 8822B's bring-up must not calibrate (IQK) while the LCK before it still
 * runs: RF18 bit 15 reads 1 until that is done, 199 ms on an 8812BU. On 2.4 GHz
 * the TX IQK of path A failed every time it was started earlier.
 * And a coex mailbox that never gets ready must not hold the IQK up.
 *
 * The device's own bring-up, on a register file that answers its polls. Silicon
 * behaviour is not covered here. */
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <future>
#include <memory>
#include <vector>

#include "jaguar2/RtlJaguar2Device.h"
#include "logger.h"

namespace {

using Clock = std::chrono::steady_clock;

class Chip final : public devourer::ITransport {
public:
  explicit Chip(int lck_ms, bool coex_ready = true)
      : _lck(lck_ms), _coex_ready(coex_ready) {}
  std::vector<uint8_t> reg = std::vector<uint8_t>(65536 + 8, 0);
  int lcks = 0, iqk_shots = 0, shots_during_lck = 0;
  int lcks_at_first_shot = 0;
  int polls_during_lck = 0; /* reads of RF18 */
  int coex_polls = 0, coex_accesses = 0; /* reads of the ready flag; commands */

  uint32_t get(uint16_t a, int n) const {
    uint32_t v = 0;
    for (int i = 0; i < n; i++)
      v |= static_cast<uint32_t>(reg[a + i]) << (8 * i);
    return v;
  }
  void set(uint16_t a, uint32_t v, int n) {
    for (int i = 0; i < n; i++)
      reg[a + i] = static_cast<uint8_t>(v >> (8 * i));
  }

  bool is_usb() const override { return true; }
  uint8_t read8(uint16_t a) override { return static_cast<uint8_t>(read(a, 1)); }
  uint16_t read16(uint16_t a) override { return static_cast<uint16_t>(read(a, 2)); }
  uint32_t read32(uint16_t a) override { return read(a, 4); }
  bool write8(uint16_t a, uint8_t v) override { return write(a, v, 1); }
  bool write16(uint16_t a, uint16_t v) override { return write(a, v, 2); }
  bool write32(uint16_t a, uint32_t v) override { return write(a, v, 4); }
  bool write_bytes(uint16_t, const uint8_t *, size_t) override { return true; }
  bool tx_async(uint8_t, uint8_t *, size_t, unsigned) override { return true; }
  int tx_sync(uint8_t, uint8_t *, size_t n, int) override {
    return static_cast<int>(n);
  }
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &) override {}

private:
  const std::chrono::milliseconds _lck;
  const bool _coex_ready;
  Clock::time_point _lck_end{};

  bool lck_runs() const { return Clock::now() < _lck_end; }
  uint32_t read(uint16_t a, int n) {
    uint32_t v = get(a, n);
    if (a == 0x0006)
      v |= 0x02; /* powered */
    if (a == 0x1703) { /* the coex mailbox is ready (but during the IQK, if not) */
      const bool away = !_coex_ready && lcks == 2;
      coex_polls += away;
      /* as long as a USB read takes */
      for (const auto t0 = Clock::now(); away && Clock::now() < t0 + std::chrono::microseconds(100);) {
      }
      v = (v & ~0x20u) | (away ? 0u : 0x20u);
    }
    if (a == 0x2800 + 0x18 * 4) { /* path A's RF18 */
      polls_during_lck += lck_runs();
      v = (v & ~0x8000u) | (lck_runs() ? 0x8000u : 0u);
    }
    return v;
  }
  bool write(uint16_t a, uint32_t v, int n) {
    set(a, v, n);
    /* bits the chip clears when done */
    reg[0x0005] &= 0xFC;
    reg[0x0208] &= 0xFE;
    reg[0x120b] &= 0x77;
    const auto touched = [&](int x) { return a <= x && x < a + n; };
    if (a == 0x1700 && !_coex_ready && lcks == 2)
      coex_accesses++;
    if (touched(0x0003) && (reg[0x0003] & 4) && (reg[0x0081] & 0x40))
      set(0x0080, 0xC078, 2); /* the firmware is up */
    if (touched(0x0033) && !(reg[0x0033] & 0x80)) {
      reg[0x0030] = 0xFF; /* efuse: empty */
      reg[0x0033] = 0x80;
    }
    if (a == 0x0c90 || a == 0x0e90) { /* the RF write it is: address, data */
      const uint32_t rf = (v >> 20) & 0xff;
      set(static_cast<uint16_t>((a == 0x0c90 ? 0x2800 : 0x2c00) + rf * 4),
          v & 0xfffffu, 4);
      /* the LCK runs to its end, whatever RF18 is written meanwhile */
      if (a == 0x0c90 && rf == 0x18 && (v & 0x8000) && !lck_runs()) {
        lcks++;
        _lck_end = Clock::now() + _lck;
      }
    }
    if (a == 0x1b00 && (v & 1)) { /* an IQK one-shot: done at once */
      if (iqk_shots++ == 0)
        lcks_at_first_shot = lcks;
      shots_during_lck += lck_runs();
      if (v & 0x10)
        set(0x2820, 0x12345, 4);
      if (v & 0x20)
        set(0x2c20, 0x12345, 4);
    }
    return true;
  }
};

int failures = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                              \
    }                                                                          \
  } while (0)

std::shared_ptr<Chip> bring_up(int channel, int lck_ms,
                               bool coex_ready = true) {
  auto log = std::make_shared<Logger>();
  log->set_level(Logger::Level::Silent);
  devourer::DeviceConfig cfg;
  cfg.tuning.thermal_track = false;
  auto chip = std::make_shared<Chip>(lck_ms, coex_ready);
  chip->set(0x00f0, 1u << 27, 4); /* 2T2R */
  chip->set(0x00fc, 0x0a, 1);
  RtlJaguar2Device dev(RtlAdapter(chip, log, cfg), log,
                       jaguar2::ChipVariant::C8822B, cfg);
  dev.InitWrite(SelectedChannel{static_cast<uint8_t>(channel), 0,
                                CHANNEL_WIDTH_20});
  return chip;
}

} // namespace

int main() {
  /* side by side: a bring-up is mostly waiting */
  auto on2 = std::async(std::launch::async, bring_up, 1, 199, true);
  auto on5 = std::async(std::launch::async, bring_up, 36, 199, true);
  /* a slower one: the RF table's still runs when do_lck starts */
  auto slower = std::async(std::launch::async, bring_up, 1, 450, true);
  /* one that does not end */
  auto endless = std::async(std::launch::async, bring_up, 1, 1 << 30, true);
  auto no_coex = std::async(std::launch::async, bring_up, 1, 199, false);

  for (const auto &chip : {on2.get(), on5.get()}) {
    CHECK(chip->lcks == 2); /* the RF table's own RF18 word starts one as well */
    CHECK(chip->iqk_shots > 0);
    CHECK(chip->shots_during_lck == 0);
    CHECK(chip->lcks_at_first_shot == 2); /* do_lck comes before the IQK */
  }
  const auto slow = slower.get();
  CHECK(slow->iqk_shots > 0);
  CHECK(slow->shots_during_lck == 0);
  /* the bring-up goes on after a while all the same, with do_lck undone */
  const auto stuck = endless.get();
  CHECK(stuck->polls_during_lck < 100); /* not by time: sleeps are long on Windows */
  CHECK(stuck->get(0x0c00, 4) != 0x4 && stuck->get(0x0e00, 4) != 0x4);
  CHECK(stuck->lcks == 1);
  CHECK(stuck->iqk_shots > 0);
  const auto coex = no_coex.get();
  CHECK(coex->iqk_shots > 0);
  CHECK(coex->coex_accesses > 0);
  CHECK(coex->coex_polls <= 100 * coex->coex_accesses);
  std::puts(failures ? "jaguar2_lck_wait: FAILED" : "jaguar2_lck_wait: ok");
  return failures ? 1 : 0;
}
