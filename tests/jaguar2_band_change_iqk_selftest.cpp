/* The 8822B's IQK on a band change (RtlJaguar2Device::tune_locked), run through
 * the device on a register file that answers the bring-up's and the IQK's polls.
 *
 * On a live chip two things happen that a bring-up seldom meets: a register
 * read fails, or a write stores what the transfer before it carried (see
 * jaguar2_periodic_writes_selftest.cpp). Either one, at any point of the change,
 * must not leave the chip set up for calibrating: TX paused, CCA off, the DAC
 * clock (0x9a4[31]) off. Also: when the IQK runs, when not, and on which clock.
 * Silicon behaviour is not covered here. */
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <ios>
#include <memory>
#include <thread>
#include <vector>

#include "jaguar2/RtlJaguar2Device.h"
#include "logger.h"

static std::atomic<int> failures{0};

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) {                                                             \
      std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      failures++;                                                              \
    }                                                                          \
  } while (0)

namespace {

class Chip final : public devourer::ITransport {
public:
  std::vector<uint8_t> reg = std::vector<uint8_t>(65536 + 8, 0);
  int reads = 0, writes = 0, wrong_at = -1, throw_at = -1, throw_count = 1;
  bool armed = false; /* count, and let the fault happen */
  int iqk_runs = 0;
  uint32_t clock_at_iqk = 0; /* 0x8ac */
  int first_shot = 0, last_shot = 0; /* `reads` at the first and last one-shot */
  int dead_reg = -1;                 /* every read of it fails */
  uint32_t grant = 0;                /* the coex grant last written */
  bool relatched = false; /* since the last one-shot: RF18 to another channel and back */
  bool trx_mode = false;  /* since the last one-shot: config_trx_mode ran */
  bool lut_2g = false, lut_5g = false; /* the IQK's band-specific RF 0x3f words */
  std::vector<uint32_t> c94;  /* its values, one after the other */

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
  void arm(int wrong, int thrown) {
    armed = true;
    reads = writes = iqk_runs = 0;
    wrong_at = wrong;
    throw_at = thrown;
    c94.clear();
    dead_reg = -1;
    throw_count = 1;
    relatched = trx_mode = lut_2g = lut_5g = false;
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
  uint32_t _last = 0; /* what the transfer before carried */
  uint32_t _rf18 = 0; /* path A's RF18 write before */
  bool _other_ch = false;

  uint32_t read(uint16_t a, int n) {
    if (armed && a == dead_reg)
      throw std::ios_base::failure("read");
    if (armed && throw_at >= 0 && reads >= throw_at &&
        reads < throw_at + throw_count) {
      reads++;
      throw std::ios_base::failure("read");
    }
    reads++;
    uint32_t v = get(a, n);
    if (a == 0x0006)
      v |= 0x02; /* powered */
    if (a == 0x1703)
      v |= 0x20; /* the coex mailbox is ready */
    return _last = v;
  }
  bool write(uint16_t a, uint32_t sent, int n) {
    const uint32_t v = armed && writes++ == wrong_at ? _last : sent;
    _last = sent;
    set(a, v, n);
    /* bits the chip clears when done */
    reg[0x0005] &= 0xFC;
    reg[0x0208] &= 0xFE;
    reg[0x120b] &= 0x77;
    const auto touched = [&](int x) { return a <= x && x < a + n; };
    if (touched(0x0003) && (reg[0x0003] & 4) && (reg[0x0081] & 0x40))
      set(0x0080, 0xC078, 2); /* the firmware is up */
    if (touched(0x0033) && !(reg[0x0033] & 0x80)) {
      reg[0x0030] = 0xFF; /* efuse: empty */
      reg[0x0033] = 0x80;
    }
    if (a == 0x0c94)
      c94.push_back(get(a, 4));
    if (a == 0x0c90 || a == 0x0e90) { /* the RF write it is: address, data */
      const uint32_t rf = (v >> 20) & 0xff;
      if (a == 0x0c90 && rf == 0x18) {
        relatched = _other_ch && (v & 0xff) != (_rf18 & 0xff);
        _other_ch = (v & 0xff) != (_rf18 & 0xff);
        _rf18 = v;
      }
      if (rf == 0x3f && (v & 0xfffff) == 0x5efce)
        lut_2g = true;
      if (rf == 0x3f && (v & 0xfffff) == 0xdefce)
        lut_5g = true;
      set(static_cast<uint16_t>((a == 0x0c90 ? 0x2800 : 0x2c00) + rf * 4),
          v & (rf == 0x18 ? 0xf7fffu : 0xfffffu), 4);
    }
    if (a == 0x19a8)
      trx_mode = true;
    if (a == 0x1700 && v == 0xc00f0038)
      grant = get(0x1704, 4);
    if (a == 0x1b00 && (v & 1)) { /* a one-shot: done at once */
      if (iqk_runs++ == 0) {
        clock_at_iqk = get(0x08ac, 4);
        first_shot = reads;
      }
      last_shot = reads;
      relatched = trx_mode = _other_ch = false;
      if (v & 0x10)
        set(0x2820, 0x12345, 4);
      if (v & 0x20)
        set(0x2c20, 0x12345, 4);
    }
    return true;
  }
};

SelectedChannel chan(int ch, ChannelWidth_t bw = CHANNEL_WIDTH_20) {
  return SelectedChannel{static_cast<uint8_t>(ch), 0, bw};
}

constexpr uint32_t kGrant = 0x5aa57711;

struct Rig {
  std::shared_ptr<Logger> log = std::make_shared<Logger>();
  std::shared_ptr<Chip> chip = std::make_shared<Chip>();
  std::unique_ptr<RtlJaguar2Device> dev;
  explicit Rig(int first, bool skip_iqk = false, bool skip_band_iqk = false) {
    log->set_level(Logger::Level::Silent);
    devourer::DeviceConfig cfg;
    cfg.tuning.thermal_track = false;
    cfg.tuning.skip_iqk = skip_iqk;
    cfg.tuning.skip_band_iqk = skip_band_iqk;
    chip->set(0x00f0, 1u << 27, 4); /* 2T2R */
    chip->set(0x00fc, 0x0a, 1);
    chip->set(0x1708, kGrant, 4); /* what the coex mailbox answers */
    dev = std::make_unique<RtlJaguar2Device>(
        RtlAdapter(chip, log, cfg), log, jaguar2::ChipVariant::C8822B, cfg);
    dev->InitWrite(chan(first));
  }
  /* the one-shots of the IQK a tune runs; 0 = none */
  int iqk(SelectedChannel c) {
    chip->arm(-1, -1);
    dev->SetMonitorChannel(c);
    chip->armed = false;
    return chip->iqk_runs;
  }
};

/* The IQK's engine and the coex mailbox hold a result or a command, not a
 * setting; 0xc94 / 0xe94 say whether a path's result is applied; 0xc90 / 0xe90 are
 * the RF write port. */
bool setting(int a) {
  const int r = a & ~3;
  return !((a & 0xff00) == 0x1b00 || (a & 0xff00) == 0x1700 || r == 0x0c94 ||
           r == 0x0e94 || r == 0x0c90 || r == 0x0e90);
}

int first_difference(const std::vector<uint8_t> &a, const std::vector<uint8_t> &b) {
  for (int i = 0; i < 65536; i++)
    if (a[i] != b[i] && setting(i))
      return i;
  return -1;
}

void when() {
  Rig r(36);
  CHECK(r.iqk(chan(44)) == 0); /* the same band */
  for (int ch : {1, 36, 11, 149}) { /* and what has to be in it, and after it */
    CHECK(r.iqk(chan(ch)) > 0);
    CHECK(r.chip->lut_2g == (ch <= 14) && r.chip->lut_5g == (ch > 14));
    CHECK(r.chip->trx_mode);
    CHECK(r.chip->relatched); /* the second tune: without it RX stays deaf */
    CHECK((r.chip->get(0x2800 + 0x18 * 4, 4) & 0xff) == static_cast<uint32_t>(ch));
    CHECK(r.chip->grant == kGrant);
    CHECK(r.iqk(chan(ch <= 14 ? 6 : 44)) == 0); /* within the band */
  }

  /* 5 and 10 MHz: on the 20 MHz clock, the narrow one after it */
  for (auto bw : {CHANNEL_WIDTH_5, CHANNEL_WIDTH_10}) {
    CHECK(r.iqk(chan(1)) > 0);
    const uint32_t clock20 = r.chip->clock_at_iqk;
    CHECK(r.iqk(chan(36, bw)) > 0);
    CHECK((r.chip->clock_at_iqk & 0xc0) == (clock20 & 0xc0));
    CHECK((r.chip->get(0x08ac, 4) & 0xc0) != (clock20 & 0xc0));
  }

  /* and after a narrow channel 0x8ac is as if it had not been there, the ADC / DAC
   * clock bits too: on silicon the IQK's TXK fails without them */
  for (auto wide : {CHANNEL_WIDTH_20, CHANNEL_WIDTH_40, CHANNEL_WIDTH_80})
    for (auto bw : {CHANNEL_WIDTH_5, CHANNEL_WIDTH_10}) {
      CHECK(r.iqk(chan(1)) > 0);
      CHECK(r.iqk(chan(36, wide)) > 0);
      const uint32_t at_iqk = r.chip->clock_at_iqk, after = r.chip->get(0x08ac, 4);
      CHECK((after & 0x10010000) == 0x10010000);
      CHECK(r.iqk(chan(1, bw)) > 0);
      CHECK((r.chip->get(0x08ac, 4) & 0x10010000) == 0);
      CHECK(r.iqk(chan(36, wide)) > 0);
      CHECK(r.chip->clock_at_iqk == at_iqk);
      CHECK(r.chip->get(0x08ac, 4) == after);
    }

  /* 0xc94[0], which applies the TX result, goes down and up again at the end of
   * every IQK, the bring-up's too: 1, 0, 1 as the last three values */
  const auto toggled = [](const std::vector<uint32_t> &v) {
    const size_t n = v.size();
    return n >= 3 && (v[n - 3] & 1) && !(v[n - 2] & 1) && (v[n - 1] & 1);
  };
  CHECK(toggled(Rig(36).chip->c94) && toggled(Rig(1).chip->c94));
  CHECK(r.iqk(chan(1)) > 0);
  CHECK(toggled(r.chip->c94));

  /* not under a carrier or with a beacon armed; made up for after it */
  r.dev->StartContinuousTx(devourer::TxMode{});
  CHECK(r.iqk(chan(36)) == 0);
  r.dev->StopContinuousTx();
  CHECK(r.iqk(chan(36)) > 0);
  r.dev->StartCwTone(1);
  CHECK(r.iqk(chan(1)) == 0);
  r.dev->StopCwTone();
  CHECK(r.iqk(chan(1)) > 0);
  const uint8_t beacon[60] = {0x80};
  CHECK(r.dev->StartBeacon(beacon, sizeof(beacon), 100));
  CHECK(r.iqk(chan(36)) == 0);
  CHECK(r.dev->StopBeacon());
  CHECK(r.iqk(chan(36)) > 0);

  Rig off(36, /*skip_iqk=*/true);
  CHECK(off.iqk(chan(1)) == 0);

  /* tuning.skip_band_iqk: the bring-up's IQK, none after it, one plain tune */
  const int full = (r.iqk(chan(1)), r.chip->reads + r.chip->writes);
  Rig plain(36, false, /*skip_band_iqk=*/true);
  CHECK(plain.chip->iqk_runs > 0);
  for (int ch : {36, 1, 36, 1}) { /* ends as `full` did, into 1 */
    CHECK(plain.iqk(chan(ch)) == 0);
    CHECK((plain.chip->get(0x2800 + 0x18 * 4, 4) & 0xff) == static_cast<uint32_t>(ch));
  }
  const int tune = plain.chip->reads + plain.chip->writes;
  CHECK(tune * 4 < full);
  std::printf("register transfers of a band change: %d, with skip_band_iqk %d\n", full, tune);
}

/* Every `step`-th fault from `from`: the changes are mostly waiting, so main()
 * runs a few of these side by side. */
void faults(int from, int step) {
  Rig r(36);
  r.iqk(chan(1));
  r.iqk(chan(36));
  const auto start = r.chip->reg;
  r.iqk(chan(1));
  const auto right = r.chip->reg;
  const int writes = r.chip->writes, reads = r.chip->reads;
  const int shot0 = r.chip->first_shot, shot1 = r.chip->last_shot;
  CHECK(writes > 300 && reads > 300);
  const auto again = [&] {
    r.chip->armed = false;
    r.dev->SetMonitorChannel(chan(36));
    r.chip->reg = start;
  };

  for (int k = from; k < writes; k += step) { /* one write stores something else */
    again();
    r.chip->arm(k, -1);
    r.dev->SetMonitorChannel(chan(1));
    const int at = first_difference(r.chip->reg, right);
    if (at >= 0)
      std::fprintf(stderr, "write %d wrong: 0x%04x\n", k, at);
    CHECK(at < 0);
  }
  for (int k = from; k < reads; k += step) { /* one read fails */
    again();
    r.chip->arm(-1, k);
    bool thrown = false;
    try {
      r.dev->SetMonitorChannel(chan(1));
    } catch (const std::exception &) {
      thrown = true; /* the tune itself is not retried */
    }
    if (k >= shot0 && k < shot1) /* the IQK is */
      CHECK(!thrown);
    CHECK(r.chip->reg[0x0522] == right[0x0522]);
    CHECK(((r.chip->reg[0x09a7] ^ right[0x09a7]) & 0x80) == 0);
    r.chip->armed = false;
    if (thrown)
      r.dev->SetMonitorChannel(chan(1)); /* the caller tries again */
    const int at = first_difference(r.chip->reg, right);
    /* 0xcbc: the antenna switch of the tune, not of the IQK (as before it) */
    if (at >= 0 && (at & ~3) != 0x0cbc) {
      std::fprintf(stderr, "read %d failed: 0x%04x\n", k, at);
      CHECK(false);
    }
  }
  if (from != 0)
    return;

  /* The IQK never gets its answer (RF 0x8 is read by nothing else): it is
   * reported, with the chip tuned, nothing half-done applied, and not left set
   * up for calibrating. */
  again();
  r.chip->arm(-1, -1);
  r.chip->dead_reg = 0x2820;
  r.chip->grant = 0;
  bool thrown = false;
  try {
    r.dev->SetMonitorChannel(chan(1));
  } catch (const std::exception &) {
    thrown = true;
  }
  CHECK(thrown);
  CHECK(r.chip->reg[0x0522] == right[0x0522]);
  CHECK((r.chip->get(0x0c94, 4) & 0xc01) == 0 && (r.chip->get(0x0e94, 4) & 0xc01) == 0);
  CHECK(r.chip->grant == kGrant);
  CHECK(r.chip->relatched);
  CHECK((r.chip->get(0x2800 + 0x18 * 4, 4) & 0xff) == 1);

  /* From a read on, all of them fail, so not even that can be undone. Whichever
   * tune comes next puts it right: the same channel again, the cheap calls too. */
  const std::function<void()> next[] = {
      [&] { r.dev->SetMonitorChannel(chan(1)); },
      [&] { r.dev->FastRetune(1, false); },
      [&] { r.dev->FastRetune(11, false); },
      [&] { r.dev->FastSetBandwidth(CHANNEL_WIDTH_20); },
      [&] { r.dev->FastSetBandwidth(CHANNEL_WIDTH_5); }};
  for (const auto &tune : next) {
    again();
    r.chip->arm(-1, (shot0 + shot1) / 2);
    r.chip->throw_count = 1 << 30;
    thrown = false;
    try {
      r.dev->SetMonitorChannel(chan(1));
    } catch (const std::exception &) {
      thrown = true;
    }
    CHECK(thrown);
    CHECK(r.chip->reg[0x0522] != right[0x0522]);
    r.chip->armed = false;
    tune();
    CHECK(r.chip->reg[0x0522] == right[0x0522]);
    CHECK(((r.chip->reg[0x09a7] ^ right[0x09a7]) & 0x80) == 0);
    if (&tune == &next[4])
      break; /* a visit to 5 MHz leaves bits of its own, with or without the IQK */
    r.dev->SetMonitorChannel(chan(1));
    CHECK(first_difference(r.chip->reg, right) < 0);
  }
}

} // namespace

int main() {
  constexpr int kSides = 16;
#ifdef _WIN32
  constexpr int kEvery = 13; /* a short sleep takes some 10 ms there: a sample */
#else
  constexpr int kEvery = 1;
#endif
  std::vector<std::thread> side;
  side.emplace_back(when);
  for (int i = 0; i < kSides; i++)
    side.emplace_back(faults, i * kEvery, kSides * kEvery);
  for (auto &t : side)
    t.join();
  std::printf("jaguar2_band_change_iqk: %s\n", failures.load() ? "FAILED" : "ok");
  return failures.load() ? 1 : 0;
}
