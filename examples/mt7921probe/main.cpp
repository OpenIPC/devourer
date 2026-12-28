/* mt7921probe — staged bring-up and fixed-rate transmit probe for MT7921E /
 * MT7922E (src/mt7921), on the core itself and not through Mt7921Radio.
 *
 *   mt7921probe --bdf 0000:02:00.0 --fw DIR id
 *   mt7921probe ... rx --channel 36 [--bw 80] [--seconds 10]
 *   mt7921probe ... hop --channel 36 --channel2 40 --count 60
 *   mt7921probe --bdf 0000:02:00.0 rom
 *   mt7921probe --bdf 0000:02:00.0 program [--count BLOCKS] [--events N]
 *                      [--kill POINT|MS] [--corrupt]
 *   mt7921probe ... tx --channel 36 --rates 6M,MCS7,VHT8x2/80 --count 1000
 *                      [--len 1000] [--gap-us 1000] [--power N] [--spe N]
 *
 * tx sends one phase per rate. Every frame carries phase * 1000000 + counter, so
 * a witness can say exactly which ones arrived (rxdemo's rx.seq); the chip's own TX status is
 * reported beside it and is not evidence that anything was decodable.
 *
 * rom and program need no firmware and never touch the radio. program runs program.S
 * on the card through the boot ROM and checks what it answers, what the host loads into
 * its memory and every word it streams back (--count 0: until a signal). A second
 * process with the same card waits beside it and puts the card in order if it dies.
 * --kill makes it die, after so many milliseconds or at a point: rom (ready), unarmed
 * (about to load), loading (the loader armed by the ROM, without data), loaded, armed
 * or half (a transfer of the host's without data, or half sent), stream, stop (in the
 * reset).
 * Then everything runs once more.
 *
 * It stops when the chip reports more than --max-power (half dBm, default 26 =
 * 13 dBm). --max-temp C adds a stop on temperature for bench runs; it is off by
 * default and is no limit of the chip. The firmware's own protection stays on.
 *
 * Events are JSON lines on stdout, diagnostics on stderr. */

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <climits>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

#include "mt7921/Chip.h"
#include "mt7921/Mt7921PciIds.h"
#include "mt7921/PcieBus.h"
#include "mt7921/regs.h"
#include "program.h"

using namespace mt7921;

namespace {
volatile sig_atomic_t g_stop = 0;
volatile sig_atomic_t g_child = 0; /* the process that runs the program */
void on_signal(int) {
  g_stop = 1;
  if (g_child > 0) kill(static_cast<pid_t>(g_child), SIGTERM);
}

/* The canonical test source address (examples/tx, examples/rx). */
const uint8_t kSa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};

struct Args {
  std::string bdf, fw, cmd, rates = "6M", kill;
  uint32_t channel = 36, bw = 20, seconds = 10, count = 100, len = 1000,
           gap_us = 1000, spe = 24, queue = 0x10, phase0 = 0, channel2 = 40;
  int power = 0, max_power = 26, max_temp = 0;
  uint32_t events = 1024; /* program: entries in the event ring */
  bool band6 = false, corrupt = false, count_set = false;
};

int usage() {
  fprintf(stderr,
          "usage: mt7921probe --bdf B rom|program [--count BLOCKS] [--events N]\n"
          "  [--kill rom|unarmed|loading|loaded|armed|half|stream|stop|MS] [--corrupt]\n"
          "       mt7921probe --bdf B --fw DIR id|rx|tx|hop [--channel N] [--6g]\n"
          "  [--bw 20|40|80|160] [--seconds N] [--rates R,R..] [--count N]\n"
          "  [--len N] [--gap-us N] [--power N] [--spe N] [--queue N]\n"
          "  [--max-power HALF_DBM] [--max-temp C]\n");
  return 2;
}

bool parse(int argc, char **argv, Args &a) {
  for (int i = 1; i < argc; i++) {
    const std::string s = argv[i];
    if (s == "id" || s == "rx" || s == "tx" || s == "hop" || s == "rom" ||
        s == "program") {
      a.cmd = s;
      continue;
    }
    if (s == "--corrupt") { a.corrupt = true; continue; }
    if (s == "--6g") { a.band6 = true; continue; }
    if (i + 1 >= argc) return false;
    const char *v = argv[++i];
    const long n = strtol(v, nullptr, 0);
    if (s == "--bdf") a.bdf = v;
    else if (s == "--fw") a.fw = v;
    else if (s == "--rates") a.rates = v;
    else if (s == "--channel") a.channel = n;
    else if (s == "--channel2") a.channel2 = n;
    else if (s == "--bw") a.bw = n;
    else if (s == "--seconds") a.seconds = n;
    else if (s == "--count") a.count = n, a.count_set = true;
    else if (s == "--events") a.events = n;
    else if (s == "--kill") a.kill = v;
    else if (s == "--len") a.len = n;
    else if (s == "--gap-us") a.gap_us = n;
    else if (s == "--power") a.power = n;
    else if (s == "--max-power") a.max_power = n;
    else if (s == "--max-temp") a.max_temp = n;
    else if (s == "--spe") a.spe = n;
    else if (s == "--queue") a.queue = n;
    else if (s == "--phase0") a.phase0 = n;
    else return false;
  }
  const bool known = a.kill == "rom" || a.kill == "unarmed" || a.kill == "loading" ||
                     a.kill == "loaded" || a.kill == "armed" ||
                     a.kill == "half" || a.kill == "stream" || a.kill == "stop";
  if (a.cmd == "rom" || a.cmd == "program")
    return !a.bdf.empty() && a.events >= 8 && a.events <= 4095 &&
           (a.kill.empty() ||
            (a.cmd == "program" && (known || atof(a.kill.c_str()) > 0)));
  return !a.bdf.empty() && !a.fw.empty() && !a.cmd.empty() && a.len >= 40 &&
         a.len <= 1500 && a.power >= -32 && a.power <= 0;
}

void print_types(Chip &c) {
  printf("{\"ev\":\"mt.types\",\"rejected\":%llu",
         (unsigned long long)c.rx_rejected);
  for (const auto &t : c.packet_types)
    printf(",\"t%u\":%llu", t.first, (unsigned long long)t.second);
  printf("}\n");
}

int run_rx(Chip &chip, const Args &a) {
  std::map<std::string, uint64_t> rates;
  uint64_t frames = 0, bytes = 0, bad = 0, beacons = 0;
  int64_t rssi[2] = {}, with_rssi = 0;
  std::map<std::string, std::pair<uint64_t, int>> aps;
  /* Frames of another mt7921probe (or txdemo-style sender), by phase. */
  struct Phase {
    std::set<uint32_t> seen;
    uint64_t copies = 0;
    int64_t rssi[2] = {};
    std::map<std::string, uint64_t> rates;
  };
  std::map<uint32_t, Phase> phases;
  chip.on_frame = [&](const RxFrame &f) {
    frames++;
    bytes += f.len;
    if (f.fcs_err) { bad++; return; }
    std::string rate = "?";
    if (f.has_rate) {
      static const char *bw[] = {"", "/40", "/80", "/160"};
      rate = rate_name(f.mode, f.idx, f.nss) + bw[f.bw & 3];
      rates[rate]++;
      rssi[0] += f.rssi[0];
      rssi[1] += f.rssi[1];
      with_rssi++;
    }
    if (f.len >= 40 && f.data[0] == 0x08 && !memcmp(f.data + 10, kSa, 6)) {
      uint32_t pctr;
      memcpy(&pctr, f.data + 26, 4);
      Phase &ph = phases[pctr / 1000000];
      ph.seen.insert(pctr % 1000000);
      ph.copies++;
      ph.rssi[0] += f.rssi[0];
      ph.rssi[1] += f.rssi[1];
      ph.rates[rate + (f.ldpc ? "/LDPC" : "") + (f.stbc ? "/STBC" : "") +
               (f.gi ? "/GI" + std::to_string(f.gi) : "")]++;
    }
    if (f.len >= 38 && f.data[0] == 0x80) {
      beacons++;
      std::string ssid;
      const size_t n = f.data[37];
      if (f.data[36] == 0 && n <= 32 && 38 + n <= f.len)
        for (size_t i = 0; i < n; i++) {
          const char ch = static_cast<char>(f.data[38 + i]);
          ssid += ch >= 32 && ch < 127 && ch != '"' && ch != '\\' ? ch : '?';
        }
      auto &e = aps[ssid];
      e.first++;
      e.second = std::max(f.rssi[0], f.rssi[1]);
    }
  };
  const int64_t t0 = now_us(), end = t0 + int64_t{a.seconds} * 1000000;
  while (!g_stop && now_us() < end)
    if (!chip.pump())
      sleep_us(100);
  printf("{\"ev\":\"mt.rx\",\"channel\":%u,\"bw\":%u,\"s\":%.1f,\"frames\":%llu,"
         "\"bytes\":%llu,\"fcs_err\":%llu,\"beacons\":%llu,\"rssi0\":%.1f,"
         "\"rssi1\":%.1f,\"rates\":{",
         a.channel, a.bw, (now_us() - t0) / 1e6, (unsigned long long)frames,
         (unsigned long long)bytes, (unsigned long long)bad,
         (unsigned long long)beacons,
         with_rssi ? double(rssi[0]) / with_rssi : 0.0,
         with_rssi ? double(rssi[1]) / with_rssi : 0.0);
  const char *sep = "";
  for (const auto &r : rates) {
    printf("%s\"%s\":%llu", sep, r.first.c_str(), (unsigned long long)r.second);
    sep = ",";
  }
  printf("}}\n");
  for (const auto &p : aps)
    printf("{\"ev\":\"mt.ap\",\"ssid\":\"%s\",\"beacons\":%llu,\"rssi\":%d}\n",
           p.first.c_str(), (unsigned long long)p.second.first, p.second.second);
  for (const auto &p : phases) {
    const Phase &h = p.second;
    printf("{\"ev\":\"mt.witness\",\"phase\":%u,\"unique\":%zu,\"copies\":%llu,"
           "\"last\":%u,\"rssi0\":%.1f,\"rssi1\":%.1f,\"rates\":{",
           p.first, h.seen.size(), (unsigned long long)h.copies,
           h.seen.empty() ? 0 : *h.seen.rbegin(), double(h.rssi[0]) / h.copies,
           double(h.rssi[1]) / h.copies);
    sep = "";
    for (const auto &r : h.rates) {
      printf("%s\"%s\":%llu", sep, r.first.c_str(), (unsigned long long)r.second);
      sep = ",";
    }
    printf("}}\n");
  }
  return frames ? 0 : 1;
}

/* Retune between --channel and --channel2; time each call, and how long after
 * it the first frame arrives. */
int run_hop(Chip &chip, const Args &a) {
  std::vector<double> sw, sn, first;
  int64_t got = 0;
  chip.on_frame = [&](const RxFrame &) { if (!got) got = now_us(); };
  for (uint32_t i = 0; i < a.count && !g_stop; i++) {
    const uint32_t ch = i & 1 ? a.channel : a.channel2;
    const int64_t t0 = now_us();
    if (!chip.set_channel(ch, a.bw, a.band6)) return 1;
    const int64_t t1 = now_us();
    if (!chip.retune_sniffer()) return 1;
    const int64_t t2 = now_us();
    sw.push_back((t1 - t0) / 1e3);
    sn.push_back((t2 - t1) / 1e3);
    got = 0;
    while (!g_stop && !got && now_us() < t2 + 150000)
      if (!chip.pump()) sleep_us(20);
    if (got) first.push_back((got - t2) / 1e3);
  }
  auto q = [](std::vector<double> &v, double p) {
    std::sort(v.begin(), v.end());
    return v.empty() ? 0.0 : v[static_cast<size_t>(p * (v.size() - 1))];
  };
  printf("{\"ev\":\"mt.hop\",\"a\":%u,\"b\":%u,\"bw\":%u,\"hops\":%zu,"
         "\"switch_ms\":[%.2f,%.2f,%.2f],\"sniffer_ms\":[%.2f,%.2f,%.2f],"
         "\"first_frame_ms\":[%.2f,%.2f],\"with_frame\":%zu}\n",
         a.channel, a.channel2, a.bw, sw.size(), q(sw, 0), q(sw, .5), q(sw, 1),
         q(sn, 0), q(sn, .5), q(sn, 1), q(first, .5), q(first, 1), first.size());
  return 0;
}

int run_tx(Chip &chip, Bus &bus, const Args &a) {
  /* No radar detection here, so no transmitting on DFS channels. */
  if (!a.band6 && a.channel > 48 && a.channel < 149) {
    log('E', "channel %u needs radar detection; not transmitting there", a.channel);
    return 2;
  }
  std::vector<std::pair<std::string, Rate>> phases;
  for (size_t p = 0; p <= a.rates.size();) {
    const size_t q = std::min(a.rates.find(',', p), a.rates.size());
    const std::string s = a.rates.substr(p, q - p);
    Rate r;
    if (!parse_rate(s, r) || (20u << r.bw) > a.bw) {
      log('E', "rate '%s' not understood, or wider than --bw", s.c_str());
      return 2;
    }
    phases.emplace_back(s, r);
    p = q + 1;
  }
  chip.on_frame = nullptr;

  std::vector<uint8_t> f(a.len, 0);
  f[0] = 0x08; /* data */
  memset(&f[4], 0xff, 6);
  memcpy(&f[10], kSa, 6);
  memcpy(&f[16], kSa, 6);
  uint32_t x = 1;
  for (size_t i = 40; i < f.size(); i++) {
    x = x * 1103515245 + 12345;
    f[i] = x >> 16;
  }
  bool ok = true;
  uint32_t seq = 0;
  for (size_t ph = 0; ph < phases.size() && !g_stop; ph++) {
    uint64_t st = 0, st_err = 0, wrong = 0;
    int pw_min = INT_MAX, pw_max = INT_MIN;
    const Rate &r = phases[ph].second;
    chip.on_tx_status = [&](const TxStatus &s) {
      st++;
      if (s.errors) st_err++;
      if (s.mode != r.mode || s.idx != r.idx) wrong++;
      pw_min = std::min(pw_min, s.power);
      pw_max = std::max(pw_max, s.power);
    };
    TxOptions o;
    o.rate = r;
    o.power_offset = a.power;
    o.spe = a.spe;
    o.queue = a.queue;
    const int64_t t0 = now_us();
    int64_t due = t0, stuck = 0;
    uint32_t sent = 0;
    int64_t next_temp = t0 + 1000000;
    const char *halt = nullptr;
    while (sent < a.count && !g_stop) {
      chip.pump();
      const int64_t now = now_us();
      if (st && pw_max > a.max_power) { halt = "power"; break; }
      if (now > next_temp) {
        if (a.max_temp && chip.temperature() >= a.max_temp) { halt = "temperature"; break; }
        next_temp = now + 1000000;
      }
      if (a.gap_us && now < due) {
        if (due - now > 200) sleep_us(50);
        continue;
      }
      const uint32_t phase = a.phase0 + static_cast<uint32_t>(ph);
      f[22] = static_cast<uint8_t>(seq << 4);
      f[23] = static_cast<uint8_t>(seq >> 4);
      /* rxdemo's rx.seq (DEVOURER_RX_PCTR) reads a counter at offset 26 */
      const uint32_t pctr = phase * 1000000 + sent;
      memcpy(&f[26], &pctr, 4);
      o.pid = sent % 16 == 0 ? 3 + sent / 16 % 200 : 0;
      if (chip.send(f.data(), f.size(), o)) {
        sent++;
        seq++;
        due += a.gap_us;
        stuck = 0;
      } else if (!stuck) {
        stuck = now;
      } else if (now - stuck > 1000000) {
        log('E', "no frame accepted for 1 s, %zu in flight", bus.frames_in_flight());
        ok = false;
        break;
      }
    }
    const int64_t drain = now_us() + 500000;
    while (bus.frames_in_flight() && now_us() < drain) chip.pump();
    const double s = (now_us() - t0) / 1e6;
    const int64_t tail = now_us() + 50000;
    while (now_us() < tail) chip.pump();
    const int t = chip.temperature();
    printf("{\"ev\":\"mt.tx\",\"phase\":%zu,\"rate\":\"%s\",\"sent\":%u,"
           "\"s\":%.3f,\"mbps\":%.1f,\"unreturned\":%zu,\"status\":%llu,"
           "\"status_err\":%llu,\"status_wrong_rate\":%llu,\"power_min\":%d,"
           "\"power_max\":%d,\"temp\":%d,\"halt\":\"%s\"}\n",
           ph + a.phase0, phases[ph].first.c_str(), sent, s,
           sent * a.len * 8 / s / 1e6, bus.frames_in_flight(),
           (unsigned long long)st, (unsigned long long)st_err,
           (unsigned long long)wrong, st ? pw_min : 0, st ? pw_max : 0,
           t == INT_MIN ? -999 : t, halt ? halt : "");
    if (halt) {
      log('W', "stopped: %s", halt);
      return 3;
    }
    fflush(stdout);
    if (!ok || t == INT_MIN) return 1;
    if (bus.frames_in_flight()) ok = false;
  }
  return ok ? 0 : 1;
}

/* ---- a program of our own on the card ----------------------------------- */

uint32_t mailbox(PcieBus &bus, uint32_t at) { return bus.rr(kMailbox + at); }

bool until(int ms, const std::function<bool()> &so) {
  for (const int64_t end = now_us() + ms * int64_t{1000};;) {
    const bool late = now_us() > end;
    if (so()) return true;
    if (late) return false;
    sleep_us(100);
  }
}

struct ProbeBus final : PcieBus {
  using PcieBus::PcieBus;
  bool die_loading = false; /* at the first data of a download */
  bool send_firmware(const uint8_t *buf, size_t len) override {
    if (die_loading) raise(SIGKILL);
    return PcieBus::send_firmware(buf, len);
  }
};

/* Shared by both processes. What may be touched after a death depends on it: a chip
 * that is held in reset doesn't answer, and asking it can hang it for good. */
enum Stage : uint32_t { kOpened, kStarting, kLoading, kRunning };
std::atomic<uint32_t> *g_stage = nullptr;
void stage(Stage s) {
  if (g_stage) *g_stage = s;
}

bool rom_up(PcieBus &bus, Chip &chip) {
  const int64_t t = now_us();
  stage(kStarting);
  if (!bus.start() || !chip.identify() || !chip.rom_ready()) return false;
  printf("{\"ev\":\"mt.rom\",\"chip\":\"%04x\",\"ms\":%.1f}\n", chip.chip_id(),
         (now_us() - t) / 1000.0);
  return true;
}

/* Command `cmd`: over within `ms`, and well? */
bool order(PcieBus &bus, uint32_t cmd, uint32_t arg, int ms) {
  const uint32_t done = mailbox(bus, kMbDone);
  bus.wr(kMailbox + kMbArg, arg);
  bus.wr(kMailbox + kMbCmd, cmd);
  const bool ok = until(ms, [&] { return mailbox(bus, kMbDone) == done + 1; });
  const uint32_t state = mailbox(bus, kMbState);
  if (!ok || state != 1)
    log('E', "program: command %u: %s, state %u", cmd, ok ? "over" : "not over", state);
  return ok && state == 1;
}

constexpr uint32_t kHeader = 44;
/* Entries of 2 KiB that a block takes in the event ring, by its length: header, block and
 * one word more. */
constexpr uint32_t kEntriesPerBlock = (kHeader + 8192 + 4 + 2047) / 2048;

struct Blocks { /* what the program streams, every word of it */
  uint32_t next = 0, nonce = 0;
  uint64_t good = 0, lost = 0, wrong = 0;
  uint64_t taken() const { return good + lost + wrong; }
  void operator()(const uint8_t *p, size_t len) {
    const auto word = [&](size_t at) {
      uint32_t v;
      memcpy(&v, p + at, 4);
      return v;
    };
    if (len < kHeader + 8192 || p[28] != 0xed || p[32] != 0xf5) return; /* another event */
    const uint32_t seq = word(36);
    bool ok = word(40) == nonce && word(44) == seq && word(44 + 8188) == ~seq;
    for (uint32_t k = 1; k < 2047 && ok; k++) ok = word(44 + 4 * k) == k;
    if (!ok) {
      wrong++;
      next++;
      return;
    }
    lost += seq - next;
    next = seq + 1;
    good++;
  }
};

void die_at(const char *point, const std::string &kill) {
  if (kill == point && !g_stop) raise(SIGKILL); /* (stopped: the parent may be gone) */
}

uint32_t entry_of(const Chip &chip) { /* after rom_up() */
  return chip.chip_id() == 0x7922 ? kEntryMt7922 : kEntryMt7921;
}

bool corrupt_image(PcieBus &bus, Chip &chip) {
  std::vector<uint8_t> bad(kProgram, kProgram + sizeof kProgram);
  bad[100] ^= 1;
  if (!rom_up(bus, chip)) return false;
  stage(kLoading);
  const bool taken = chip.load_program(entry_of(chip), bad.data(), bad.size());
  printf("{\"ev\":\"mt.corrupt\",\"taken\":%s}\n", taken ? "true" : "false");
  return !taken;
}

/* 64 KiB into the card's memory while the program runs, which adds them up. */
bool memory(PcieBus &bus, uint32_t seed) {
  std::vector<uint32_t> w(16384);
  uint32_t x = seed, sum = 0;
  for (uint32_t &v : w) {
    v = x = x * 1664525 + 1013904223;
    sum = (sum << 1 | sum >> 31) + v;
  }
  const int64_t t = now_us();
  const bool loaded =
      bus.load(kData, reinterpret_cast<const uint8_t *>(w.data()), w.size() * 4);
  const double ms = (now_us() - t) / 1000.0;
  const bool same = loaded && order(bus, 1, static_cast<uint32_t>(w.size()), 100) &&
                    mailbox(bus, kMbResult) == sum;
  printf("{\"ev\":\"mt.memory\",\"bytes\":%zu,\"ms\":%.2f,\"same\":%s}\n", w.size() * 4, ms,
         same ? "true" : "false");
  return same;
}

/* `count` blocks (0: until a signal), for as long as they keep coming.
 * The program sends only what the ring has room for, which it is told in kMbRoom. The
 * chip's memory is read only after the last block, or when the ring was looked at once more
 * after 2 ms without one and was empty. On an MT7922 streams through a small ring, with
 * that memory read all the time, have left the chip's internal bus dead (docs/mt7921.md,
 * "Open"). */
bool stream(PcieBus &bus, const Args &a, uint32_t count, uint32_t nonce,
            const std::string &kill) {
  Blocks b;
  b.nonce = nonce;
  const uint32_t room = (a.events - 1) / kEntriesPerBlock; /* one entry always stays empty */
  bus.poll_events([](const uint8_t *, size_t) {}); /* what the ROM left there */
  const uint32_t done = mailbox(bus, kMbDone);
  bus.wr(kMailbox + kMbRoom, room);
  bus.wr(kMailbox + kMbArg, count);
  bus.wr(kMailbox + kMbCmd, 2);
  const int64_t t = now_us();
  bool over = false, asked = false;
  uint64_t told = 0; /* blocks taken, as far as the program knows */
  uint32_t looks = 0;  /* at the chip's memory */
  int64_t longest = 0; /* round of this loop */
  for (int64_t came = t, looked = t, last = t; !over && now_us() - came < 2000000;) {
    const int64_t now = now_us(); /* before the look at the ring: this may be held up after it */
    longest = std::max(longest, now - last);
    last = now;
    if ((g_stop || now_us() - came > 1000000) && !asked) {
      asked = true;
      bus.wr(kMailbox + kMbStop, 1);
    }
    const uint64_t had = b.taken();
    bus.poll_events(std::ref(b)); /* once round the ring at most */
    if (b.taken() != had) came = now_us();
    if (b.taken() - told >= std::max(room / 4, 1u)) {
      told = b.taken();
      bus.wr(kMailbox + kMbRoom, static_cast<uint32_t>(told) + room);
      came = now_us(); /* the program may have waited for this until now */
    }
    if (((count && b.taken() >= count) || now - came > 2000) && now - looked > 200) {
      looked = now;
      looks++;
      over = mailbox(bus, kMbDone) == done + 1;
    }
    if (now - t > 50000) die_at("stream", kill);
  }
  bus.poll_events(std::ref(b)); /* what came before it was over */
  const double s = (now_us() - t) / 1e6;
  const uint32_t sent = mailbox(bus, kMbSent), state = mailbox(bus, kMbState);
  printf("{\"ev\":\"mt.stream\",\"events\":%u,\"sent\":%u,\"good\":%llu,\"lost\":%llu,"
         "\"wrong\":%llu,\"mb_s\":%.1f,\"looks\":%u,\"longest_ms\":%.1f}\n",
         a.events, sent, (unsigned long long)b.good, (unsigned long long)b.lost,
         (unsigned long long)b.wrong, b.good * 8192 / s / 1e6, looks, longest / 1000.0);
  if (!over || state != 1) log('E', "program: the stream ended badly (%d, %u)", over, state);
  return over && state == 1 && b.good == sent && (!count || sent == count) && !b.lost &&
         !b.wrong;
}

bool run_program(ProbeBus &bus, Chip &chip, const Args &a, const std::string &kill) {
  if (a.corrupt && !corrupt_image(bus, chip)) return false;
  if (!rom_up(bus, chip)) return false;
  die_at("rom", kill);
  const uint32_t entry = entry_of(chip);
  const uint32_t nonce = static_cast<uint32_t>(now_us()) | 1;
  for (uint32_t at = 0; at <= kMbRoom; at += 4) bus.wr(kMailbox + at, 0);
  bus.wr(kMailbox + kMbNonce, nonce);
  const int64_t t = now_us();
  stage(kLoading);
  die_at("unarmed", kill);
  bus.die_loading = kill == "loading" && !g_stop;
  if (!chip.load_program(entry, kProgram, sizeof kProgram)) return false;
  die_at("loaded", kill);
  stage(kRunning);
  if (!chip.start_program(entry) ||
      !until(100, [&] { return mailbox(bus, kMbMagic) == kMagic; }) ||
      mailbox(bus, kMbResponse) != (nonce ^ kResponseXor)) {
    log('E', "program: no answer (magic %08x)", mailbox(bus, kMbMagic));
    return false;
  }
  printf("{\"ev\":\"mt.program\",\"bytes\":%zu,\"ms\":%.2f}\n", sizeof kProgram,
         (now_us() - t) / 1000.0);
  if (!memory(bus, nonce)) return false;
  if (kill == "armed" || kill == "half") { /* a transfer of 8 KiB, and none or half of it */
    bus.wr(MT_PDA_ADDR, kData);
    bus.wr(MT_PDA_LEN, 8192);
    const std::vector<uint8_t> half(4096);
    if (kill == "half" && !bus.send_firmware(half.data(), half.size())) return false;
    if (!g_stop) raise(SIGKILL);
    return bus.finish_load(kData) >= 0; /* the parent may be gone */
  }
  /* A process that is to be killed streams until it is. */
  const bool endless = !kill.empty() && kill != "stop";
  return stream(bus, a, endless ? 0 : a.count_set ? a.count : 100000, nonce, kill);
}

/* Before a reset: the program is told to stop, and a transfer that was begun is ended, for
 * the loader waits for the rest even through the reset. The bytes that were missing, or -1. */
int settle(PcieBus &bus, uint32_t at, uint64_t &packets) {
  const int64_t t = now_us();
  if (at == kRunning) {
    /* It looks at this between two blocks. Those under way still come. */
    bus.wr(kMailbox + kMbStop, 1);
    for (int64_t quiet = now_us(); now_us() - quiet < 20000 && now_us() - t < 2000000;) {
      const int n = bus.poll_events([](const uint8_t *, size_t) {});
      packets += n;
      if (n) quiet = now_us();
      else sleep_us(50);
    }
  }
  return bus.finish_load(kData);
}

/* The parent, once its child is dead: what that left on the card is ended. */
bool clean_up(PcieBus &bus) {
  const int64_t t = now_us();
  const uint32_t at = *g_stage;
  uint64_t packets = 0;
  int missing = 0;
  if (at >= kLoading && bus.take_over_events()) missing = settle(bus, at, packets);
  bool ok = at == kOpened || bus.halt();
  /* A start or a stop that was cut off: once more, undisturbed. */
  if (ok && (at == kStarting || at == kLoading)) {
    ok = bus.start();
    bus.stop();
  }
  printf("{\"ev\":\"mt.cleanup\",\"stage\":%u,\"packets\":%llu,\"missing\":%d,\"reset\":%s,"
         "\"ms\":%.1f}\n",
         at, (unsigned long long)packets, missing, ok ? "true" : "false",
         (now_us() - t) / 1000.0);
  return ok && missing >= 0;
}

void end_stop(int) { raise(SIGKILL); }

/* In a process of its own, so that this one can put the card in order if it dies.
 * 0: all well, 1: not, -1: it was killed, and the card is in order again. */
int guarded(ProbeBus &bus, Chip &chip, const Args &a, const std::string &kill) {
  *g_stage = kOpened;
  fflush(stdout);
  const pid_t parent = getpid(), child = fork();
  if (child < 0) return 1;
  if (!child) {
    prctl(PR_SET_PDEATHSIG, SIGTERM); /* it then stops the card itself */
    if (getppid() != parent) _exit(1);
    const bool ok = a.cmd == "rom" ? rom_up(bus, chip) : run_program(bus, chip, a, kill);
    uint64_t packets = 0;
    if (!ok && *g_stage >= kLoading) settle(bus, *g_stage, packets);
    stage(kStarting); /* or stopping: the chip may be held in reset */
    if (kill == "stop" && !g_stop) { /* 20 ms into it, which is in the reset */
      signal(SIGALRM, end_stop);
      const struct itimerval in = {{0, 0}, {0, 20000}};
      setitimer(ITIMER_REAL, &in, nullptr);
    }
    bus.stop();
    stage(kOpened);
    fflush(stdout);
    _exit(ok ? 0 : 1);
  }
  g_child = child;
  if (g_stop) ::kill(child, SIGTERM); /* it came before that */
  const double ms = atof(kill.c_str());
  if (ms > 0) {
    const int64_t end = now_us() + static_cast<int64_t>(ms * 1000);
    for (int64_t left; (left = end - now_us()) > 0 && !g_stop;)
      sleep_us(std::min<int64_t>(left, 10000));
    if (!g_stop) ::kill(child, SIGKILL);
  }
  int st = 0;
  while (waitpid(child, &st, 0) < 0)
    if (errno != EINTR) return 1;
  g_child = 0; /* (its number may be another's soon) */
  if (WIFEXITED(st)) return WEXITSTATUS(st) ? 1 : 0;
  log('W', "the process that ran the program was killed (signal %d)", WTERMSIG(st));
  return clean_up(bus) ? -1 : 1;
}

int own_program(const Args &a) {
  signal(SIGHUP, on_signal);
  signal(SIGQUIT, on_signal);
  signal(SIGPIPE, SIG_IGN); /* a reader that has gone is no reason to leave the card */
  ProbeBus bus(a.bdf, a.events);
  if (!bus.open()) return 1;
  if (a.cmd == "program" && a.events < 1024 && pci_chip_at(a.bdf) == PciChip::Mt7922)
    log('W', "an event ring of %u: streams through a small one have left an MT7922 dead until "
        "it was unplugged", a.events);
  Chip chip(bus);
  void *m = mmap(nullptr, 4096, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  if (m == MAP_FAILED) return 1;
  g_stage = new (m) std::atomic<uint32_t>(kOpened);
  if (!a.kill.empty()) {
    if (guarded(bus, chip, a, a.kill) != -1) {
      log('E', "it should have been killed");
      return 1;
    }
    if (g_stop) return 1;
  }
  return guarded(bus, chip, a, "") == 0 && !g_stop ? 0 : 1;
}
} /* namespace */

int main(int argc, char **argv) {
  Args a;
  if (!parse(argc, argv, a))
    return usage();
  setvbuf(stdout, nullptr, _IOLBF, 0);
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

  if (a.cmd == "rom" || a.cmd == "program")
    return own_program(a);

  PcieBus bus(a.bdf);
  if (!bus.open())
    return 1;
  Chip chip(bus);
  const int64_t t0 = now_us();
  if (!bus.start())
    return 1;
  if (!chip.identify()) {
    log('E', "chip id 0x%04x is neither MT7921 nor MT7922", chip.chip_id());
    return 1;
  }
  const int64_t t1 = now_us();
  if (getenv("MT7921_DUMP")) bus.dump();
  if (!chip.load_firmware(a.fw))
    return 1;
  const int64_t t2 = now_us();
  printf("{\"ev\":\"mt.id\",\"chip\":\"%04x\",\"rev\":%u,\"six_ghz\":%s,"
         "\"temp\":%d,\"reset_ms\":%lld,\"fw_ms\":%lld}\n",
         chip.chip_id(), chip.revision(), chip.has_6ghz() ? "true" : "false",
         chip.temperature(), (long long)(t1 - t0) / 1000,
         (long long)(t2 - t1) / 1000);
  int rc = 0;
  if (a.cmd != "id") {
    if (!chip.init_mac() || !chip.monitor(a.channel, a.bw, a.band6))
      rc = 1;
    else {
      log('I', "monitor up in %lld ms", (long long)(now_us() - t0) / 1000);
      rc = a.cmd == "rx"    ? run_rx(chip, a)
           : a.cmd == "hop" ? run_hop(chip, a)
                            : run_tx(chip, bus, a);
    }
    print_types(chip);
  }
  bus.stop();
  return rc;
}
