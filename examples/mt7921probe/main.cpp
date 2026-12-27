/* mt7921probe — staged bring-up and fixed-rate transmit probe for MT7921E /
 * MT7922E (src/mt7921), on the core itself and not through Mt7921Radio.
 *
 *   mt7921probe --bdf 0000:02:00.0 --fw DIR id
 *   mt7921probe ... rx --channel 36 [--bw 80] [--seconds 10]
 *   mt7921probe ... hop --channel 36 --channel2 40 --count 60
 *   mt7921probe ... tx --channel 36 --rates 6M,MCS7,VHT8x2/80 --count 1000
 *                      [--len 1000] [--gap-us 1000] [--power N] [--spe N]
 *
 * tx sends one phase per rate. Every frame carries phase * 1000000 + counter, so
 * a witness can say exactly which ones arrived (rxdemo's rx.seq); the chip's own TX status is
 * reported beside it and is not evidence that anything was decodable.
 *
 * It stops when the chip reports more than --max-power (half dBm, default 26 =
 * 13 dBm). --max-temp C adds a stop on temperature for bench runs; it is off by
 * default and is no limit of the chip. The firmware's own protection stays on.
 *
 * Events are JSON lines on stdout, diagnostics on stderr. */

#include <algorithm>
#include <climits>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "mt7921/Chip.h"
#include "mt7921/PcieBus.h"

using namespace mt7921;

namespace {
volatile sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

/* The canonical test source address (examples/tx, examples/rx). */
const uint8_t kSa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};

struct Args {
  std::string bdf, fw, cmd, rates = "6M";
  uint32_t channel = 36, bw = 20, seconds = 10, count = 100, len = 1000,
           gap_us = 1000, spe = 24, queue = 0x10, phase0 = 0, channel2 = 40;
  int power = 0, max_power = 26, max_temp = 0;
  bool band6 = false;
};

int usage() {
  fprintf(stderr,
          "usage: mt7921probe --bdf B --fw DIR id|rx|tx|hop [--channel N] [--6g]\n"
          "  [--bw 20|40|80|160] [--seconds N] [--rates R,R..] [--count N]\n"
          "  [--len N] [--gap-us N] [--power N] [--spe N] [--queue N]\n"
          "  [--max-power HALF_DBM] [--max-temp C]\n");
  return 2;
}

bool parse(int argc, char **argv, Args &a) {
  for (int i = 1; i < argc; i++) {
    const std::string s = argv[i];
    if (s == "id" || s == "rx" || s == "tx" || s == "hop") { a.cmd = s; continue; }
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
    else if (s == "--count") a.count = n;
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
} /* namespace */

int main(int argc, char **argv) {
  Args a;
  if (!parse(argc, argv, a))
    return usage();
  setvbuf(stdout, nullptr, _IOLBF, 0);
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);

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
