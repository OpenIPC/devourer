/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#pragma once

/* Chip — the Connac2 core for MT7921 / MT7922: firmware download, MCU
 * commands, channel and monitor setup, RX parsing and TX descriptors. Knows
 * nothing about the bus (Bus.h).
 *
 * One thread at a time, polled. Mt7921Radio is the IRadio on top of it. */

#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "Bus.h"

namespace mt7921 {

struct Rate {
  uint32_t mode = 1; /* PhyMode */
  uint32_t idx = 11; /* hardware rate index; 11 = OFDM 6M */
  uint32_t nss = 1;
  uint32_t bw = 0;   /* 0..3 = 20/40/80/160 */
  uint32_t gi = 0;   /* HT/VHT: 1 = short. HE: 0/1/2 = 0.8/1.6/3.2 us */
  uint32_t ltf = 0;  /* HE: 0/1/2 = 1x/2x/4x */
  bool ldpc = false, stbc = false;
};
/* The pairs HE SU defines: 0.8 us with any field, 2x + 1.6 us, 4x + 3.2 us. */
constexpr bool he_gi_ltf_valid(uint32_t gi, uint32_t ltf) {
  return gi <= 2 && ltf <= 2 && (gi == 0 || gi == ltf);
}
/* "6M", "MCS7", "HT15", "VHT8x2", "HE11x2", then any of /20 /40 /80 /160
 * /SGI /LDPC /STBC; HE: /LTF1 /LTF4 (default 2x), /GI16 /GI32 (default 0.8). */
bool parse_rate(const std::string &s, Rate &out);
std::string rate_name(uint32_t mode, uint32_t idx, uint32_t nss);

struct RxFrame {
  const uint8_t *data;
  size_t len;
  bool fcs_err;
  uint32_t tsf;      /* chip microseconds, 0 if absent */
  bool has_rate;
  uint32_t mode, idx, nss, bw, gi;
  bool ldpc, stbc;
  int rssi[2];       /* dBm */
  uint32_t ch;
};

/* One TX status, as the chip reports it. "acked/ok" is the chip's opinion; it
 * says nothing about whether anyone could decode the frame. */
struct TxStatus {
  uint32_t pid, mode, idx, nss, bw;
  uint32_t errors; /* TXS0 [22:16] */
  int power;       /* raw TXS1 [7:0], half dB */
};

struct TxOptions {
  Rate rate;
  int power_offset = 0; /* signed steps of the TXD field */
  uint32_t spe = 24;    /* antenna map; 24 = both chains for one stream */
  uint32_t queue = 0x10; /* LMAC_ALTX0: takes the air sooner than LMAC_BE */
  uint32_t pid = 0;     /* >= 3 asks for a TX status */
  /* Unicast: expect an ACK, and send again without one. The chip counts only ACKs to
   * own_address(), so the frame's sender has to be that. */
  bool ack = false;
  uint32_t tries = 1;   /* with `ack`: how often at most, 1..TX_TRIES_MAX */
  uint32_t tag = 0;     /* comes back in Chip::on_tx_done */
};

class Chip {
public:
  explicit Chip(Bus &bus) : _bus(bus) {
    _bus.on_tx_done = [this](const TxDone &d) { tx_done(d); };
    for (size_t i = 0; i < kFlights; i++)
      _open[i] = static_cast<uint16_t>(i);
  }
  ~Chip() { _bus.on_tx_done = nullptr; }

  bool identify(); /* readable any time the bus answers */
  uint32_t chip_id() const { return _id; }
  uint32_t revision() const { return _rev; }
  const uint8_t *mac() const { return _mac; }
  bool has_6ghz() const { return _has_6g; }

  /* `dir` holds linux-firmware's WIFI_*.bin, decompressed. */
  bool load_firmware(const std::string &dir);
  /* Instead of load_firmware(): a program of the caller's on the WF MCU, started
   * by the boot ROM. After Bus::start(): rom_ready(), load_program(), start_program().
   * The image is in whole words and ends in the ROM's checksum word; a wrong one is
   * refused, and the next try needs a new start(). The ROM jumps without an answer: the
   * program has to give a sign of its own. What it sends comes from the bus, not from
   * pump(). Example with the program's source: examples/mt7921probe. */
  bool rom_ready();
  bool load_program(uint32_t entry, const uint8_t *image, size_t size);
  bool start_program(uint32_t entry);
  bool init_mac();
  bool monitor(uint32_t channel, uint32_t bw_mhz, bool band6, int ht40 = 0);
  /* Before monitor(): pass frames with a bad FCS on, marked fcs_err. */
  bool keep_bad_fcs = false;
  /* The one unicast address the chip acknowledges, its own until this is
   * called. After monitor(). False: the one before still applies, or, if the chip has
   * stopped answering, nobody knows which, and is_own() is false for all. */
  bool set_address(const uint8_t mac[6]) { return set_address(mac, kQuickReplyMs); }
  bool is_own(const uint8_t mac[6]) const {
    return _own_known && !std::memcmp(mac, _own, 6);
  }
  /* How soon the best-effort queue takes the air: AIFS in slots after the 16 us
   * SIFS, contention window in slots. After monitor(). */
  bool set_be_access(uint32_t aifsn, uint32_t cw_min, uint32_t cw_max);
  /* Channel change on a running monitor: the switch, then the sniffer's own
   * channel. */
  bool retune(uint32_t channel, uint32_t bw_mhz, bool band6, int ht40 = 0) {
    return set_channel(channel, bw_mhz, band6, ht40) &&
           (_tuned = sniffer_channel());
  }
  /* `ht40`: which side the second 20 MHz is on, +1 above or -1 below. Only
   * 2.4 GHz has the choice; elsewhere the channel plan fixes it. 0 = pick. */
  bool set_channel(uint32_t channel, uint32_t bw_mhz, bool band6, int ht40 = 0);
  static uint32_t center_channel(uint32_t channel, uint32_t bw, bool band6,
                                 int ht40);
  bool retune_sniffer() { return sniffer_channel(); }
  /* False from the start of a channel change until all of it has worked: after
   * one that failed the firmware may be on either channel. */
  bool tuned() const { return _tuned; }
  int temperature(); /* deg C, INT32_MIN if not answered */

  /* The 802.11 header's length; 0: a frame send() never takes. */
  static uint32_t header_len(const uint8_t *frame, size_t len);
  bool send(const uint8_t *frame, size_t len, const TxOptions &o);
  /* Before a frame that wants an ACK from `mac`, to learn why it can't go: send()
   * does the same, but its false says "no room". Busy: frames in flight name every
   * entry; pump() and ask again. */
  enum class PeerState { Ready, Busy, Refused };
  PeerState add_peer(const uint8_t mac[6]) {
    const int e = peer_entry(mac);
    return e > 0 ? PeerState::Ready : e ? PeerState::Refused : PeerState::Busy;
  }

  /* Give everything received to the callbacks. */
  int pump();
  std::function<void(const RxFrame &)> on_frame;
  std::function<void(const TxStatus &)> on_tx_status;
  /* Every frame the chip is done with, with its TxOptions::tag. */
  std::function<void(const TxDone &)> on_tx_done;
  /* When a new peer may have the place of one with a frame in flight, see overdue():
   * after the first of these if the chip has given back a later frame of the same
   * queue, after the second in any case. */
  int64_t peer_lost_us = 5000000, peer_silent_us = 60000000;

  std::map<uint32_t, uint64_t> packet_types; /* RXD type -> count */
  uint64_t rx_rejected = 0;

private:
  friend struct Mt7921ChipTest;
  enum Kind { CMD, EXT, CE, UNI };
  /* Replies start at the RXD. An empty reply means timeout. */
  static constexpr int kReplyMs = 3000;
  /* For commands sent while others wait for the radio; the answer takes about 1 ms. */
  static constexpr int kQuickReplyMs = 300;
  bool command(Kind kind, uint8_t cid, const void *data, size_t len, bool wait,
               std::vector<uint8_t> *reply = nullptr, bool query = false,
               int wait_ms = kReplyMs);
  bool uni(uint8_t cid, const void *data, size_t len, const char *what,
           int wait_ms = kReplyMs);
  bool ext(uint8_t cid, const void *data, size_t len, const char *what);
  bool load_patch(const std::string &path);
  bool load_ram(const std::string &path);
  bool download(uint32_t addr, uint32_t len, uint32_t mode, const uint8_t *p);
  bool capabilities();
  bool chip_config(const char *text);
  bool channel_command(uint8_t cid);
  bool sniffer_channel();
  bool injection_peer();
  int peer_entry(const uint8_t mac[6]); /* -1: refused, 0: busy */
  void tx_done(const TxDone &d);
  bool device_info(const uint8_t mac[6], int wait_ms);
  bool set_address(const uint8_t mac[6], int wait_ms);
  void packet(const uint8_t *p, size_t len);
  void frame(const uint8_t *p, size_t len);

  Bus &_bus;
  uint32_t _id = 0, _rev = 0;
  uint8_t _mac[6] = {}, _own[6] = {}; /* _own: the last one the chip confirmed */
  bool _own_known = false;
  /* Station-table entries 1..8. A new peer takes the longest unused one that no
   * frame in flight names; that costs one firmware command, about a millisecond. */
  struct Peer {
    uint8_t mac[6];
    uint64_t used; /* 0: free */
    uint32_t flying;
  } _peers[8] = {};
  /* A new peer that found frames to eight others in flight, and the place that takes
   * no more of them until it is free, or until that peer has not asked for 100 ms. */
  struct {
    Peer *place;
    uint8_t mac[6];
    int64_t until;
  } _next = {};
  /* The frames in flight; the bus gets a frame's place here as its tag. */
  struct Flight {
    uint32_t tag, queue;
    Peer *peer;  /* or nullptr */
    int64_t at;  /* when it was handed over, */
    uint64_t nth; /* and as which */
    bool out;
  };
  static constexpr size_t kFlights = Bus::kTxSlots;
  Flight _flights[kFlights] = {};
  uint16_t _open[kFlights]; /* the free ones, _opens of them */
  size_t _opens = kFlights;
  uint64_t _sent = 0, _back[32] = {}; /* the last one given back, by queue */
  bool overdue(const Flight &f) const;
  size_t drop_overdue();
  uint64_t _peer_clock = 0;
  int64_t _peer_hold = 0; /* no new peer before this time */
  int _peer_silent = 0;   /* peer commands without an answer, in a row */
  bool _has_6g = false;
  uint8_t _seq = 0;
  int _want_seq = -1, _want_cid = -1; /* -1: none; any */
  std::vector<uint8_t> _reply;
  uint32_t _ch = 36, _center = 36, _bw = 0;
  bool _band6 = false, _tuned = false;
};

} /* namespace mt7921 */
