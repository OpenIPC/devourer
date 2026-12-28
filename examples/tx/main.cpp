#include <atomic>
#include <cassert>
#include <chrono>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(_MSC_VER)
  /* libusb.h explicitly: the pre-seam RtlUsbAdapter.h used to pull it in
   * for every consumer; the bus-neutral RtlAdapter.h no longer does. */
  #include <libusb.h>
  #include <windows.h>
  #include <process.h>
  typedef int pid_t;
  #define fork() (0)
  #define sleep(seconds) Sleep((seconds)*1000)
#elif defined(__ANDROID__)
  #include <libusb.h>
#elif defined(__APPLE__)
  #include <unistd.h>
  #include <libusb.h>
#else
  #include <unistd.h>
  #include <libusb-1.0/libusb.h>
#endif

#include "BfReportDetect.h"
#include "ChannelFreq.h"
#include "DeviceSession.h"
#include "cell/RxReceipt.h"
#include "HopSchedule.h"
#include "hopset/HopsetAuthority.h"
#include "hopset/HopsetEvents.h"
#include "hopset/HopsetFusion.h"
#include "hopset/HopsetSense.h"
#include "hopset/HopsetWire.h"
#include "RxPacket.h"
#include "stream_stdin.h"
#include "SweepSpec.h"
#include "TxPower.h" /* txpkt_pwr_db_for_step — DEVOURER_TX_PKT_OFSET fan-out */
#include "caps_event.h"
#include "poll_skip.h"
#include "station_arm_env.h"
#if defined(DEVOURER_HAVE_JAGUAR1)
#include "jaguar1/RtlJaguarDevice.h"
#endif
#if defined(DEVOURER_HAVE_JAGUAR2)
#include "jaguar2/RtlJaguar2Device.h"
#endif
#if defined(DEVOURER_HAVE_JAGUAR3)
#include "jaguar3/RtlJaguar3Device.h"
#endif
#include "RtlAdapter.h"
#include "SignalStop.h"
#include "UsbOpen.h"
#if defined(DEVOURER_HAVE_KESTREL)
#include "kestrel/KestrelUsb3Switch.h"
#endif
#if defined(DEVOURER_HAVE_SDIO)
#include "SdioTransport.h"
#endif
#if defined(DEVOURER_HAVE_JAGUAR2_8822B)
#include "jaguar2/Jaguar2Usb3Switch.h"
#endif
#if defined(DEVOURER_HAVE_PCIE)
#include "PcieTransport.h"
#include "pcie_env.h"
#endif
#include "WiFiDriver.h"
#include "IRtlRadio.h"
#include "env_config.h"
#include "RadiotapBuilder.h"
#include "logger.h"

#define USB_VENDOR_ID 0x0bda

  /* Known USB product IDs driven by this library — same set as the RX demo
   * (examples/rx/main.cpp). */
  static constexpr uint16_t kRealtekProductIds[] = {
      0x8812, 0x0811, 0xa811, 0xb811, 0x8813,
      0xb812, 0xb82c, /* RTL8822BU (Jaguar2); OEM VIDs via DEVOURER_VID/PID */
      0xc82c, 0xc82e, 0xc812,         /* RTL8822CU/8812CU (Jaguar3 CU) */
      /* a81a = BL-M8812EU2. 881a also ships on the Jaguar1 RTL8812AU-VS
       * (observed: chip-id 0x04) — the factory dispatches on the SYS_CFG2
       * chip-id, not the PID, so the collision is harmless. */
      0x881a, 0x881b, 0x881c, 0xa81a, /* RTL8812EU (Jaguar3 EU) */
      0xe822, 0xa82a,                 /* RTL8822EU (Jaguar3 EU) */
      0xf72b, 0xb733, /* RTL8731BU/RTL8733BU Wi-Fi function (HALMAC 87xx);
                         b733 is the combo module's ID from the vendor table */
  };

  /* Event sink for the demo's own JSONL emissions (packetProcessor is a free
   * function) — points at the main() Logger's sink, set before InitWrite(). */
  static devourer::EventSink *g_ev = nullptr;

  /* Process-start reference for the init.timing events (see src/InitTimer.h).
   * stage=txdemo.first_tx_submit is the end-to-end "ready to TX" mark:
   * exec → first bulk-OUT submitted. */
  static const std::chrono::steady_clock::time_point g_proc_start =
      std::chrono::steady_clock::now();
  static long long ms_since_start() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now() - g_proc_start)
        .count();
  }

/* Build a radiotap header carrying CHANNEL (freq) + TX_FLAGS, then append the
 * 802.11 body. The library reads the CHANNEL field and FastRetunes per packet. */
static std::vector<uint8_t> build_frame_with_channel(uint16_t freq,
                                                     const uint8_t *body,
                                                     size_t body_len) {
  std::vector<uint8_t> f;
  /* version, pad, len(le16)=14, present(le32)= CHANNEL(bit3)|TX_FLAGS(bit15) */
  const uint8_t hdr[] = {0x00, 0x00, 0x0e, 0x00, 0x08, 0x80, 0x00, 0x00};
  f.insert(f.end(), hdr, hdr + sizeof(hdr));
  f.push_back(freq & 0xff);          /* CHANNEL freq le16 */
  f.push_back((freq >> 8) & 0xff);
  f.push_back(0x00);                  /* CHANNEL flags le16 (unused) */
  f.push_back(0x00);
  f.push_back(0x08);                  /* TX_FLAGS le16 */
  f.push_back(0x00);
  f.insert(f.end(), body, body + body_len);
  return f;
}

/* Rebuild a rate-less beacon's radiotap to carry a DBM_TX_POWER field (signed
 * dB), for validating the library's per-packet TX-power path (Jaguar2 honours
 * it as a per-packet offset quantized to the TXPWR_OFSET LUT). Keeps it
 * rate-less so SetTxMode still supplies the rate. `body`/`body_len` is the
 * 802.11 frame (radiotap already stripped). Present = DBM_TX_POWER(bit10) |
 * TX_FLAGS(bit15); fields in ascending bit order with natural alignment. */
static std::vector<uint8_t> build_frame_with_pkt_pwr(int8_t db,
                                                     const uint8_t *body,
                                                     size_t body_len) {
  std::vector<uint8_t> f;
  const uint8_t hdr[] = {0x00, 0x00, 0x0c, 0x00, 0x00, 0x84, 0x00, 0x00};
  f.insert(f.end(), hdr, hdr + sizeof(hdr));
  f.push_back(static_cast<uint8_t>(db)); /* DBM_TX_POWER (offset 8, 1 signed B) */
  f.push_back(0x00);                     /* pad to 2-byte align for TX_FLAGS */
  f.push_back(0x08);                     /* TX_FLAGS le16 */
  f.push_back(0x00);
  f.insert(f.end(), body, body + body_len);
  return f;
}

/* Adaptive hopset (DEVOURER_HOP_ADAPTIVE=1): this side is the schedule
 * authority. File-scope because packetProcessor — a free function running on
 * the RX thread under DEVOURER_TX_WITH_RX=thread — is where follower
 * proposals arrive; the mutex covers the machine and the view together. */
static std::mutex g_hopset_mu;
static std::optional<devourer::hopset::HopsetKeys> g_hopset_keys;
static std::optional<devourer::hopset::HopsetAuthority> g_hopset_auth;
static std::optional<devourer::hopset::AdaptiveScheduleView> g_hopset_view;
static IRadio *g_hopset_dev = nullptr;
static std::atomic<uint64_t> g_hopset_tick_slot{0};
/* Quiet-window sensing (DEVOURER_TX_SENSE=1) and the fusion layer that decides
 * whether this side's own evidence may act on the schedule. */
static std::optional<devourer::hopset::HopsetSensor> g_hopset_sensor;
static devourer::hopset::FusionConfig g_hopset_fusion;
static uint64_t g_hopset_tx_originated = 0;
static size_t g_hopset_pending_bit = SIZE_MAX;
static bool g_hopset_pending_restore = false;
static uint32_t g_hopset_delays = 0;

/* DEVOURER_TX_SENSE_INJECT — synthetic per-channel occupancy for this side's
 * sensor. A TEST LEVER, in the same spirit as DEVOURER_HOP_ADAPTIVE_SCRIPT and
 * DEVOURER_HOP_MUTE, not a production knob: it exists because the two
 * endpoint-disagreement scenarios cannot be built on a bench where the
 * adapters sit inches apart and any interferer strong enough to degrade one is
 * equally audible at the other. Indexed by base-hopset position; negative
 * means "read the hardware for this one". */
static std::vector<double> g_sense_inject;

/* Execute the authority's actions (caller holds g_hopset_mu). Commit and
 * status frames air as their own small MPDUs beside the payload stream, so
 * caller payload bytes are never touched. */
static void hopset_route(
    const std::vector<devourer::hopset::HopsetAction> &acts) {
  for (const auto &a : acts) {
    if (a.kind == devourer::hopset::HopsetAction::Activate) {
      g_hopset_view->set_state(a.state);
      if (g_hopset_sensor)
        g_hopset_sensor->on_activation(a.state.active_mask,
                                       g_hopset_auth->round_of(
                                           g_hopset_tick_slot.load()));
      if (g_hopset_pending_bit != SIZE_MAX) {
        const uint64_t b = uint64_t(1) << g_hopset_pending_bit;
        if (g_hopset_pending_restore)
          g_hopset_tx_originated &= ~b;
        else
          g_hopset_tx_originated |= b;
        g_hopset_pending_bit = SIZE_MAX;
      }
    } else if (a.kind == devourer::hopset::HopsetAction::SendControl) {
      /* robust 6M radiotap + broadcast probe-req header + the authenticated
       * HopsetWire bytes */
      std::vector<uint8_t> frame =
          devourer::build_stream_radiotap(devourer::parse_tx_mode_str("6M"));
      static const uint8_t sa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};
      uint8_t hdr[24] = {0x40, 0x00, 0x00, 0x00, 0xff, 0xff,
                         0xff, 0xff, 0xff, 0xff};
      std::memcpy(hdr + 10, sa, 6);
      std::memcpy(hdr + 16, sa, 6);
      hdr[22] = 0x90;
      hdr[23] = 0x00;
      frame.insert(frame.end(), hdr, hdr + 24);
      const auto body = devourer::hopset::hopset_encode(a.msg, *g_hopset_keys);
      frame.insert(frame.end(), body.begin(), body.end());
      if (g_hopset_dev)
        g_hopset_dev->send_packet(frame.data(), frame.size());
    } else if (a.kind == devourer::hopset::HopsetAction::Event) {
      devourer::hopset::emit_action(*g_ev, a, "tx",
                                    g_hopset_tick_slot.load());
    }
  }
}

/* Take one quiet-window observation on the channel we are dwelling on.
 *
 * The discipline is chanscout's, with one hazard chanscout does not have: on
 * this side the PREVIOUS dwell's own transmissions also raced through these
 * counters, so the settle must outlast both the retune and the last queued
 * frame draining. The barrier read resets the deltas; everything after it
 * belongs to this channel and this window alone.
 *
 * window_us is measured, not nominal — the hardware keeps counting during the
 * read's own bus round-trips, so excluding that time would inflate the rate. */
static bool hopset_sense_window(IRtlRadio *dev, uint32_t settle_us,
                                uint32_t window_us, bool with_nhm,
                                devourer::hopset::SensePhase phase,
                                uint64_t slot, uint64_t round,
                                uint32_t base_index, bool probe, int channel,
                                uint32_t generation) {
  if (!dev || !g_hopset_sensor)
    return false;
  /* An injected channel skips the hardware entirely — on a part whose front
   * end is blind on this band the counters would be a fiction anyway — but it
   * still spends the settle and the window, so the slot budget and the
   * duty-cycle cost of sensing are exactly what an un-injected run pays. */
  const double inject =
      base_index < g_sense_inject.size() ? g_sense_inject[base_index] : -1.0;
  const auto t_settle0 = std::chrono::steady_clock::now();
  if (settle_us)
    std::this_thread::sleep_for(std::chrono::microseconds(settle_us));
  if (inject < 0.0)
    (void)dev->GetRxEnergy(/*with_nhm=*/false); /* DISCARD BARRIER */
  const auto t_w0 = std::chrono::steady_clock::now();
  std::this_thread::sleep_for(std::chrono::microseconds(window_us));
  const auto t_r0 = std::chrono::steady_clock::now();
  const RxEnergy e = inject < 0.0 ? dev->GetRxEnergy(with_nhm) : RxEnergy{};
  const auto t_r1 = std::chrono::steady_clock::now();
  auto us = [](auto a, auto b) {
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(b - a).count());
  };

  devourer::hopset::TxSenseSample x;
  x.slot = slot;
  x.round = round;
  x.base_index = base_index;
  x.phase = phase;
  x.probe = probe;
  x.window_us = us(t_w0, t_r1);
  if (inject >= 0.0) {
    x.injected = true;
    x.injected_occupancy = inject;
    x.flags |= devourer::hopset::kTsInjected;
    devourer::hopset::SenseScore isc;
    const bool iscored =
        devourer::hopset::score_sample(x, g_hopset_sensor->config(), isc);
    {
      std::lock_guard<std::mutex> lk(g_hopset_mu);
      g_hopset_sensor->ingest(x);
    }
    devourer::hopset::emit_sense(*g_ev, x, channel, generation,
                                 us(t_settle0, t_w0), 0, isc.occupancy,
                                 iscored);
    return true;
  }
  x.valid_fa = e.valid_fa;
  x.fa_ofdm = e.fa_ofdm;
  x.fa_cck = e.fa_cck;
  x.cca_ofdm = e.cca_ofdm;
  x.cca_cck = e.cca_cck;
  x.valid_igi = e.valid_igi;
  x.igi = e.igi;
  if (e.valid_nhm) {
    uint32_t total = 0;
    for (int i = 0; i < 12; ++i)
      total += e.nhm[i];
    x.valid_nhm = total > 0;
    x.nhm_busy_pct =
        total ? static_cast<uint8_t>(100u * (total - e.nhm[0]) / total) : 0;
    x.nhm_env_pct = e.nhm_env_ratio_pct;
    x.nhm_duration = e.nhm_duration;
  } else {
    x.flags |= devourer::hopset::kTsNhmMissing;
  }
  x.valid_clm = e.valid_clm;
  x.clm_ratio_pct = e.clm_ratio_pct;
  if (!e.valid_fa && !e.valid_igi && !x.valid_nhm)
    x.flags |= devourer::hopset::kTsReadFailed;

  devourer::hopset::SenseScore sc;
  const bool scored =
      devourer::hopset::score_sample(x, g_hopset_sensor->config(), sc);
  {
    std::lock_guard<std::mutex> lk(g_hopset_mu);
    g_hopset_sensor->ingest(x);
  }
  devourer::hopset::emit_sense(*g_ev, x, channel, generation,
                               us(t_settle0, t_w0), us(t_r0, t_r1),
                               sc.occupancy, scored);
  return true;
}

/* Atomic: the station arm reads it from the main thread as proof the RX loop
 * is running. */
static std::atomic<int> g_rx_count{0};
/* Windowed RX receipts (src/cell/RxReceipt.h): DEVOURER_TX_RECEIPTS=1 arms
 * the transmitter-side ledger. Receipts name our TA — DEVOURER_TX_SA when
 * set, else the canonical SA — and anything else refuses to absorb. */
static const bool g_receipts_on =
    std::getenv("DEVOURER_TX_RECEIPTS") != nullptr;
static devourer::cell::ReceiptLedger g_receipt_ledger;
static uint8_t g_receipt_ta[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};

static void packetProcessor(const Packet &packet) {
  /* C2H packets are chip-side status (one per TX during concurrent TX+RX on
   * Jaguar3), not 802.11 frames — skip before counting/parsing. */
  if (packet.RxAtrib.pkt_rpt_type == RX_PACKET_TYPE::C2H_PACKET)
    return;
  const int rx_n = ++g_rx_count;
  /* Windowed RX receipts (DEVOURER_TX_RECEIPTS=1, needs TX_WITH_RX=thread):
   * a plain data frame whose body parses as a receipt TLV naming OUR TA is
   * the receiver's delivered-set update (src/cell/RxReceipt.h). Every
   * absorbed receipt is emitted WITH its TLV hex — the verifier replays the
   * merge against the receiver's own rx.seq ledger, so decimating here would
   * break the frame-exact comparison. */
  if (g_receipts_on &&
      packet.Data.size() >= 24 + devourer::cell::kReceiptHeader &&
      packet.Data[0] == 0x08) {
    const uint8_t *tlv = packet.Data.data() + 24;
    const size_t tlv_len = packet.Data.size() - 24;
    const long fresh = g_receipt_ledger.absorb(tlv, tlv_len, g_receipt_ta);
    if (fresh >= 0) {
      devourer::Ev(*g_ev, "tx.receipt")
          .t()
          .f("fresh", fresh)
          .f("total", (unsigned long long)g_receipt_ledger.delivered_total())
          .f("covered",
             (unsigned long long)g_receipt_ledger.highest_covered())
          .f("receipts", (unsigned long long)g_receipt_ledger.receipts())
          .hex("tlv", tlv, tlv_len);
      return;
    }
  }
  /* RX liveness marker for the TX+RX=thread mode: first frame + every 500th.
   * Without it a deaf RX loop is indistinguishable from a quiet channel. */
  if (rx_n == 1 || rx_n % 500 == 0) {
    devourer::Ev(*g_ev, "rx.count")
        .f("total", rx_n)
        .f("len", packet.Data.size());
  }
  /* BF self-sounding report detector (DEVOURER_BF_DETECT_REPORT modes 1-4,
   * shared with rxdemo): with DEVOURER_TX_WITH_RX=thread this is how
   * a single-radio sounder surfaces its own captured beamforming reports. */
  devourer::bf::detect_report(packet);
  /* Surface frames whose source MAC matches the txdemo's injected beacon
   * (57:42:75:05:d6:00). The 802.11 header starts at packet.Data[0]; SA is
   * at bytes [10..15] for a non-FromDS, non-ToDS frame. */
  if (packet.Data.size() >= 16) {
    static const uint8_t kTxSa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};
    if (std::memcmp(packet.Data.data() + 10, kTxSa, 6) == 0) {
      static int hits = 0;
      ++hits;
      /* rx.txhit fields are parsed by tests/regress.py — keep names stable. */
      devourer::Ev(*g_ev, "rx.txhit")
          .f("hits", hits)
          .f("total_rx", rx_n)
          .f("len", packet.Data.size());
    }
  }
  /* The receiver's feedback opportunity: an authenticated exclusion or
   * restoration proposal. The authority validates it against its own
   * structural limits and answers with a commit (or a status carrying the
   * rejection reason) — the receiver decides which channel, never how much
   * of the schedule may change at once. */
  if (g_hopset_auth && packet.Data.size() > 24 + 16 &&
      packet.Data[0] == 0x40) {
    devourer::hopset::HopsetMsg hm;
    if (devourer::hopset::hopset_decode(packet.Data.data() + 24,
                                        packet.Data.size() - 24,
                                        *g_hopset_keys, 0, hm) ==
            devourer::hopset::HopsetReason::None &&
        (hm.type == devourer::hopset::HT_PROPOSAL ||
         (hm.type == devourer::hopset::HT_STATUS && hm.role == 0))) {
      std::lock_guard<std::mutex> lk(g_hopset_mu);
      const uint64_t now = g_hopset_tick_slot.load();
      if (hm.type == devourer::hopset::HT_STATUS) {
        /* The receiver's heartbeat. It has nothing to propose, which is
         * exactly why it matters: without it a content receiver is
         * indistinguishable from a deaf one, and the failsafe below would
         * fire on a link that is working. */
        g_hopset_auth->note_feedback(now);
      } else if (g_hopset_sensor &&
                 g_hopset_fusion.mode !=
                     devourer::hopset::FusionMode::RxAuthoritative) {
        /* Let this side's own evidence object — but only ever on the grounds
         * that the move leaves US worse off, never that we disagree about the
         * receiver's target. See HopsetFusion.h. */
        devourer::hopset::HopsetDecision rx;
        rx.kind = devourer::hopset::HopsetDecision::Kind::ProposeExclude;
        rx.proposed_mask = hm.active_mask;
        rx.reason_bitmap = hm.reason_bitmap;
        rx.chans.resize(g_hopset_view->base_size());
        const uint64_t cur = g_hopset_auth->state().generation
                                 ? g_hopset_auth->state().active_mask
                                 : devourer::hopset::full_mask(
                                       g_hopset_view->base_size());
        const uint64_t gone = cur & ~hm.active_mask;
        for (size_t i = 0; i < g_hopset_view->base_size(); ++i)
          if (gone & (uint64_t(1) << i))
            rx.target_index = i;
        auto cand = g_hopset_sensor->evaluate(g_hopset_auth->round_of(now));
        devourer::hopset::FusionInput in;
        in.rx = &rx;
        in.tx = &cand;
        in.active_mask = cur;
        in.feedback_age_rounds = g_hopset_auth->feedback_age_rounds(now);
        in.now_round = g_hopset_auth->round_of(now);
        in.consecutive_delays = g_hopset_delays;
        const auto f = devourer::hopset::fuse(g_hopset_fusion, in);
        g_hopset_sensor->clear_outstanding(g_hopset_auth->round_of(now));
        if (f.veto == devourer::hopset::FusionVeto::BroadTxDegradation ||
            f.veto == devourer::hopset::FusionVeto::RemainingWorse) {
          ++g_hopset_delays;
          devourer::hopset::emit_fusion(
              *g_ev, f, now, in.now_round,
              devourer::hopset::fusion_mode_name(g_hopset_fusion.mode));
          /* Answer, always: a silently dropped proposal leaves the receiver
           * latched until its retries run out. */
          hopset_route(g_hopset_auth->reject_proposal(
              hm, devourer::hopset::HopsetReason::TxVeto, now));
        } else {
          g_hopset_delays = 0;
          /* Record the pass-through as deliberately as the veto. When this
           * side saw a clean band and let a proposal through anyway — the
           * hidden node — the only evidence that it HAD a view and declined
           * to argue is this event; without it, a blind sensor and a
           * disciplined one look identical in the log. */
          devourer::hopset::emit_fusion(
              *g_ev, f, now, in.now_round,
              devourer::hopset::fusion_mode_name(g_hopset_fusion.mode));
          hopset_route(g_hopset_auth->on_proposal(hm, now));
        }
      } else {
        hopset_route(g_hopset_auth->on_proposal(hm, now));
      }
    }
  }
}

void usb_event_loop(Logger_t _logger, libusb_context *ctx) {
  /* No context on the SDIO path: an SDIO host need not have a USB bus at
   * all, and libusb_init fails outright on one that does not. */
  if (ctx == nullptr)
    return;
  /* Poll with a timeout (not the blocking libusb_handle_events) so the thread
   * notices g_devourer_should_stop and returns — letting main() join it before
   * libusb_exit. A still-running event thread inside libusb at exit time trips
   * libusb's mutex-destroy assertion (SIGABRT/core dump). */
  while (!g_devourer_should_stop) {
    struct timeval tv {0, 100000};
    int r = libusb_handle_events_timeout_completed(ctx, &tv, nullptr);
    /* TIMEOUT is normal poll-expiry; INTERRUPTED (EINTR) is a transient wakeup
     * (a signal hit the underlying poll, more likely under concurrent USB load).
     * Neither is fatal. Do NOT break on them: this thread services async TX
     * completions, so if it exits, the completion callbacks stop firing,
     * submitted URBs are never freed, and within a few frames every
     * libusb_submit_transfer fails — the "TX works briefly then every send
     * fails" wedge (seen intermittently while an RX ran concurrently). Keep
     * polling; only log a genuinely unexpected error and carry on. */
    if (r < 0 && r != LIBUSB_ERROR_TIMEOUT && r != LIBUSB_ERROR_INTERRUPTED) {
      static int logged = 0;
      if (logged++ < 5)
        _logger->error("libusb_handle_events: {} (continuing)", r);
    }
  }
}

int main(int argc, char **argv) {
  libusb_context *context = nullptr;
  libusb_device_handle *handle = nullptr;
  int rc;

  auto logger = std::make_shared<Logger>();
  apply_logging_env(*logger); /* DEVOURER_LOG_LEVEL / DEVOURER_EVENTS / ... */
  g_ev = &logger->events();
  devourer::bf::bf_events = g_ev; /* BfReportDetect.h emits through this */

  /* SIGINT/SIGTERM -> break the TX loop and run a clean chip de-init, so the
   * harness's `timeout` doesn't leave the adapter's USB core hung. */
  install_devourer_signal_handlers();

  /* Owns the teardown order (device -> interface -> handle -> context; see
   * DeviceSession.h). Declared before every thread below, so the threads are
   * joined before the adapter is released. Each early return from here on
   * unwinds whatever has been adopted so far. */
  devourer::DeviceSession session{logger};

  /* Two modes:
   *  1. Termux/Android: argv[1] = numeric USB fd (wrapped via
   *     libusb_wrap_sys_device).
   *  2. Linux/macOS: no argv (or non-numeric) — open by VID/PID using the
   *     same list as the RX demo. DEVOURER_PID=0xNNNN restricts to a single
   *     PID. */
  long fd = (argc >= 2) ? std::strtol(argv[1], nullptr, 0) : 0;
  const bool termux_mode = (fd > 0);

  /* DEVOURER_PCIE_BDF=0000:01:00.0 — drive a PCIe adapter (RTL8821CE) through
   * the vfio transport instead of libusb (DEVOURER_PCIE builds; mirrors the RX
   * demo). USB open/claim is skipped; libusb is still initialised so the
   * (idle) event thread below runs unchanged. */
  const char *pcie_bdf = std::getenv("DEVOURER_PCIE_BDF");
  /* DEVOURER_SDIO_DEV=/dev/devourer_sdio0 — likewise for an SDIO adapter
   * (RTL8733BS) behind the devourer_sdio shim (DEVOURER_SDIO builds). */
  const char *sdio_dev = std::getenv("DEVOURER_SDIO_DEV");

  if (sdio_dev) {
    /* Nothing to open: libusb is never initialised on this path. */
  } else if (pcie_bdf) {
    rc = libusb_init(&context);
    if (rc < 0)
      return rc;
    session.adopt_context(context);
  } else if (termux_mode) {
    logger->info("Termux mode: wrapping fd {}", fd);
    libusb_set_option(NULL, LIBUSB_OPTION_NO_DEVICE_DISCOVERY);
    libusb_set_option(NULL, LIBUSB_OPTION_WEAK_AUTHORITY);
    rc = libusb_init(&context);
    session.adopt_context(context);
    rc = libusb_wrap_sys_device(context, (intptr_t)fd, &handle);
  } else {
    rc = libusb_init(&context);
    if (rc < 0) return rc;
    session.adopt_context(context);

    const char *pid_env = std::getenv("DEVOURER_PID");
    uint16_t target_pid = 0;
    if (pid_env != nullptr) {
      target_pid = static_cast<uint16_t>(std::strtoul(pid_env, nullptr, 0));
      logger->info("DEVOURER_PID={:04x} (limiting to this PID)", target_pid);
    }
    /* DEVOURER_VID overrides the VID (default 0x0bda) — needed for OEM-rebadged
     * Jaguar dongles like the TP-Link Archer T2U Plus (2357:0120). */
    uint16_t target_vid = USB_VENDOR_ID;
    if (const char *vid_env = std::getenv("DEVOURER_VID")) {
      target_vid = static_cast<uint16_t>(std::strtoul(vid_env, nullptr, 0));
      logger->info("DEVOURER_VID={:04x} (overriding default VID)", target_vid);
    }
    /* DEVOURER_USB_BUS (+ optional DEVOURER_USB_PORT) select a device by USB
     * topology when several share one VID:PID and even the serial — e.g. two
     * identical RTL8814AU dongles. DEVOURER_USB_PORT is the dotted libusb port
     * path (sysfs `devpath` / `lsusb -t`). Unset = the VID:PID open loop below.
     * Mirrors the RX demo (examples/rx/main.cpp). */
    if (const char *bus_env = std::getenv("DEVOURER_USB_BUS")) {
      const auto want_bus =
          static_cast<uint8_t>(std::strtoul(bus_env, nullptr, 0));
      const char *port_env = std::getenv("DEVOURER_USB_PORT");
      /* A named socket is EXPECTED to hold the device — but the previous
       * session's close/kill leaves the chip re-enumerating (firmware reload
       * through ROM, sometimes via the ZeroCD id) for several seconds. Poll
       * bounded instead of failing on the first empty scan. */
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(15);
      bool waited = false;
      do {
        libusb_device **list = nullptr;
        ssize_t n = libusb_get_device_list(context, &list);
        for (ssize_t i = 0; i < n && handle == NULL; ++i) {
          libusb_device_descriptor dd{};
          if (libusb_get_device_descriptor(list[i], &dd) != 0) continue;
          if (dd.idVendor != target_vid) continue;
          if (target_pid != 0 && dd.idProduct != target_pid) continue;
          if (libusb_get_bus_number(list[i]) != want_bus) continue;
          if (port_env != nullptr) {
            uint8_t ports[8];
            int pc = libusb_get_port_numbers(list[i], ports, sizeof(ports));
            std::string path;
            for (int p = 0; p < pc; ++p)
              path += (path.empty() ? "" : ".") + std::to_string(ports[p]);
            if (path != port_env) continue;
          }
          if (libusb_open(list[i], &handle) == 0)
            logger->info("Opened device {:04x}:{:04x} on bus {} port {}",
                         dd.idVendor, dd.idProduct, want_bus,
                         port_env ? port_env : "(any)");
        }
        if (list != nullptr) libusb_free_device_list(list, 1);
        if (handle != NULL) break;
        if (!waited) {
          logger->warn("DEVOURER_USB_BUS={} PORT={} matched no device — "
                       "waiting for it to (re-)enumerate",
                       want_bus, port_env ? port_env : "(any)");
          waited = true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      } while (std::chrono::steady_clock::now() < deadline);
      /* Topology selection is strict: falling through to the VID:PID loop
       * here would silently open a DIFFERENT adapter sharing the id (the
       * exact ambiguity DEVOURER_USB_BUS exists to resolve) — fail instead. */
      if (handle == NULL) {
        logger->error("DEVOURER_USB_BUS={} PORT={} matched no device", want_bus,
                      port_env ? port_env : "(any)");
        return 1;
      }
    }

    for (uint16_t pid : kRealtekProductIds) {
      if (handle != NULL) break;
      if (target_pid != 0 && pid != target_pid) continue;
      handle = libusb_open_device_with_vid_pid(context, target_vid, pid);
      if (handle != NULL) {
        logger->info("Opened device {:04x}:{:04x}", target_vid, pid);
        break;
      }
    }
    /* DEVOURER_PID can name a PID not in kRealtekProductIds (e.g. 0x0120 for
     * the T2U Plus). Try that direct combination once before giving up. */
    if (handle == NULL && target_pid != 0) {
      handle = libusb_open_device_with_vid_pid(context, target_vid, target_pid);
      if (handle != NULL) {
        logger->info("Opened device {:04x}:{:04x} (via DEVOURER_PID)",
                     target_vid, target_pid);
      }
    }
    if (handle == NULL) {
      logger->error("No supported device found under VID {:04x}", target_vid);
      return 1;
    }
  }

  std::shared_ptr<devourer::UsbDeviceLock> usb_lock;
  if (!pcie_bdf && !sdio_dev) {
    libusb_device *device = libusb_get_device(handle);
    libusb_device_descriptor desc{};
    libusb_get_device_descriptor(device, &desc);
    logger->info("Vendor/Product ID: {:04x}:{:04x}", desc.idVendor,
                 desc.idProduct);

    devourer::Ev(*g_ev, "init.timing")
        .f("stage", "txdemo.open_device")
        .f("ms", ms_since_start());
    /* Claim-before-reset (see src/UsbOpen.h): the exclusive interface claim is
     * the primary guard — a second devourer on this adapter gets BUSY and we
     * bail here before the reset, so it can't re-enumerate the adapter out from
     * under the owner. Reset skipped in termux_mode (forked child shares the
     * fd) and for DEVOURER_SKIP_RESET (warm pickup). */
    /* Reopen variant: recovers in place when the reset re-enumerates the
     * device (warm Kestrel firmware-drop through ROM / ZeroCD). */
    rc = devourer::claim_interface_reset_reopen(context, handle, logger,
        !termux_mode && std::getenv("DEVOURER_SKIP_RESET") == nullptr, usb_lock);
    devourer::Ev(*g_ev, "init.timing")
        .f("stage", "txdemo.usb_reset")
        .f("ms", ms_since_start());
    if (rc != 0) {
      /* The claim failed, so nothing owns the handle yet — hand it to the
       * session purely so the unwind closes it. */
      session.adopt_handle(handle);
      return 1;
    }
    /* DEVOURER_KESTREL_USB3=1: move an 8852C found at USB 2 onto USB 3 before
     * bring-up (opt-in; contract in src/kestrel/KestrelUsb3Switch.h). Any
     * other value, empty included, leaves the adapter alone. Not on a shared
     * fd: it cannot follow a re-enumeration. */
#if defined(DEVOURER_HAVE_KESTREL)
    if (const char *usb3 = std::getenv("DEVOURER_KESTREL_USB3");
        !termux_mode && usb3 != nullptr && std::string(usb3) == "1") {
      rc = devourer::kestrel_usb3_switch_reopen(context, handle, logger,
                                                usb_lock);
      devourer::Ev(*g_ev, "init.timing")
          .f("stage", "txdemo.usb3_switch")
          .f("ms", ms_since_start());
      if (rc != 0) {
        if (handle != nullptr)
          session.adopt_handle(handle);
        return 1;
      }
    }
#endif
    /* DEVOURER_JAGUAR2_USB3=1: the same for an RTL8812BU / 8822BU
     * (jaguar2/Jaguar2Usb3Switch.h). */
#if defined(DEVOURER_HAVE_JAGUAR2_8822B)
    if (const char *usb3 = std::getenv("DEVOURER_JAGUAR2_USB3");
        !termux_mode && usb3 != nullptr && std::string(usb3) == "1") {
      rc = devourer::jaguar2_usb3_switch_reopen(context, handle, logger,
                                                usb_lock);
      devourer::Ev(*g_ev, "init.timing")
          .f("stage", "txdemo.usb3_switch")
          .f("ms", ms_since_start());
      if (rc != 0) {
        if (handle != nullptr)
          session.adopt_handle(handle);
        return 1;
      }
    }
#endif
    session.adopt_handle(handle);
    session.adopt_lock(usb_lock);
  }

  /* USB-wire sentinel writes — gated behind DEVOURER_USB_SENTINEL=1. Used by
   * tools/usbmon_pcap_diff.py --phase-split to delimit the init phase in a
   * devourer-side capture. We write to REG_DUMMY (0x04FC, documented as a
   * no-side-effect scratch register in hal_com_reg.h:322) so the sentinel
   * cannot perturb chip state. The 2-byte payload encodes the marker:
   * 0xDEAD before init, 0xBEEF at init-done. Diff tool matches by
   * wValue (== REG_DUMMY) AND payload (\\xad\\xde or \\xef\\xbe LE). */
  const bool sentinel_enabled = std::getenv("DEVOURER_USB_SENTINEL") != nullptr;
  auto write_sentinel = [&](uint16_t marker, const char *label) {
    if (!sentinel_enabled) return;
    uint16_t payload = marker;
    int srt = libusb_control_transfer(
        handle, /*bmRequestType*/ 0x40, /*bRequest*/ 5,
        /*wValue=REG_DUMMY*/ 0x04FC, /*wIndex*/ 0,
        reinterpret_cast<unsigned char *>(&payload), sizeof(payload),
        /*timeout_ms*/ 500);
    logger->info("USB sentinel {}: REG_DUMMY <= 0x{:04x} rc={}", label, marker, srt);
  };

  write_sentinel(0xDEAD, "pre-init");

  /* Optional interrupt-IN poller on EP 0x85 — gated by
   * DEVOURER_POLL_INTR_IN=1. The 8814AU descriptor exposes an Interrupt IN
   * endpoint at 0x85 (64-byte, bInterval=1) which carries C2H (chip-to-host)
   * messages; the upstream aircrack-ng 8814au driver submits a perpetual URB
   * on it under CONFIG_USB_INTERRUPT_IN_PIPE. Devourer currently never reads
   * it, so the chip's C2H buffer fills and firmware may stall waiting for
   * drainage — a candidate explanation for "bulk-OUT URBs complete OK but
   * nothing reaches the air" (issue #36). This thread polls EP 0x85 until
   * the process is killed; failures other than -ETIMEDOUT are logged once
   * per N. */
  /* DEVOURER_STA_IDENTITY (examples/common/station_arm_env.h). Here it needs
   * DEVOURER_TX_WITH_RX=thread: IRadio orders the arm after the RX loop, and
   * a station that cannot hear its ACKs is not one. Checked before any
   * thread below is started, so a refusal returns with nothing to join. */
  bool sta_bad = false;
  const auto sta_req = devourer::station_arm_request_from_env(logger, sta_bad);
  if (sta_bad)
    return 1;
  if (sta_req) {
    const char *twr = std::getenv("DEVOURER_TX_WITH_RX");
    if (twr == nullptr || std::string(twr) != "thread") {
      logger->error("DEVOURER_STA_IDENTITY needs DEVOURER_TX_WITH_RX=thread "
                    "on txdemo");
      return 1;
    }
  }
  /* Optional bulk-IN drainer on EP 0x81 — gated by DEVOURER_DRAIN_BULK_IN=1.
   * The kernel `88XXau` driver pre-arms 8 bulk-IN URBs of 32 KB each on
   * EP 0x81 at the end of init, *before* the first TX. The RTL8814AU
   * delivers TX-status reports back on the bulk-IN endpoint mixed with
   * RX data; if the host never has IN URBs pending, the chip cannot
   * deliver TX status and queues TX indefinitely — which fits the
   * observed pathology exactly (bulk-OUT URBs complete OK at the libusb
   * level but nothing reaches the air). Spawn a thread that pre-submits
   * a small pool of bulk-IN URBs on EP 0x81 before TX begins and keeps
   * a stream of them in flight. */
  std::atomic<bool> bulk_in_running{false};
  std::thread bulk_in_thread;
  if (std::getenv("DEVOURER_DRAIN_BULK_IN")) {
    bulk_in_running = true;
    bulk_in_thread = std::thread([handle, &bulk_in_running, logger]() {
      static constexpr int BUF_SIZE = 16 * 1024;
      uint8_t buf[BUF_SIZE];
      uint64_t reads = 0;
      while (bulk_in_running) {
        int actual = 0;
        int rc = libusb_bulk_transfer(handle, 0x81, buf, sizeof(buf),
                                       &actual, 200 /* ms */);
        if (rc == 0 && actual > 0) {
          ++reads;
          if (reads <= 5 || (reads % 200) == 0) {
            logger->info("EP 0x81 IN #{}: {} bytes (head=0x{:02x}{:02x})",
                         reads, actual, buf[0], buf[1]);
          }
        } else if (rc != 0 && rc != LIBUSB_ERROR_TIMEOUT) {
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
    });
    logger->info("DEVOURER_DRAIN_BULK_IN — EP 0x81 bulk-IN drainer running");
  }

  std::atomic<bool> intr_running{false};
  std::thread intr_in_thread;
  if (std::getenv("DEVOURER_POLL_INTR_IN")) {
    intr_running = true;
    intr_in_thread = std::thread([handle, &intr_running, logger]() {
      uint8_t buf[64];
      uint64_t reads = 0, errs = 0;
      while (intr_running) {
        int actual = 0;
        int rc = libusb_interrupt_transfer(handle, 0x85, buf, sizeof(buf),
                                            &actual, 100 /* ms */);
        if (rc == 0 && actual > 0) {
          ++reads;
          if (reads <= 20 || (reads % 100) == 0) {
            char hex[64 * 2 + 1] = {0};
            /* Explicit template arg so MSVC's `windows.h` `min` macro doesn't
             * mangle this — same pattern as RtlAdapter.cpp:435. */
            int hex_len = std::min<int>(actual, 32);
            for (int k = 0; k < hex_len; ++k) {
              static const char hd[] = "0123456789abcdef";
              hex[2*k]   = hd[buf[k] >> 4];
              hex[2*k+1] = hd[buf[k] & 0xF];
            }
            logger->info("EP 0x85 IN #{}: {} bytes, head={}",
                         reads, actual, hex);
          }
        } else if (rc != 0 && rc != LIBUSB_ERROR_TIMEOUT) {
          ++errs;
          if ((errs % 50) == 1) {
            logger->error("EP 0x85 IN rc={} (#{})", rc, errs);
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
      }
    });
    logger->info("DEVOURER_POLL_INTR_IN — EP 0x85 interrupt-IN poller running");
  }
  /* Stops and joins the optional IN drainers on every exit from here: a
   * still-joinable std::thread terminates the process when destroyed, and
   * both threads poll `handle`, so the normal path joins them explicitly
   * before session.close(). (The DEVOURER_TX_WITH_RX fork child never runs
   * this: it leaves through std::_Exit - see there.) */
  struct DrainerJoin {
    std::atomic<bool> &bulk_running, &intr_running;
    std::thread &bulk, &intr;
    void join() {
      bulk_running = false;
      intr_running = false;
      if (bulk.joinable())
        bulk.join();
      if (intr.joinable())
        intr.join();
    }
    ~DrainerJoin() { join(); }
  } drainers{bulk_in_running, intr_running, bulk_in_thread, intr_in_thread};

  WiFiDriver wifi_driver{logger};
  std::unique_ptr<IRadio> owned_device;
#if defined(DEVOURER_HAVE_MT7921)
  if (pcie_bdf)
    owned_device = wifi_driver.CreateRadioMt7921(pcie_bdf,
                                                 devourer_config_from_env());
#endif
  if (owned_device) {
    /* a MediaTek card: it opens itself at InitWrite */
  } else
#if defined(DEVOURER_HAVE_PCIE)
  if (pcie_bdf) {
    auto transport = devourer::PcieTransport::Open(
        pcie_bdf, logger, pcie_config_from_env());
    if (!transport)
      return 1;
    devourer::Ev(*g_ev, "init.timing")
        .f("stage", "txdemo.open_device")
        .f("ms", ms_since_start());
    owned_device = wifi_driver.CreateRadioPcie(std::move(transport),
                                                   devourer_config_from_env());
  } else
#endif
#if defined(DEVOURER_HAVE_SDIO)
  if (sdio_dev) {
    auto transport = devourer::SdioTransport::Open(sdio_dev, logger);
    if (!transport)
      return 1;
    devourer::Ev(*g_ev, "init.timing")
        .f("stage", "txdemo.open_device")
        .f("ms", ms_since_start());
    owned_device = wifi_driver.CreateRadioSdio(std::move(transport),
                                               devourer_config_from_env());
  } else
#endif
  {
    if (sdio_dev) {
      logger->error("DEVOURER_SDIO_DEV set but this build has DEVOURER_SDIO=OFF");
      return 1;
    }
    if (pcie_bdf) {
      logger->error("DEVOURER_PCIE_BDF: no such card, or no driver for it in "
                    "this build (DEVOURER_PCIE is OFF)");
      return 1;
    }
    owned_device = wifi_driver.CreateRadio(handle, nullptr, usb_lock,
                                               devourer_config_from_env());
  }
  if (!owned_device) {
    /* Factory returns null when this chip's generation wasn't compiled in
     * (per-chip CMake options); it already logged which. */
    logger->error("No driver for this chip in this build — exiting");
    return 1;
  }
  /* The session owns the device from here: it is what guarantees the device
   * (and its in-flight TX) dies before libusb does. */
  session.adopt_device(std::move(owned_device));
  IRadio *const rtlDevice = session.device();
  devourer::Ev(*g_ev, "init.timing")
      .f("stage", "txdemo.create_device")
      .f("ms", ms_since_start());
  devourer::emit_adapter_caps(*g_ev, rtlDevice);

  /* Jaguar1-only research features (TX-mode default, fast-retune hopping,
   * thermal telemetry, TXAGC override, BB-reg probe) are not part of the
   * IRadio contract — reach them by downcasting. jag is null on Jaguar3,
   * where those call sites are skipped, and compiled out entirely when Jaguar1
   * support isn't built. */
#if defined(DEVOURER_HAVE_JAGUAR1)
  RtlJaguarDevice *jag = dynamic_cast<RtlJaguarDevice *>(rtlDevice);
#endif
  /* Jaguar2 (8822BU) downcast — used only for the CW single-tone idle-hold. */
#if defined(DEVOURER_HAVE_JAGUAR2)
  RtlJaguar2Device *jag2 = dynamic_cast<RtlJaguar2Device *>(rtlDevice);
#endif
  /* Jaguar3 (8822C/E) downcast — used only for the CW single-tone idle-hold. */
#if defined(DEVOURER_HAVE_JAGUAR3)
  RtlJaguar3Device *jag3 = dynamic_cast<RtlJaguar3Device *>(rtlDevice);
#endif
  /* Realtek-only members (frame-free energy counters, the crystal-cap trim).
   * Null on a non-Realtek radio; every feature that needs it says so and
   * skips rather than reporting a fictional measurement. */
  IRtlRadio *const rtlRadio = dynamic_cast<IRtlRadio *>(rtlDevice);

  int channel = 161;
  if (const char *ch_env = std::getenv("DEVOURER_CHANNEL")) {
    channel = std::atoi(ch_env);
    logger->info("DEVOURER_CHANNEL set — tuning TX to channel {}", channel);
  }

  /* Bandwidth for init + hopping. DEVOURER_HOP_BW = 20|40|80 (default 20),
   * DEVOURER_HOP_OFFSET = primary-channel offset (0=DONT_CARE, 1=LOWER/HT40+,
   * 2=UPPER/HT40-) for 40/80. FastRetune reuses the device's bandwidth.
   * DEVOURER_NB_BW = 5|10 re-clocks the baseband to narrowband (Jaguar2/3;
   * check the adapter.caps narrowband_ok flag). */
  ChannelWidth_t init_width = CHANNEL_WIDTH_20;
  uint8_t init_offset = 0;
  if (const char *e = std::getenv("DEVOURER_HOP_BW")) {
    int mhz = std::atoi(e);
    init_width = mhz == 160 ? CHANNEL_WIDTH_160
               : mhz == 80  ? CHANNEL_WIDTH_80
               : mhz == 40  ? CHANNEL_WIDTH_40
                            : CHANNEL_WIDTH_20;
    if (init_width != CHANNEL_WIDTH_20)
      init_offset = 1; /* HT40+ by default */
    if (const char *o = std::getenv("DEVOURER_HOP_OFFSET"))
      init_offset = static_cast<uint8_t>(std::atoi(o));
  }
  if (const char *nb = std::getenv("DEVOURER_NB_BW")) {
    int mhz = std::atoi(nb);
    if (mhz == 5)
      init_width = CHANNEL_WIDTH_5;
    else if (mhz == 10)
      init_width = CHANNEL_WIDTH_10;
    logger->info("DEVOURER_NB_BW={} — TX bandwidth {} MHz", nb, mhz);
  }

  /* TX power: only override when DEVOURER_TX_PWR is set. Without it, the library
   * programs its own efuse-calibrated default per chip (see InitWrite) — the
   * demo must NOT impose a flat reference or it clobbers that default (a
   * hardcoded 40 left the 8822e ~3 dB below the kernel). */
  if (const char *p = std::getenv("DEVOURER_TX_PWR"))
    rtlDevice->SetTxPower(static_cast<uint8_t>(std::strtol(p, nullptr, 0)));

  /* DEVOURER_TX_PWR_OFFSET_QDB=N — quarter-dB offset relative to the
   * efuse-calibrated per-rate/per-path default (SetTxPowerOffsetQdb).
   * Unlike DEVOURER_TX_PWR (flat: both paths forced to ONE index, per-rate
   * diffs zeroed) this PRESERVES the per-path trim and by-rate shape —
   * e.g. -44 on an 8822e shifts both OFDM refs down 11 dB while keeping
   * the path-A/path-B calibration spread. Recorded now, applied at
   * bring-up. */
  if (const char *p = std::getenv("DEVOURER_TX_PWR_OFFSET_QDB"))
    rtlDevice->SetTxPowerOffsetQdb(
        static_cast<int>(std::strtol(p, nullptr, 0)));

  /* DEVOURER_TX_RATE_DIFFS=cck,legacy,m0,...,m7 — ten signed qdB replacing the
   * chip's calibrated per-rate shape (SetTxPowerRateDiffs, src/TxPower.h):
   * every rate sits at the HT MCS7 anchor plus its own diff. The range lever
   * for a fixed-rate link — boost CCK / low-MCS, trim high-MCS for PA
   * headroom — independent of the descriptor rate. Composes with
   * DEVOURER_TX_PWR_OFFSET_QDB above; unset leaves the calibrated shape.
   * Quantized to the family step (0.25 dB Jaguar3/Kestrel, 0.5 dB
   * Jaguar1/Jaguar2), so an odd qdB rounds. */
  if (const char *p = std::getenv("DEVOURER_TX_RATE_DIFFS")) {
    devourer::TxRateDiffsQdb d;
    int v[10] = {0};
    int n = 0;
    const char *cur = p;
    char *end = nullptr;
    while (n < 10) {
      v[n++] = static_cast<int>(std::strtol(cur, &end, 10));
      if (*end != ',')
        break;
      cur = end + 1;
    }
    bool in_range = true;
    for (int j = 0; j < n; ++j)
      if (v[j] < -64 || v[j] > 63)
        in_range = false; /* the int8_t cast below would wrap the sign */
    if (n != 10 || (end && *end != '\0')) {
      logger->error("DEVOURER_TX_RATE_DIFFS wants 10 comma-separated qdB "
                    "(cck,legacy,m0..m7) — ignoring '{}'", p);
    } else if (!in_range) {
      logger->error("DEVOURER_TX_RATE_DIFFS values must be in [-64, 63] qdB "
                    "— ignoring '{}'", p);
    } else {
      d.cck = static_cast<int8_t>(v[0]);
      d.legacy = static_cast<int8_t>(v[1]);
      for (int j = 0; j < 8; ++j)
        d.mcs[j] = static_cast<int8_t>(v[2 + j]);
      if (!rtlDevice->SetTxPowerRateDiffs(d))
        logger->warn("DEVOURER_TX_RATE_DIFFS: per-rate diffs unsupported on "
                     "this chip");
    }
  }

  /* DEVOURER_TX_PKT_OFSET=N — default per-packet TX-power LUT step written
   * into every TX descriptor: 0=none, 1=-3dB, 2=-7dB, 3=-11dB, 4=+3dB,
   * 5=+6dB. One env var, four families: Jaguar2 8822B/8821C
   * (descriptor TXPWR_OFSET, on-air-confirmed), Jaguar1 8814A (dword5
   * [30:28], same LUT), Jaguar3 8822C/8822E (the step's nominal dB is
   * mapped onto a programmable 0x1e70 offset bank), and Kestrel 8852B/8852C
   * (no descriptor field — the nominal dB rides the session fixed-dBm
   * offset, which a radiotap DBM_TX_POWER still overrides per frame). The
   * measurement driver for tests/txpkt_pwr_ofset_onair.sh. */
  if (const char *p = std::getenv("DEVOURER_TX_PKT_OFSET")) {
    const uint8_t step = static_cast<uint8_t>(std::strtol(p, nullptr, 0));
#if defined(DEVOURER_HAVE_JAGUAR2)
    if (jag2)
      jag2->SetTxPacketPowerStep(step);
#endif
#if defined(DEVOURER_HAVE_JAGUAR1)
    if (jag)
      jag->SetTxPacketPowerStep(step);
#endif
#if defined(DEVOURER_HAVE_JAGUAR3)
    if (jag3)
      jag3->SetTxPacketPowerOffsetQdb(4 *
                                      devourer::txpkt_pwr_db_for_step(step));
#endif
    if (rtlDevice->GetAdapterCaps().generation ==
        devourer::ChipGeneration::Kestrel)
      rtlDevice->SetTxPowerOffsetQdb(4 *
                                     devourer::txpkt_pwr_db_for_step(step));
    (void)step;
  }

  /* DEVOURER_TX_PKT_PWR_QDB=N — Jaguar3-only fine-grained per-packet power
   * default in quarter-dB (the bank mechanism is continuous, unlike the LUT
   * families). Overrides DEVOURER_TX_PKT_OFSET's mapped value when both are
   * set. */
#if defined(DEVOURER_HAVE_JAGUAR3)
  if (const char *p = std::getenv("DEVOURER_TX_PKT_PWR_QDB")) {
    if (jag3)
      jag3->SetTxPacketPowerOffsetQdb(
          static_cast<int>(std::strtol(p, nullptr, 0)));
  }
#endif

  /* DEVOURER_TX_FAST_PWR_QDB=N — Jaguar1 fast global BB-swing power offset
   * (FastSetTxPowerOffsetQdb): 0.5 dB steps, -12..+2 dB, 1-4 BB writes.
   * Per-burst, NOT per-packet — the compensating lever for the 8812A/8821A,
   * whose descriptors have no per-frame power field. */
#if defined(DEVOURER_HAVE_JAGUAR1)
  if (const char *p = std::getenv("DEVOURER_TX_FAST_PWR_QDB")) {
    if (jag)
      jag->FastSetTxPowerOffsetQdb(static_cast<int>(std::strtol(p, nullptr, 0)));
  }
#endif

  /* DEVOURER_TX_WITH_RX — concurrent RX alongside the TX loop on the SAME
   * claimed adapter. Two modes:
   *
   * =thread (recommended): one bring-up (InitWrite below), then StartRxLoop on
   * a std::thread next to the TX loop — the single-radio self-sounding ground
   * station (arm the sounder with DEVOURER_BF_ARM_SOUNDER and surface the
   * captured reports with DEVOURER_BF_DETECT_REPORT). The RX thread is spawned
   * after InitWrite, further down.
   *
   * Any other non-empty value: the legacy fork of an RX child on the same
   * handle. That pattern is Termux-specific (libusb_wrap_sys_device keeps the
   * kernel fd shared across fork); on a regular Linux libusb context after
   * fork(), both processes race on the same URB submission queue and the first
   * vendor request after fork tends to fail with "rtw_read: iostream error". */
  const char *tx_with_rx = std::getenv("DEVOURER_TX_WITH_RX");
  const bool rx_thread_mode = tx_with_rx && std::string(tx_with_rx) == "thread";
  if (tx_with_rx && !rx_thread_mode) {
    pid_t fpid = fork();
    if (fpid == 0) {
#if !defined(_MSC_VER) /* fork() is a real fork here, not the (0) stub */
      /* The post-fork rule: the child holds copies of the parent's objects -
       * the IN-drainer std::threads among them, joinable copies of threads
       * that do not exist here - so it must run no destructor. It flushes
       * stdio and leaves through std::_Exit, never through a return; an
       * exception from Init must not unwind it either. */
      try {
        rtlDevice->Init(packetProcessor,
                        SelectedChannel{
                            .Channel = static_cast<uint8_t>(channel),
                            .ChannelOffset = 0,
                            .ChannelWidth = CHANNEL_WIDTH_20,
                        });
      } catch (const std::exception &e) {
        logger->error("RX child: {}", e.what());
      } catch (...) {
        logger->error("RX child: unknown exception");
      }
      std::fflush(nullptr);
      std::_Exit(1);
#else
      /* The stub: this IS the only process, so it tears down normally. */
      rtlDevice->Init(packetProcessor,
                      SelectedChannel{
                          .Channel = static_cast<uint8_t>(channel),
                          .ChannelOffset = 0,
                          .ChannelWidth = CHANNEL_WIDTH_20,
                      });
      return 1;
#endif
    }
  }

  /* DEVOURER_BAND=6 -> 6 GHz (WiFi 6E, RTL8852C tri-band); band can't be
   * inferred from the channel number (6G/5G channel numbers collide). */
  uint8_t tx_band = 0;
  if (const char *b = std::getenv("DEVOURER_BAND"))
    tx_band = static_cast<uint8_t>(std::atoi(b));
  const SelectedChannel bringup_channel{
      .Channel = static_cast<uint8_t>(channel),
      .ChannelOffset = init_offset,
      .ChannelWidth = init_width,
      .Band = tx_band};
  /* DEVOURER_TX_VIA_INIT=<ms> — bring the chip up through Init() (the RX
   * bring-up, on the RX thread further down) instead of InitWrite(), then
   * inject as usual. For checking that something a backend programs at
   * bring-up is there after either entry point (tests/ac_lifetime_onair.sh).
   * Init() only returns when its RX loop ends and nothing signals "brought
   * up", so the value is how long to wait for it before the first send: it
   * has to cover the bring-up, and a send before that is not caught here.
   * Jaguar1/2/3 only (run on an RTL8812AU, 8812BU and 8812CU): the RTL8733B
   * and Kestrel do not enable TX from Init(), so every send is refused. */
  long via_init_ms = 0;
  if (const char *e = std::getenv("DEVOURER_TX_VIA_INIT"))
    via_init_ms = std::strtol(e, nullptr, 0);
  const bool via_init = via_init_ms > 0;
  try {
    if (!via_init)
      rtlDevice->InitWrite(bringup_channel);
  } catch (const std::exception &e) {
    /* InitWrite returns void, so a refused bring-up (e.g. a channel/width/
     * offset combination the chip rejects) surfaces as an exception. The
     * device already tore itself down; exit cleanly instead of aborting
     * (the drainers guard joins the IN-drainer threads). */
    logger->error("TX bring-up failed: {}", e.what());
    return 1;
  }
  /* DEVOURER_CCA_GATES=<primary>,<edcca> (each 0/1, 1 = that gate OFF): the
   * one-bit-at-a-time form of DEVOURER_DIS_CCA (IRtlRadio::SetCcaGates) for
   * telling a preamble deferral from an energy deferral on a band where
   * injection stalls. Demo-local; applied once the MAC is up. */
  auto apply_cca_gates = [&] {
    const char *g = std::getenv("DEVOURER_CCA_GATES");
    if (!g)
      return;
    int p = 0, e = 0;
    if (sscanf(g, "%d,%d", &p, &e) == 2) {
      auto *rtl = dynamic_cast<IRtlRadio *>(rtlDevice);
      if (!rtl || !rtl->SetCcaGates(p != 0, e != 0))
        logger->error("DEVOURER_CCA_GATES: SetCcaGates refused (not ported on "
                      "this backend or not brought up)");
    } else {
      logger->error("DEVOURER_CCA_GATES: want <primary>,<edcca> (0/1 each)");
    }
  };
  if (!via_init) /* via Init() the MAC is not up yet: applied after the wait */
    apply_cca_gates();

  write_sentinel(0xBEEF, "post-init/pre-TX");
  devourer::Ev(*g_ev, "init.timing")
      .f("stage", "txdemo.init_write")
      .f("ms", ms_since_start());

  std::thread usb_thread(usb_event_loop, logger, context);

  /* DEVOURER_TX_WITH_RX=thread: run the RX worker loop on its own thread next
   * to the TX loop — one bring-up (the InitWrite above), one claimed handle.
   * StartRxLoop assumes the chip is up and takes over bulk-IN; send_packet's
   * bulk-OUT is safe alongside it. packetProcessor runs on this thread. */
  std::thread rx_thread;
  /* Set once StartRxLoop has returned or thrown - the RX loop is gone. The
   * station arm below refuses on it. */
  std::atomic<bool> rx_ended{false};
  if (via_init) {
    rx_thread = std::thread([&rtlDevice, &rx_ended, logger, bringup_channel] {
      try {
        rtlDevice->Init(packetProcessor, bringup_channel);
      } catch (const std::exception &e) {
        logger->error("DEVOURER_TX_VIA_INIT: Init failed: {}", e.what());
      }
      rx_ended = true;
    });
    for (long waited = 0; waited < via_init_ms && !rx_ended; waited += 50)
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
  } else if (rx_thread_mode) {
    rx_thread = std::thread([&rtlDevice, &rx_ended, logger] {
      /* An uncaught exception in a std::thread is std::terminate — a transient
       * USB read failure in the RX loop must not tear down the TX process. */
      try {
        rtlDevice->StartRxLoop(packetProcessor);
      } catch (const std::exception &e) {
        logger->error("RX loop died: {} (TX continues)", e.what());
      }
      rx_ended = true;
    });
    logger->info("DEVOURER_TX_WITH_RX=thread: RX loop started alongside TX");
  }
  /* Stops and joins the RX and USB event threads on every exit from here,
   * the early returns below included - a joinable std::thread destructor
   * terminates the process. The normal teardown's order: StopRxLoop and the
   * RX join, then the event pump (which polls g_devourer_should_stop). It is
   * declared after the session, so on an early return it runs while the
   * device and libusb are still alive. Both threads start after the
   * DEVOURER_TX_WITH_RX fork, so a fork child never reaches here. */
  struct IoThreadsJoin {
    IRadio *dev;
    std::thread &rx, &usb;
    bool done = false;
    void join() {
      if (done)
        return;
      done = true;
      dev->StopRxLoop();
      if (rx.joinable())
        rx.join();
      g_devourer_should_stop = true;
      if (usb.joinable())
        usb.join();
    }
    ~IoThreadsJoin() { join(); }
  } io_threads{rtlDevice, rx_thread, usb_thread};
  if (via_init) {
    if (rx_ended) {
      logger->error("DEVOURER_TX_VIA_INIT: Init() ended before the first send");
      return 1;
    }
    logger->info("DEVOURER_TX_VIA_INIT: brought up through Init(), waited {} ms",
                 via_init_ms);
    apply_cca_gates();
  }

  /* DEVOURER_STA_IDENTITY: arm before the first frame, once the RX loop is
   * shown running - its first received frame (3 s cap: a silent channel still
   * arms) - and refuse if it has failed or ended (rx_ended). A refused arm
   * sends nothing and exits 1 - frames from an unarmed station must not be
   * scored as a station's. */
  std::atomic<bool> sta_stop{false};
  std::thread sta_clear_thread;
  /* Joins the scheduled clear on every exit path, the early returns below
   * included - a joinable std::thread destructor terminates the process. */
  struct StaClearJoin {
    std::atomic<bool> &stop;
    std::thread &t;
    ~StaClearJoin() {
      stop = true;
      if (t.joinable())
        t.join();
    }
  } sta_clear_join{sta_stop, sta_clear_thread};
  bool sta_failed = false;
  if (sta_req) {
    for (int s = 0; s < 3000 && !rx_ended.load() && !g_devourer_should_stop &&
                    g_rx_count.load() == 0;
         s += 50)
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (!devourer::station_arm_run(rtlDevice, *sta_req, *g_ev, logger,
                                   sta_stop, &rx_ended)) {
      sta_failed = true;
      g_devourer_should_stop = true;
    } else if (sta_req->clear_after_ms > 0) {
      const devourer::StationArmRequest req = *sta_req;
      sta_clear_thread = std::thread([&sta_stop, rtlDevice, req, logger]() {
        devourer::station_clear_after(rtlDevice, req, *g_ev, logger, sta_stop);
      });
    }
  }

  uint8_t beacon_frame[] = {
      0x00, 0x00, 0x0a, 0x00, 0x00, 0x80, 0x00, 0x00, 0x08,
      0x00, // radiotap: TX_FLAGS only (rate-less) — rate comes from SetTxMode
      /* Mgmt / probe-request frame (FC=0x40 0x00). Was DATA / ToDS=1
       * (FC=0x08 0x01) which requires an AP context the chip doesn't
       * have in monitor mode — the chip silently NAKed every bulk OUT. */
      0x40, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x57,
      0x42, 0x75, 0x05, 0xd6, 0x00, 0x57, 0x42, 0x75, 0x05, 0xd6, 0x00,
      0x80, 0x00, // 80211 header
      0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x24, 0x4f,
      0xa0, 0xc5, 0x4a, 0xbb, 0x6a, 0x55, 0x03, 0x72, 0xf8, 0x4d, 0xc4,
      0x9d, 0x1a, 0x51, 0xb7, 0x3f, 0x98, 0xf1, 0xe7, 0x46, 0x4d, 0x1c,
      0x21, 0x86, 0x15, 0x21, 0x02, 0xf4, 0x88, 0x63, 0xff, 0x51, 0x66,
      0x34, 0xf2, 0x16, 0x71, 0xf5, 0x76, 0x0b, 0x35, 0xc0, 0xe1, 0x44,
      0xcd, 0xce, 0x4e, 0x35, 0xd9, 0x85, 0x9a, 0xcf, 0x4d, 0x48, 0x4c,
      0x8f, 0x28, 0x6f, 0x10, 0xb0, 0xa9, 0x5d, 0xbf, 0xcb, 0x6f};

  /* On-air rate/modulation comes from the device TX-mode default.
   * devourer_tx_mode_from_env() reads DEVOURER_TX_RATE — a single string
   * "<rate>[/<bw>][/SGI][/LDPC][/STBC]" (e.g. "MCS7/40/SGI", "VHT2SS_MCS3/80",
   * "6M") — into a TxMode. The beacon's rate-less radiotap (above) lets that
   * default apply; a frame embedding its own rate radiotap overrides it per
   * packet. Default (no env) = 6 M legacy. Replaces the former per-knob
   * DEVOURER_TX_MCS/_VHT/_LDPC/_STBC/_BW env vars + the DEVOURER_TX_HT_MCS gate. */
  /* TX-mode default (DEVOURER_TX_RATE) — now a first-class IRadio feature so
   * it applies to Jaguar3 (8822CU/EU) too. The demo's beacon is rate-less, so
   * without this its Jaguar3 TX fell back to MGN_1M (1 Mbps) regardless of
   * DEVOURER_TX_RATE. Per-packet radiotap still overrides. */
  const devourer::TxMode tx_mode_base = devourer_tx_mode_from_env();
  rtlDevice->SetTxMode(tx_mode_base);

  /* DEVOURER_CONT_TX: arm modulated continuous TX (the sibling of the CW tone).
   * All three generations engage a true 100%-duty hardware modulated carrier the
   * demo idle-holds (cont_hw): Jaguar1 via the 0x914 continuous mode, Jaguar2 via
   * the same once rCCAonSec (0x838) is set, Jaguar3 via the JGR3 PMAC packet
   * generator (a fixed 6M OFDM carrier). Rate from DEVOURER_TX_RATE (Jaguar1/2). */
  const bool cont_tx = std::getenv("DEVOURER_CONT_TX") != nullptr;
  bool cont_hw = false; /* true = HW continuous engaged (idle-hold); false = feed */
  if (cont_tx) {
    bool armed = false;
#if defined(DEVOURER_HAVE_JAGUAR1)
    if (jag) { jag->StartContinuousTx(tx_mode_base); armed = true; cont_hw = true; }
#endif
#if defined(DEVOURER_HAVE_JAGUAR2)
    if (jag2) { jag2->StartContinuousTx(tx_mode_base); armed = true; cont_hw = true; }
#endif
#if defined(DEVOURER_HAVE_JAGUAR3)
    if (jag3) { jag3->StartContinuousTx(tx_mode_base); armed = true; cont_hw = true; }
#endif
    if (armed)
      logger->info("DEVOURER_CONT_TX: armed ({})",
                   cont_hw ? "HW 100%-duty carrier, idle-hold"
                           : "rate applied, beacon feed");
    else
      logger->error("DEVOURER_CONT_TX set but device is not a supported chip");
  }

  /* DEVOURER_TX_STBC_TOGGLE=1 alternates the STBC bit every frame (keeping the
   * rate from DEVOURER_TX_RATE, which must be HT/VHT for STBC to apply). The RX
   * reports the received STBC bit per frame, so an alternating TX lets one
   * moving capture compare STBC vs single-stream delivery on the same fading —
   * the transmit-side mobility measurement, tagged for free by the receiver. */
  const bool stbc_toggle = std::getenv("DEVOURER_TX_STBC_TOGGLE") != nullptr;
  if (stbc_toggle)
    logger->info("DEVOURER_TX_STBC_TOGGLE: alternating STBC on/off per frame");

  std::vector<uint8_t> tx_buf(beacon_frame, beacon_frame + sizeof(beacon_frame));

  /* DEVOURER_TX_PKT_PWR_DB=N — carry a per-packet TX-power delta (dB) in the
   * beacon's radiotap DBM_TX_POWER field. Exercises the LIBRARY's per-packet
   * path (vs DEVOURER_TX_PKT_OFSET, which sets the device default) — the
   * adaptive-link integration point. Rebuilds the rate-less radiotap; the
   * 802.11 body starts after the beacon's 10-byte radiotap prefix. */
  if (const char *e = std::getenv("DEVOURER_TX_PKT_PWR_DB")) {
    const int8_t db = static_cast<int8_t>(std::strtol(e, nullptr, 0));
    tx_buf = build_frame_with_pkt_pwr(db, beacon_frame + 10,
                                      sizeof(beacon_frame) - 10);
    logger->info("DEVOURER_TX_PKT_PWR_DB={} — per-packet power via radiotap", db);
  }

  /* DEVOURER_TX_QOS_DATA=1 — A-MPDU spike frame shape (tests/ampdu_spike.sh):
   * replace the mgmt probe with a QoS-Data frame (FC 0x88, no-DS), TID 0 —
   * the only frame type the MAC's A-MPDU engine aggregates. SA/BSSID stay the
   * canonical TX SA so the rxdemo rx.txhit matcher keeps working; RA defaults
   * to broadcast (DEVOURER_TX_RA=aa:bb:.. overrides — unicast toward a
   * hardware-ACKing peer is the ACKed flavor). DEVOURER_TX_QOS_NOACK=1 sets
   * the QoS ack-policy to No-Ack (the wfb-style broadcast flavor). Body =
   * 64 zero bytes; DEVOURER_TX_PAYLOAD_BYTES below pads it further. Overrides
   * the PKT_PWR/NDPA frame shapes. */
  bool qos_stamp = false;
  if (std::getenv("DEVOURER_TX_QOS_DATA") != nullptr) {
    qos_stamp = true;
    /* SA/TA defaults to the canonical TX SA so rx.txhit keeps matching — but
     * note its I/G bit is SET (a group address). An ACK's RA is the
     * soliciting frame's addr2, so hardware-ACK experiments need a UNICAST
     * TA: DEVOURER_TX_SA overrides (the third appearance of the I/G footgun
     * after docs/ap-mode.md's BSSID and the responder MAC). */
    uint8_t kQosSa[6] = {0x57, 0x42, 0x75, 0x05, 0xd6, 0x00};
    if (const char *e = std::getenv("DEVOURER_TX_SA")) {
      if (auto m = devourer::parse_mac(e))
        std::memcpy(kQosSa, m->data(), 6);
      else
        logger->warn("DEVOURER_TX_SA unparseable — keeping the canonical SA");
    }
    std::memcpy(g_receipt_ta, kQosSa, 6); /* receipts name this TA */
    uint8_t ra[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
    if (const char *e = std::getenv("DEVOURER_TX_RA")) {
      if (auto m = devourer::parse_mac(e))
        std::memcpy(ra, m->data(), 6);
      else
        logger->warn("DEVOURER_TX_RA unparseable — keeping broadcast RA");
    }
    const bool noack = std::getenv("DEVOURER_TX_QOS_NOACK") != nullptr;
    /* Same rate-less TX_FLAGS-only radiotap as the probe frame above. */
    static const uint8_t kRtap[10] = {0x00, 0x00, 0x0a, 0x00, 0x00,
                                      0x80, 0x00, 0x00, 0x08, 0x00};
    std::vector<uint8_t> f(kRtap, kRtap + sizeof(kRtap));
    if (!noack && !(ra[0] & 1))
      f[8] = 0x00; /* TX_FLAGS without NOACK: the MediaTek backends obey it */
    const uint8_t qos_hdr[26] = {
        0x88, 0x00, /* FC: QoS Data, no To/FromDS */
        0x00, 0x00, /* duration */
        ra[0], ra[1], ra[2], ra[3], ra[4], ra[5],
        kQosSa[0], kQosSa[1], kQosSa[2], kQosSa[3], kQosSa[4], kQosSa[5],
        kQosSa[0], kQosSa[1], kQosSa[2], kQosSa[3], kQosSa[4], kQosSa[5],
        0x00, 0x00, /* seq (EN_HWSEQ overwrites) */
        /* QoS ctrl: TID 0; ack-policy bits [6:5] = 01 (No Ack) / 00. */
        static_cast<uint8_t>(noack ? 0x20 : 0x00), 0x00};
    f.insert(f.end(), qos_hdr, qos_hdr + sizeof(qos_hdr));
    f.insert(f.end(), 64, 0x00);
    tx_buf = std::move(f);
    logger->info("DEVOURER_TX_QOS_DATA — QoS-Data TID0, RA {}, ack-policy {}",
                 (ra[0] == 0xff) ? "broadcast" : "unicast",
                 noack ? "no-ack" : "normal");
  }

  /* Frame-size knob for throughput benchmarking. DEVOURER_TX_PAYLOAD_BYTES=N
   * pads the 802.11 body so the on-air PSDU is exactly N bytes — send_packet
   * writes real_packet_length (= PSDU) into the 16-bit TX-desc PKT_SIZE, so N
   * up to 65535 is valid (the chip's RX side caps at 16383). Pad-up only: if N
   * is below the existing body we leave it and warn. The on-wire bulk-OUT URB
   * is N + TXDESC_SIZE bytes. Default unset = the small probe-request beacon. */
  if (const char *e = std::getenv("DEVOURER_TX_PAYLOAD_BYTES")) {
    long want = std::strtol(e, nullptr, 0);
    size_t radiotap_len = 10;  /* rate-less TX_FLAGS-only radiotap */
    size_t body_len = tx_buf.size() - radiotap_len;
    if (want > 0 && static_cast<size_t>(want) > body_len) {
      tx_buf.insert(tx_buf.end(), static_cast<size_t>(want) - body_len, 0x00);
      logger->info("DEVOURER_TX_PAYLOAD_BYTES — PSDU padded {} -> {} bytes",
                   body_len, want);
    } else if (want > 0) {
      logger->warn("DEVOURER_TX_PAYLOAD_BYTES={} <= current body {} — ignored "
                   "(pad-up only)", want, body_len);
    }
  }

  /* DEVOURER_TX_NDPA_RA=aa:bb:cc:dd:ee:ff — beamforming-sounding probe:
   * replace the beacon with a 19-byte VHT NDP Announcement control frame
   * (IEEE 802.11-2016 9.3.1.19) addressed to RA, TA = the canonical SA.
   * Pair with DEVOURER_TX_NDPA=1 (library-side TX-descriptor NDPA bit, so
   * the MAC auto-appends the hardware-generated NDP) and
   * DEVOURER_TX_RATE=VHT2SS_MCS0 (sounding must be a VHT PPDU).
   * STA Info = AID 0 (non-AP/unassociated), SU feedback, Nc index 0. */
  if (const char *ra_env = std::getenv("DEVOURER_TX_NDPA_RA")) {
    unsigned ra[6];
    if (std::sscanf(ra_env, "%x:%x:%x:%x:%x:%x", &ra[0], &ra[1], &ra[2],
                    &ra[3], &ra[4], &ra[5]) != 6) {
      logger->error("DEVOURER_TX_NDPA_RA — bad MAC '{}'", ra_env);
      return 1;
    }
    /* STA Info (2 bytes LE): [11:0] AID, [12] feedback type (0=SU, 1=MU),
     * [15:13] Nc index. DEVOURER_TX_NDPA_MU=1 sets the MU bit so the
     * beamformee appends the per-tone delta-SNR MU Exclusive report. */
    const uint8_t sta_info_hi =
        std::getenv("DEVOURER_TX_NDPA_MU") ? 0x10 : 0x00; /* bit 12 */
    std::vector<uint8_t> ndpa(tx_buf.begin(), tx_buf.begin() + 10); // radiotap
    const uint8_t ndpa_body[19] = {
        0x54, 0x00,             /* FC: type=control, subtype=NDPA */
        0x64, 0x00,             /* duration ~100 us */
        static_cast<uint8_t>(ra[0]), static_cast<uint8_t>(ra[1]),
        static_cast<uint8_t>(ra[2]), static_cast<uint8_t>(ra[3]),
        static_cast<uint8_t>(ra[4]), static_cast<uint8_t>(ra[5]),
        0x57, 0x42, 0x75, 0x05, 0xd6, 0x00, /* TA = canonical SA */
        0x04,                   /* sounding dialog token: seq=1, bits[1:0]=0 */
        0x00, sta_info_hi       /* STA Info: AID=0, SU/MU feedback, Nc=0 */
    };
    ndpa.insert(ndpa.end(), ndpa_body, ndpa_body + sizeof(ndpa_body));
    tx_buf = std::move(ndpa);
    logger->info("DEVOURER_TX_NDPA_RA — sending VHT NDPA to {} instead of "
                 "the beacon", ra_env);
  }

  /* DEVOURER_TX_STDIN=1 — carry caller payload instead of the demo body, in
   * the same <u32_le len><PSDU body> framing streamtx reads (and
   * tools/precoder/fused_fec_tx.py writes). This is what lets the adaptive
   * hopset be measured in FEC delivery rather than in sync markers: the
   * schedule authority, the sensing windows and the recovery probes all live
   * in THIS demo, so the payload has to come to them.
   *
   * The header is frozen here, after every frame-shape knob has run, and each
   * frame is rebuilt from it. That keeps the marker append below at its
   * invariant — the marker is the trailing element of the frame — with no
   * chance of last frame's body surviving into this one. */
  const bool stdin_src = std::getenv("DEVOURER_TX_STDIN") != nullptr;
  std::vector<uint8_t> stdin_hdr, stdin_body;
  size_t stdin_max = 4096;
  long stdin_bodies = 0;
  bool stdin_done = false, stdin_truncated = false;
  bool hop_failed = false;
  if (stdin_src) {
    /* Each of these either writes into the caller's body or replays one, and
     * a silently duplicated FEC shard is worse to a decoder than a lost one. */
    struct { const char *env; const char *why; bool count; } kBad[] = {
        {"DEVOURER_TX_BATCH", "replays one body N times", true},
        {"DEVOURER_TX_THREADS", "aux senders loop a stale body", true},
        {"DEVOURER_TX_QOS_DATA", "its counter stamp overwrites body[0..3]", false},
        {"DEVOURER_TX_NDPA_RA", "a control frame carries no payload", false},
        {"DEVOURER_TX_PAYLOAD_BYTES", "the body length is the caller's", false},
        {"DEVOURER_HOP_RADIOTAP", "it rebuilds the frame inside the loop", false},
        {"DEVOURER_CONT_TX", "an idle carrier has no per-frame path", false},
    };
    for (const auto &b : kBad) {
      const char *v = std::getenv(b.env);
      if (!v || (b.count && std::strtol(v, nullptr, 0) <= 1))
        continue;
      logger->error("DEVOURER_TX_STDIN with {} — {}", b.env, b.why);
      return 1;
    }
    const size_t demo_body = sizeof(beacon_frame) - 34; /* radiotap + 802.11 */
    if (tx_buf.size() <= demo_body) {
      logger->error("DEVOURER_TX_STDIN — unexpected frame shape");
      return 1;
    }
    stdin_hdr.assign(tx_buf.begin(), tx_buf.end() - demo_body);
    if (const char *e = std::getenv("DEVOURER_TX_STDIN_MAX"))
      stdin_max = static_cast<size_t>(std::strtoul(e, nullptr, 0));
    stream_stdin::set_stdin_binary();
    logger->info("DEVOURER_TX_STDIN — {}-byte header + caller PSDU bodies from "
                 "stdin; stdin paces the link (DEVOURER_TX_GAP_US adds on top)",
                 stdin_hdr.size());
  }

  /* Thermal monitoring — read inline on the TX (owning) thread, so no
   * background thread shares the libusb handle (no USB contention). Use a
   * wall-clock deadline: frame-count conversion becomes wrong as soon as a
   * caller changes the inter-frame delay. DEVOURER_THERMAL_POLL_MS=0 disables
   * polling. DEVOURER_THERMAL_WARN_DELTA overrides the warn threshold (thermal
   * units above the EFUSE baseline; default 15. MT7921 / MT7922: steps of 2 C
   * above the session's first reading, so 15 warns at +30 C). */
  long thermal_poll_ms = 0;
  if (const char *e = std::getenv("DEVOURER_THERMAL_POLL_MS")) {
    long ms = std::strtol(e, nullptr, 0);
    if (ms > 0) thermal_poll_ms = ms;
  }
  int thermal_warn_delta = 15;
  if (const char *e = std::getenv("DEVOURER_THERMAL_WARN_DELTA")) {
    thermal_warn_delta = std::atoi(e);
  }
  if (thermal_poll_ms > 0) {
    logger->info("DEVOURER_THERMAL_POLL_MS — thermal monitor on, every ~{} ms, "
                 "warn_delta={}", thermal_poll_ms, thermal_warn_delta);
  }
  bool thermal_warned = false;
  devourer::PollSkips thermal_skips("DEVOURER_THERMAL_POLL_MS");
  auto thermal_next_poll = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(thermal_poll_ms);

  /* Inter-frame gap. Default 2 ms (~500 fps, gentle on the USB bulk EP). Lower
   * it (e.g. DEVOURER_TX_GAP_US=0) to raise the TX duty cycle for thermal /
   * heating experiments — at the default gap the PA barely warms. */
  long tx_gap_us = 2000;
  bool tx_gap_set = false; /* explicit DEVOURER_TX_GAP_US wins (incl. 0 = no gap) */
  if (const char *e = std::getenv("DEVOURER_TX_GAP_US")) {
    tx_gap_us = std::strtol(e, nullptr, 0);
    if (tx_gap_us < 0) tx_gap_us = 0;
    tx_gap_set = true;
  }

  /* Keyframe-burst emulation for the RX-ring loss study: send flat-out for
   * DEVOURER_TX_BURST_ON_MS, then idle for DEVOURER_TX_BURST_OFF_MS, repeat.
   * This reproduces the bursty arrival a video keyframe imposes on the receiver
   * — the load pattern that starves the async RX ring — instead of the steady
   * cadence tx_gap/tx_interval produce. When on_ms > 0 it overrides the gap. */
  long burst_on_ms = 0, burst_off_ms = 0;
  if (const char *e = std::getenv("DEVOURER_TX_BURST_ON_MS")) {
    burst_on_ms = std::strtol(e, nullptr, 0);
    if (burst_on_ms < 0) burst_on_ms = 0;
  }
  if (const char *e = std::getenv("DEVOURER_TX_BURST_OFF_MS")) {
    burst_off_ms = std::strtol(e, nullptr, 0);
    if (burst_off_ms < 0) burst_off_ms = 0;
  }
  const bool burst_mode = burst_on_ms > 0 && burst_off_ms > 0;
  auto burst_cycle_start = std::chrono::steady_clock::now();
  if (burst_mode)
    logger->info("DEVOURER_TX_BURST — keyframe emulation {} ms on / {} ms off",
                 burst_on_ms, burst_off_ms);

  /* DEVOURER_TX_BATCH=N: drive the send_packets batch API in groups of N
   * frames per call — the USB TX aggregation bench mode. Pair with
   * DEVOURER_TX_USB_AGG (library knob) to actually pack the group into shared
   * bulk-OUT URBs; without it send_packets degrades to the per-frame loop.
   * Default 1 = the classic send_packet loop, byte-identical. */
  long tx_batch = 1;
  if (const char *e = std::getenv("DEVOURER_TX_BATCH")) {
    tx_batch = std::strtol(e, nullptr, 0);
    if (tx_batch < 1)
      tx_batch = 1;
    if (tx_batch > 1)
      logger->info("DEVOURER_TX_BATCH — send_packets batches of {}", tx_batch);
  }
  std::vector<TxPacketView> tx_batch_views;
  /* Batch mode sends N frames per send_packets call — each needs its OWN
   * buffer so the per-frame counter stamp (QoS spike uniqueness) differs
   * within the batch. */
  std::vector<std::vector<uint8_t>> tx_batch_bufs;

  /* DEVOURER_TX_THREADS=N (A-MPDU feed-depth bench): N-1 auxiliary sender
   * threads run send_packets floods in parallel with the main loop, each with
   * its own stamped buffer copies drawing frame counters from a shared atomic
   * — so the chip's TX queue holds ~N URBs in flight (sync bulk transfers on
   * one endpoint are legal from multiple threads and simply queue). Deeper
   * co-residency is what lets the MAC form multi-MPDU aggregates instead of
   * SIFS-bursting single-MPDU ones. Aux threads emit no events and skip the
   * hop/thermal machinery; frame accounting rides tx_counter. Default 1. */
  long tx_threads = 1;
  if (const char *e = std::getenv("DEVOURER_TX_THREADS")) {
    tx_threads = std::strtol(e, nullptr, 0);
    if (tx_threads < 1)
      tx_threads = 1;
    if (tx_threads > 1)
      logger->info("DEVOURER_TX_THREADS — {} parallel senders", tx_threads);
  }
  /* DEVOURER_TX_ALT_RATE=<rate spec> — every ODD-counter frame carries its own
   * rate radiotap built from this spec (the DEVOURER_TX_RATE grammar, /NOAGG
   * included); even frames keep the rate-less default. Needs
   * DEVOURER_TX_QOS_DATA: the receiver tells the two apart by the stamped
   * counter's parity (rx.seq pctr). The A-MPDU mixed-rate harness
   * (tests/tx_no_agg_onair.sh). Replaces the frame each send, so it does not
   * combine with the hop markers or DEVOURER_TX_STBC_TOGGLE. */
  std::vector<uint8_t> tx_base_buf, tx_alt_buf;
  if (const char *e = std::getenv("DEVOURER_TX_ALT_RATE")) {
    if (!qos_stamp) {
      logger->warn("DEVOURER_TX_ALT_RATE needs DEVOURER_TX_QOS_DATA — ignored");
    } else {
      const size_t rl = tx_buf[2] | (tx_buf[3] << 8);
      tx_base_buf = tx_buf;
      /* NOACK like the base frame's rate-less radiotap. */
      tx_alt_buf =
          devourer::build_stream_radiotap(devourer::parse_tx_mode_str(e));
      tx_alt_buf.insert(tx_alt_buf.end(), tx_buf.begin() + rl, tx_buf.end());
      logger->info("DEVOURER_TX_ALT_RATE={} — odd-counter frames", e);
    }
  }
  /* Stamp the QoS per-frame counter at MPDU bytes 26..29 (after the frame's
   * own radiotap), picking the ALT_RATE variant by parity first. */
  auto stamp_counter = [&](std::vector<uint8_t> &b, uint32_t v) {
    if (!tx_alt_buf.empty())
      b = (v & 1) ? tx_alt_buf : tx_base_buf;
    const size_t rl = b.size() >= 4 ? (b[2] | (b[3] << 8)) : b.size();
    if (qos_stamp && b.size() >= rl + 26 + 4)
      std::memcpy(b.data() + rl + 26, &v, 4);
  };
  std::atomic<long> tx_counter{0}; /* shared frame-stamp source (threads>1) */
  std::vector<std::thread> tx_aux;

  /* Channel-hopping mode (frequency-diversity validation). When
   * DEVOURER_HOP_CHANNELS="1,6,11" is set the TX loop dwells DWELL_FRAMES
   * frames on each listed channel, then retunes to the next via
   * SetMonitorChannel, cycling for HOP_ROUNDS full passes (0 = forever). Each
   * retune is wall-clock timed and announced as a hop.dwell event so a
   * wideband SDR receiver can correlate which frames landed on which channel
   * and confirm none are dropped across the retune. Intra-band (e.g. all of
   * 1/6/11 in 2.4 GHz) is the cheap case — no band switch, no IQK — so the
   * measured switch_us here is the real per-hop cost of the current
   * (un-optimised) SetMonitorChannel path. */
  std::vector<int> hop_channels;
  long hop_dwell = 50;
  long hop_rounds = 0;
  long hop_slot_ms = 0;
  bool hop_adaptive = false;
  bool tx_sense = false, tx_sense_nhm = false;
  uint32_t tx_sense_settle_us = 3000, tx_sense_window_us = 4000;
  uint32_t tx_sense_post_us = 0, tx_sense_every = 4;
  uint32_t tx_sense_max_frac_pct = 30;
  devourer::hopset::FusionMode hop_fusion_mode =
      devourer::hopset::FusionMode::RxPlusTxVeto;
  std::optional<devourer::HopSchedule> hop_schedule;
  /* 0 = full SetMonitorChannel; 1 = FastRetune (cached RF writes, fastest);
   * 2 = FastRetune without the RF cache (sw_chnl only, for A/B measurement). */
  const int hop_fast =
      std::getenv("DEVOURER_HOP_FAST") ? std::atoi(std::getenv("DEVOURER_HOP_FAST")) : 0;
  /* When set, drive hopping through the radiotap CHANNEL field (the library
   * FastRetunes per packet) instead of calling FastRetune from the demo —
   * exercises the radiotap-driven path. */
  const char *hop_rt_env = std::getenv("DEVOURER_HOP_RADIOTAP");
  const bool hop_radiotap = hop_rt_env != nullptr && hop_rt_env[0] != '\0';
  /* SweepSpec grammar: channels ("1,6,11"), channel ranges ("36-48/4"), or
   * MHz ranges ("5170-5250/5") — the same bin-list language as
   * DEVOURER_RX_SWEEP, so a sounding pair takes one spec for both sides. */
  hop_channels = devourer::parse_sweep_spec(std::getenv("DEVOURER_HOP_CHANNELS"));
  if (!hop_channels.empty()) {
    if (const char *e = std::getenv("DEVOURER_HOP_DWELL_FRAMES")) {
      hop_dwell = std::strtol(e, nullptr, 0);
      if (hop_dwell < 1) hop_dwell = 1;
    }
    if (const char *e = std::getenv("DEVOURER_HOP_SLOT_MS")) {
      hop_slot_ms = std::strtol(e, nullptr, 0);
      if (hop_slot_ms < 1)
        throw std::invalid_argument("DEVOURER_HOP_SLOT_MS must be positive");
      if (std::getenv("DEVOURER_HOP_DWELL_FRAMES"))
        throw std::invalid_argument(
            "hop slot and frame dwell are mutually exclusive");
    }
    if (const char *seed = std::getenv("DEVOURER_HOP_SEED"))
      hop_schedule.emplace(devourer::HopSchedule::parse_seed(seed));
    else if (hop_slot_ms > 0)
      // Slot-mode sequential hopping still goes through a (keyless) schedule so
      // it emits the sync marker a lockstep RX needs — same channels[slot % n]
      // order as before, now trackable. Frame-dwell hopping is unchanged.
      hop_schedule.emplace(devourer::HopSchedule::sequential());
    if (const char *e = std::getenv("DEVOURER_HOP_ROUNDS")) {
      hop_rounds = std::strtol(e, nullptr, 0);
      if (hop_rounds < 0) hop_rounds = 0;
    }
    if (std::getenv("DEVOURER_HOP_ADAPTIVE")) {
      /* Adaptive hopset mode: this side is the schedule authority. Needs the
       * keyed schedule (the control MAC derives from the same seed — a
       * sequential schedule has no key, so no authentication) and slot mode
       * (activation is an absolute-slot instant). */
      if (!std::getenv("DEVOURER_HOP_SEED") || hop_slot_ms <= 0)
        throw std::invalid_argument("DEVOURER_HOP_ADAPTIVE needs "
                                    "DEVOURER_HOP_SEED and "
                                    "DEVOURER_HOP_SLOT_MS");
      if (hop_channels.size() > devourer::hopset::kMaxBaseChannels)
        throw std::invalid_argument("adaptive hopset caps the base at 64");
      hop_adaptive = true;
      if (const char *fm = std::getenv("DEVOURER_HOP_FUSION"))
        if (!devourer::hopset::parse_fusion_mode(fm, hop_fusion_mode))
          throw std::invalid_argument(
              "DEVOURER_HOP_FUSION must be rx|veto|either|failsafe");
    }
    if (std::getenv("DEVOURER_TX_SENSE")) {
      /* Quiet-window sensing: the chip cannot transmit and listen on one
       * channel at once, so the only honest local observation is a window in
       * which we deliberately do not send. */
      if (!hop_adaptive)
        throw std::invalid_argument(
            "DEVOURER_TX_SENSE needs DEVOURER_HOP_ADAPTIVE");
      tx_sense = true;
      auto envu = [](const char *n, uint32_t &dst) {
        if (const char *e = std::getenv(n))
          dst = static_cast<uint32_t>(std::strtoul(e, nullptr, 0));
      };
      envu("DEVOURER_TX_SENSE_SETTLE_US", tx_sense_settle_us);
      envu("DEVOURER_TX_SENSE_WINDOW_US", tx_sense_window_us);
      envu("DEVOURER_TX_SENSE_POSTBURST_US", tx_sense_post_us);
      envu("DEVOURER_TX_SENSE_EVERY", tx_sense_every);
      envu("DEVOURER_TX_SENSE_MAX_FRAC_PCT", tx_sense_max_frac_pct);
      if (std::getenv("DEVOURER_TX_SENSE_NHM"))
        tx_sense_nhm = std::atoi(std::getenv("DEVOURER_TX_SENSE_NHM")) != 0;
      /* DEVOURER_TX_SENSE_INJECT="<idx>:<occ>[,...]" with an optional
       * "*:<occ>" default for the positions not named. An index left
       * un-injected reads the hardware as usual, so a run can mix the two. */
      if (const char *sp = std::getenv("DEVOURER_TX_SENSE_INJECT")) {
        g_sense_inject.assign(hop_channels.size(), -1.0);
        std::string s(sp), tok;
        std::stringstream ss(s);
        while (std::getline(ss, tok, ',')) {
          const auto colon = tok.find(':');
          if (colon == std::string::npos)
            throw std::invalid_argument(
                "DEVOURER_TX_SENSE_INJECT wants <idx|*>:<occupancy> entries");
          const std::string key = tok.substr(0, colon);
          const double occ = std::strtod(tok.c_str() + colon + 1, nullptr);
          if (occ < 0.0 || occ > 1.0)
            throw std::invalid_argument(
                "DEVOURER_TX_SENSE_INJECT occupancy must be in [0,1]");
          if (key == "*") {
            for (auto &v : g_sense_inject)
              if (v < 0.0)
                v = occ;
          } else {
            const long idx = std::strtol(key.c_str(), nullptr, 0);
            if (idx < 0 || size_t(idx) >= g_sense_inject.size())
              throw std::invalid_argument(
                  "DEVOURER_TX_SENSE_INJECT index outside the base hopset");
            g_sense_inject[size_t(idx)] = occ;
          }
        }
        std::string shown;
        for (size_t i = 0; i < g_sense_inject.size(); ++i)
          shown += (i ? "," : "") +
                   (g_sense_inject[i] < 0.0
                        ? std::string("hw")
                        : std::to_string(g_sense_inject[i]).substr(0, 4));
        logger->warn("DEVOURER_TX_SENSE_INJECT — synthetic sensing evidence "
                     "[{}]: this run's transmitter view is fabricated, not "
                     "measured", shown);
      }
      if (tx_sense_every < 1)
        tx_sense_every = 1;
    }
    std::string list;
    for (size_t i = 0; i < hop_channels.size(); ++i)
      list += (i ? "," : "") + std::to_string(hop_channels[i]);
    logger->info("DEVOURER_HOP_CHANNELS — hopping [{}] dwell={} frames "
                 "rounds={} ({}){}",
                 list, hop_dwell, hop_rounds,
                 hop_rounds ? "bounded" : "forever",
                 hop_fast ? " [FastRetune]" : "");
  }

  /* TX-gain ramp (thermal-vs-gain experiment). When DEVOURER_TX_PWR_START is
   * set, force the per-rate TXAGC index to an absolute value and step it up by
   * STEP every STEP_MS, in one continuous TX session (chip never stops, so we
   * observe cumulative heating). Each (re-)apply re-runs the channel-set so the
   * new index reaches the TXAGC registers. A txpwr.set event is emitted
   * on every change so the harness can correlate gain index with the thermal /
   * SDR streams. Without START, behaviour is unchanged (EFUSE per-rate power). */
  bool pwr_ramp = false;
  int pwr_cur = 0, pwr_stop = 0, pwr_step = 4;
  long pwr_step_ms = 30000;
  long pwr_next_step_ms = 0;
  bool txpwr_readback = std::getenv("DEVOURER_TX_PWR_READBACK") != nullptr;

  /* DEVOURER_TX_MCS_SWEEP="MCS0,MCS2,MCS4,..." — the MCS-headroom axis of the
   * link probe: step the on-air rate through the list every DEVOURER_TX_MCS_STEP_MS
   * (default 2000), emitting a tx.contx event (mcs=<spec>) per step. A
   * beacon-feed rate sweep (decoupled from the idle-hold HW carrier, like the
   * power ramp) so the ground reads decodable per-frame SNR/delivery at each MCS
   * and picks the highest rate the link holds. */
  std::vector<std::pair<devourer::TxMode, std::string>> mcs_sweep;
  long mcs_step_ms = 2000, mcs_next_step_ms = 0;
  size_t mcs_idx = 0;
  if (const char *e = std::getenv("DEVOURER_TX_MCS_SWEEP")) {
    std::string s = e, tok;
    std::stringstream ss(s);
    while (std::getline(ss, tok, ',')) {
      if (tok.empty()) continue;
      mcs_sweep.emplace_back(devourer::parse_tx_mode_str(tok), tok);
    }
    if (const char *ms = std::getenv("DEVOURER_TX_MCS_STEP_MS"))
      mcs_step_ms = std::strtol(ms, nullptr, 0);
    if (!mcs_sweep.empty())
      logger->info("DEVOURER_TX_MCS_SWEEP — {} rates, {} ms/step",
                   mcs_sweep.size(), mcs_step_ms);
  }
  auto apply_txpwr = [&](int idx) {
    /* Unified runtime TX-power API — the flat-index override applies live on
     * every generation (previously Jaguar1-only via SetTxPowerOverride +
     * ApplyTxPower), so the ramp — and tests/link_probe.sh --axis power —
     * covers Jaguar2/Jaguar3 emitters too. */
    if (!rtlDevice->GetTxPowerCaps().supported)
      return;
    rtlDevice->SetTxPowerIndexOverride(idx);
    devourer::Ev(*g_ev, "txpwr.set")
        .f("index", idx)
        .f("t_ms", ms_since_start());
    if (txpwr_readback) {
      /* Confirm the TXAGC writes landed: representative path-A indices from
       * GetTxPowerState — register readback where the family's TXAGC block is
       * readable (rb=1), the software shadow otherwise (Jaguar2 / 8814A,
       * whose TXAGC ports are write-only). */
      const devourer::TxPowerState st = rtlDevice->GetTxPowerState();
      devourer::Ev(*g_ev, "txpwr.readback")
          .f("index", idx)
          .f("cck1m", st.cck_index)
          .f("ofdm6m", st.ofdm_index)
          .f("mcs7", st.mcs7_index)
          .f("rb", st.hw_readback ? 1 : 0);
    }
  };
  if (const char *e = std::getenv("DEVOURER_TX_PWR_START")) {
    pwr_ramp = true;
    pwr_cur = std::atoi(e);
    pwr_stop = pwr_cur;
    if (const char *s = std::getenv("DEVOURER_TX_PWR_STOP")) pwr_stop = std::atoi(s);
    if (const char *s = std::getenv("DEVOURER_TX_PWR_STEP")) pwr_step = std::atoi(s);
    if (const char *s = std::getenv("DEVOURER_TX_PWR_STEP_MS"))
      pwr_step_ms = std::strtol(s, nullptr, 0);
    if (pwr_step < 1) pwr_step = 1;
    logger->info("DEVOURER_TX_PWR ramp — index {}..{} step {} every {} ms",
                 pwr_cur, pwr_stop, pwr_step, pwr_step_ms);
  }
  if (!hop_channels.empty() && pwr_ramp) {
    logger->warn("hop mode active — disabling TX-power ramp (both drive "
                 "SetMonitorChannel)");
    pwr_ramp = false;
  }

  /* Hop bookkeeping: dwell_no counts dwells from 0; frames_in_dwell counts
   * frames sent on the current dwell. When hop_rounds>0 we stop after exactly
   * that many full passes over the channel list. */
  long dwell_no = -1;
  long frames_in_dwell = 0;
  const long total_dwells =
      hop_rounds > 0 ? hop_rounds * static_cast<long>(hop_channels.size()) : 0;
  const auto hop_start = std::chrono::steady_clock::now();
  const uint32_t hop_epoch = static_cast<uint32_t>(
      std::chrono::high_resolution_clock::now().time_since_epoch().count());

  /* Adaptive hopset (DEVOURER_HOP_ADAPTIVE=1): this side is the schedule
   * authority. The exclusion policy will feed it follower proposals; until
   * then the
   * test lever is DEVOURER_HOP_ADAPTIVE_SCRIPT="slot:mask,slot:mask,..."
   * (mask = hex bitmap over base-hopset positions) driving authority-
   * originated commits. Commit/status frames air as their own small 802.11
   * frames next to the payload stream — caller payload bytes are untouched. */
  std::vector<std::pair<uint64_t, uint64_t>> hopset_script;
  size_t hopset_script_next = 0;
  bool hopset_ticked = false;
  bool hop_probe_slot = false;
  size_t hop_last_base_index = 0;
  bool hopset_fb_alive = false;
  uint64_t hopset_feedback_since = 0;
  bool sense_armed = false, sense_post_done = false;
  if (hop_adaptive) {
    g_hopset_keys = devourer::hopset::HopsetKeys::derive(
        devourer::HopSchedule::parse_seed(std::getenv("DEVOURER_HOP_SEED")));
    devourer::hopset::HopsetParams hp;
    hp.n_base = hop_channels.size();
    std::vector<uint32_t> chlist(hop_channels.begin(), hop_channels.end());
    hp.base_fp = devourer::hopset::hopset_fp(*g_hopset_keys, chlist.data(),
                                             chlist.size());
    /* The authority's own diversity floor. The receiver's policy applies a
     * hard max(3, configured) to anything it proposes; this copy is what
     * stops a buggy or hostile proposal, and an operator driving the
     * scripted lever on a small base hopset can lower it deliberately. */
    hp.min_active = 3;
    if (const char *ma = std::getenv("DEVOURER_HOP_MIN_ACTIVE"))
      hp.min_active = static_cast<unsigned>(std::strtoul(ma, nullptr, 0));
    if (hp.min_active < 2)
      hp.min_active = 2;
    g_hopset_auth.emplace(hp, static_cast<uint32_t>(std::random_device{}()));
    g_hopset_view.emplace(*hop_schedule, *g_hopset_keys, hop_channels.size());
    /* view and authority must agree from slot 0 (gen 0 = full mask) so the
     * marker's mask fingerprint matches a fresh follower's initial state */
    g_hopset_view->set_state(g_hopset_auth->state());
    unsigned probe_rounds = 8;
    if (const char *pr = std::getenv("DEVOURER_HOP_PROBE_ROUNDS"))
      probe_rounds = static_cast<unsigned>(std::strtoul(pr, nullptr, 0));
    g_hopset_view->set_probe_period(probe_rounds);
    g_hopset_dev = rtlDevice;
    g_hopset_fusion.mode = hop_fusion_mode;
    if (tx_sense) {
      /* The aux flood threads send from their own threads and `send_packets`
       * returns on submit, not on air — so a "gated" quiet window would still
       * contain an unknown number of our own frames and read as interference.
       * A silently wrong measurement feeding an exclusion is worse than no
       * measurement, so refuse rather than half-gate. */
      if (!rtlRadio) {
        logger->error("DEVOURER_TX_SENSE needs a Realtek radio (IRtlRadio "
                      "frame-free counters) — sensing not armed");
        tx_sense = false;
      }
      if (tx_threads > 1) {
        logger->error("DEVOURER_TX_SENSE is incompatible with "
                      "DEVOURER_TX_THREADS>1 — sensing not armed");
        tx_sense = false;
      } else {
        const uint64_t slot_us = static_cast<uint64_t>(hop_slot_ms) * 1000;
        const uint64_t budget = slot_us * tx_sense_max_frac_pct / 100;
        uint64_t want = tx_sense_settle_us + tx_sense_window_us +
                        tx_sense_post_us + 2000 /* two reads */;
        if (want > budget && want) {
          const double k = static_cast<double>(budget) / double(want);
          tx_sense_settle_us = uint32_t(tx_sense_settle_us * k);
          tx_sense_window_us = uint32_t(tx_sense_window_us * k);
          tx_sense_post_us = uint32_t(tx_sense_post_us * k);
          logger->warn("TX sensing scaled to {}% of a {} ms slot "
                       "(settle {} us, window {} us, post {} us)",
                       tx_sense_max_frac_pct, hop_slot_ms, tx_sense_settle_us,
                       tx_sense_window_us, tx_sense_post_us);
        }
        /* Below roughly a millisecond and a half the delta is dominated by
         * counter quantization and the read's own latency, so the rate the
         * classifier normalizes to is noise. Refuse instead. */
        if (tx_sense_window_us < 1500) {
          logger->error("slot too short for a usable sense window "
                        "({} us) — sensing not armed", tx_sense_window_us);
          tx_sense = false;
        }
      }
      if (tx_sense) {
        g_hopset_sensor.emplace(devourer::hopset::TxSenseConfig{},
                                hop_channels.size());
        logger->info("DEVOURER_TX_SENSE — quiet-window sensing armed "
                     "(settle {} us, window {} us, post {} us, 1-in-{} dwells,"
                     " nhm={}, fusion={})",
                     tx_sense_settle_us, tx_sense_window_us, tx_sense_post_us,
                     tx_sense_every, tx_sense_nhm ? 1 : 0,
                     devourer::hopset::fusion_mode_name(hop_fusion_mode));
      }
    }
    if (const char *sc = std::getenv("DEVOURER_HOP_ADAPTIVE_SCRIPT")) {
      for (const char *p = sc; *p;) {
        char *end = nullptr;
        const uint64_t at = std::strtoull(p, &end, 0);
        if (!end || *end != ':')
          throw std::invalid_argument(
              "DEVOURER_HOP_ADAPTIVE_SCRIPT is slot:mask[,slot:mask...]");
        const uint64_t mask = std::strtoull(end + 1, &end, 0);
        hopset_script.emplace_back(at, mask);
        p = *end == ',' ? end + 1 : end;
      }
    }
  }
  long tx_count = 0;
  /* A finite frame bound is useful for first-light and regression captures:
   * it exits through the ordinary Stop() path, unlike killing a timed flood.
   * Keep the default unbounded for existing throughput/soak workflows. */
  long tx_frame_limit = 0;
  if (const char *limit = std::getenv("DEVOURER_TX_FRAMES")) {
    tx_frame_limit = std::strtol(limit, nullptr, 0);
    if (tx_frame_limit < 0)
      tx_frame_limit = 0;
  }
  long consec_fail = 0;
  /* Transport failures counted at the start of the CURRENT failure streak,
   * so the abort below can tell a NAKing chip from frames the backend refused
   * before any USB (GetTxStats().failed is cumulative over the session). */
  uint64_t streak_failed_base = 0;
  /* If the TX path isn't enabled the chip NAKs every bulk-OUT; hammering a
   * non-draining endpoint for the whole run is what wedged its USB core. Bail
   * out after a short burst of consecutive failures so we shut down cleanly
   * (Stop()) instead of flooding the chip into a -71 hang. */
  /* DEVOURER_TX_MAXFAIL raises the consecutive-failure abort threshold (0 =
   * never abort). Lets a bench run ride out transient bulk-OUT NAK bursts
   * instead of bailing on the first one — e.g. when characterising sustained
   * wide-bandwidth TX — the way the kernel driver (which retries forever) does. */
  long kMaxConsecFail = 8;
  if (const char *mf = std::getenv("DEVOURER_TX_MAXFAIL")) {
    long v = std::atol(mf);
    kMaxConsecFail = (v <= 0) ? LONG_MAX : v; /* LONG_MAX, not std::...::max() —
      MSVC <windows.h> defines a max() macro that would mangle the latter */
  }
  /* Inter-frame delay (default 2 ms ~ 500 fps). DEVOURER_TX_INTERVAL_MS overrides
   * it — used to test whether the Jaguar3 sustained-TX ceiling is wall-clock
   * (timer) or frame-count (per-frame resource) bound. */
  int tx_interval_ms = 2;
  if (const char *iv = std::getenv("DEVOURER_TX_INTERVAL_MS"))
    tx_interval_ms = std::atoi(iv);

  /* DEVOURER_CW_TONE: the CW carrier was armed inside InitWrite (Jaguar-1 or
   * Jaguar-2) — the baseband modulators are off, so there is nothing to
   * transmit. Idle-hold until SIGINT keeps the carrier up, then StopCwTone
   * restores the chip; control falls through to the normal de-init below. */
  if (std::getenv("DEVOURER_CW_TONE")) {
    bool cw = false;
#if defined(DEVOURER_HAVE_JAGUAR1)
    if (jag) cw = true;
#endif
#if defined(DEVOURER_HAVE_JAGUAR2)
    if (jag2) cw = true;
#endif
#if defined(DEVOURER_HAVE_JAGUAR3)
    if (jag3) cw = true;
#endif
    if (cw) {
      logger->info("CW tone hold — idling until SIGINT (Ctrl-C to stop)");
      /* DEVOURER_XTAL_STEP="c1,c2,..." + DEVOURER_XTAL_STEP_MS=N: step the
       * crystal-cap trim live on the warmed carrier (no re-bring-up), logging
       * a `xtal.step` event per value. Lets an SDR measure the LO shift per
       * cap on ONE chip — the thermal drift between adjacent steps is seconds,
       * not a cold power-cycle. This is also the primitive a closed-loop CFO
       * controller drives. */
      const char *steps = std::getenv("DEVOURER_XTAL_STEP");
      if (steps) {
        int dwell = 4000;
        if (const char *ms = std::getenv("DEVOURER_XTAL_STEP_MS"))
          dwell = std::atoi(ms);
        if (!rtlRadio)
          logger->warn("DEVOURER_XTAL_STEP is Realtek-only (IRtlRadio) — "
                       "steps are logged with cap=-1 on this radio");
        std::string s(steps);
        size_t pos = 0;
        while (!g_devourer_should_stop && pos < s.size()) {
          size_t comma = s.find(',', pos);
          int cap = std::strtol(s.substr(pos, comma - pos).c_str(), nullptr, 0);
          pos = (comma == std::string::npos) ? s.size() : comma + 1;
          int applied = rtlRadio ? rtlRadio->SetXtalCap(cap) : -1;
          devourer::Ev(*g_ev, "xtal.step").f("cap", applied);
          logger->info("xtal.step cap=0x{:02x}", applied);
          for (int t = 0; t < dwell && !g_devourer_should_stop; t += 100)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
      }
      while (!g_devourer_should_stop)
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
#if defined(DEVOURER_HAVE_JAGUAR1)
      if (jag) jag->StopCwTone();
#endif
#if defined(DEVOURER_HAVE_JAGUAR2)
      if (jag2) jag2->StopCwTone();
#endif
#if defined(DEVOURER_HAVE_JAGUAR3)
      if (jag3) jag3->StopCwTone();
#endif
    }
  }

  /* DEVOURER_CONT_TX HW-continuous idle-hold (all generations): the continuous
   * mode holds a 100%-duty modulated carrier once armed. Prime a few frames so
   * the Jaguar1/2 engine has a PPDU to repeat (harmless on Jaguar3, whose PMAC
   * self-generates), then idle-hold — the carrier self-radiates. SIGINT falls
   * through to StopContinuousTx in the de-init below. NB: this is the
   * spectral/thermal stimulus; the link probe uses the plain feed + power ramp
   * (no DEVOURER_CONT_TX) for decodable per-frame SNR. */
  if (cont_tx && cont_hw) {
    for (int i = 0; i < 64 && !g_devourer_should_stop; i++)
      rtlDevice->send_packet(tx_buf.data(), tx_buf.size()); /* prime (NAKs ok) */
    logger->info("DEVOURER_CONT_TX hold — 100%%-duty modulated carrier up, "
                 "idling until SIGINT (Ctrl-C to stop)");
    while (!g_devourer_should_stop)
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }

  /* DEVOURER_TX_BEACON_TU=N (demo-local; unset or 0 = off): arm the hardware
   * TBTT beacon (IRadio::StartBeacon) at an N-TU interval before the injection
   * loop, then inject exactly as without it. This is the in-tree reproducer
   * for the Jaguar2/3 TX page-ring defect (docs/jaguar3-tx-ring.md): the data
   * ring only overwrites the beacon page when a beacon is armed, so plain
   * injection never shows it. It reproduces with data-sized frames and the RX
   * loop running - DEVOURER_TX_QOS_DATA=1 DEVOURER_TX_PAYLOAD_BYTES=1400
   * DEVOURER_TX_WITH_RX=thread plus DEVOURER_TX_FRAMES=8000
   * DEVOURER_TX_GAP_US=0 (the canonical 100-byte frame alone did not, on an
   * 8812CU); the verdict is `failed` / was_timeout in tx.stats, and
   * txdma_status where a sample catches it. SA/BSSID = the canonical SA, so
   * rx.txhit witnesses match the beacon too. A refused StartBeacon warns and
   * the run continues unbeaconed.
   *
   * The beacon is a plain 802.11 MPDU, no radiotap: the IRadio contract says
   * a leading radiotap is stripped, but only the Jaguar1/2/3 and MT7612U
   * backends do; Kestrel hands its buffer to the firmware as-is. A bare MPDU
   * with a zero Duration field is what every backend accepts - the Jaguar
   * backends read bytes [2:3] as a radiotap length, which is 0 here. Only
   * Jaguar2/3 are armed at all (below).
   *
   * The chip beacons AUTONOMOUSLY once armed, so the stop is a scope guard,
   * not a teardown line: `attempted` is set BEFORE StartBeacon (a call that
   * throws or refuses may still have armed part of it), and the guard stops
   * the beacon on every exit from here - the normal teardown calls stop()
   * explicitly, before Stop() powers the chip down; the destructor covers an
   * exception or an early return. It is declared after the DeviceSession, so
   * it runs before the device is destroyed. `attempted` is cleared only by a
   * StopBeacon that returned true, or a clean false when nothing was armed;
   * after three failed attempts (throws, or a refused disable of an armed
   * beacon) it stays set, so a later stop() - the destructor on an exception
   * path - tries again. detach() drops the device
   * before the normal path destroys it. */
  struct TxBeaconGuard {
    IRadio *dev;
    std::shared_ptr<Logger> log;
    bool attempted = false;
    bool armed = false;
    void stop() {
      if (!attempted || dev == nullptr)
        return;
      for (int i = 0; i < 3; i++) {
        try {
          /* After a successful arm, false means the disable was refused
           * (Jaguar2/3), so retry. Otherwise a clean false is nothing
           * active - expected after a refused StartBeacon. */
          if (!dev->StopBeacon() && armed)
            continue;
          attempted = false;
          return;
        } catch (const std::exception &e) {
          log->warn("DEVOURER_TX_BEACON_TU: StopBeacon threw: {}", e.what());
        }
      }
      /* Three failures: `attempted` stays set so a later stop() tries again. */
      log->error("DEVOURER_TX_BEACON_TU: StopBeacon failed 3 times - the "
                 "beacon may keep airing until the adapter is re-enumerated "
                 "or powered down (Jaguar2 powers down as the device goes, "
                 "unless DEVOURER_TEARDOWN_POWER_DOWN=0)");
    }
    /* The device is about to be destroyed: stop calling into it. */
    void detach() { dev = nullptr; }
    ~TxBeaconGuard() {
      try {
        stop();
      } catch (...) {
      }
    }
  } tx_beacon{rtlDevice, logger};
  /* Not after a CW/continuous hold: those return only on shutdown. */
  if (const char *btu = std::getenv("DEVOURER_TX_BEACON_TU");
      btu && !g_devourer_should_stop) {
    char *btu_end = nullptr;
    const long tu = std::strtol(btu, &btu_end, 0);
    const bool btu_ok = btu_end != btu && *btu_end == '\0';
    /* Armed on Jaguar2 and Jaguar3 only: the dies with the page-ring defect
     * this knob reproduces, and the ones whose StartBeacon is all-or-nothing
     * (a true return means armed; a failed arm rolls back) and whose
     * StopBeacon disarms it. Jaguar1's StartBeacon returns true even when
     * its closing PinBeaconTbtt(0) re-download fails, so the arm cannot be
     * confirmed there (pre-existing); Kestrel has no StopBeacon override at
     * all (pre-existing). Everything else warns and runs unbeaconed. */
    const devourer::ChipGeneration bgen =
        rtlDevice->GetAdapterCaps().generation;
    const bool bgen_ok = bgen == devourer::ChipGeneration::Jaguar2 ||
                         bgen == devourer::ChipGeneration::Jaguar3;
    if (!btu_ok) {
      logger->warn("DEVOURER_TX_BEACON_TU='{}' is not a number - no beacon",
                   btu);
    } else if (tu != 0 && bgen == devourer::ChipGeneration::Jaguar1) {
      logger->warn("DEVOURER_TX_BEACON_TU: not armed: the reproducer targets "
                   "Jaguar2/3, and Jaguar1's StartBeacon cannot confirm the "
                   "arm (it ignores its PinBeaconTbtt(0) re-download result)");
    } else if (tu != 0 && !bgen_ok) {
      logger->warn("DEVOURER_TX_BEACON_TU: not armed: the reproducer targets "
                   "Jaguar2/3 ({})",
                   devourer::generation_name(bgen));
    } else if (tu > 0 && tu <= 0xFFFF) {
      const bool five_g = tx_band == 6 || channel > 14;
      const uint8_t rate = five_g ? 0x8c /* 6M basic */ : 0x82 /* 1M basic */;
      const uint8_t bcn[] = {
          0x80, 0x00, 0x00, 0x00,                         // FC beacon + dur 0
          0xff, 0xff, 0xff, 0xff, 0xff, 0xff,             // addr1 broadcast
          0x57, 0x42, 0x75, 0x05, 0xd6, 0x00,             // addr2 = canonical SA
          0x57, 0x42, 0x75, 0x05, 0xd6, 0x00,             // addr3 = BSSID
          0x00, 0x00,                                     // seq
          0, 0, 0, 0, 0, 0, 0, 0,                         // timestamp (HW fills)
          static_cast<uint8_t>(tu & 0xff),
          static_cast<uint8_t>((tu >> 8) & 0xff),         // beacon interval
          0x00, 0x00,                                     // capability
          0x00, 15, 'd', 'e', 'v', 'o', 'u', 'r', 'e', 'r', '-', 't', 'x', 'r',
          'i', 'n', 'g',                                  // SSID "devourer-txring"
          0x01, 0x01, rate};                              // supported rates
      tx_beacon.attempted = true; /* before the call - see TxBeaconGuard */
      try {
        tx_beacon.armed =
            rtlDevice->StartBeacon(bcn, sizeof(bcn), static_cast<int>(tu));
      } catch (const std::exception &e) {
        logger->warn("DEVOURER_TX_BEACON_TU: StartBeacon threw: {}", e.what());
      }
      if (tx_beacon.armed)
        logger->info("DEVOURER_TX_BEACON_TU: hardware beacon armed, {} TU", tu);
      else
        logger->warn("DEVOURER_TX_BEACON_TU: StartBeacon refused - continuing "
                     "without a beacon");
    } else if (tu != 0) {
      logger->warn("DEVOURER_TX_BEACON_TU={} is outside 1..65535 - no beacon",
                   btu);
    }
  }

  while (!g_devourer_should_stop) {
    if (tx_count == 0) {
      devourer::Ev(*g_ev, "init.timing")
          .f("stage", "txdemo.first_tx_submit")
          .f("ms", ms_since_start());
      if (pwr_ramp) {
        apply_txpwr(pwr_cur);
        pwr_next_step_ms = ms_since_start() + pwr_step_ms;
      }
    }
    if (pwr_ramp && pwr_cur < pwr_stop && ms_since_start() >= pwr_next_step_ms) {
      pwr_cur += pwr_step;
      if (pwr_cur > pwr_stop) pwr_cur = pwr_stop;
      apply_txpwr(pwr_cur);
      pwr_next_step_ms = ms_since_start() + pwr_step_ms;
    }
    /* MCS-headroom sweep: apply each rate for one dwell, marking the boundary. */
    if (!mcs_sweep.empty() &&
        (tx_count == 0 || ms_since_start() >= mcs_next_step_ms)) {
      if (tx_count != 0) mcs_idx = (mcs_idx + 1) % mcs_sweep.size();
      rtlDevice->SetTxMode(mcs_sweep[mcs_idx].first);
      devourer::Ev(*g_ev, "tx.contx")
          .f("mcs", mcs_sweep[mcs_idx].second)
          .f("t_ms", ms_since_start());
      mcs_next_step_ms = ms_since_start() + mcs_step_ms;
    }
    /* Retune at each dwell boundary. The first iteration (frames_in_dwell==0,
     * dwell_no==-1) selects the first hop channel; SetMonitorChannel
     * early-returns if it equals the InitWrite channel. */
    uint64_t desired_slot =
        hop_slot_ms > 0
            ? static_cast<uint64_t>(
                  std::chrono::duration_cast<std::chrono::milliseconds>(
                      std::chrono::steady_clock::now() - hop_start)
                      .count() /
                  hop_slot_ms)
            : static_cast<uint64_t>(dwell_no + (frames_in_dwell == 0 ? 1 : 0));
    if (g_hopset_auth && (!hopset_ticked ||
                          desired_slot != g_hopset_tick_slot.load())) {
      /* once per slot: scripted commits due at this slot, then the authority
       * heartbeat (commit repetition, activation swap, status beacon) */
      g_hopset_tick_slot.store(desired_slot);
      hopset_ticked = true;
      std::lock_guard<std::mutex> lk(g_hopset_mu);
      while (hopset_script_next < hopset_script.size() &&
             desired_slot >= hopset_script[hopset_script_next].first) {
        hopset_route(g_hopset_auth->start_change(
            hopset_script[hopset_script_next].second, desired_slot));
        ++hopset_script_next;
      }
      hopset_route(g_hopset_auth->on_tick(desired_slot));
      /* This side's own decision point. Ordered after on_tick so a commit
       * already in flight makes the local change return Busy rather than
       * racing the activation swap. */
      if (g_hopset_sensor) {
        const uint64_t round = g_hopset_auth->round_of(desired_slot);
        const uint64_t age = g_hopset_auth->feedback_age_rounds(desired_slot);
        if (age <= g_hopset_fusion.feedback_timeout_rounds &&
            age != devourer::hopset::kNoFeedback && !hopset_fb_alive) {
          hopset_fb_alive = true;
          hopset_feedback_since = round; /* the uplink just came back */
        } else if (age > g_hopset_fusion.feedback_timeout_rounds) {
          hopset_fb_alive = false;
        }
        auto cand = g_hopset_sensor->evaluate(round);
        devourer::hopset::FusionInput in;
        in.tx = &cand;
        in.active_mask = g_hopset_auth->state().generation
                             ? g_hopset_auth->state().active_mask
                             : devourer::hopset::full_mask(hop_channels.size());
        in.feedback_age_rounds = age;
        in.now_round = round;
        in.tx_originated_mask = g_hopset_tx_originated;
        in.feedback_fresh_since_round = hopset_feedback_since;
        const auto f = devourer::hopset::fuse(g_hopset_fusion, in);
        if (f.action == devourer::hopset::FusedAction::Exclude ||
            f.action == devourer::hopset::FusedAction::Restore) {
          devourer::hopset::emit_fusion(
              *g_ev, f, desired_slot, round,
              devourer::hopset::fusion_mode_name(g_hopset_fusion.mode));
          g_hopset_pending_bit = f.target_index;
          g_hopset_pending_restore =
              f.action == devourer::hopset::FusedAction::Restore;
          hopset_route(g_hopset_auth->start_local_change(f.mask, desired_slot,
                                                         f.reason_bitmap));
          if (!g_hopset_auth->committing()) {
            /* refused by the authority's own structural limits — a refused
             * attempt still spends the budget */
            g_hopset_sensor->clear_outstanding(round);
            g_hopset_pending_bit = SIZE_MAX;
          }
        } else if (cand.kind !=
                   devourer::hopset::TxSenseCandidate::Kind::None) {
          /* This side wanted to act and the fusion layer held it — under the
           * default mode, because this side does not originate. That is the
           * mirror of the hidden node: the transmitter sees something the
           * receiver's delivery does not corroborate, and the right answer is
           * to spend nothing. Say so anyway: a disagreement that leaves no
           * trace is indistinguishable from a sensor that never fired.
           * Rate-limited to the shape of the argument, not its repetition. */
          static size_t last_target = SIZE_MAX;
          static uint32_t last_hold = 0xffffffffu;
          static uint64_t last_round = 0;
          const uint32_t hold_now = static_cast<uint32_t>(f.hold);
          /* Round numbering REBASES at each activation, so the elapsed test
           * has to tolerate going backwards — an unsigned difference would
           * wrap and leave the limiter permanently open from the first
           * commit onwards, flooding the log at exactly the moment it most
           * needs to be readable. */
          const bool stale = round < last_round || round - last_round >= 60;
          if (f.target_index != last_target || hold_now != last_hold || stale) {
            last_target = f.target_index;
            last_hold = hold_now;
            last_round = round;
            devourer::hopset::emit_fusion(
                *g_ev, f, desired_slot, round,
                devourer::hopset::fusion_mode_name(g_hopset_fusion.mode));
          }
          g_hopset_sensor->clear_outstanding(round);
        } else {
          /* Nothing proposed. Say why, at the shape of the answer rather than
           * its repetition: a sensor held on a floor, a sensor with no
           * evidence and a sensor that is not running are otherwise the same
           * silence, and telling them apart on air took a whole bench
           * session. */
          static uint32_t last_eval_hold = 0xffffffffu;
          static uint64_t last_eval_round = 0;
          const uint32_t h = static_cast<uint32_t>(cand.hold);
          /* Same rebase hazard as the fused-decision limiter above. */
          if (h != last_eval_hold || round < last_eval_round ||
              round - last_eval_round >= 120) {
            last_eval_hold = h;
            last_eval_round = round;
            devourer::hopset::emit_sense_eval(*g_ev, cand, desired_slot, round);
          }
        }
      }
    }
    if (!hop_channels.empty() &&
        ((hop_slot_ms > 0 && desired_slot != static_cast<uint64_t>(dwell_no)) ||
         (hop_slot_ms == 0 && frames_in_dwell == 0))) {
      dwell_no = static_cast<long>(desired_slot);
      if (total_dwells > 0 && dwell_no >= total_dwells) break;
      int ch;
      if (g_hopset_view) {
        std::lock_guard<std::mutex> lk(g_hopset_mu);
        const auto si = g_hopset_view->slot_info(desired_slot);
        ch = hop_channels[si.base_index];
        /* A keyed recovery probe: this dwell airs on an excluded channel so
         * the receiver can see whether it came back. Only sync/control goes
         * out — the payload stream stays on the active set. */
        hop_probe_slot = si.is_probe;
        hop_last_base_index = si.base_index;
        if (si.is_probe)
          devourer::hopset::emit_probe(
              *g_ev, "tx", desired_slot,
              (desired_slot - g_hopset_view->state().activate_slot) /
                  (g_hopset_view->active_count()
                       ? g_hopset_view->active_count()
                       : 1),
              static_cast<uint32_t>(si.base_index), ch, true, 0);
      } else {
        hop_probe_slot = false;
        hop_last_base_index = 0;
        ch = hop_schedule ? hop_schedule->channel(desired_slot, hop_channels)
                          : hop_channels[desired_slot % hop_channels.size()];
      }
      auto sw0 = std::chrono::steady_clock::now();
      const char *mode = nullptr;
      try {
        if (hop_radiotap) {
          /* Library retunes from the CHANNEL field on the next send_packet; the
           * 802.11 body is beacon_frame past its 10-byte radiotap. */
          tx_buf = build_frame_with_channel(devourer::chan_to_freq(ch),
                                            beacon_frame + 10,
                                            sizeof(beacon_frame) - 10);
          mode = "radiotap";
        }
        else if (hop_fast) {
          /* IRadio virtual: every generation implements the lean fast path
           * (cached RF18 write + on-change constants, with the internal
           * band-change fallback to the full set). */
          rtlDevice->FastRetune(static_cast<uint8_t>(ch),
                                /*cache_rf=*/hop_fast != 2);
          mode = "fast";
        }
        else {
          rtlDevice->SetMonitorChannel(SelectedChannel{
              .Channel = static_cast<uint8_t>(ch),
              .ChannelOffset = init_offset,
              .ChannelWidth = init_width});
        }
      } catch (const std::exception &e) {
        /* A backend may refuse a channel by exception (one that does not exist
         * at this width): leave through the ordinary teardown below. */
        logger->error("hop to channel {} failed: {}", ch, e.what());
        hop_failed = true;
        break;
      }
      long long switch_us =
          std::chrono::duration_cast<std::chrono::microseconds>(
              std::chrono::steady_clock::now() - sw0)
              .count();
      {
        devourer::Ev ev(*g_ev, "hop.dwell");
        ev.f("dwell", dwell_no)
            .f("slot", (unsigned long long)desired_slot)
            .f("round", dwell_no / static_cast<long>(hop_channels.size()))
            .f("channel", ch)
            .f("frame", tx_count)
            .f("switch_us", switch_us)
            .f("t_ms", ms_since_start());
        if (hop_schedule)
          ev.hexf("seed_fp", hop_schedule->fingerprint(), 8);
        if (mode != nullptr)
          ev.f("mode", mode);
        /* On a probe dwell the beacon this demo airs IS the small known
         * probe body — it carries the sync marker and nothing else. A demo
         * streaming caller payload would suppress that payload here instead;
         * probes must never spend FEC shards on an excluded channel. */
        if (hop_probe_slot)
          ev.f("probe", true);
      }
      /* A probe dwell is the cheapest sensing opportunity there is — the
       * payload is already suppressed and the channel is one we excluded —
       * so it is always sensed, divisor or not. */
      sense_armed = tx_sense && (hop_probe_slot ||
                                 (dwell_no % long(tx_sense_every)) == 0);
      sense_post_done = false;
      if (sense_armed) {
        bool committing = false;
        uint64_t round = 0;
        uint32_t gen = 0;
        {
          std::lock_guard<std::mutex> lk(g_hopset_mu);
          committing = g_hopset_auth->committing();
          round = g_hopset_auth->round_of(desired_slot);
          gen = g_hopset_view->state().generation;
        }
        /* Never sense while a commit is in flight: the commit frame would
         * land inside our own quiet window and we would read our own
         * transmission as interference — a self-jamming false positive that
         * then feeds the veto. Repetition matters more than one sample. */
        if (committing) {
          sense_armed = false;
        } else {
          hopset_sense_window(rtlRadio, tx_sense_settle_us,
                              tx_sense_window_us, tx_sense_nhm,
                              devourer::hopset::SensePhase::PreBurst,
                              desired_slot, round,
                              static_cast<uint32_t>(hop_last_base_index),
                              hop_probe_slot, ch, gen);
        }
      }
    }
    /* Post-burst window: stop transmitting shortly before the slot ends and
     * listen on the channel we have just been hammering. A reactive emitter
     * keys up only after it detects us, so it is invisible to the pre-burst
     * window and plain here — this is the pre-vs-post comparison the measured
     * follower reaction floor motivates. The `continue` IS the window: it
     * suppresses the rest of this dwell's payload. */
    if (sense_armed && tx_sense_post_us > 0 && !sense_post_done &&
        hop_slot_ms > 0) {
      const uint64_t slot_us = static_cast<uint64_t>(hop_slot_ms) * 1000;
      const uint64_t phase_us = static_cast<uint64_t>(
          std::chrono::duration_cast<std::chrono::microseconds>(
              std::chrono::steady_clock::now() - hop_start)
              .count() %
          slot_us);
      const uint64_t guard = tx_sense_post_us + 2000;
      if (slot_us > guard && phase_us >= slot_us - guard) {
        uint64_t round = 0;
        uint32_t gen = 0;
        {
          std::lock_guard<std::mutex> lk(g_hopset_mu);
          round = g_hopset_auth->round_of(desired_slot);
          gen = g_hopset_view->state().generation;
        }
        sense_post_done = true;
        hopset_sense_window(rtlRadio, 0, tx_sense_post_us,
                            tx_sense_nhm,
                            devourer::hopset::SensePhase::PostBurst,
                            desired_slot, round,
                            static_cast<uint32_t>(hop_last_base_index),
                            hop_probe_slot,
                            hop_channels[hop_last_base_index], gen);
        continue;
      }
    }
    /* Caller payload for this frame. Placed after the post-burst window's
     * `continue` (that dwell airs nothing, so it must consume nothing) and
     * before the marker append, which owns the tail of the frame.
     *
     * A probe dwell reads no body at all: the shard is not spent on an
     * excluded channel, and it is not thrown away either — it is simply still
     * there for the next data dwell. The probe still airs its header and
     * marker, which is what makes it a probe. */
    if (stdin_src && !stdin_done) {
      if (hop_probe_slot) {
        tx_buf.assign(stdin_hdr.begin(), stdin_hdr.end());
      } else {
        uint32_t len = 0;
        const auto r =
            stream_stdin::read_record(stdin, stdin_body, stdin_max, &len);
        switch (r) {
        case stream_stdin::RecordResult::Ok:
          /* Progress, not just a final tally: a harness that scores one phase
           * of a longer session needs the body count AT the phase boundary,
           * and the process is still running then. */
          if (++stdin_bodies % 100 == 0)
            devourer::Ev(*g_ev, "tx.stdin")
                .f("bodies", (unsigned long long)stdin_bodies)
                .f("final", 0);
          break;
        case stream_stdin::RecordResult::Eof:
          stdin_done = true;
          break;
        case stream_stdin::RecordResult::BadLength:
          logger->error("DEVOURER_TX_STDIN — body length {} out of range "
                        "(max {})", len, stdin_max);
          stdin_done = stdin_truncated = true;
          break;
        default: /* Short, EofMidBody — a shard the producer never finished */
          logger->error("DEVOURER_TX_STDIN — truncated record ({} bytes) after "
                        "{} bodies", len, stdin_bodies);
          stdin_done = stdin_truncated = true;
          break;
        }
        if (stdin_done)
          break; /* out of the TX loop, into the ordinary teardown */
        tx_buf.assign(stdin_hdr.begin(), stdin_hdr.end());
        tx_buf.insert(tx_buf.end(), stdin_body.begin(), stdin_body.end());
      }
    }
    if (hop_schedule && hop_slot_ms > 0) {
      /* strip the previous frame's marker (either version — one run emits
       * only one, but the size differs) before appending the fresh one.
       *
       * NOT in stdin mode: there the frame was just rebuilt from the frozen
       * header plus a fresh body, so no marker can be present — and the test
       * is only two bytes deep, so on caller payload (RS symbols, uniformly
       * random) it matches about one frame in 65536 and would silently chop
       * 37 bytes off that shard. At 450 frames a second that is a corrupted
       * body every couple of minutes, arriving with a valid FCS. */
      const size_t msz = hop_adaptive ? devourer::hopset::HopSyncMarkerV2::kSize
                                      : devourer::HopSyncMarker::kSize;
      if (!stdin_src && tx_buf.size() >= msz &&
          tx_buf[tx_buf.size() - msz] == 221 &&
          tx_buf[tx_buf.size() - msz + 5] == 0x48)
        tx_buf.resize(tx_buf.size() - msz);
      const auto now = std::chrono::steady_clock::now();
      const uint64_t us = static_cast<uint64_t>(
          std::chrono::duration_cast<std::chrono::microseconds>(now - hop_start)
              .count());
      const uint32_t phase = static_cast<uint32_t>(
          us % (static_cast<uint64_t>(hop_slot_ms) * 1000));
      const uint64_t slot = us / (static_cast<uint64_t>(hop_slot_ms) * 1000);
      if (hop_adaptive) {
        /* v2: the v1 fields + the LIVE (generation, mask fingerprint), so a
         * follower detects a missed transition from the hot path alone */
        devourer::hopset::HopSyncMarkerV2 marker;
        marker.fingerprint = hop_schedule->fingerprint();
        marker.epoch = hop_epoch;
        marker.phase_us = phase;
        marker.slot = slot;
        std::lock_guard<std::mutex> lk(g_hopset_mu);
        marker.generation = g_hopset_view->state().generation;
        marker.mask_fp = devourer::hopset::mask_fp(
            *g_hopset_keys, g_hopset_view->state().generation,
            g_hopset_view->state().active_mask);
        auto wire = devourer::hopset::HopSyncMarkerV2::encode(marker);
        tx_buf.insert(tx_buf.end(), wire.begin(), wire.end());
      } else {
        devourer::HopSyncMarker marker{hop_schedule->fingerprint(), hop_epoch,
                                       phase, slot};
        auto wire = devourer::HopSyncMarker::encode(marker);
        tx_buf.insert(tx_buf.end(), wire.begin(), wire.end());
      }
    }
    if (stbc_toggle) {
      devourer::TxMode m = tx_mode_base;
      m.stbc = static_cast<uint8_t>(tx_count & 1);   /* 0,1,0,1,… per frame */
      rtlDevice->SetTxMode(m);
    }
    /* QoS spike frames carry a per-frame counter at body[0..3] (MPDU bytes
     * 26..29) so the receiver can count UNIQUE frames vs hardware re-airings
     * (the A-MPDU engine renumbers seqs per aggregate, so seq can't). */
    stamp_counter(tx_buf, static_cast<uint32_t>(tx_count));
    /* Lazy-start the auxiliary senders on the first main-loop pass (the
     * chip is up and the first frame primed by then). */
    if (tx_threads > 1 && tx_aux.empty()) {
      for (long t = 1; t < tx_threads; ++t) {
        tx_aux.emplace_back([&, t]() {
          std::vector<std::vector<uint8_t>> bufs(
              static_cast<size_t>(tx_batch > 1 ? tx_batch : 1), tx_buf);
          std::vector<TxPacketView> views;
          while (!g_devourer_should_stop) {
            views.clear();
            const long base =
                tx_counter.fetch_add(static_cast<long>(bufs.size()));
            for (size_t k = 0; k < bufs.size(); ++k) {
              auto &b = bufs[k];
              stamp_counter(b, static_cast<uint32_t>(base + (long)k));
              views.push_back(TxPacketView{b.data(), b.size()});
            }
            rtlDevice->send_packets(views.data(), views.size());
          }
        });
      }
    }
    if (tx_batch > 1) {
      /* Batch mode: N frames through send_packets (each keeps its own
       * descriptor; the library packs them into shared URBs when
       * DEVOURER_TX_USB_AGG is on). Each batch entry is its own buffer copy
       * with a DISTINCT counter stamp — stamping one shared buffer would
       * make every frame in the batch byte-identical and fake a
       * "first-frame repeated" signature on the receiver. rc = the whole
       * batch submitted. */
      tx_batch_bufs.assign(static_cast<size_t>(tx_batch), tx_buf);
      tx_batch_views.clear();
      for (long k = 0; k < tx_batch; ++k) {
        auto &b = tx_batch_bufs[static_cast<size_t>(k)];
        stamp_counter(b, static_cast<uint32_t>(tx_threads > 1
                                                   ? tx_counter.fetch_add(1)
                                                   : tx_count + k));
        tx_batch_views.push_back(TxPacketView{b.data(), b.size()});
      }
      const size_t okn = rtlDevice->send_packets(tx_batch_views.data(),
                                                 tx_batch_views.size());
      rc = okn == tx_batch_views.size();
      tx_count += tx_batch;
      if (!hop_channels.empty())
        frames_in_dwell += tx_batch - 1; /* the shared ++ below adds one */
    } else {
      rc = rtlDevice->send_packet(tx_buf.data(), tx_buf.size());
      ++tx_count;
    }
    if (tx_frame_limit > 0 && tx_count >= tx_frame_limit)
      g_devourer_should_stop = true;
    if (!hop_channels.empty() && hop_slot_ms == 0 &&
        ++frames_in_dwell >= hop_dwell)
      frames_in_dwell = 0;
    if (tx_count <= 10 || tx_count % 500 == 0) {
      /* t: the tx.report timebase, so a harness can date the first submit. */
      devourer::Ev(*g_ev, "tx.frame").f("n", tx_count).f("rc", rc).t();
      /* TX submission health — the driver-drop / congestion feed (xtx). A
       * climbing failed with was_timeout=1 is a full TX FIFO (recoverable
       * back-pressure); a hard rc is a broken path. */
      auto ts = rtlDevice->GetTxStats();
      /* The MAC's TX-DMA fault latch (IRtlRadio::GetTxDmaStatus), on the
       * same 1-in-500 cadence as the rest of this event - never per frame.
       * Emitted raw: not every set bit means stopped (which ones do:
       * IRtlRadio::GetTxDmaStatus). */
      /* A register read can throw under load (a control transfer racing the
       * bulk-IN); that sample then omits the field and says so, rather than
       * reporting a 0 that reads as healthy - or killing the demo. */
      /* Only where the backend reads the real latch (HasTxDmaStatus): its 0
       * default elsewhere would read as "healthy" for a chip never asked. */
      uint32_t txdma = 0;
      bool txdma_have = false, txdma_ok = true;
      if (auto *rr = dynamic_cast<IRtlRadio *>(rtlDevice);
          rr && rr->HasTxDmaStatus()) {
        txdma_have = true;
        try {
          txdma = rr->GetTxDmaStatus();
        } catch (const std::exception &) {
          txdma_ok = false;
        }
      }
      auto ev = devourer::Ev(*g_ev, "tx.stats");
      ev.f("submitted", (unsigned long long)ts.submitted)
          .f("failed", (unsigned long long)ts.failed)
          .f("was_timeout", ts.last_was_timeout ? 1 : 0)
          .f("last_rc", ts.last_error_rc);
      if (txdma_have && txdma_ok)
        ev.f("txdma_status", (unsigned long long)txdma);
      else if (txdma_have)
        ev.f("txdma_read_failed", 1);
    }
    /* Thermal telemetry via the generation-agnostic GetThermalStatus
     * (previously Jaguar1-only): every family reads its RF 0x42 meter —
     * Jaguar1 [15:10] + EFUSE baseline, Jaguar2 [15:10] + efuse 0xBA,
     * Jaguar3 [6:1] + efuse 0xd0 (E) / first-read cold reference (C). */
    if (thermal_poll_ms > 0 &&
        std::chrono::steady_clock::now() >= thermal_next_poll) {
      thermal_next_poll = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(thermal_poll_ms);
      devourer::ThermalStatus t;
      try {
        t = rtlDevice->GetThermalStatus();
      } catch (const std::exception &e) {
        thermal_skips.note(*logger, e);
      }
      if (t.valid || t.raw != 0) {
        devourer::Ev ev(*g_ev, "thermal");
        ev.t().f("raw", t.raw);
        if (t.valid)
          ev.f("baseline", t.baseline).f("delta", t.delta);
        else
          ev.f("baseline", nullptr);
        ev.f("status", devourer::ThermalBucket(t));
      }
      if (t.valid) {
        if (t.delta >= thermal_warn_delta && !thermal_warned) {
          logger->warn("thermal: chip running hot — raw={} baseline={} "
                       "delta=+{} (>= {}); TX power tracking backing off, "
                       "sustained TX may degrade the PA",
                       t.raw, t.baseline, t.delta, thermal_warn_delta);
          thermal_warned = true;
        } else if (t.delta < thermal_warn_delta) {
          thermal_warned = false;
        }
      }
    }
    if (rc) {
      consec_fail = 0;
    } else if ((consec_fail == 0 &&
                (streak_failed_base = rtlDevice->GetTxStats().failed, true)),
               ++consec_fail >= kMaxConsecFail) {
      /* Two different failures share send_packet's `false`: the transport
       * refusing the URB (a NAKing chip — the wedge risk this abort exists
       * for) and the backend refusing the FRAME before any USB happens (a
       * width or rate the channel cannot carry, logged by name by the
       * backend). GetTxStats().failed counts only the former, so it tells
       * them apart; blaming the USB path for a refused frame sent more than
       * one operator after the wrong fault. */
      const auto st = rtlDevice->GetTxStats();
      if (st.failed > streak_failed_base)
        logger->error("TX aborting: {} consecutive bulk-OUT failures — TX "
                      "path not enabled (chip NAKing). Stopping to avoid "
                      "wedging the adapter; clean card-disable follows.",
                      consec_fail);
      else
        logger->error("TX aborting: the backend refused {} consecutive frames "
                      "before any USB transfer (no bulk-OUT failures) — a "
                      "rate/width/encoding the channel cannot carry; its own "
                      "error line above names it.",
                      consec_fail);
      break;
    }
    bool burst_off_window = false;
    if (burst_mode) {
      /* Keyframe-burst pacing: send at the normal inter-frame rate during the
       * ON window, idle during OFF. A single sleep spans the remainder of the
       * OFF window, then the cycle restarts — reproducing the bursty arrival
       * that starves the RX ring. (ON keeps the tx_gap rate rather than going
       * gap-0: a flat-out flood wedges the Jaguar1 async TX path, and a high
       * finite rate already over-subscribes a slow RX consumer.) */
      const auto now = std::chrono::steady_clock::now();
      const long long in_cycle_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(
              now - burst_cycle_start)
              .count();
      if (in_cycle_ms >= burst_on_ms) {
        burst_off_window = true;
        const long long total = burst_on_ms + burst_off_ms;
        if (in_cycle_ms < total)
          std::this_thread::sleep_for(
              std::chrono::milliseconds(total - in_cycle_ms));
        burst_cycle_start = std::chrono::steady_clock::now();
      }
    }
    if (burst_off_window) {
      /* idled above for the OFF window — no additional inter-frame gap. */
    } else if (tx_gap_set) {
      /* explicit gap wins: >0 sleeps, 0 = no inter-frame sleep (max flood) */
      if (tx_gap_us > 0)
        std::this_thread::sleep_for(std::chrono::microseconds(tx_gap_us));
    } else if (tx_interval_ms > 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(tx_interval_ms));
  }

  g_devourer_should_stop = 1; /* stop the aux senders with the main loop */
  for (auto &th : tx_aux)
    if (th.joinable())
      th.join();

  { /* Final TX-submission tally — the periodic tx.stats above emits only
     * every 500 frames, so a short run would otherwise never report its true
     * count (test scripts read the last tx.stats as the frames-sent
     * denominator). */
    auto ts = rtlDevice->GetTxStats();
    devourer::Ev(*g_ev, "tx.stats")
        .f("submitted", (unsigned long long)ts.submitted)
        .f("failed", (unsigned long long)ts.failed)
        .f("was_timeout", ts.last_was_timeout ? 1 : 0)
        .f("last_rc", ts.last_error_rc)
        .f("final", 1)
        .t();
  }

  /* Shard accounting: what the producer handed us versus what the chip was
   * asked to air. A harness that reads only the receiver's side cannot tell a
   * body that never left from one that did not arrive. */
  if (stdin_src) {
    devourer::Ev(*g_ev, "tx.stdin")
        .f("bodies", (unsigned long long)stdin_bodies)
        .f("truncated", stdin_truncated ? 1 : 0)
        .f("eof", stdin_done && !stdin_truncated ? 1 : 0)
        .f("final", 1);
    logger->info("DEVOURER_TX_STDIN — {} caller bodies aired{}", stdin_bodies,
                 stdin_truncated ? " (input truncated)" : "");
  }

  /* Bounded hop mode (DEVOURER_HOP_ROUNDS>0) reaches here when its rounds
   * complete; the signal and back-off paths also fall through. */
  if (!hop_channels.empty()) {
    devourer::Ev(*g_ev, "hop.done")
        .f("frames", tx_count)
        .f("dwells", dwell_no + 1);
  }

  /* Stop and join the libusb event thread BEFORE any teardown: a thread still
   * inside libusb when libusb_exit runs trips an internal mutex-destroy assertion
   * (core dump). Setting the flag also covers the back-off exit path, where no
   * signal was delivered. */
  g_devourer_should_stop = true;

  /* Undo modulated continuous TX before de-init (clears the 0x914/0x1ca4 hold +
   * BB reset), so the chip returns to normal TX/RX and re-enumerates cleanly. */
  if (cont_tx) {
#if defined(DEVOURER_HAVE_JAGUAR1)
    if (jag) jag->StopContinuousTx();
#endif
#if defined(DEVOURER_HAVE_JAGUAR2)
    if (jag2) jag2->StopContinuousTx();
#endif
#if defined(DEVOURER_HAVE_JAGUAR3)
    if (jag3) jag3->StopContinuousTx();
#endif
  }

  /* DEVOURER_TX_BEACON_TU: stop the beacon now, while the chip is still up
   * (Stop() below powers it down; session.close() destroys the device before
   * the guard's own destructor would run). Idempotent - see TxBeaconGuard. */
  tx_beacon.stop();

  /* Join the RX loop BEFORE Stop(): the chip de-init must not race in-flight
   * RX URBs (and StartRxLoop's event pump must exit before libusb_exit). */
  sta_stop = true;
  if (sta_clear_thread.joinable())
    sta_clear_thread.join();
  io_threads.join();

  /* Clean chip de-init before releasing the interface: card-disable PWR_SEQ on
   * the HalMAC families, TX quiesce on Jaguar1 — so the adapter re-enumerates
   * instead of hanging its USB core. */
  rtlDevice->Stop();

  /* Device, then interface, handle and context (DeviceSession.h). Explicit
   * only because the process has nothing left to do here — the destructor
   * does exactly the same on every other exit path. */
  /* The beacon guard must not call into the device once it is gone. */
  tx_beacon.detach();
  drainers.join();   /* they poll the handle session.close() releases */
  session.close();
  /* A truncated caller stream is a producer fault, and a harness that scored
   * the run as if it had ended cleanly would be scoring a short measurement. */
  if (sta_failed || hop_failed)
    return 1;
  return stdin_truncated ? 2 : 0;
}
