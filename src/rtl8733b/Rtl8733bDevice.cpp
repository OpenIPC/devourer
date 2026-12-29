#include "Rtl8733bDevice.h"
#include "RtlTsf.h"
#include <ios>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "AcTxQueue.h"
#include "AckResponder.h" /* hardware ACK responder recipe */
#include "RateDefinitions.h"
#include "RadiotapPeek.h" /* send_packets batch pre-parse */
#include "RadiotapTxFlags.h"
#include "RxParseAbort.h" /* rx.parse_abort — abandoned-aggregate event */
#include "rtl8733b/Rtl8733bUsbIds.h"
#include "rtl8733b/TxDescriptor8733b.h"
#include "SignalStop.h"
#include "TxAggPlan.h" /* shared USB TX aggregation layout planner */
#include "TxReport.h"  /* CCX C2H decode + tx.report emission */

extern "C" {
#include "ieee80211_radiotap.h"
}

Rtl8733bDevice::Rtl8733bDevice(RtlAdapter device, Logger_t logger,
                               devourer::DeviceConfig cfg)
    : _device(device), _logger(std::move(logger)), _cfg(std::move(cfg)),
      _bringup(device, _logger), _mac(device, _logger),
      _phy(device, _logger) {
  _phy.set_narrowband_overrides(_cfg.tuning.nb_dac, _cfg.tuning.nb_adc);
}

Rtl8733bDevice::~Rtl8733bDevice() {
  try {
    Stop();
  } catch (...) {
    // Destruction must not terminate the process after a USB unplug/error.
  }
}

void Rtl8733bDevice::bring_up_to_phy() {
  if (_phy_ready)
    return;
  /* The queues are about to be reset: credits counted against the last
   * session's pages say nothing about this one's. */
  _sdio_fs = {};
  if (!_firmware_ready) {
    _chip = _bringup.read_chip_info();
    if (!_chip.matches())
      throw std::runtime_error(
          "RTL8733B identity changed during initialization");
    if (!_chip.efuse_autoload_ok)
      throw std::runtime_error("RTL8733B EFUSE autoload failed");
    /* Arm the teardown BEFORE the attempt, not after it. power_on() walks the
     * card-disable -> card-emulation -> active sequence write by write and can
     * fail at any poll with several enables already landed; latching
     * _power_ready only on success would make Stop() skip power_off() in
     * exactly the case that left the card half-enabled, and the next attempt
     * would depend on the sequence being re-enterable from an undefined state.
     * power_off() is the full HALMAC card-disable flow and is safe to run
     * against a partially enabled card. */
    _power_ready = true;
    if (!_bringup.power_on())
      throw std::runtime_error("RTL8733B card-enable sequence failed");
    if (!_mac.read_efuse(_efuse))
      throw std::runtime_error("RTL8733B EFUSE read/parse failed");
    _fw_boot = {.supported = true, .attempted = true};
    const bool firmware_ok = _bringup.download_default_firmware(_chip.cut);
    _fw_boot.attempted = _bringup.download_attempted();
    _fw_boot.checksum_ok = _bringup.checksum_ok();
    _fw_boot.ready_ok = _bringup.ready_ok();
    if (!firmware_ok)
      throw std::runtime_error("RTL8733B firmware download/boot failed");
    if (!_mac.initialize(_efuse))
      throw std::runtime_error("RTL8733B HALMAC/MAC initialization failed");
    _mac_ready = true;
    _firmware_ready = true;
    /* MAC init just wrote 0x0520 = 0x6f (both carrier-sense gates ON), so a
     * fresh MAC resets the gate pair to the configured default — bring-up IS
     * a reset here, as on Jaguar1 — unless SetCcaMode was called BEFORE this
     * bring-up, in which case that request is what gets applied (it returns
     * void, so recording it is the only way to honour it; SetCcaGates
     * refuses pre-bring-up instead, per its contract). Runtime state set
     * later in the session survives retunes (re-asserted there), not a
     * Stop()/Init() cycle. */
    if (!_cca_requested) {
      _cca_primary_disabled = _cfg.tuning.disable_cca;
      _cca_edcca_disabled = _cfg.tuning.disable_cca;
    }
    _cca_requested = false;
    /* Written unconditionally, the enabled state included: the chip keeps
     * 0x0520 across a warm re-init (the vendor MAC table's 0x6f is not among
     * the registers this bring-up rewrites), so a session that ended with a
     * gate off would otherwise hand the next session that gate still off
     * while its state said "default". Seen on the bench as a regcheck that
     * passed once and failed on the run after it. */
    apply_cca_gates_locked(_cca_primary_disabled, _cca_edcca_disabled);
  }
  if (!_phy.initialize(_chip.cut, _efuse))
    throw std::runtime_error("RTL8733B PHY/RF initialization failed");
  _phy_ready = true;
  _logger->info("RTL8733B factory path reached PHY-ready (cut {})",
                _chip.cut);

  /* ACK window (DEVOURER_ACK_TIMEOUT_US): the one library default every
   * generation programs identically, replacing the vendor value init_wmac just
   * wrote (0x21 = 33 us — the bottom of the 33..128 per-chip spread the single
   * default exists to abolish). Same clamp as jaguar1/2/3, applied here to
   * both the normal and CCK response-window registers; see the DeviceConfig
   * field doc for the range budget it buys.
   *
   * Applied rather than left at the vendor value for the reason this backend
   * refuses knobs elsewhere (disable_cca, SetTxPowerIndexOverride): a config
   * value that reads as applied while the radio runs something else is the one
   * failure worse than an unported knob. The window is load-bearing here —
   * both ends of a hardware-ARQ link work on this die (SetAckResponder,
   * tx.retry_limit).
   *
   * Sited in bring_up_to_phy for the same reason the disable_cca warning below
   * is: it is where the MAC bring-up that wrote the vendor value has just run,
   * once per bring-up, on both the RX and TX session shapes. */
  const uint8_t ackto_want = static_cast<uint8_t>(
      _cfg.tx.ack_timeout_us > 255   ? 255
      : _cfg.tx.ack_timeout_us < 1 ? 1
                                   : _cfg.tx.ack_timeout_us);
  const auto ackto = _mac.set_ack_timeout_us(ackto_want);
  if (ackto.non_cck != ackto_want || ackto.cck != ackto_want) {
    _logger->error(
        "RTL8733B: ACK window did not latch — REG_ACKTO={} us "
        "REG_ACKTO_CCK={} us, wanted {} us",
        ackto.non_cck, ackto.cck, ackto_want);
    throw std::runtime_error("RTL8733B: configured ACK window did not latch");
  }
  if (!ackto.writes_ok)
    _logger->warn(
        "RTL8733B: ACK-window write reported a transport failure, but both "
        "register readbacks match {} us",
        ackto_want);
  _logger->info(
      "RTL8733B: ACK window {} us (REG_ACKTO 0x640 + CCK 0x639, verified)",
      ackto_want);
  /* DEVOURER_ACK_RESPONDER — opt-in only, never a default: it turns a passive
   * monitor into an active SIFS-timed transmitter. Sited here with the other
   * bring-up knobs so an RX-only session (Init) arms it too, which is the
   * session shape a pure responder actually runs. */
  if (_cfg.rx.ack_responder &&
      !SetAckResponder(*_cfg.rx.ack_responder)) {
    /* The caller asked for a responder, not a monitor. Swallowing the refusal
     * here would hand back a green init and a session that silently answers
     * nothing — the operator then debugs the RF link instead of the config
     * (a group MAC in DEVOURER_ACK_RESPONDER is the easy way in: the canonical
     * TX SA 57:42:.. has the I/G bit set). Fail the bring-up instead; the
     * setter has already logged which of the two reasons applied. */
    throw std::runtime_error(
        "RTL8733B: configured ACK responder could not be armed");
  }
  /* DEVOURER_TX_REPORT needs nothing at bring-up beyond a freshly loaded
   * firmware (download_firmware never reuses a running image — a reused one
   * emits no C2H) and the SPE_RPT/SW_DEFINE stamps build_tx_block adds. The
   * reports need an RX loop to arrive on, like Jaguar1/2. */
  if (_cfg.tx.report)
    _logger->info(
        "RTL8733B: tx.report armed — CCX reports arrive on the C2H RX path, "
        "one terminal report per frame (src/rtl8733b/CLAUDE.md)");
}

void Rtl8733bDevice::Init(Action_ParsedRadioPacket packetProcessor,
                          SelectedChannel channel) {
  _rx_stop = false;
  try {
    {
      std::lock_guard<std::recursive_mutex> lock(_reg_mu);
      /* Bring-up forgets any armed busy window: the BB is reprogrammed and
       * retuned below, so a window armed against the previous state describes
       * a chip that no longer exists.
       *
       * INSIDE _reg_mu — which is held across the whole bring-up — and scoped
       * within it so the CCX lock is never held across a call that re-enters
       * this class. Ahead of _reg_mu the reset would be close to pointless:
       * with_ccx takes _reg_mu first, so an arm landing between the released
       * CCX lock and _reg_mu would survive the very bring-up the reset exists
       * to forget. Same argument as SetMonitorChannel's note below. */
      {
        std::lock_guard<std::mutex> ccx(busy_window_mutex());
        busy_window_reset();
      }
      bring_up_to_phy();
      if (!_phy.set_channel(channel))
        throw std::runtime_error("RTL8733B channel configuration failed");
      _channel = channel;
      _rx_configured_bw = channel.ChannelWidth == CHANNEL_WIDTH_40 ? 1 : 0;
      if (!_mac.configure_monitor_rx(_cfg.rx))
        throw std::runtime_error("RTL8733B monitor RX configuration failed");
      apply_response_rates_locked();
    }
    /* Measurement-only live disarm. Constructed only after bring-up has
     * completed under _reg_mu, so even a zero delay cannot clear a cold port
     * and then be undone by SetAckResponder later in Init. jthread's stop
     * request bounds normal/exceptional shutdown even for a very long delay. */
    std::jthread ack_disarm_thread;
    if (_ack_disarm_after_ms) {
      const uint32_t delay_ms = *_ack_disarm_after_ms;
      _ack_disarm_after_ms.reset();
      ack_disarm_thread = std::jthread(
          [this, delay_ms](std::stop_token stop) {
            const auto deadline = std::chrono::steady_clock::now() +
                                  std::chrono::milliseconds(delay_ms);
            while (!stop.stop_requested() &&
                   std::chrono::steady_clock::now() < deadline) {
              const auto left = deadline - std::chrono::steady_clock::now();
              const auto quantum =
                  std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                      std::chrono::milliseconds(25));
              std::this_thread::sleep_for(left < quantum ? left : quantum);
            }
            if (stop.stop_requested())
              return;
            _logger->info(
                "DEVOURER_ACK_DISARM_AFTER_MS: disarming RTL8733B ACK "
                "responder {} ms after completed bring-up",
                delay_ms);
            ClearAckResponder();
          });
    }
    start_rx_loop(std::move(packetProcessor), false);
  } catch (...) {
    Stop();
    throw;
  }
}

/* DEVOURER_TX_RESPONSE_RATES, from both bring-ups (Init and InitWrite),
 * after MAC init (which rewrites REG_RRSR): the set decides the rate this
 * adapter ACKs at, and the ACKing end of a link is usually the receive-only
 * session. Caller holds _reg_mu. */
void Rtl8733bDevice::apply_response_rates_locked() {
  if (devourer::response_rates_refused(_cfg.tx.response_rates))
    _logger->warn("RTL8733B: tx.response_rates=0x{:03x} has no OFDM rate - "
                  "not applied, the chip's own set stays",
                  _cfg.tx.response_rates);
  if (!devourer::apply_response_rates(_device, _cfg.tx))
    throw std::runtime_error("RTL8733B response rates could not be set");
}

void Rtl8733bDevice::InitWrite(SelectedChannel channel) {
  try {
    std::lock_guard<std::recursive_mutex> lock(_reg_mu);
    /* Same as Init, and inside _reg_mu for the same reason. */
    {
      std::lock_guard<std::mutex> ccx(busy_window_mutex());
      busy_window_reset();
    }
    bring_up_to_phy();
    if (!_phy.set_channel(channel))
      throw std::runtime_error("RTL8733B channel configuration failed");
    _channel = channel;
    _rx_configured_bw = channel.ChannelWidth == CHANNEL_WIDTH_40 ? 1 : 0;
    if (!configure_tx_power(channel))
      throw std::runtime_error("RTL8733B safe TX power setup failed");
    if (_cfg.rx.enable_with_tx &&
        !_mac.configure_monitor_rx(_cfg.rx))
      throw std::runtime_error("RTL8733B monitor RX configuration failed");
    _tx_ready = true;
    _tx_submits = 0;
    /* DEVOURER_TX_BE_FAST_RETRY / _AC_LIFETIME_US, after init_edca and
     * before the A-MPDU mode captures the EDCA word it later restores. */
    if (!devourer::apply_ac_tx_queue(_device, _cfg.tx))
      throw std::runtime_error("RTL8733B AC-queue options could not be set");
    apply_response_rates_locked();
    /* DEVOURER_TX_AMPDU_MODE: MAC init rewrote the pacing registers, so a
     * recorded mode is re-applied on every TX bring-up. */
    if (_cfg.tx.ampdu && !_ampdu.enabled)
      _ampdu = *_cfg.tx.ampdu;
    if (_ampdu.enabled)
      apply_ampdu_mode_locked();
    /* One-shot thermal snapshot at bring-up — the PA-heating baseline for the
     * session, same as the Kestrel InitWrite snapshot. Logged, never acted on:
     * the meter is a PA-bias tracking index, not a calibrated °C sensor, and
     * docs/warm-tx-degradation.md shows it is not a validated degradation
     * predictor. Live monitoring is the caller's job via GetThermalStatus /
     * DEVOURER_THERMAL_POLL_MS. */
    const auto thermal = GetThermalStatus();
    _logger->info(
        "RTL8733B ready for bounded monitor injection: ch={} width={} "
        "thermal={}/{} delta={}",
        channel.Channel, static_cast<unsigned>(channel.ChannelWidth),
        thermal.raw, thermal.baseline, thermal.valid ? thermal.delta : 0);
  } catch (...) {
    Stop();
    throw;
  }
}

bool Rtl8733bDevice::configure_tx_power(SelectedChannel channel) {
  _tssi_tracking = false;
  /* Closed-loop TSSI is the TX-power control on a TSSI-offset PG unit, so it
   * is not optional there: the flat fallback index below is a conservative
   * bring-up value, and on-air it runs cold enough that HT rates do not
   * survive the link (measured on the DUT: MCS7 undecodable by an RTL8812AU
   * witness, 300/300 submitted, 0 captured). A unit whose EFUSE carries no
   * TSSI calibration has nothing to drive the loop and takes the flat path. */
  if (_efuse.tx_power_mode != rtl8733b::TxPowerPgMode8733b::TssiOffset) {
    /* No loop, so no actuator. A runtime offset latched BEFORE bring-up (the
     * demos' ordering: DEVOURER_TX_PWR_OFFSET_QDB is applied before InitWrite)
     * was accepted on the promise of being applied here, and there is nothing
     * to apply it to. Drop it loudly and zero the latch so the reported state
     * agrees with the chip — leaving it set would make GetTxPowerState claim an
     * offset no register carries, which is the exact failure this knob exists
     * to end. Not fatal: an unported optional knob is not a hardware-safety
     * event. */
    if (_tx_offset_qdb != 0) {
      _logger->error(
          "RTL8733B: dropping the {} qdB TX-power offset — this unit's EFUSE "
          "carries no TSSI calibration, so TX power is the fixed flat index "
          "and has no runtime actuator",
          _tx_offset_qdb);
      _tx_offset_qdb = 0;
      _tx_sat_low = false;
      _tx_sat_high = false;
    }
    return _phy.set_flat_tx_power(rtl8733b::kSafeTxAgcIndex8733b);
  }

  /* Pick the thermal-compensation curve once, from the TX mode configured at
   * this point, and leave it alone — the vendor's own setup keys the table on
   * `phydm_get_tx_rate` at TSSI-setup time and never re-selects it at runtime.
   * It is never re-selected per frame, so send_packet does no register I/O,
   * like every other generation.
   *
   * The curve choice is inert on this silicon at any temperature the part
   * reaches: the CCK and OFDM/HT tables are bit-identical for thermal deltas
   * 0..+17 and first differ at +18, while a five-minute max-duty MCS7 soak
   * plateaued at +8 after two minutes and stopped climbing. It is set from the
   * rate class anyway because that costs nothing and is what the vendor does —
   * but do not expect it to be measurable.
   *
   * Which is just as well, because this is weaker than the vendor's keying in
   * the canonical demo flow: txdemo calls InitWrite before SetTxMode, so
   * _tx_mode_default is usually unset here and the OFDM/HT table is what a
   * DEVOURER_TX_RATE=1M session loads — the CCK branch is reached only by a
   * caller that configures the mode first, or by a later SetMonitorChannel.
   * The vendor keys on the rate in flight at setup instead. Nothing chases
   * that gap, because closing it would buy a table identical to the one
   * already loaded at every delta this part reaches. */
  const bool cck_table = _tx_mode_default.has_value() &&
                         _tx_mode_default->mode ==
                             devourer::TxMode::Mode::Legacy &&
                         rtl8733b::is_cck_rate_500kbps(
                             _tx_mode_default->legacy_rate_500kbps);
  if (!_phy.prepare_tssi_bb(channel, _efuse) ||
      !_phy.prepare_tssi_thermal(_efuse, cck_table) ||
      !_phy.prepare_tssi_offsets(channel, _efuse) ||
      /* The ceiling argument stays the safe first-light value; a POSITIVE
       * session offset therefore lifts the resulting targets above it here, by
       * design (GetTxPowerCaps argues why the positive half exists). That is a
       * deliberate widening of what bring-up can program, not a hole in
       * enable_tssi_tracking's `max_target_qdbm > 64` guard, which still refuses
       * a caller that tries to raise the ceiling itself. */
      !_phy.enable_tssi_tracking(channel, _efuse,
                                 rtl8733b::kSafeTssiTargetQdbm8733b,
                                 _tx_offset_qdb))
    return false;
  _tssi_tracking = true;
  /* The enable above already installed the offset, so this recomputes the same
   * plan, writes nothing, and returns the rails it hit — which is how the
   * saturation flags stay chip-derived on the bring-up and channel-change
   * paths without a second code path for the arithmetic. */
  rtl8733b::TssiOffsetSat8733b sat;
  if (!_phy.set_tssi_offset(channel, rtl8733b::kSafeTssiTargetQdbm8733b,
                            _tx_offset_qdb, &sat))
    return false;
  _tx_sat_low = sat.low;
  _tx_sat_high = sat.high;
  return true;
}

void Rtl8733bDevice::StartRxLoop(
    Action_ParsedRadioPacket packetProcessor) {
  start_rx_loop(std::move(packetProcessor), true);
}

void Rtl8733bDevice::start_rx_loop(
    Action_ParsedRadioPacket packetProcessor, bool clear_stale) {
  /* A signal has already landed: skip the setup below rather than build it
   * for a loop whose own predicate would exit on its first pass. */
  if (g_devourer_should_stop)
    return;

  Action_ParsedRadioPacket rx_packet_processor = std::move(packetProcessor);
  uint8_t rx_channel = 0;
  {
    std::lock_guard<std::recursive_mutex> lock(_reg_mu);
    if (!_phy_ready || !_mac_ready)
      throw std::runtime_error("RTL8733B RX loop requires initialized hardware");
    if (_rx_active)
      throw std::runtime_error("RTL8733B RX loop is already active");
    if (clear_stale) {
      _rx_stop = false;
    } else if (_rx_stop) {
      /* Stop requested during Init must prevent its receive loop from starting */
      return;
    }
    _rx_active = true;
    rx_channel = _channel.Channel;
  }
  uint64_t completions = 0;
  uint64_t frames = 0;
  uint64_t malformed = 0;
  uint64_t aggregate_mismatch = 0;
  long long parse_aborts = 0;

  auto on_data = [&](const uint8_t *data, int length) {
    if (++completions <= 8)
      _logger->debug("RTL8733B RX: completion #{} -> {} bytes", completions,
                     length);
    size_t offset = 0;
    uint8_t advertised = 0;
    uint32_t packets = 0;
    while (offset + rtl8733b::kRxDescSize <= static_cast<size_t>(length)) {
      rtl8733b::RxFrame8733b frame{};
      if (!rtl8733b::parse_rx_8733b(data + offset,
                                    static_cast<size_t>(length) - offset,
                                    frame)) {
        const size_t remaining = static_cast<size_t>(length) - offset;
        if (!devourer::rx_parse_remainder_is_zero_padding(data + offset,
                                                          remaining)) {
          ++malformed;
          devourer::emit_rx_parse_abort(
              _logger->events(), data + offset, remaining,
              static_cast<long long>(offset), length, frame.frame_len,
              frame.drvinfo_size, frame.shift, parse_aborts);
        }
        break;
      }
      if (packets == 0)
        advertised = frame.dma_aggregate_count;
      ++packets;

      Packet packet{};
      packet.RxAtrib.pkt_len = static_cast<uint16_t>(frame.frame_len);
      packet.RxAtrib.physt = frame.physt;
      packet.RxAtrib.drvinfo_sz = static_cast<uint8_t>(frame.drvinfo_size);
      packet.RxAtrib.shift_sz = frame.shift;
      packet.RxAtrib.qos = frame.qos;
      packet.RxAtrib.priority = frame.tid;
      packet.RxAtrib.mdata = frame.more_data;
      packet.RxAtrib.mfrag = frame.more_fragment;
      packet.RxAtrib.seq_num = frame.sequence;
      packet.RxAtrib.frag_num = frame.fragment;
      packet.RxAtrib.bdecrypted = frame.sw_decrypted;
      packet.RxAtrib.encrypt = frame.security;
      packet.RxAtrib.crc_err = frame.crc_err;
      packet.RxAtrib.icv_err = frame.icv_err;
      packet.RxAtrib.tsfl = frame.tsfl;
      packet.RxAtrib.data_rate = frame.rx_rate;
      packet.RxAtrib.paggr = frame.paggr;
      packet.RxAtrib.ppdu_cnt = frame.ppdu_count;
      packet.RxAtrib.pkt_rpt_type = frame.c2h
                                       ? RX_PACKET_TYPE::C2H_PACKET
                                       : RX_PACKET_TYPE::NORMAL_RX;
      if (frame.c2h) {
        /* Firmware report, not an 802.11 frame. The payload starts right
         * after the RX descriptor (parse_rx_8733b keeps drvinfo/shift at 0
         * for C2H). The CCX report is the fw-offload C2H pkt 0xFF/0x0F the
         * shared parser decodes (src/TxReport.h); anything else is counted
         * and, for the first few, dumped for the diagnostic plane. */
        const uint64_t n = _c2h_seen.fetch_add(1) + 1;
        if (devourer::is_ccx_halmac(frame.frame, frame.frame_len)) {
          DeliverTxReport(_logger->events(),
                          devourer::parse_ccx_halmac(frame.frame,
                                                     frame.frame_len),
                          "halmac");
        } else if (n <= 8) {
          std::string hex;
          for (size_t i = 0; i < frame.frame_len && i < 16; ++i) {
            char b[4];
            std::snprintf(b, sizeof b, "%02x ", frame.frame[i]);
            hex += b;
          }
          _logger->debug("RTL8733B RX: C2H #{} len={} id=0x{:02x} sub=0x{:02x} "
                         "bytes={}",
                         n, frame.frame_len, frame.frame[0],
                         frame.frame_len > 2 ? frame.frame[2] : 0, hex);
        }
      }
      bool phy_parsed = false;
      if (!frame.c2h && frame.physt && frame.drvinfo_size >= 24)
        phy_parsed = rtl8733b::parse_phy_status_8733b(
            data + offset + rtl8733b::kRxDescSize, frame.drvinfo_size,
            frame.rx_rate, _rx_configured_bw.load(),
            packet.RxAtrib);
      packet.Data = std::span<uint8_t>(const_cast<uint8_t *>(frame.frame),
                                       frame.frame_len);
      if (rx_packet_processor)
        rx_packet_processor(packet);
      /* First-frames breadcrumb: per-frame diagnostics belong on the debug
       * plane, like every other generation's RX walk. */
      if (++frames <= 8) {
        const uint8_t *status = data + offset + rtl8733b::kRxDescSize;
        _logger->debug(
            "RTL8733B RX: frame len={} rate={} crc={} c2h={} physt={} drv={} "
            "page={} phy_ok={} rssi={}",
            frame.frame_len, frame.rx_rate, frame.crc_err, frame.c2h,
            frame.physt, frame.drvinfo_size,
            frame.drvinfo_size != 0 ? status[0] & 0x0f : 0xff, phy_parsed,
            packet.RxAtrib.rssi[0]);
      }

      if (frame.next_offset == 0)
        break;
      offset += frame.next_offset;
      if (advertised != 0 && packets >= advertised)
        break;
    }
    if (advertised != 0 && packets != advertised)
      ++aggregate_mismatch;
  };

  /* Floor at the device-side aggregate ceiling, not at some generic minimum: a
   * URB smaller than one aggregate lets the aggregate straddle two completions,
   * which is the exact failure the 12 KiB cap was introduced to remove (the
   * walk stays in bounds, but every split aggregate becomes a malformed abort
   * and its frames are lost). DEVOURER_RX_URB_BYTES may raise this, never
   * lower it below rtl8733b::kRxAggregateBytes8733b. */
  int urb_bytes = _cfg.rx.urb_bytes.value_or(16 * 1024);
  if (urb_bytes < rtl8733b::kRxAggregateBytes8733b) {
    if (_cfg.rx.urb_bytes)
      _logger->warn(
          "RTL8733B RX: raising urb_bytes {} -> {} (device RX aggregate cap)",
          urb_bytes, rtl8733b::kRxAggregateBytes8733b);
    urb_bytes = rtl8733b::kRxAggregateBytes8733b;
  }
  _logger->info("RTL8733B RX: entering {} loop ch={} urb={}x8",
                _device.is_sdio() ? "SDIO interrupt" : "async", rx_channel,
                urb_bytes);
  try {
    _device.bulk_read_async_loop(urb_bytes, 8, on_data, [this]() -> bool {
      return _rx_stop || g_devourer_should_stop;
    });
  } catch (...) {
    _rx_active = false;
    throw;
  }
  _rx_active = false;
  _logger->info(
      "RTL8733B RX: stopped completions={} frames={} malformed={} agg_mismatch={}",
      completions, frames, malformed, aggregate_mismatch);
}

void Rtl8733bDevice::SetMonitorChannel(SelectedChannel channel) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  /* A window armed before this retune would integrate across the channel
   * change and report the blend of two channels as one channel's occupancy.
   *
   * Inside _reg_mu, which is held across the whole tune below, and which
   * with_ccx takes BEFORE the CCX lock — so a concurrent arm cannot land
   * between this note and the tune. That is the Jaguar2/3 situation, not
   * Jaguar1's, and it is why one note suffices here rather than a pair
   * bracketing the tune.
   *
   * Scoped, and never held across the tune: FastRetune below calls this
   * function on its declined path while already holding _reg_mu (which is
   * recursive, so that part is fine), and the CCX mutex is NOT recursive —
   * holding it across the tune would self-deadlock on that path. */
  {
    std::lock_guard<std::mutex> ccx(busy_window_mutex());
    busy_window_note_retune();
  }
  bring_up_to_phy();
  const bool was_tx_ready = _tx_ready;
  _tx_ready = false;
  if (_tssi_tracking) {
    if (!_phy.disable_tssi_tracking())
      throw std::runtime_error("RTL8733B TSSI rollback before retune failed");
    _tssi_tracking = false;
  }
  if (!_phy.set_channel(channel))
    throw std::runtime_error("RTL8733B channel configuration failed");
  _channel = channel;
  _rx_configured_bw = channel.ChannelWidth == CHANNEL_WIDTH_40 ? 1 : 0;
  /* Gate state is sticky across a retune by re-assertion, not by luck. */
  if (_cca_primary_disabled || _cca_edcca_disabled)
    apply_cca_gates_locked(_cca_primary_disabled, _cca_edcca_disabled);
  if (was_tx_ready) {
    if (!configure_tx_power(channel)) {
      _tx_ready = false;
      throw std::runtime_error("RTL8733B safe TX power reapply failed");
    }
    _tx_ready = true;
  }
}

void Rtl8733bDevice::FastRetune(uint8_t channel, bool cache_rf) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (_phy_ready && channel == _channel.Channel)
    return;
  /* Noted AFTER the same-channel early return above: that path tunes nothing,
   * so spoiling a window there would refuse a measurement that was never
   * disturbed. Scoped for the reason SetMonitorChannel spells out — the
   * declined path below calls it, and the CCX mutex is not recursive. */
  {
    std::lock_guard<std::mutex> ccx(busy_window_mutex());
    busy_window_note_retune();
  }
  SelectedChannel target = _channel;
  target.Channel = channel;
  if (_phy_ready &&
      _phy.fast_retune(target, _tssi_tracking,
                       rtl8733b::kSafeTssiTargetQdbm8733b, cache_rf,
                       _tx_offset_qdb)) {
    _channel = target;
    if (_cca_primary_disabled || _cca_edcca_disabled)
      apply_cca_gates_locked(_cca_primary_disabled, _cca_edcca_disabled);
    return;
  }
  /* Fast path declined (band/width change, cold radio) — full channel set at
   * the current width/offset, under the same recursive lock. */
  SetMonitorChannel(target);
}

bool Rtl8733bDevice::send_packet(const uint8_t *packet, size_t length) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_phy_ready || !_mac_ready || !_tx_ready) {
    _logger->error("RTL8733B TX rejected before InitWrite");
    return false;
  }
  if (packet == nullptr)
    return false;
  /* No thermal read here. read_thermal() is 3 RF writes + a 15 us settle + an
   * RF read, each several USB control transfers — per frame that dominates the
   * send budget on a USB-HS part, and no other generation does register I/O on
   * the send path. The bring-up snapshot in InitWrite is the baseline; live
   * monitoring rides GetThermalStatus from the caller's own cadence. */
  const uint16_t radiotap_length =
      devourer::radiotap_hdr_len(packet, length);
  if (radiotap_length == 0)
    return false;
  const size_t frame_len = length - radiotap_length;
  /* The packet-offset shim exists to keep a transfer off a bulk max-packet
   * multiple; SDIO has no such boundary. */
  const uint8_t packet_offset =
      _device.is_sdio()
          ? uint8_t{0}
          : devourer::single_block_pkt_offset(
                rtl8733b::kTxDescSize, frame_len,
                devourer::usb_bulk_mps(_device.speed()));
  std::vector<uint8_t> usb_frame(rtl8733b::kTxDescSize +
                                     static_cast<size_t>(packet_offset) * 8u +
                                     frame_len,
                                 0);
  const size_t built = build_tx_block(packet, length, usb_frame.data(),
                                      packet_offset);
  if (built == 0 || built != usb_frame.size())
    return false;

  /* QSEL_MGNT maps to HALMAC's HIGH DMA mapping in the normal 3-bulk-OUT
   * profile, hence bulk-out ID 0 / the first enumerated endpoint (0x05 on the
   * tested f72b). Use synchronous TX so every submission has an
   * immediate, bounded result and no buffer outlives this call. */
  const uint8_t endpoint = ep_for_qsel(usb_frame[0x05] & 0x1f);
  if (_device.is_sdio() &&
      !sdio_tx_admit_locked(usb_frame[0x05] & 0x1f, usb_frame.size()))
    return false;
  const uint8_t rate_hw = usb_frame[0x10] & 0x7f;
  const uint8_t rate_id = usb_frame[0x06] & 0x1f;
  const uint8_t bandwidth = (usb_frame[0x14] >> 5) & 0x3;
  const uint8_t short_gi = (usb_frame[0x14] >> 4) & 0x1;
  const uint8_t ldpc = (usb_frame[0x14] >> 7) & 0x1;
  const int sent = _device.bulk_send_sync_ep(
      endpoint, usb_frame.data(), usb_frame.size(), 100);
  if (sent != static_cast<int>(usb_frame.size())) {
    _logger->error("RTL8733B TX failed/short on EP 0x{:02x}: {}/{}", endpoint,
                   sent, usb_frame.size());
    /* Whether a refused write took pages is unknowable from here; drop the
     * shadow so the next frame asks the chip. */
    _sdio_fs = {};
    return false;
  }
  if (_tx_submits.fetch_add(1) == 0) {
    _logger->info(
        "RTL8733B first TX accepted: EP=0x{:02x} bytes={} frame={} shim={} "
        "rate_hw={} rate_id={} bw={} sgi={} ldpc={} fifo={} empty=0x{:04x} "
        "txdma=0x{:08x} pause=0x{:02x} bb_tx_en={} bb_tx_on={}",
        endpoint, sent, frame_len, packet_offset, rate_hw, rate_id, bandwidth,
        short_gi, ldpc,
        _device.rtw_read8(0x0207), _device.rtw_read16(0x041a),
        _device.rtw_read32(0x0210), _device.rtw_read8(0x0522),
        _device.rtw_read16(0x2de0), _device.rtw_read16(0x2de2));
  }
  return true;
}

/* tx_allowed_sdio_8733b for one frame. The shadow is debited per frame and
 * only re-read from the chip when it says there is no room, so a link with
 * headroom costs no bus traffic here; a full FIFO is polled with back-to-back
 * 13-byte CMD53 reads until pages return or the budget — the same 100 ms the
 * USB path gives a NAKing endpoint — runs out. */
bool Rtl8733bDevice::sdio_tx_admit_locked(uint8_t qsel, size_t block_bytes) {
  if (rtl8733b::sdio_qsel_is_exempt_8733b(qsel))
    return true;
  bool qsel_ok = false;
  const rtl8733b::SdioTxFifo fifo =
      rtl8733b::sdio_fifo_for_qsel_8733b(qsel, qsel_ok);
  if (!qsel_ok) {
    _logger->error("RTL8733B SDIO TX: QSEL 0x{:02x} has no queue mapping",
                   qsel);
    return false;
  }
  const uint32_t pages = rtl8733b::sdio_tx_pages_8733b(block_bytes);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  constexpr unsigned kSdioTxPollsPerSleep = 127;
  unsigned empty_polls = 0;
  for (;;) {
    if (_sdio_fs.pages_fit(fifo, pages) && _sdio_fs.oqt_take(qsel)) {
      _sdio_fs.debit(fifo, pages);
      return true;
    }
    uint8_t raw[13] = {};
    if (!_device.read_bytes_wide(0x10250020 /* REG_SDIO_FREE_TXPG */, raw,
                                 sizeof(raw)))
      return false;
    _sdio_fs.load_free_pages(raw);
    if (_sdio_fs.pages_fit(fifo, pages) && _sdio_fs.oqt_take(qsel)) {
      _sdio_fs.debit(fifo, pages);
      return true;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      if (_sdio_tx_full.fetch_add(1) < 4)
        _logger->warn(
            "RTL8733B SDIO TX: no room for {} pages (queue {} pub {} oqt "
            "ac/non-ac {}/{})",
            pages, _sdio_fs.queue(fifo), _sdio_fs.pub, _sdio_fs.ac_oqt,
            _sdio_fs.non_ac_oqt);
      return false;
    }
    /* The vendor's cadence (rtl8733bs_xmit.c over tx_allowed_sdio_8733b):
     * re-read back to back, and give the CPU away for a millisecond only
     * every ~127 reads. The read is itself the wait — one bus round trip —
     * and a frame's worth of pages comes back within a few of them. A sleep
     * per read is the wrong unit: on a kernel without high-resolution timers
     * the shortest sleep is a scheduler tick, an order of magnitude longer
     * than the frame being waited for. */
    if (++empty_polls % kSdioTxPollsPerSleep == 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

uint8_t Rtl8733bDevice::ep_for_qsel(uint8_t qsel) const {
  if (_device.is_sdio()) {
    bool ok = false;
    return static_cast<uint8_t>(rtl8733b::sdio_fifo_for_qsel_8733b(qsel, ok));
  }
  if (_device.bulk_out_ep_count() < 3)
    return _device.first_bulk_out_ep();
  switch (qsel) {
  case 0: case 3: case 1: case 2: /* BE, BK -> LOW */
    return _device.nth_bulk_out_ep(2);
  case 4: case 5: case 6: case 7: /* VI, VO -> NORMAL */
    return _device.nth_bulk_out_ep(1);
  default: /* MGT 0x12, HIQ 0x11, beacon, cmd -> HIGH */
    return _device.first_bulk_out_ep();
  }
}

/* EDCA parameter register of the access category a TID rides (802.11 UP ->
 * AC): BE 0x0508 (TIDs 0, 3), BK 0x050c (1, 2), VI 0x0504 (4, 5), VO 0x0500
 * (6, 7). */
static uint16_t edca_reg_for_tid(uint8_t tid) {
  switch (tid & 7) {
  case 1: case 2: return 0x050c;
  case 4: case 5: return 0x0504;
  case 6: case 7: return 0x0500;
  default: return 0x0508;
  }
}

/* The pacing half of the A-MPDU mode on this die. The Jaguar2 pair is
 * programmed too (REG_AMPDU_MAX_TIME is 0x0456 here; the burst gate
 * 0x04BC[6] reads 0x40 after init) but neither moved the needle: what paces
 * a data queue on this MAC is its EDCA TXOP limit — the vendor init's BE
 * value 0x005ea42b holds each launch for the full 0x5e x 32 us = 3.0 ms
 * (VO 0x2f = 1.5 ms), so a data-queue frame airs every ~3.3 ms (~310 fps
 * against ~2600 on the MGMT queue, measured). With the TXOP limit zeroed
 * the queue runs free and aggregates form (EN_HWSEQ permitting). The AC's
 * register is saved on first enable and restored on disable. */
void Rtl8733bDevice::apply_ampdu_mode_locked() {
  const uint16_t edca = edca_reg_for_tid(_ampdu.tid);
  if (_ampdu.enabled) {
    if (_ampdu.max_time != 0)
      _device.rtw_write8(0x0456, _ampdu.max_time); /* REG_AMPDU_MAX_TIME_8733B */
    if (_ampdu.clear_burst_mode) {
      const uint8_t cur = _device.rtw_read8(0x04bc);
      if (!_burst_ctrl_orig)
        _burst_ctrl_orig = cur;
      _device.rtw_write8(0x04bc, static_cast<uint8_t>(cur & ~(1u << 6)));
    }
    /* A TID change across access categories hands the previous register
     * its saved value back before the new one is captured and zeroed, so a
     * clear restores every register the mode touched, not just the last. */
    if (_edca_orig && _edca_orig->first != edca) {
      _device.rtw_write32(_edca_orig->first, _edca_orig->second);
      _edca_orig.reset();
    }
    const uint32_t cur_edca = _device.rtw_read32(edca);
    if (!_edca_orig)
      _edca_orig = std::make_pair(edca, cur_edca);
    _device.rtw_write32(edca, cur_edca & 0x0000ffffu); /* TXOP limit 0 */
    _logger->info("RTL8733B: A-MPDU mode ON (tid={} max={} density={} {} "
                  "max_time=0x{:02x} burst_ctrl 0x{:02x}->0x{:02x} "
                  "EDCA[0x{:03x}] 0x{:08x}->0x{:08x}, HW sequence numbers)",
                  _ampdu.tid, _ampdu.max_num, _ampdu.density,
                  _ampdu.no_ack ? "no-ack" : "ack", _ampdu.max_time,
                  _burst_ctrl_orig.value_or(_device.rtw_read8(0x04bc)),
                  _device.rtw_read8(0x04bc), edca, cur_edca,
                  _device.rtw_read32(edca));
  } else {
    _device.rtw_write8(0x0456, 0x70);
    if (_burst_ctrl_orig)
      _device.rtw_write8(0x04bc, *_burst_ctrl_orig);
    if (_edca_orig)
      _device.rtw_write32(_edca_orig->first, _edca_orig->second);
    /* Forgotten once restored: the next enable captures what bring-up or a
     * caller left there, not a value from a previous session's registers. */
    _burst_ctrl_orig.reset();
    _edca_orig.reset();
    _logger->info("RTL8733B: A-MPDU mode OFF (pacing restored)");
  }
}

bool Rtl8733bDevice::SetAmpduMode(const devourer::AmpduMode &mode) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  _ampdu = mode;
  if (_mac_ready)
    apply_ampdu_mode_locked();
  return true;
}

void Rtl8733bDevice::ClearAmpduMode() { SetAmpduMode(devourer::AmpduMode{}); }

void Rtl8733bDevice::SetTxMode(const devourer::TxMode &mode) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  _tx_mode_default = mode;
}

void Rtl8733bDevice::ClearTxMode() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  _tx_mode_default.reset();
}

SelectedChannel Rtl8733bDevice::GetSelectedChannel() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  return _channel;
}

size_t Rtl8733bDevice::send_packets(const TxPacketView *pkts, size_t count) {
  const unsigned agg = _cfg.tx.usb_agg_max;
  if (agg <= 1 || !_device.is_usb() || count == 0)
    return IRadio::send_packets(pkts, count);

  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_phy_ready || !_mac_ready || !_tx_ready) {
    _logger->error("RTL8733B TX rejected before InitWrite");
    return 0;
  }

  devourer::TxAggLimits lim;
  lim.desc_size = rtl8733b::kTxDescSize;
  lim.bulk_size = devourer::usb_bulk_mps(_device.speed());
  /* BLK_DESC_NUM: MAC init already programs 3 into DWBCN0_CTRL[7:4]
   * (Halmac8733bMac.cpp) — the same field and value the HalMAC 88xx siblings
   * use — so 3 descriptors per bulk transfer is what this TXDMA parses.
   * Layout is rtw88/HalMAC parity: no first-block PKT_OFFSET reserve. */
  lim.max_frames = std::min<unsigned>(agg, 3u);
  lim.descs_per_bulk = 0;
  lim.first_reserve = false;

  size_t done = 0, ok = 0;
  while (done < count) {
    /* Collect the contiguous run for ONE URB. A frame carrying a radiotap
     * CHANNEL other than the session channel ends the run — this backend does
     * not retune mid-submission, so build_tx_block refuses such a frame
     * outright and it must not be packed beside frames that would have
     * aired. */
    std::vector<size_t> lens;
    bool run_data = false;
    for (size_t i = done; i < count && lens.size() < lim.max_frames; ++i) {
      /* A null view is treated exactly like a malformed one: it ends the run
       * and, if it led, is skipped per the IRadio::send_packets
       * contract. */
      const uint16_t rlen =
          pkts[i].data == nullptr
              ? uint16_t{0}
              : devourer::radiotap_hdr_len(pkts[i].data, pkts[i].len);
      if (rlen == 0)
        break;
      /* DEVOURER_TX_DATA_BE: DATA rides BE and everything else MGMT, on
       * different endpoints, and one URB goes to one endpoint — a change of
       * frame type ends the run. */
      if (_cfg.tx.data_on_be) {
        const bool data =
            pkts[i].len > rlen && devourer::dot11_is_data(pkts[i].data[rlen]);
        if (lens.empty())
          run_data = data;
        else if (data != run_data)
          break;
      }
      const int want =
          devourer::radiotap_peek_channel(pkts[i].data, pkts[i].len);
      if (want > 0 && want != _channel.Channel) {
        /* This backend retunes for nobody mid-submission — build_tx_block
         * refuses an off-channel frame outright. A LEADING one still has to
         * enter the run alone, so the single-frame path below refuses it and
         * `done` moves past it; ending the run empty here instead would spin
         * this loop forever on the same entry, holding _reg_mu. */
        if (lens.empty())
          lens.push_back(pkts[i].len - rlen);
        break;
      }
      lens.push_back(pkts[i].len - rlen);
    }
    if (lens.empty()) {
      /* The leading view was null or malformed. This is also the loop's
       * termination guarantee: `done` advances on every iteration whatever
       * the collector above decided, so no future run rule can reintroduce a
       * non-advancing path. */
      ++done;
      continue;
    }

    const devourer::TxAggPlan plan =
        devourer::plan_tx_agg(lens.data(), lens.size(), lim);
    if (plan.frames() <= 1) {
      /* One block (or a frame the URB cap refuses): the classic single-frame
       * path is byte-identical and uncapped. */
      if (send_packet(pkts[done].data, pkts[done].len))
        ++ok;
      ++done;
      continue;
    }

    /* The block count rides the FIRST descriptor, and it must be in place
     * before that descriptor is checksummed — hence built in, not patched on
     * afterwards the way the 8822C does it (its checksum is recomputable in
     * isolation; this one is folded inside fill_tx_desc_8733b). */
    std::vector<uint8_t> urb(plan.total, 0);
    size_t built = 0;
    for (size_t k = 0; k < plan.frames(); ++k) {
      const uint8_t poff = (k == 0 && plan.shim) ? 1 : 0;
      const uint8_t anum =
          k == 0 ? static_cast<uint8_t>(plan.frames()) : uint8_t{0};
      if (build_tx_block(pkts[done + k].data, pkts[done + k].len,
                         urb.data() + plan.blocks[k].offset, poff, anum) == 0)
        break; /* pre-validated, so only a defensive bail */
      ++built;
    }
    if (built != plan.frames()) {
      for (size_t k = 0; k < plan.frames(); ++k, ++done)
        if (send_packet(pkts[done].data, pkts[done].len))
          ++ok;
      continue;
    }

    const uint8_t agg_ep = ep_for_qsel(urb[0x05] & 0x1f);
    const int rc = _device.bulk_send_sync_ep(agg_ep,
                                             urb.data(), urb.size(),
                                             /*timeout_ms=*/100);
    /* bulk_send_sync_ep returns BYTES SUBMITTED, so `rc >= 0` also covers a
     * short write. A truncated URB means the chip got a prefix — some
     * trailing block is partial or absent — and there is no way to say which
     * frames aired, so none of them may be reported as submitted. The
     * single-frame path already refuses a short write; the aggregated one
     * must not be the looser of the two in the same backend. */
    const bool sent_all = rc == static_cast<int>(urb.size());
    if (!sent_all)
      /* Both failure shapes reach stderr — rc < 0 (transport error) and a
       * short write — because the single-frame path logs both and this
       * backend has no NAK-backoff flood concern excusing silence. */
      _logger->error("RTL8733B aggregated TX failed/short on EP 0x{:02x}: "
                     "{}/{} ({} frames dropped)",
                     agg_ep, rc, urb.size(),
                     plan.frames());
    devourer::Ev(_logger->events(), "tx.agg")
        .f("frames", (unsigned long long)plan.frames())
        .f("bytes", (unsigned long long)urb.size())
        .f("sent", (long long)rc)
        .f("shim", plan.shim)
        .f("ok", sent_all);
    if (sent_all) {
      ok += plan.frames();
      /* Same one-shot latch send_packet uses — a session whose very first TX
       * is aggregated must still say so once, or the "first TX accepted"
       * breadcrumb goes missing exactly when the packing is what is on
       * trial. It counts URB acceptances, not frames; it is a latch, not a
       * meter. */
      if (_tx_submits.fetch_add(1) == 0)
        _logger->info(
            "RTL8733B first TX accepted (aggregated): EP=0x{:02x} frames={} "
            "bytes={} shim={}",
            agg_ep, plan.frames(), urb.size(), plan.shim);
    }
    done += plan.frames();
  }
  return ok;
}

size_t Rtl8733bDevice::build_tx_block(const uint8_t *packet, size_t length,
                                      uint8_t *out, uint8_t packet_offset,
                                      uint8_t agg_num) {
  if (packet == nullptr || out == nullptr)
    return 0;
  const uint16_t radiotap_length =
      devourer::radiotap_hdr_len(packet, length);
  if (radiotap_length == 0)
    return 0;
  const size_t frame_len = length - radiotap_length;
  /* The monitor-injection path deliberately requires a normal 24-byte
   * 802.11 header and the hardware's 12-bit MPDU-length range. */
  if (frame_len < 24 || frame_len > 4095 || packet_offset > 1)
    return 0;

  uint8_t fixed_rate = MGN_6M;
  ChannelWidth_t frame_width = CHANNEL_WIDTH_20;
  int requested_channel = 0;

  /* A per-packet radiotap rate below remains authoritative. Rate-less frames
   * use the same SetTxMode default as the established backends and txdemo. */
  bool short_gi = false;
  bool ldpc = false;
  /* Every refusal below is said once, by name: a silent `return 0` reaches
   * txdemo as a run of failed sends, and the operator is then told to look
   * at the USB path for a frame this backend never tried to send. */
  const auto refuse = [this](const char *why) -> size_t {
    if (!_refusal_logged.exchange(true))
      _logger->error("RTL8733B TX refused: {}", why);
    return 0;
  };
  if (_tx_mode_default) {
    const auto &mode = *_tx_mode_default;
    /* One predicate covers the family (VHT/HE refused outright) and its
     * modulation parameters, so the SetTxMode branch and the radiotap branch
     * below cannot drift apart — and the refusals are testable without
     * hardware (tests/rtl8733b_tx_desc_selftest.cpp). */
    if (!rtl8733b::tx_mode_supported_8733b(mode))
      return refuse("the configured TX mode is outside this die's contract "
                    "(1SS legacy/HT MCS0-7, 20/40 MHz, no STBC/VHT/HE; CCK "
                    "on 2.4 GHz at 20 MHz only)");
    if (mode.mode == devourer::TxMode::Mode::Legacy) {
      fixed_rate = mode.legacy_rate_500kbps;
    } else {
      fixed_rate = static_cast<uint8_t>(MGN_MCS0 + mode.ht_mcs);
      frame_width = mode.bw_mhz == 40 ? CHANNEL_WIDTH_40 : CHANNEL_WIDTH_20;
      short_gi = mode.sgi;
      ldpc = mode.ldpc;
    }
  }

  auto *header = reinterpret_cast<struct ieee80211_radiotap_header *>(
      const_cast<uint8_t *>(packet));
  struct ieee80211_radiotap_iterator iterator;
  if (ieee80211_radiotap_iterator_init(&iterator, header, radiotap_length,
                                       nullptr) != 0)
    return 0;
  while (ieee80211_radiotap_iterator_next(&iterator) == 0) {
    switch (iterator.this_arg_index) {
    case IEEE80211_RADIOTAP_RATE:
      fixed_rate = *iterator.this_arg;
      frame_width = CHANNEL_WIDTH_20;
      short_gi = false;
      ldpc = false;
      break;
    case IEEE80211_RADIOTAP_CHANNEL:
      requested_channel =
          devourer::freq_to_chan(get_unaligned_le16(iterator.this_arg));
      if (requested_channel <= 0)
        return refuse("radiotap CHANNEL names no 802.11 channel");
      break;
    case IEEE80211_RADIOTAP_MCS: {
      const auto m = devourer::decode_radiotap_mcs_field(iterator.this_arg);
      if (!m.have_mcs ||
          !rtl8733b::ht_request_supported_8733b(m.mcs, m.bw40 ? 40 : 20,
                                                m.sgi != 0, m.ldpc != 0,
                                                m.stbc != 0))
        return refuse("radiotap MCS asks for HT this die refuses (MCS > 7, "
                      "a second stream, or STBC)");
      fixed_rate = static_cast<uint8_t>(MGN_MCS0 + m.mcs);
      frame_width = m.bw40 ? CHANNEL_WIDTH_40 : CHANNEL_WIDTH_20;
      short_gi = m.sgi != 0;
      ldpc = m.ldpc != 0;
      break;
    }
    case IEEE80211_RADIOTAP_VHT:
    case IEEE80211_RADIOTAP_HE:
      return refuse("radiotap VHT/HE — this die is 802.11b/g/n only");
    default:
      break;
    }
  }

  /* This initial path does not retune during a submission. Refuse a mismatched
   * radiotap CHANNEL instead of silently airing on the session channel. */
  if (requested_channel > 0 && requested_channel != _channel.Channel)
    return refuse("radiotap CHANNEL differs from the tuned channel — this "
                  "backend retunes for nobody mid-submission (FastRetune "
                  "first, or drop the field)");

  if (frame_width == CHANNEL_WIDTH_40 &&
      _channel.ChannelWidth != CHANNEL_WIDTH_40)
    return refuse(_channel.ChannelWidth == CHANNEL_WIDTH_20
                      ? "a 40 MHz frame on a 20 MHz-configured channel — "
                        "bring the channel up at 40 MHz (txdemo: "
                        "DEVOURER_HOP_BW=40) or send a 20 MHz frame"
                      : "a 40 MHz frame on a narrowband-configured channel");
  if (_channel.ChannelWidth != CHANNEL_WIDTH_20 &&
      _channel.ChannelWidth != CHANNEL_WIDTH_40 &&
      _channel.ChannelWidth != CHANNEL_WIDTH_5 &&
      _channel.ChannelWidth != CHANNEL_WIDTH_10)
    return refuse("the tuned channel width is not one this die injects on");

  uint8_t data_sc = 0;
  if (_channel.ChannelWidth == CHANNEL_WIDTH_40 &&
      frame_width == CHANNEL_WIDTH_20) {
    data_sc = _channel.ChannelOffset == 2
                  ? 1 // primary is upper 20 MHz
                  : _channel.ChannelOffset == 1 ? 2 : 0;
  }

  const uint8_t *dot11 = packet + radiotap_length;
  const uint16_t sequence = static_cast<uint16_t>(
      (static_cast<uint16_t>(dot11[22]) |
       (static_cast<uint16_t>(dot11[23]) << 8)) >>
      4);
  const bool bmc = (dot11[4] & 1u) != 0;
  rtl8733b::TxDescConfig cfg;
  cfg.packet_size = static_cast<uint16_t>(frame_len);
  cfg.sequence = sequence;
  cfg.rate_hw = MRateToHwRate(fixed_rate);
  cfg.bandwidth = frame_width == CHANNEL_WIDTH_40 ? 1 : 0;
  cfg.rate_id = rtl8733b::tx_rate_id_8733b(
      cfg.rate_hw, cfg.bandwidth, _channel.Channel > 14);
  cfg.data_sc = data_sc;
  cfg.packet_offset = packet_offset;
  cfg.agg_num = agg_num;
  cfg.retry_limit = static_cast<uint8_t>(
      std::clamp(_cfg.tx.retry_limit, 0, 63));
  cfg.short_gi = short_gi;
  cfg.ldpc = ldpc;
  cfg.bmc = bmc;
  /* DEVOURER_TX_DATA_BE: DATA frames ride BE; send_packet / send_packets
   * route the block to the BE queue's endpoint through ep_for_qsel. */
  if (_cfg.tx.data_on_be && devourer::dot11_is_data(dot11[0]))
    cfg.qsel = 0;
  if (_ampdu.enabled) {
    cfg.qsel = static_cast<uint8_t>(_ampdu.tid & 0x07);
    cfg.agg_en = true;
    cfg.max_agg_num = static_cast<uint8_t>(_ampdu.max_num & 0x1f);
    cfg.ampdu_density = static_cast<uint8_t>(_ampdu.density & 0x07);
    cfg.hw_seq = true;
    if (_ampdu.no_ack)
      cfg.retry_limit = 0;
  }
  /* The raw per-field spike knobs (DeviceConfig::debug tx_qsel / tx_ampdu_*)
   * override the product mode, as on Jaguar2 — register-level isolation of
   * queue vs AGG_EN vs retry, nothing a consumer should set. */
  if (_cfg.debug.tx_qsel)
    cfg.qsel = static_cast<uint8_t>(*_cfg.debug.tx_qsel & 0x1f);
  if (_cfg.debug.tx_ampdu_max) {
    cfg.agg_en = true;
    cfg.max_agg_num = static_cast<uint8_t>(*_cfg.debug.tx_ampdu_max & 0x1f);
    cfg.ampdu_density = static_cast<uint8_t>(_cfg.debug.tx_ampdu_density & 0x7);
    if (_cfg.debug.tx_ampdu_rty)
      cfg.retry_limit = static_cast<uint8_t>(*_cfg.debug.tx_ampdu_rty & 0x3f);
  }
  if (_cfg.tx.report) {
    /* DEVOURER_TX_REPORT: SPE_RPT on every Nth frame, the SW_DEFINE tag on
     * every frame, the same shape as Jaguar2/3 so tests/txrpt_coverage_attrib
     * reads this die's reports unchanged. */
    const uint64_t k = _tx_rpt_tag.fetch_add(1);
    cfg.spe_rpt = k % static_cast<uint64_t>(_cfg.tx.report) == 0;
    cfg.sw_define = static_cast<uint16_t>(k & 0xff);
  }
  if (!rtl8733b::fill_tx_desc_8733b(out, rtl8733b::kTxDescSize, cfg))
    return refuse("the descriptor encoder rejected the rate/width/coding "
                  "combination (CCK off 2.4 GHz or at 40 MHz, legacy SGI/"
                  "LDPC, or an out-of-range field)");

  const size_t frame_offset =
      rtl8733b::kTxDescSize + static_cast<size_t>(packet_offset) * 8u;
  std::memcpy(out + frame_offset, dot11, frame_len);
  return frame_offset + frame_len;
}

bool Rtl8733bDevice::SetAckResponder(const devourer::MacAddr &mac) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_mac_ready) {
    _logger->error("RTL8733B: ACK responder requires MAC bring-up first");
    return false;
  }
  /* The AckResponder.h recipe is map-identical on this die, which is not an
   * assumption: the vendor 8733BU tree's port-0 descriptor names exactly these
   * three registers — net_type = REG_CR_8733B + 2 (0x0100 + 2 = 0x0102, shift
   * 0), macaddr = REG_MACID_8733B (0x0610), bssid = REG_BSSID_8733B (0x0618)
   * (hal/rtl8733b/rtl8733b_ops.c port_cfg[0], hal/halmac/halmac_reg_8733b.h).
   *
   * MAC bring-up leaves net_type at 0 (No Link) but programs the adapter MAC
   * into MACID. NoLink does not silence this die: the port already answers for
   * that identity. SetAckResponder applies the shared register recipe while
   * retargeting MACID; ClearAckResponder must move MACID back. */
  if (!devourer::ack::is_unicast(mac.data())) {
    _logger->error("RTL8733B: ACK responder needs a UNICAST MAC (I/G set in "
                   "{:02x}) — not armed",
                   mac.bytes[0]);
    return false;
  }
  if (!devourer::ack::enable(_device, mac.data())) {
    /* enable() writes MACID before its final gate write, so a failure here can
     * leave the identity ON the responder address — a live responder on this
     * die. Roll back through the same disarm ClearAckResponder uses. */
    if (!disarm_ack_responder()) {
      _logger->error(
          "RTL8733B: ACK responder arm failed with hardware state UNKNOWN");
    } else {
      _logger->error(
          "RTL8733B: ACK responder register write failed — not armed");
    }
    return false;
  }
  /* Verify with the shared readback rather than a local copy of the map:
   * this backend does not report a write it cannot confirm. A failed arm is
   * rolled back and the NoLink gate is read back before false is returned. */
  if (!devourer::ack::verify(_device, mac.data())) {
    if (!disarm_ack_responder()) {
      _logger->error(
          "RTL8733B: ACK responder verify failed with hardware state UNKNOWN");
    } else {
      _logger->error("RTL8733B: ACK responder did not latch for "
                     "{:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                     mac.bytes[0], mac.bytes[1], mac.bytes[2], mac.bytes[3],
                     mac.bytes[4], mac.bytes[5]);
    }
    return false;
  }
  _logger->info("RTL8733B: hardware ACK responder armed for "
                "{:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} (net_type=AP)",
                mac.bytes[0], mac.bytes[1], mac.bytes[2], mac.bytes[3],
                mac.bytes[4], mac.bytes[5]);
  return true;
}

/* The disarm, shared by ClearAckResponder and SetAckResponder's rollback.
 *
 * BOTH halves are attempted and neither gates the other. The gate write is
 * kept for the generations where it means something and because leaving
 * net_type set would be untidy, but on this die it changes nothing: measured,
 * a never-armed port answers on its own MAC at 85.2 % / 82.5 % against 0.0 %
 * for an address nobody holds, and an armed one at 83.3 % — so the engine
 * matches MACID and 0x0102[1:0] is inert. The identity half is therefore the
 * one that decides anything, and it must not be skipped because a transport
 * read for the half that decides nothing happened to throw.
 *
 * Restores the adapter's own MAC — what initialize()'s program_mac wrote — not
 * zero: many Realtek MAC TX paths refuse to schedule a frame when the MAC ID
 * is zero (the T1 canary bug REG_MACID programming exists to fix,
 * src/jaguar1/HalModule.cpp), and a radio being disarmed live may still be
 * injecting. _efuse.mac is always valid here: initialize() refuses to bring the
 * MAC up without mac_valid(), and _mac_ready is set only after that succeeded.
 *
 * This returns the port to the state a never-armed session ships in. It does
 * NOT make it silent — on this die nothing can, short of taking the MAC down —
 * and the log says so. */
bool Rtl8733bDevice::disarm_ack_responder() {
  const bool gate = devourer::ack::disable_verified(_device);
  if (!gate)
    _logger->error("RTL8733B: ACK responder gate did not latch closed — "
                   "continuing to the identity, which is what this die "
                   "actually matches on");
  const bool transfer = devourer::ack::retarget(_device, _efuse.mac.data());
  /* A failed transfer status does not prove the write had no effect. Always
   * perform the authoritative identity readback rather than short-circuiting
   * it on `transfer`. */
  const bool id = devourer::ack::macid_is(_device, _efuse.mac.data());
  if (!id) {
    _logger->error("RTL8733B: ACK responder MACID could not be restored — the "
                   "port may still answer for the responder address");
    return false;
  }
  if (!transfer)
    _logger->warn("RTL8733B: ACK responder MACID write reported a transport "
                  "failure, but identity readback confirms the adapter's "
                  "own address");
  _logger->info("RTL8733B: hardware ACK responder disarmed (MACID back to the "
                "adapter's own address; this port answers for that address "
                "either way on this die)");
  /* Identity is the measured disarm result on this die. A failed/inert gate
   * readback is diagnosed above but must not turn a verified identity move
   * into the contradictory caller result "hardware state UNKNOWN". */
  return true;
}

void Rtl8733bDevice::ClearAckResponder() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_mac_ready)
    return;
  (void)disarm_ack_responder();
}

/* 0x0520[14] BIT_DIS_CCA (primary carrier-sense) / [15] BIT_DIS_EDCCA, plus
 * 0x0524[11] BIT_EDCCA_MSK_CNTDOWN_EN following the EDCCA gate alone — the
 * Jaguar3 recipe, on a register map halmac_bit_8733b.h names identically.
 * MAC bits only: the vendor's BB CCA-off writes (0x1d58[11:3], and on this
 * die 0x2a24[13] for CCK) stop detection and deafen the RX, so they stay out.
 * Caller holds _reg_mu. */
void Rtl8733bDevice::apply_cca_gates_locked(bool primary_disabled,
                                            bool edcca_disabled) {
  uint32_t v520 = _device.rtw_read32(0x0520);
  uint32_t v524 = _device.rtw_read32(0x0524);
  if (primary_disabled) v520 |= (1u << 14); else v520 &= ~(1u << 14);
  if (edcca_disabled)   v520 |= (1u << 15); else v520 &= ~(1u << 15);
  if (edcca_disabled)   v524 &= ~(1u << 11); else v524 |= (1u << 11);
  _device.rtw_write32(0x0520, v520);
  _device.rtw_write32(0x0524, v524);
}

bool Rtl8733bDevice::GetCcaGates(bool &primary_disabled, bool &edcca_disabled) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_mac_ready)
    return false;
  const uint32_t v = _device.rtw_read32(0x0520);
  primary_disabled = (v & (1u << 14)) != 0;
  edcca_disabled = (v & (1u << 15)) != 0;
  return true;
}

bool Rtl8733bDevice::SetCcaGates(bool primary_disabled, bool edcca_disabled) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_mac_ready)
    return false;
  _cca_primary_disabled = primary_disabled;
  _cca_edcca_disabled = edcca_disabled;
  apply_cca_gates_locked(primary_disabled, edcca_disabled);
  _logger->info("RTL8733B: CCA gates primary={} edcca={}",
                primary_disabled ? "OFF" : "on", edcca_disabled ? "OFF" : "on");
  return true;
}

void Rtl8733bDevice::SetCcaMode(bool disabled) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  _cca_primary_disabled = disabled;
  _cca_edcca_disabled = disabled;
  if (_mac_ready) {
    apply_cca_gates_locked(disabled, disabled);
  } else {
    /* Nothing to write yet; bring-up applies this instead of the config
     * default. Said out loud so a pre-bring-up call is never mistaken for
     * one that took effect on the chip. */
    _cca_requested = true;
    _logger->info("RTL8733B: MAC carrier-sense {} recorded before bring-up — "
                  "applied when the MAC comes up",
                  disabled ? "DISABLE" : "enable");
  }
  _logger->info("RTL8733B: MAC carrier-sense {}",
                disabled ? "DISABLED (dis_cca: CCA+EDCCA)" : "enabled (default)");
}

void Rtl8733bDevice::Stop() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  /* The armed window dies with the session. Clearing _phy_ready below is not
   * enough on its own: SetMonitorChannel and FastRetune both call
   * bring_up_to_phy(), which sets it true again, so a window armed before a
   * Stop would come back to life on the revived chip — and the retune note
   * would hand the caller a Retuned spoil earned by a hardware session that
   * no longer exists. Invalid either way, but the reason would be a lie.
   *
   * Scoped, and taken under _reg_mu (already held) in the house order. Never
   * held across the teardown I/O below: nothing Stop() calls re-enters this
   * class, but the CCX mutex is non-recursive and this is not the place to
   * start depending on that. */
  {
    std::lock_guard<std::mutex> ccx(busy_window_mutex());
    busy_window_reset();
  }
  _rx_stop = true;
  /* A beacon dies with the session: the enables come off while the chip
   * still answers (it would go on airing where teardown leaves the MAC
   * powered), and the bookkeeping goes whether or not they did, so nothing
   * after a Stop can update or steer a beacon that is no longer armed. */
  if (_bcn_interval_tu > 0 || _bcn_hw_touched) {
    try {
      if (!disable_beacon_locked())
        _logger->warn("RTL8733B beacon: a disable write was refused at Stop");
    } catch (const std::exception &e) {
      _logger->warn("RTL8733B beacon: disable failed at Stop: {}", e.what());
    }
  }
  _bcn_interval_tu = 0;
  _bcn_hw_touched = false;
  _rd_ctrl1_orig.reset();
  _tbtt_off_us = 0;
  ++_bcn_gen;
  _device.quiesce_tx();
  _tx_ready = false;
  if (_tssi_tracking) {
    try {
      if (!_phy.disable_tssi_tracking())
        _logger->warn("RTL8733B TSSI rollback did not match before shutdown");
    } catch (const std::exception &e) {
      /* A disconnect can make rollback reads fail. Continue into MAC/card
       * shutdown: leaving the teardown half-run is less safe than losing the
       * readback assertion after the USB device has gone away. */
      _logger->warn("RTL8733B TSSI rollback failed during shutdown: {}",
                    e.what());
    }
    _tssi_tracking = false;
  }
  _phy_ready = false;
  if (_mac_ready) {
    _mac.stop();
    _mac_ready = false;
  }
  _firmware_ready = false;
  if (_power_ready && _cfg.tuning.teardown_power_down) {
    if (!_bringup.power_off())
      _logger->warn("RTL8733B card-disable sequence did not reach off state");
    _power_ready = false;
  }
}

devourer::TxCaps Rtl8733bDevice::GetTxCaps() {
  /* Advertised surface: one spatial stream, 2.4-GHz long-preamble CCK, legacy
   * OFDM, and HT MCS0-7 at 20/40 MHz, long or short GI, BCC or LDPC — SGI
   * and LDPC each measured on air (TxDescriptor8733b.h). ldpc_ok is the
   * TRANSMIT claim — the frame airs LDPC-coded and a witness decodes it with
   * its LDPC flag set; the coding GAIN (the Jaguars' ~+3 dB waterfall) is
   * unmeasured on this die and not implied by the flag. TxCaps has no
   * separate CCK flag. Experimental 5/10 MHz is omitted until an
   * occupied-bandwidth and cross-receiver gate passes. */
  return devourer::tx_caps_for_chains(1, true, true, 40);
}

devourer::AdapterCaps Rtl8733bDevice::GetAdapterCaps() {
  devourer::AdapterCaps caps;
  caps.supported = true;
  caps.chip_name = "RTL8733B";
  caps.marketing_names = "RTL8731BU/RTL8733BU";
  caps.chip_id = rtl8733b::kChipId;
  caps.generation = devourer::ChipGeneration::Rtl8733b;
  /* Busy airtime yes, phydm counters no — and this die is the first backend
   * where those two split.
   *
   * CCX CLM is ported (see with_ccx), on the JGR3 map the vendor puts this
   * die on (phydm_pre_define.h:513 and :523-525 at the pinned
   * reference/rtl8733bu-20230626). It needs no IGI reference —
   * arm_clm_only/read_clm_only take none, because busy airtime is a tick
   * count rather than a histogram referenced to the receiver's own floor — so
   * it works here even though the phydm FA/CCA block is not wired up and
   * GetRxEnergy is not overridden. The sampled path consequently still
   * reports NO READING; the armed window (IRadio::ArmChannelBusy) is how a
   * caller gets a number out of this backend.
   *
   * rx_energy_ok stays false, which is the half of the old caps note that was
   * always right: the IRtlRadio cast would imply an FA/CCA/IGI reader that
   * does not exist here. */
  caps.busy_airtime_ok = true;
  /* Separated on air through tests/busy_window_probe.sh on an RTL8733BU
   * against an MT7612U flooder on ch165: 0% quiet, 69% under a steady load,
   * and a 50/450 ms burst (true duty ~9%) at a mean of 6-10% over five
   * windows with a 19-point spread — a 240 ms window inside a 500 ms burst
   * period misses whole bursts, so only the mean means anything there. A
   * Jaguar3 8812CU on the same flooder read 69% too, so the two register
   * paths agree on one load. Every spoiler refused with its reason. */
  caps.busy_airtime_measured = true;
  caps.rx_energy_ok = false;
  caps.variant = "cut-selected";
  caps.transport = _device.bus_name();
  caps.tx_chains = 1;
  caps.rx_chains = 1;
  caps.tx = GetTxCaps();
  caps.bw_mask = devourer::bw_mask_for_generation(caps.generation);
  caps.tune_2g4 = {true, 2412, 2484};
  caps.characterized_2g4 = caps.tune_2g4;
  /* The production channel planner intentionally accepts only standard
   * 5-GHz channels 36..177, not the wider Jaguar extended-frequency range. */
  caps.tune_5g = {true, 5180, 5885};
  caps.characterized_5g = {true, 5180, 5825};
  caps.hw_rx_timestamp = true;
  /* Measured on air on both buses - see AdapterCaps.h. */
  caps.hw_beacon_txtsf = true;
  caps.tsf_write_ok = true;
  caps.tbtt_follows_tsf = true;
  caps.beacon_backoff_ctl = true;
  /* Lean FastRetune override exists (Phy8733b::fast_retune): intra-band,
   * same-width hops with TSSI tracking kept live. Measured on the
   * validation unit: ~55 ms call / ~10 ms p50 radio-live, vs the
   * ~330-440 ms full path (USB HS). */
  caps.fastretune_ok = true;
  /* 10 MHz only — kBw5 is deliberately absent from bw_mask and WIDTH_5 is
   * refused at channel_plan: on this die the 5 MHz BB small-BW mode airs no
   * packets (measured across the full DAC/ADC divider code space), while
   * 10 MHz is SDR- and cross-decode-qualified on both bands
   * (docs/rtl8733b.md "Narrowband status"). */
  caps.narrowband_ok = true;
  /* Hardware ARQ (truth table at the AdapterCaps declarations): both knobs
   * measured true on this die. The responder had to be proven before the TX
   * side could be, because this die has no CCX path to judge its own frames —
   * so the retry knob is witnessed from the air instead of from tx.report
   * (tests/rtl8733b_retry_limit_onair.sh; bench narrative in
   * src/rtl8733b/CLAUDE.md "Hardware ARQ"). */
  caps.ack_responder_ok = true;
  caps.blockack_rx_ok = true;
  caps.rx_mac_filters_ok = true;
  caps.tx_ac_lifetime_ok = true;
  caps.tx_be_fast_retry_ok = caps.tx_be_aifs_ok = true;
  caps.tx_response_rates_ok = true;
  caps.tx_retry_limit_ok = true;
  /* RX-LDPC measured absent, as the vendor HAL declares: 0 of 1542 MCS7/20
   * LDPC frames from an RTL8822BU decoded on the b733 against 1435/1542
   * (93%) BCC in the same session shape (ch36). The RX parser also carries
   * no LDPC indicator. TX-LDPC is the separate, true claim in GetTxCaps. */
  caps.ldpc_rx_ht = false;
  caps.ldpc_rx_vht = false;
  caps.ldpc_rx_flag = false;
  caps.txpwr = GetTxPowerCaps();
  return caps;
}

/* A dBm-TARGET model, not an index model — the TSSI loop's per-rate target
 * table is quarter-dBm, so index_max stays 0 (the value TxPowerCaps reserves
 * for exactly this shape) and one step is one qdB, the same answer Kestrel's
 * fixed-dBm BB target gives.
 *
 * Offset 0 is kSafeTssiTargetQdbm8733b (16 dBm), a first-light clip the backend
 * imposes at or below this part's factory targets — which run 18..20 dBm at
 * 2.4 GHz and 16..19 dBm at 5 GHz (kMaxPgTargetQdbm8733b).
 *
 * The range is the int8 delta field at BOTH ends, and neither end is a
 * characterised PA window. The 0x3a00 bytes are a signed offset from the
 * 64 qdBm anchor, so the field spans [-128, +127] — targets from -16 dBm to
 * +47.75 dBm. Where the hardware stops responding is measured and documented
 * per end rather than clamped, the same answer Jaguar1/3 give:
 *
 *   - Down to -128 qdB, a -16 dBm target. An earlier cut stopped at -64 (a
 *     0 dBm target) on the assumption that a negative absolute target was
 *     meaningless; the sweep says otherwise. Power keeps falling past it with
 *     no sign wrap — 7.3 dB more between the 0 dBm and -4 dBm targets — and
 *     only pins from about -96 qdB (-8 dBm), where three successive rungs read
 *     52.96 / 52.97 / 52.99. Stopping at -64 threw away ~9 dB of working
 *     backoff, which is real range for a near-field bench or a link that wants
 *     to sit quiet. So the floor is the field, as at the top, and ~-96 qdB is
 *     the measured end of usable travel — documented, not enforced.
 *   - Up to +127 qdB, the delta field's positive limit — the same
 *     clamped-only-at-the-hardware-rail answer Jaguar1 (+126) and Jaguar3
 *     (+127) give. src/TxPower.h is deliberate that headroom above the
 *     generated table belongs to the operator, and a per-unit EFUSE trimmed
 *     too cold is precisely the case a bench calibration exists to correct:
 *     clamping at the PG table would make this the one backend where a
 *     measured operating point cannot be commanded.
 *
 * Measured where that goes, because "the operator's call" is only a fair
 * answer if the operator is told what they are choosing between. Sweeping UP
 * from the clip (MCS0, ch36, witness EVM alongside RSSI): +16 qdB — the top of
 * the PG table — bought 2.8 dB but EVM had already fallen from -62 to -50; by
 * +32 the witness read 8.7 dB more RSSI with EVM COLLAPSED to -18, and +48 and
 * +64 changed nothing at all (RSSI pinned, EVM pinned at -18). That is the PA
 * in hard compression: more energy, unusable constellation, and SNR never
 * moved (58..64) so it cannot be the tell — see docs/bench-testing-near-field.md.
 * Below the clip EVM stays flat at -58..-61 across the whole 16 dB of backoff.
 * So the vendor's PG table lands about where this part stops being linear:
 * treat +16 qdB as the edge of usable overdrive, not the edge of the range.
 *
 * step_measured stays false, and now for a MEASURED reason rather than an
 * unexamined one. On-air against an RTL8812AU witness (chip-RSSI ground
 * station, tests/txpwr_offset_onair.sh's method; the B210 saturates at this
 * range), two independent 6-point passes: the lever is monotone and worth
 * 14.2 / 14.8 dB of received power for the full 16 dB of command, overall
 * slope 0.222 / 0.231 dB per qdB against the 0.25 nominal. But the step is NOT
 * constant across the advertised range — the bottom 12 qdB delivered 0.125 and
 * 0.126 dB/qdB, the one structure that reproduced exactly, while everything
 * above -52 qdB ran 0.233..0.242. The closed loop compresses as its target
 * approaches 0 qdBm, so a controller near the floor gets about half the dB it
 * asked for while saturated_low still reads false (the clamp only fires at
 * -64). This is the same call the 8822E gets for the same reason: calibrate
 * your own dB-per-qdB, or lean on GetTxPowerState plus the ground's RSSI.
 *
 * The counterparts: one physical unit, one witness, near-field geometry, and
 * an integer-quantised RSSI scale. The mid-range slope scattered 0.219..0.252
 * between the two passes, so the ~0.24 figure is a bench average, not a
 * constant. No SDR has been on this silicon, as with every other RF-domain
 * claim in this backend.
 *
 * Static and state-free, per the GetAdapterCaps contract (resolved at
 * construction, callable before Init, safe from any thread). In particular it
 * does NOT consult the EFUSE PG mode, which is unknown until bring-up: a
 * flat-PG unit's lack of an actuator surfaces on SetTxPowerOffsetQdb (refused,
 * loudly) and GetTxPowerState, not by mutating the family's capabilities. */
devourer::TxPowerCaps Rtl8733bDevice::GetTxPowerCaps() {
  devourer::TxPowerCaps c;
  c.supported = true;
  c.index_max = 0;
  c.step_qdb = 1;
  c.step_measured = false;
  c.offset_min_qdb = -128; /* the int8 delta field's negative limit */
  c.offset_max_qdb = 127; /* the int8 per-rate delta field's positive limit */
  c.rate_diffs = false;
  c.rate_diffs_hw_table = false;
  c.rate_diffs_measured = false;
  return c;
}

void Rtl8733bDevice::SetTxPowerIndexOverride(int idx) {
  /* kSafeTxAgcIndex8733b is the only flat index this backend programs, and it
   * was witnessed unable to carry HT at all (MCS7, 300/300 submitted, 0
   * captured, twice), so no dB-per-step slope has ever been measured for the
   * index on this part. SetTxPowerOffsetQdb is the ported lever. */
  _logger->error("RTL8733B: SetTxPowerIndexOverride({}) ignored — the flat "
                 "TXAGC index is not ported on this backend; use "
                 "SetTxPowerOffsetQdb (GetTxPowerCaps reports the dBm model)",
                 idx);
}

int Rtl8733bDevice::SetTxPowerOffsetQdb(int qdb) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  const devourer::TxPowerCaps caps = GetTxPowerCaps();
  const int applied = devourer::quantize_offset_qdb(qdb, caps, nullptr);
  const bool req_low = qdb < caps.offset_min_qdb;
  const bool req_high = qdb > caps.offset_max_qdb;

  if (_tx_ready && !_tssi_tracking) {
    /* This unit's EFUSE carries no TSSI calibration, so TX runs the flat
     * kSafeTxAgcIndex8733b path, which has no runtime actuator here. Say so
     * rather than return a number that reads like a successful apply — that
     * indistinguishability is the whole reason this knob exists. */
    _logger->error(
        "RTL8733B: SetTxPowerOffsetQdb({}) refused — no TSSI calibration on "
        "this unit, so TX power is the fixed flat index and has no runtime "
        "actuator",
        qdb);
    return 0;
  }

  if (!_tx_ready) {
    /* Recorded now, applied by configure_tx_power at InitWrite — the family
     * contract for a knob moved before the chip is up. */
    _tx_offset_qdb = static_cast<int16_t>(applied);
    _tx_sat_low = req_low;
    _tx_sat_high = req_high;
    _logger->info("RTL8733B: TX-power offset {} qdB recorded (requested {}), "
                  "applied at InitWrite",
                  applied, qdb);
    return applied;
  }

  rtl8733b::TssiOffsetSat8733b sat;
  if (!_phy.set_tssi_offset(_channel, rtl8733b::kSafeTssiTargetQdbm8733b,
                            applied, &sat))
    return 0;
  _tx_offset_qdb = static_cast<int16_t>(applied);
  _tx_sat_low = sat.low || req_low;
  _tx_sat_high = sat.high || req_high;
  _logger->info("RTL8733B: SetTxPowerOffsetQdb({}) -> applied {} qdB "
                "(target {} qdBm) sat_low={} sat_high={}",
                qdb, applied,
                rtl8733b::kSafeTssiTargetQdbm8733b + applied, _tx_sat_low,
                _tx_sat_high);
  return applied;
}

devourer::TxPowerState Rtl8733bDevice::GetTxPowerState() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  devourer::TxPowerState s;
  if (!_phy_ready || !_tx_ready)
    return s; /* valid=false — no TX-power state has been programmed yet. */
  s.valid = true;

  if (!_tssi_tracking) {
    /* Flat-PG unit: no actuator, but the TXAGC registers ARE the level and
     * they read back, so report chip truth. set_flat_tx_power writes one index
     * to both references and zeroes the per-rate diffs, so every
     * representative rate sits at that index. */
    const rtl8733b::TxAgcState8733b agc = _phy.read_txagc_state();
    /* Note the reading this shares with src/TxPower.h's convention: there,
     * flat_index >= 0 means "a flat override is active" and clearing it is the
     * caller's move.  Here nothing can have set one — SetTxPowerIndexOverride
     * refuses — and there is nothing to clear.  The index is simply what this
     * unit runs at, because a no-TSSI-calibration EFUSE leaves bring-up's flat
     * index as the level.  A consumer reaching for
     * SetTxPowerIndexOverride(-1) to "release" it gets a logged refusal, which
     * is the honest answer: this unit has no runtime power actuator at all. */
    s.flat_index = agc.ofdm_ref_a;
    s.cck_index = agc.cck_ref_a;
    s.ofdm_index = agc.ofdm_ref_a;
    s.mcs7_index = agc.ofdm_ref_a;
    s.hw_readback = true;
    return s;
  }

  /* TSSI path: a dBm-target model, so there is no TXAGC index to report and
   * flat_index / the three representative fields stay -1 rather than carrying
   * quarter-dBm targets in fields declared as indices (Kestrel reports the
   * same shape). hw_readback says the offset below was confirmed against the
   * chip's live target table, not just read out of this shadow — the
   * distinction a consumer needs when the whole failure mode being fixed was a
   * shadow that always agreed with itself. */
  s.offset_qdb = _tx_offset_qdb;
  s.offset_steps = _tx_offset_qdb; /* 1 step == 1 qdB on the dBm model */
  s.saturated_low = _tx_sat_low;
  s.saturated_high = _tx_sat_high;
  s.hw_readback = _phy.tssi_offsets_confirmed(
      _channel, rtl8733b::kSafeTssiTargetQdbm8733b, _tx_offset_qdb);
  /* Latched, because this is a getter a control loop polls: an unconfirmed
   * chip would otherwise emit one warning per poll forever. The state field is
   * the machine-readable signal; the log line only has to fire the first
   * time. */
  if (!s.hw_readback && !_tx_readback_warned) {
    _tx_readback_warned = true;
    _logger->warn("RTL8733B: TX-power state unconfirmed — the chip's TSSI "
                  "target table does not match the {} qdB offset this session "
                  "believes it applied (warned once)",
                  _tx_offset_qdb);
  }
  return s;
}

devourer::ThermalStatus Rtl8733bDevice::GetThermalStatus() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  devourer::ThermalStatus status;
  if (!_phy_ready)
    return status;
  status.raw = _phy.read_thermal();
  status.baseline = _efuse.thermal;
  status.valid = status.raw != 0 && status.baseline != 0xff;
  status.delta = status.valid ? static_cast<int>(status.raw) -
                                  static_cast<int>(status.baseline)
                              : 0;
  return status;
}

bool Rtl8733bDevice::GetPermanentMacAddress(uint8_t out[6]) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (out == nullptr || !_efuse.valid || !_efuse.mac_valid())
    return false;
  std::copy(_efuse.mac.begin(), _efuse.mac.end(), out);
  return true;
}

devourer::EfuseStability Rtl8733bDevice::ProbeEfuseStability(int reads) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_mac_ready)
    return {};
  auto status = devourer::ProbeEfuseStabilityImpl(
      [this](uint8_t *map) {
        rtl8733b::EfuseInfo fresh;
        if (!_mac.read_efuse(fresh))
          return false;
        std::copy(fresh.logical.begin(), fresh.logical.end(), map);
        return true;
      },
      static_cast<uint16_t>(rtl8733b::kLogicalEfuseSize), reads);
  _logger->info(
      "RTL8733B EFUSE stability: reads={} mismatched={} invalid_id={} "
      "id=0x{:04x}",
      status.reads, status.mismatched_reads, status.invalid_id_reads,
      status.eeprom_id);
  return status;
}

uint64_t Rtl8733bDevice::ReadTsf() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_phy_ready)
    return 0;
  return read_tsf_locked();
}

uint64_t Rtl8733bDevice::read_tsf_locked() {
  /* A failed USB control transfer throws on its own. A refused SDIO transfer
   * does not: it reads as zeros and only the transport's error count moves,
   * so half a timestamp would come back as a whole one. The count is this
   * thread's own: a failure the RX loop has on its thread during the read is
   * not this read's. */
  const uint64_t errs = _device.io_errors_thread();
  const uint64_t tsf = devourer::read_tsftr(_device);
  if (_device.io_errors_thread() != errs)
    throw std::ios_base::failure("RTL8733B ReadTsf: register transfer failed");
  return tsf;
}

bool Rtl8733bDevice::WriteTsf(uint64_t tsf) {
  /* The vendor's port-0 TSF load (rtw_hal_correct_tsf) is the register pair
   * with the beacon function off around it; with it left on the write does
   * not take. Success rule: devourer::write_tsftr, plus the function bit
   * going back on. */
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_phy_ready)
    return false;
  const uint8_t bc = _device.rtw_read8(0x0550 /* REG_BCN_CTRL */);
  if (!_device.rtw_write8(0x0550, static_cast<uint8_t>(bc & ~(1u << 3))))
    return false; /* with the function left on the write would not take */
  bool ok = false;
  try {
    ok = devourer::write_tsftr(_device, tsf);
  } catch (...) {
    /* The function bit goes back on whatever the write did. */
    try {
      _device.rtw_write8(0x0550, bc);
    } catch (...) {
    }
    throw;
  }
  const bool back = _device.rtw_write8(0x0550, bc);
  if (ok && back)
    _tbtt_off_us = 0; /* the re-latch puts the TBTT grid on the new TSF */
  return ok && back;
}

bool Rtl8733bDevice::download_beacon_locked(const uint8_t *mpdu, size_t len) {
  /* The vendor's send_beacon: one management descriptor with QSEL_BEACON and
   * the frame, written like any other frame, lands at the reserved boundary
   * and is queued; the engine transmits it at every TBTT. Not halmac's
   * dl_rsvd_page_87xx: that one masks the beacon queue around the write
   * (ENSWBCN, EN_BCNQ_DL off), which stores the bytes without queueing them
   * - REG_BCNQ_INFO stays empty and every TBTT is a TXBCN error (HISR0[26])
   * with nothing on air. */
  constexpr size_t kReservedBytes = 16 * 128;
  const size_t mps = devourer::usb_bulk_mps(_device.speed());
  const uint8_t packet_offset =
      _device.is_sdio() ? uint8_t{0}
                        : devourer::single_block_pkt_offset(
                              rtl8733b::kTxDescSize, len, mps);
  const size_t shim = static_cast<size_t>(packet_offset) * 8u;
  if (len < 24 || rtl8733b::kTxDescSize + shim + len > kReservedBytes) {
    _logger->error("RTL8733B beacon: frame of {} bytes does not fit the "
                   "reserved pages", len);
    return false;
  }
  rtl8733b::TxDescConfig cfg;
  cfg.packet_size = static_cast<uint16_t>(len);
  cfg.rate_hw = 4; /* 6M */
  cfg.rate_id = rtl8733b::tx_rate_id_8733b(cfg.rate_hw, 0, _channel.Channel > 14);
  cfg.packet_offset = packet_offset;
  cfg.qsel = 0x10; /* QSEL_BEACON */
  cfg.bmc = (mpdu[4] & 0x01) != 0;
  /* Nothing acknowledges a TBTT frame. */
  cfg.retry_limit = 0;
  cfg.hw_seq = true;
  std::vector<uint8_t> block(rtl8733b::kTxDescSize + shim + len, 0);
  if (!rtl8733b::fill_tx_desc_8733b(block.data(), block.size(), cfg))
    return false;
  std::memcpy(block.data() + rtl8733b::kTxDescSize + shim, mpdu, len);

  /* BCN_VALID is write-1-to-clear; the chip sets it once the frame is in
   * the beacon queue. */
  if (!_device.rtw_write8(0x020a, static_cast<uint8_t>(
                                      _device.rtw_read8(0x020a) | 0x01)) ||
      (_device.rtw_read8(0x020a) & 0x01)) {
    /* A bit left over from the last download would pass for this one's. */
    _logger->error("RTL8733B beacon: BCN_VALID did not clear");
    return false;
  }

  const uint8_t ep = ep_for_qsel(cfg.qsel);
  const int sent =
      _device.bulk_send_sync_ep(ep, block.data(), block.size(), 1000);
  bool ok = sent == static_cast<int>(block.size());
  if (!ok) {
    _logger->error("RTL8733B beacon: reserved-page write failed/short ({}/{})",
                   sent, block.size());
  } else {
    ok = false;
    for (unsigned count = 1000; count != 0; --count) {
      if (_device.rtw_read8(0x020a) & 0x01) {
        ok = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
    if (!ok)
      _logger->error("RTL8733B beacon: reserved-page valid poll timed out");
  }
  return ok;
}

namespace {
/* A caller may pass [radiotap][MPDU]; the reserved page takes the MPDU. */
size_t beacon_radiotap_len(const uint8_t *b, size_t len) {
  const size_t rt = len >= 4 ? static_cast<size_t>(b[2] | (b[3] << 8)) : 0;
  return rt > len ? 0 : rt;
}
} // namespace

bool Rtl8733bDevice::StartBeacon(const uint8_t *beacon, size_t len,
                                 int interval_tu) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (!_tx_ready) {
    _logger->error("RTL8733B beacon: needs TX bring-up (InitWrite) first");
    return false;
  }
  if (interval_tu <= 0 || interval_tu > 0xffff)
    interval_tu = 100;
  const size_t rt = beacon_radiotap_len(beacon, len);
  const uint8_t *mpdu = beacon + rt;
  const size_t mpdu_len = len - rt;
  if (!download_beacon_locked(mpdu, mpdu_len))
    return false;

  /* From the first enabling write on, a failure must not leave a half-armed
   * beacon: the chip transmits it on its own. */
  _bcn_hw_touched = true;
  bool armed = false;
  try {
    /* Port 0 identity from the frame (REG_MACID / REG_BSSID). */
    armed = devourer::ack::retarget(_device, mpdu + 10);
    for (unsigned i = 0; armed && i < 6; ++i)
      armed = _device.rtw_write8(static_cast<uint16_t>(0x0618 + i), mpdu[16 + i]);
    /* Vendor set_opmode_port0(_HW_STATE_AP_) without its TSF reset: the
     * counter keeps running, as on the other generations. */
    const uint8_t nt = _device.rtw_read8(0x0102 /* REG_CR + 2 */);
    armed = armed &&
            _device.rtw_write8(0x0102, static_cast<uint8_t>((nt & ~0x03u) | 0x03u)) &&
            _device.rtw_write8(0x05aa /* REG_HIQ_NO_LMT_EN_V2 + 2 */,
                               static_cast<uint8_t>(_device.rtw_read8(0x05aa) &
                                                    ~(1u << 7))) /* ATIM on */ &&
            _device.rtw_write8(0x04fc /* REG_DUMMY_PAGE4 */, 0x01) /* HW seq */ &&
            _device.rtw_write8(0x0559 /* REG_BCNDMATIM */, 0x02) &&
            _device.rtw_write8(0x05a0 /* REG_ATIMWND_GROUP1 */, 0x0c) &&
            _device.rtw_write16(0x0518 /* REG_TSFTR_SYN_OFFSET */, 0x7fff) &&
            _device.rtw_write8(0x0454 /* REG_CCK_CHECK */,
                               static_cast<uint8_t>(_device.rtw_read8(0x0454) &
                                                    ~(1u << 5))) /* BCN on port 0 */ &&
            _device.rtw_write8(0x0511 /* REG_BCNTCFG + 1: CW min, max */,
                               _bcn_backoff_random ? 0x44 : 0x00) &&
            _device.rtw_write16(0x0554 /* REG_MBSSID_BCN_SPACE */,
                                static_cast<uint16_t>(interval_tu));
    /* beacon_function_enable: EN_BCN_FUNCTION | DIS_TSF_UDT, off then on so
     * the TBTT grid latches from the running TSF. */
    if (!_rd_ctrl1_orig)
      _rd_ctrl1_orig = _device.rtw_read8(0x0525 /* REG_RD_CTRL + 1 */);
    armed = armed && _device.rtw_write8(0x0550, 1u << 4) &&
            _device.rtw_write8(0x0550, (1u << 3) | (1u << 4)) &&
            _device.rtw_write8(0x0525, 0x6f);
    /* ResumeTxBeacon: EN_BCNQ_DL and the running hold time. */
    armed = armed &&
            _device.rtw_write8(0x0422, static_cast<uint8_t>(
                                           _device.rtw_read8(0x0422) | (1u << 6))) &&
            _device.rtw_write8(0x0540 /* REG_TBTT_PROHIBIT */, 0x04) &&
            _device.rtw_write8(0x0541, 0x80) &&
            _device.rtw_write8(0x0542, static_cast<uint8_t>(
                                           _device.rtw_read8(0x0542) & 0xf0));
  } catch (...) {
    _bcn_interval_tu = 0;
    try {
      if (disable_beacon_locked())
        _bcn_hw_touched = false;
    } catch (...) {
    }
    _logger->error("RTL8733B beacon: StartBeacon threw mid-arm — {}",
                   _bcn_hw_touched ? "rollback did not land, StopBeacon retries"
                                   : "rolled back");
    throw;
  }
  if (!armed) {
    _bcn_interval_tu = 0;
    if (disable_beacon_locked())
      _bcn_hw_touched = false;
    _logger->error("RTL8733B beacon: a register write was refused — {}",
                   _bcn_hw_touched ? "rollback did not land, StopBeacon retries"
                                   : "rolled back");
    return false;
  }
  _bcn_interval_tu = interval_tu;
  _tbtt_off_us = 0;
  ++_bcn_gen;
  _logger->info("RTL8733B beacon: {} bytes, interval {} TU", mpdu_len,
                interval_tu);
  return true;
}

bool Rtl8733bDevice::UpdateBeaconPayload(const uint8_t *beacon, size_t len) {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (_bcn_interval_tu <= 0) {
    _logger->error("RTL8733B beacon: UpdateBeaconPayload without a beacon");
    return false;
  }
  const size_t rt = beacon_radiotap_len(beacon, len);
  return download_beacon_locked(beacon + rt, len - rt);
}

bool Rtl8733bDevice::disable_beacon_locked() {
  /* StopTxBeacon, then the port back to No Link with the adapter's own MAC.
   * EN_BCN_FUNCTION stays set: bring-up leaves it on and the TSF needs it. */
  bool ok = _device.rtw_write8(
      0x0422, static_cast<uint8_t>(_device.rtw_read8(0x0422) & ~(1u << 6)));
  /* No beacon, no hold: see init_edca on why the vendor's idle value is not
   * put back. */
  ok = _device.rtw_write8(0x0541, 0x00) && ok;
  ok = _device.rtw_write8(0x0542, static_cast<uint8_t>(
                                      _device.rtw_read8(0x0542) & 0xf0)) && ok;
  ok = _device.rtw_write8(0x05aa, static_cast<uint8_t>(
                                      _device.rtw_read8(0x05aa) | (1u << 7))) && ok;
  ok = _device.rtw_write8(0x0102, static_cast<uint8_t>(
                                      _device.rtw_read8(0x0102) & ~0x03u)) && ok;
  if (_rd_ctrl1_orig) {
    if (_device.rtw_write8(0x0525, *_rd_ctrl1_orig))
      _rd_ctrl1_orig.reset();
    else
      ok = false;
  }
  ok = devourer::ack::retarget(_device, _efuse.mac.data()) && ok;
  return ok;
}

bool Rtl8733bDevice::StopBeacon() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (_bcn_interval_tu <= 0 && !_bcn_hw_touched)
    return false;
  const bool off = disable_beacon_locked();
  _bcn_interval_tu = 0;
  ++_bcn_gen;
  _bcn_hw_touched = !off;
  if (!off) {
    _logger->error("RTL8733B beacon: a disable write was refused; retry "
                   "StopBeacon");
    return false;
  }
  _logger->info("RTL8733B beacon: stopped");
  return true;
}

bool Rtl8733bDevice::SetBeaconBackoff(bool random) {
  /* REG_BCNTCFG's contention-window exponents: the vendor's 4/4 is 0..15
   * slots after the AIFS, 0/0 none. Kept for the next StartBeacon too. */
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  _bcn_backoff_random = random;
  if (!_tx_ready)
    return true;
  return _device.rtw_write8(0x0511, random ? 0x44 : 0x00);
}

int32_t Rtl8733bDevice::AdjustBeaconTiming(int32_t microseconds) {
  /* One beacon period at interval +- delta moves every later TBTT by delta
   * whole TU without touching the TSF. The lock is let go for the waits, so
   * each block checks that the beacon it started on is still the one armed. */
  int nominal;
  uint64_t gen;
  {
    std::lock_guard<std::recursive_mutex> lock(_reg_mu);
    nominal = _bcn_interval_tu;
    gen = _bcn_gen;
  }
  if (nominal <= 0)
    return 0;
  const int64_t want = microseconds;
  int64_t delta_tu = (want >= 0 ? want + 512 : want - 512) / 1024;
  /* The stretched interval has to fit its 16-bit register. */
  delta_tu = std::clamp<int64_t>(delta_tu, 1 - nominal, 0xffff - nominal);
  if (delta_tu == 0)
    return 0;
  const int one = nominal + static_cast<int>(delta_tu);
  const int64_t period_us = static_cast<int64_t>(nominal) * 1024;
  auto grid_pos = [&]() {
    const int64_t p = static_cast<int64_t>(
        read_tsf_locked() % static_cast<uint64_t>(period_us));
    return ((p - _tbtt_off_us) % period_us + period_us) % period_us;
  };
  int64_t pos;
  {
    std::lock_guard<std::recursive_mutex> lock(_reg_mu);
    if (_bcn_gen != gen)
      return 0;
    pos = grid_pos();
  }
  if (pos > period_us - 20000)
    std::this_thread::sleep_for(
        std::chrono::microseconds(period_us - pos + 5000));
  {
    std::lock_guard<std::recursive_mutex> lock(_reg_mu);
    if (_bcn_gen != gen)
      return 0;
    pos = grid_pos();
    if (!_device.rtw_write16(0x0554, static_cast<uint16_t>(one))) {
      /* Refused: put the nominal back in case part of it landed. */
      _device.rtw_write16(0x0554, static_cast<uint16_t>(nominal));
      return 0;
    }
  }
  std::this_thread::sleep_for(std::chrono::microseconds(
      (period_us - pos) + static_cast<int64_t>(one) * 512));
  {
    std::lock_guard<std::recursive_mutex> lock(_reg_mu);
    if (_bcn_gen != gen)
      return 0; /* stopped or re-armed meanwhile: that beacon's interval is its own */
    if (!_device.rtw_write16(0x0554, static_cast<uint16_t>(nominal))) {
      /* The stretched interval is still programmed and the beacon is
       * drifting by delta every period. Stop it rather than report a steer. */
      _logger->error("RTL8733B beacon: interval restore refused after a "
                     "coarse steer; stopping the beacon");
      StopBeacon();
      return 0;
    }
    _tbtt_off_us = ((_tbtt_off_us + delta_tu * 1024) % period_us + period_us) %
                   period_us;
  }
  return static_cast<int32_t>(delta_tu * 1024);
}

bool Rtl8733bDevice::shift_tsf_locked(int64_t delta_us, bool relatch) {
  /* The counter runs on between the read and the write, so a plain
   * read-modify-write loses that time on every call (four register
   * transfers; figures in CLAUDE.md "Beacon and TSF"). The host clock gives
   * it back: the low word is the middle one of read_tsf_locked's three
   * reads, the counter loads on the second (high-word) write, and each write
   * is taken to last as long as the one just before them. */
  using clock = std::chrono::steady_clock;
  auto us = [](clock::duration d) {
    return std::chrono::duration_cast<std::chrono::microseconds>(d).count();
  };
  const auto r0 = clock::now();
  const uint64_t tsf = read_tsf_locked();
  const auto r1 = clock::now();
  const uint8_t bc = _device.rtw_read8(0x0550);
  const auto w0 = clock::now();
  if (!_device.rtw_write8(
          0x0550, relatch ? static_cast<uint8_t>(bc & ~(1u << 3)) : bc))
    return false; /* nothing moved yet */
  const auto w1 = clock::now();
  const int64_t elapsed = us(w1 - r0) - us(r1 - r0) / 2 + us(w1 - w0) * 3 / 2;
  const uint64_t nt = tsf + static_cast<uint64_t>(elapsed + delta_us);
  bool ok = false;
  try {
    /* Both words are attempted: half a TSF is worse than a reported failure. */
    const bool lo = _device.rtw_write32(0x0560, static_cast<uint32_t>(nt));
    ok = _device.rtw_write32(0x0564, static_cast<uint32_t>(nt >> 32)) && lo;
  } catch (...) {
    /* The beacon function goes back on whatever the writes did: left off,
     * the beacon stops with nobody told. */
    if (relatch) {
      try {
        _device.rtw_write8(0x0550, static_cast<uint8_t>(bc | (1u << 3)));
      } catch (...) {
      }
    }
    throw;
  }
  if (relatch &&
      !_device.rtw_write8(0x0550, static_cast<uint8_t>(bc | (1u << 3)))) {
    _logger->error("RTL8733B beacon: the beacon function did not come back "
                   "on after a TSF shift; the beacon is not airing");
    return false;
  }
  return ok;
}

int32_t Rtl8733bDevice::AdjustBeaconTimingFine(int32_t microseconds) {
  /* Shift the TSF by the correction with the beacon function off around the
   * write (the vendor's TSF load); the function coming back on re-derives
   * the TBTT grid from the shifted counter. 0 if a write was refused. */
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (_bcn_interval_tu <= 0)
    return 0;
  if (!shift_tsf_locked(-static_cast<int64_t>(microseconds), true))
    return 0;
  _tbtt_off_us = 0;
  return microseconds;
}

int32_t Rtl8733bDevice::PinBeaconTbtt(int32_t offset_us) {
  /* Latch the grid with the TSF pulled back by the offset, then put the
   * counter back on its own timeline: a TSF write with the beacon function
   * left on does not move the TBTT, which then sits at
   * TSF % interval == offset. */
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  if (_bcn_interval_tu <= 0)
    return 0;
  const int64_t period_us = static_cast<int64_t>(_bcn_interval_tu) * 1024;
  /* Whole TU only: the write that puts the counter back carries its
   * sub-TU part into the TBTT too, so that part of an offset does not
   * survive. */
  const int64_t off =
      (((static_cast<int64_t>(offset_us) % period_us) + period_us) % period_us) /
      1024 * 1024;
  if (!shift_tsf_locked(-off, true))
    return 0;
  /* The grid is latched at the pulled-back counter now. If the counter does
   * not go back, the TBTT still sits where it was asked to, and the clock is
   * `off` behind: say so, as a pin of 0 would hide it. */
  if (!shift_tsf_locked(off, false))
    _logger->error("RTL8733B beacon: pinned, but the TSF was left {} us "
                   "behind (the write that restores it was refused)", off);
  _tbtt_off_us = off;
  return static_cast<int32_t>(off);
}

devourer::FwBootStatus Rtl8733bDevice::GetFwBootStatus() {
  std::lock_guard<std::recursive_mutex> lock(_reg_mu);
  return _fw_boot;
}
