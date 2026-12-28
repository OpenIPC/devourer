#ifndef MT7921_RADIO_H
#define MT7921_RADIO_H

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "DeviceConfig.h"
#include "IRadio.h"
#include "logger.h"
#include "mt7612u/Mt7612uRxQueue.h" /* header-only, chip-neutral hand-off queue */
#include "mt7921/Chip.h"
#include "mt7921/Mt7921PciIds.h"

namespace mt7921 {
struct TxRequest; /* Mt7921Mapping.h */
}

/* The MediaTek MT7921 / MT7922 (Connac2, 802.11ax, 2x2) behind IRadio, over
 * PCIe. Derives from IRadio, not IRtlRadio: there is no Realtek register plane.
 *
 * The core (Chip) and the bus (PcieBus) are single-threaded and polled. Here
 * `_mu` serialises them, and a pump thread, alive from bring-up to Stop(),
 * takes everything the chip delivers: received frames go into a queue, and the
 * StartRxLoop thread runs the caller's processor from it. So the processor may
 * transmit or retune, and a slow one costs its own frames (counted) and not the
 * chip's queues.
 *
 * A unicast frame whose radiotap has no NOACK flag waits for an ACK and is sent again,
 * at its own rate, up to tx.retry_limit times; tx.report tells the outcome of each.
 * The sink runs on the pump thread: it may send or arm the responder, but a slow
 * one holds up reception too, and it can't stop, start or destroy the radio, nor run
 * an RX loop.
 *
 * Not ported, and falling through to IRadio's defaults: A-MPDU, beacons, TSF
 * access, a lifetime for queued frames. On 6 GHz the MT7922 only receives.
 * Measurements and limits: docs/mt7921.md. */
class Mt7921Radio : public IRadio {
public:
  Mt7921Radio(std::string bdf, mt7921::PciChip chip, Logger_t logger,
              devourer::DeviceConfig cfg);
  ~Mt7921Radio() override;

  void Init(Action_ParsedRadioPacket packetProcessor,
            SelectedChannel channel) override;
  void InitWrite(SelectedChannel channel) override;
  void StartRxLoop(Action_ParsedRadioPacket packetProcessor) override;
  void StopRxLoop() override;
  /* Frames already handed over go out on the old channel first, so this takes as
   * long as they do (up to 256), and others wait for the radio meanwhile. Only if
   * none leaves for 100 ms (15 ms more per allowed retry, enough for 1500 B at 1M), on
   * a channel too busy to send on, are they left to the new one, with a warning; a
   * change to 6 GHz throws instead. Throws if the channel is not set. */
  void SetMonitorChannel(SelectedChannel channel) override;
  SelectedChannel GetSelectedChannel() override;
  /* False: refused (not up; a malformed header; a rate, frame type or channel
   * that can't be sent), which is logged and not counted in GetTxStats(), or there
   * was no room for it for that same time, which is counted: 256 frames in flight, or
   * more than eight receivers to acknowledge, which take turns. A radiotap CHANNEL other
   * than the current one is refused: per-frame hopping is not ported. True:
   * handed over, which says nothing about reception. */
  bool send_packet(const uint8_t *packet, size_t length) override;
  void Stop() override;

  void SetTxMode(const devourer::TxMode &mode) override;
  void ClearTxMode() override;
  void SetCcaMode(bool disabled) override;

  /* 0.5 dB steps down from the firmware's calibrated power, 16 dB at most. Not for
   * the RTS an MT7922 opens an acknowledged frame with: it was about 14 dB louder.
   * Raising it is refused: an offset above 0 is taken as 0. */
  int SetTxPowerOffsetQdb(int qdb) override;
  /* Refused with an error: there is no absolute level to set. */
  void SetTxPowerIndexOverride(int idx) override;
  devourer::TxPowerCaps GetTxPowerCaps() override;
  devourer::TxPowerState GetTxPowerState() override;

  /* In degrees C, see ThermalStatus.h; the baseline is the session's first reading.
   * One firmware command, about a millisecond: not for the send path. */
  devourer::ThermalStatus GetThermalStatus() override;
  devourer::TxStats GetTxStats() override;
  devourer::TxCaps GetTxCaps() override;
  devourer::AdapterCaps GetAdapterCaps() override;
  bool GetPermanentMacAddress(uint8_t out[6]) override;

  /* The chip answers for one unicast address: its factory one from bring-up on,
   * `mac` from here on, the factory one again after ClearAckResponder(). It never
   * falls silent. It also counts only ACKs to that address, so a frame that is to be
   * retransmitted (tx.retry_limit) has to come from it; another is sent once and
   * gets no TX report. A change waits for the frames already handed over, as
   * SetMonitorChannel does. */
  bool SetAckResponder(const devourer::MacAddr &mac) override;
  void ClearAckResponder() override;
  /* rxdemo's DEVOURER_ACK_DISARM_AFTER_MS: Init() clears the responder this long
   * after the bring-up that armed it. */
  void ScheduleAckResponderDisarmForTest(uint32_t delay_ms) {
    _ack_disarm_after_ms = delay_ms;
  }

private:
  /* for_rx: Init, which a stop since its start cancels. */
  void bring_up(SelectedChannel channel, bool for_rx);
  /* The rest of it, on a chip that runs its firmware. _mu held. */
  void attach(std::unique_ptr<mt7921::Bus> bus, std::unique_ptr<mt7921::Chip> chip,
              SelectedChannel channel);
  friend struct Mt7921RadioTest; /* attaches a model */
  void tune(SelectedChannel channel, bool first); /* _mu held */
  const char *unsendable(const mt7921::TxRequest &rq) const; /* _mu held */
  size_t drain(); /* _mu held. Returns the frames that did not leave. */
  void pump_loop();
  void deliver(const std::vector<devourer::TxReport> &reports);
  bool on_pump() const { return _pump_id.load() == std::this_thread::get_id(); }
  void not_on_pump() const;
  void run_rx(Action_ParsedRadioPacket packetProcessor);
  bool refuse(const char *why);
  bool respond_as(const uint8_t *mac);
  bool disarm_responder(); /* false: not up, or it may still answer */
  bool change_address(const uint8_t *mac);
  std::unique_lock<std::mutex> lock_chip();

  const std::string _bdf;
  const mt7921::PciChip _pci;
  Logger_t _logger;
  const devourer::DeviceConfig _cfg;

  /* Bring-up and Stop() exclude each other. Taken before _mu, and never by a
   * running RX loop, so the packet processor may call Stop(). */
  std::mutex _life_mu;
  std::atomic<int> _stopping{0}; /* Stop() calls waiting for a bring-up */

  /* The chip, and everything below down to the next blank line. */
  std::mutex _mu;
  std::atomic<int> _waiting{0}; /* threads that want _mu; the pump yields */
  std::unique_ptr<mt7921::Bus> _bus;
  std::unique_ptr<mt7921::Chip> _chip;
  SelectedChannel _channel{};
  std::optional<devourer::TxMode> _tx_mode;
  int _power_steps = 0;
  bool _power_low = false, _power_high = false; /* the last request was cut */
  int _temp_first = 0;
  bool _temp_known = false;
  devourer::TxStats _tx_stats;
  uint64_t _refused = 0;
  uint32_t _tries = 1; /* of a frame that wants an ACK */
  int64_t _leave_us = 0; /* no frame left for this long: none will */
  uint32_t _tx_count = 0, _report_count = 0; /* all; those a report can tell of */
  bool _said_foreign = false;
  std::vector<devourer::TxReport> _reports; /* for the pump to deliver */
  uint64_t _reports_lost = 0;

  std::thread _pump;
  std::optional<uint32_t> _ack_disarm_after_ms;
  std::atomic<std::thread::id> _pump_id{}; /* reports are delivered on it */
  std::atomic<bool> _pump_stop{false};
  std::atomic<bool> _lost{false}; /* the card stopped answering */

  mt7612u::RxQueue _rx_q;
  std::atomic<bool> _rx_stop{false};
  std::atomic<bool> _rx_active{false};
};

#endif /* MT7921_RADIO_H */
