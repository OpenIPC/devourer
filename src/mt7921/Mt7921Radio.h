#ifndef MT7921_RADIO_H
#define MT7921_RADIO_H

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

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
 * Not ported, and falling through to IRadio's defaults: hardware ACK and
 * retransmission (every frame is sent once, without asking for an ACK), A-MPDU,
 * beacons, TSF access, TX reports. On 6 GHz the MT7922 only receives.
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
   * none leaves for 100 ms, on a channel too busy to send on, are they left to the
   * new one, with a warning. Throws if the channel is not set. */
  void SetMonitorChannel(SelectedChannel channel) override;
  SelectedChannel GetSelectedChannel() override;
  /* False: refused (not up; a malformed header; a rate, frame type or channel
   * that can't be sent), which is logged and not counted in GetTxStats(), or there
   * was no room for it for 100 ms, which is counted. A radiotap CHANNEL other
   * than the current one is refused: per-frame hopping is not ported. True:
   * handed over, which says nothing about reception. */
  bool send_packet(const uint8_t *packet, size_t length) override;
  void Stop() override;

  void SetTxMode(const devourer::TxMode &mode) override;
  void ClearTxMode() override;
  void SetCcaMode(bool disabled) override;

  /* 0.5 dB steps down from the firmware's calibrated power, 16 dB at most.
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

private:
  /* for_rx: Init, which a stop since its start cancels. */
  void bring_up(SelectedChannel channel, bool for_rx);
  void tune(SelectedChannel channel, bool first); /* _mu held */
  const char *unsendable(const mt7921::TxRequest &rq) const; /* _mu held */
  void pump_loop();
  void run_rx(Action_ParsedRadioPacket packetProcessor);
  bool refuse(const char *why);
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

  std::thread _pump;
  std::atomic<bool> _pump_stop{false};
  std::atomic<bool> _lost{false}; /* the card stopped answering */

  mt7612u::RxQueue _rx_q;
  std::atomic<bool> _rx_stop{false};
  std::atomic<bool> _rx_active{false};
};

#endif /* MT7921_RADIO_H */
