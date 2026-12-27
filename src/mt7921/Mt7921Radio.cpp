#include "mt7921/Mt7921Radio.h"

#include <climits>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "SignalStop.h"
#include "mt7921/Mt7921Mapping.h"
#include "mt7921/PcieBus.h"

using namespace mt7921;

namespace {

constexpr size_t kRxQueue = 2048;       /* frames; ~40 ms at 50,000 a second */
constexpr int64_t kSendWaitUs = 100000; /* for a free slot, then the send fails */
constexpr int64_t kDrainUs = 200000;    /* Stop() waits this long for them */
constexpr int kLostReads = 3;           /* chip ids of all ones in a row */
constexpr int kStarts = 3;              /* mt76 starts over up to 10 times */

/* linux-firmware's files, decompressed. A directory counts if it holds the
 * RAM image of this chip; the ROM patch ships beside it. */
std::string firmware_dir(const devourer::DeviceConfig &cfg, PciChip chip) {
  std::vector<std::string> dirs;
  if (cfg.mt7921.firmware_dir)
    dirs.push_back(*cfg.mt7921.firmware_dir);
  dirs.emplace_back("/lib/firmware/mediatek");
  dirs.emplace_back("firmware");
  const char *name = chip == PciChip::Mt7922 ? "WIFI_RAM_CODE_MT7922_1.bin"
                                             : "WIFI_RAM_CODE_MT7961_1.bin";
  std::string tried;
  std::error_code ec;
  for (const std::string &d : dirs) {
    if (std::filesystem::exists(std::filesystem::path(d) / name, ec))
      return d;
    tried += (tried.empty() ? "" : ", ") + d;
  }
  throw std::runtime_error(
      std::string("MT7921: no ") + name + " in " + tried +
      ". linux-firmware ships it compressed on most distributions: decompress "
      "it and its WIFI_*_patch_mcu file and set DeviceConfig "
      "mt7921.firmware_dir (demos: DEVOURER_MT7921_FW_DIR)");
}

/* The channel's width in MHz. Throws for what the chip has not or is not ported. */
uint32_t width_mhz(const SelectedChannel &c, PciChip chip) {
  if (c.Band == 6 && chip != PciChip::Mt7922)
    throw std::runtime_error("MT7921: this chip has no 6 GHz");
  switch (c.ChannelWidth) {
  case CHANNEL_WIDTH_20: return 20;
  case CHANNEL_WIDTH_40: return 40;
  case CHANNEL_WIDTH_80: return 80;
  default:
    throw std::runtime_error("MT7921: only 20, 40 and 80 MHz are ported");
  }
}

} // namespace

Mt7921Radio::Mt7921Radio(std::string bdf, PciChip chip, Logger_t logger,
                         devourer::DeviceConfig cfg)
    : _bdf(std::move(bdf)), _pci(chip), _logger(std::move(logger)),
      _cfg(std::move(cfg)) {}

Mt7921Radio::~Mt7921Radio() {
  try {
    Stop();
  } catch (...) {
  }
}

/* The pump gives way while anyone waits here: std::mutex is not fair, and under
 * a full receive ring the pump would take it straight back. */
std::unique_lock<std::mutex> Mt7921Radio::lock_chip() {
  _waiting.fetch_add(1);
  std::unique_lock<std::mutex> lock(_mu);
  _waiting.fetch_sub(1);
  return lock;
}

/* --- bring-up and tuning --------------------------------------------------- */

void Mt7921Radio::bring_up(SelectedChannel channel, bool for_rx) {
  std::lock_guard<std::mutex> life(_life_mu);
  if (for_rx && _rx_stop.load())
    return; /* a Stop() that is over already would leave the chip running */
  auto lock = lock_chip();
  if (_chip) { /* InitWrite then Init, or a second InitWrite */
    tune(channel, false);
    return;
  }
  width_mhz(channel, _pci); /* before the card is touched */
  Logger_t logger = _logger;
  set_log([logger](char level, const char *text) {
    if (level == 'E')
      logger->error("MT7921: {}", text);
    else if (level == 'W')
      logger->warn("MT7921: {}", text);
    else
      logger->info("MT7921: {}", text);
  });
  const std::string fw = firmware_dir(_cfg, _pci);

  auto pcie = std::make_unique<PcieBus>(_bdf);
  if (!pcie->open())
    throw std::runtime_error("MT7921: cannot open " + _bdf +
                             " (bound to vfio-pci? tests/pcie_vfio_bind.sh)");
  auto chip = std::make_unique<Chip>(*pcie);
  bool up = false;
  for (int i = 0; i < kStarts && !up; i++) {
    if (g_devourer_should_stop || _stopping.load())
      throw std::runtime_error("MT7921: bring-up stopped");
    if (i)
      _logger->warn("MT7921: starting over ({} of {})", i + 1, kStarts);
    /* identify() after start(): only then is the chip surely awake. */
    up = pcie->start() && chip->identify() && chip->load_firmware(fw) &&
         chip->init_mac();
    if (!up)
      pcie->stop();
  }
  if (!up)
    throw std::runtime_error("MT7921: bring-up failed; the log above names the "
                             "step");
  if (_cfg.tuning.disable_cca)
    _logger->warn("MT7921: DEVOURER_DIS_CCA / tuning.disable_cca is not ported; "
                  "carrier sense stays ENABLED");
  chip->keep_bad_fcs = _cfg.rx.keep_corrupted;
  chip->on_frame = [this](const RxFrame &f) {
    if (_rx_active.load(std::memory_order_relaxed) && f.len >= 10)
      _rx_q.push(to_attrib(f), f.data, f.len);
  };
  const uint8_t *m = chip->mac();
  char mac[18];
  std::snprintf(mac, sizeof mac, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1],
                m[2], m[3], m[4], m[5]);
  _logger->info("MT7921 up: chip {:04x} rev {:02x} MAC {}", chip->chip_id(),
                chip->revision(), mac);
  _bus = std::move(pcie);
  _chip = std::move(chip);
  _temp_known = false;
  _lost = false;
  _pump_stop = false;
  try {
    tune(channel, true);
    _pump = std::thread(&Mt7921Radio::pump_loop, this);
  } catch (...) {
    _chip.reset();
    _bus.reset();
    throw;
  }
}

void Mt7921Radio::tune(SelectedChannel c, bool first) {
  const uint32_t mhz = width_mhz(c, _pci);
  const bool g6 = c.Band == 6;
  if (g6 && !_chip->has_6ghz())
    throw std::runtime_error("MT7921: this card has no 6 GHz");
  if (_lost.load())
    throw std::runtime_error("MT7921: the card no longer answers; Stop() first");
  /* What is queued belongs to the old channel, and the chip would send it on the
   * new one. Wait as long as it gets shorter; a channel too busy to send on must
   * not hold the radio there. */
  size_t left = _bus ? _bus->frames_in_flight() : 0;
  for (int64_t end = now_us() + kSendWaitUs; left && now_us() < end;) {
    if (!_chip->pump())
      sleep_us(50);
    if (const size_t n = _bus->frames_in_flight(); n < left) {
      left = n;
      end = now_us() + kSendWaitUs;
    }
  }
  if (left)
    _logger->warn("MT7921: channel changed with {} frames still queued", left);
  /* ChannelOffset, the Realtek convention: 1 = the primary is the lower half. */
  const int ht40 = c.ChannelOffset == 1 ? 1 : c.ChannelOffset == 2 ? -1 : 0;
  const bool ok = first ? _chip->monitor(c.Channel, mhz, g6, ht40)
                        : _chip->retune(c.Channel, mhz, g6, ht40);
  if (!ok)
    throw std::runtime_error("MT7921: channel " + std::to_string(c.Channel) +
                             " at " + std::to_string(mhz) + " MHz not set");
  _channel = c;
}

void Mt7921Radio::SetMonitorChannel(SelectedChannel channel) {
  auto lock = lock_chip();
  if (!_chip)
    throw std::runtime_error("MT7921: channel set before bring-up");
  tune(channel, false);
}

SelectedChannel Mt7921Radio::GetSelectedChannel() {
  auto lock = lock_chip();
  return _channel;
}

/* --- the pump -------------------------------------------------------------- */

void Mt7921Radio::pump_loop() {
  int64_t next_check = now_us() + 1000000;
  int misses = 0;
  while (!_pump_stop.load()) {
    int got = 0;
    {
      std::lock_guard<std::mutex> lock(_mu);
      got = _chip->pump();
      /* A card that is gone reads all ones and its rings just stay empty. */
      const int64_t now = now_us();
      if (now >= next_check) {
        misses = _bus->rr(MT_HW_CHIPID) == 0xffffffff ? misses + 1 : 0;
        next_check = now + (misses && misses < kLostReads ? 10000 : 1000000);
        if (misses >= kLostReads && !_lost.exchange(true)) {
          _logger->error("MT7921: the card no longer answers");
          _rx_q.wake();
        }
      }
    }
    if (_lost)
      sleep_us(10000);
    else if (_waiting.load() > 0)
      sleep_us(10);
    else if (!got)
      sleep_us(100);
  }
}

/* --- receive --------------------------------------------------------------- */

void Mt7921Radio::InitWrite(SelectedChannel channel) {
  bring_up(channel, false);
}

void Mt7921Radio::Init(Action_ParsedRadioPacket packetProcessor,
                       SelectedChannel channel) {
  if (_rx_active.load())
    throw std::runtime_error("MT7921: the RX loop is already running");
  _rx_stop = false; /* a stop from here on is for this session */
  bring_up(channel, true);
  run_rx(std::move(packetProcessor));
}

void Mt7921Radio::StartRxLoop(Action_ParsedRadioPacket packetProcessor) {
  /* Before the wait for _mu: a stop during that wait is for this loop. */
  if (_rx_active.load())
    throw std::runtime_error("MT7921: the RX loop is already running");
  _rx_stop = false;
  run_rx(std::move(packetProcessor));
}

void Mt7921Radio::run_rx(Action_ParsedRadioPacket packetProcessor) {
  {
    auto lock = lock_chip(); /* the producer runs under it: safe to reset */
    if (_rx_active.load())
      throw std::runtime_error("MT7921: the RX loop is already running");
    if (_rx_stop.load())
      return; /* stopped during Init's bring-up or the wait for _mu */
    if (!_chip)
      throw std::runtime_error("MT7921: RX loop before bring-up");
    _rx_q.reset(kRxQueue);
    _rx_active = true;
  }
  struct Off {
    std::atomic<bool> &a;
    ~Off() { a = false; }
  } off{_rx_active};
  uint64_t frames = 0;
  while (!_rx_stop.load() && !g_devourer_should_stop && !_lost.load()) {
    mt7612u::RxQueue::Slot *slot =
        _rx_q.pop_begin(std::chrono::milliseconds(20), _rx_stop);
    if (!slot)
      continue;
    Packet packet{};
    packet.RxAtrib = slot->attrib;
    packet.Data = std::span<uint8_t>(slot->data.data(), slot->data.size());
    if (packetProcessor)
      packetProcessor(packet);
    _rx_q.pop_commit(slot);
    frames++;
  }
  if (const uint64_t n = _rx_q.dropped())
    _logger->warn("MT7921 RX stopped: {} frames delivered, {} DROPPED because "
                  "the packet processor could not keep up", frames, n);
  else
    _logger->info("MT7921 RX stopped: {} frames delivered", frames);
}

void Mt7921Radio::StopRxLoop() {
  _rx_stop = true;
  _rx_q.wake();
}

/* --- transmit -------------------------------------------------------------- */

/* _mu held. A stream sends thousands of these: say it at 1, 10, 100, ... */
bool Mt7921Radio::refuse(const char *why) {
  uint64_t n = ++_refused;
  while (n % 10 == 0)
    n /= 10;
  if (n == 1)
    _logger->warn("MT7921: frame not sent: {} ({} so far)", why, _refused);
  return false;
}

/* Why a parsed frame can't go out now, or nullptr. */
const char *Mt7921Radio::unsendable(const TxRequest &rq) const {
  if (!_chip || _lost.load())
    return "the radio is not up";
  if (!_chip->tuned())
    return "the last channel change failed, so the channel is not known";
  if (_channel.Band == 6) /* the MT7922 soon takes no more frames there */
    return "on 6 GHz this radio only receives";
  if (rq.mhz && rq.mhz != channel_mhz(_channel.Channel, false))
    return "its radiotap CHANNEL is not the current channel, and per-frame "
           "hopping is not ported";
  if (rq.rate.bw > static_cast<uint32_t>(_channel.ChannelWidth))
    return "wider than the channel the radio is on";
  if (rq.rate.mode == PHY_CCK && _channel.Channel > 14)
    return "CCK exists on 2.4 GHz only";
  return nullptr;
}

bool Mt7921Radio::send_packet(const uint8_t *packet, size_t length) {
  TxRequest rq;
  const size_t hdr = packet ? parse_radiotap(packet, length, rq) : 0;

  auto lock = lock_chip();
  if (!_chip || _lost.load())
    return refuse("the radio is not up");
  if (!hdr)
    return refuse("radiotap header malformed, or a rate this chip can't send");
  if (!rq.has_rate && _tx_mode && !rate_from_tx_mode(*_tx_mode, rq.rate))
    return refuse("the default TX mode is one this chip can't send");
  if (const char *why = unsendable(rq))
    return refuse(why);

  const uint8_t *frame = packet + hdr;
  const size_t len = length - hdr;
  if (!Chip::header_len(frame, len) || len > 1536)
    return refuse("not a whole data or management frame of up to 1536 bytes");
  TxOptions o;
  o.rate = rq.rate;
  o.power_offset = power_steps(_power_steps, rq.power_db);

  const int64_t end = now_us() + kSendWaitUs;
  while (!_chip->send(frame, len, o)) {
    const bool got = _chip->pump(); /* gives back what the chip has sent */
    if (now_us() > end) {
      _tx_stats.failed++;
      _tx_stats.last_was_timeout = true;
      _tx_stats.last_error_rc = -7; /* LIBUSB_ERROR_TIMEOUT, as elsewhere */
      _logger->warn("MT7921: no room for a frame within {} ms",
                    kSendWaitUs / 1000);
      return false;
    }
    if (got && !_waiting.load())
      continue;
    lock.unlock(); /* a full receive ring must not keep the others out */
    sleep_us(20);
    lock = lock_chip();
    if (const char *why = unsendable(rq)) /* stopped or retuned meanwhile */
      return refuse(why);
  }
  _tx_stats.submitted++;
  return true;
}

void Mt7921Radio::SetTxMode(const devourer::TxMode &mode) {
  Rate r;
  if (!rate_from_tx_mode(mode, r))
    _logger->warn("MT7921: SetTxMode with a rate this chip can't send: frames "
                  "without a rate of their own will be refused");
  auto lock = lock_chip();
  _tx_mode = mode;
}

void Mt7921Radio::ClearTxMode() {
  auto lock = lock_chip();
  _tx_mode.reset();
}

void Mt7921Radio::SetCcaMode(bool disabled) {
  if (disabled)
    _logger->warn("MT7921: carrier sense can't be turned off, it is not ported; "
                  "the chip keeps deferring to a busy channel");
}

int Mt7921Radio::SetTxPowerOffsetQdb(int qdb) {
  int steps = 0;
  const int applied = devourer::quantize_offset_qdb(qdb, GetTxPowerCaps(), &steps);
  auto lock = lock_chip();
  _power_steps = steps;
  _power_low = qdb < 2 * kPowerStepsMin;
  _power_high = qdb > 0;
  return applied;
}

void Mt7921Radio::SetTxPowerIndexOverride(int idx) {
  if (idx >= 0)
    _logger->error("MT7921: an absolute TX power ({}) can't be set; the level is "
                   "UNCHANGED. SetTxPowerOffsetQdb (demos: "
                   "DEVOURER_TX_PWR_OFFSET_QDB) lowers it", idx);
}

devourer::TxPowerCaps Mt7921Radio::GetTxPowerCaps() {
  devourer::TxPowerCaps c;
  c.supported = true;
  c.index_max = 0; /* no index: a trim on the firmware's own power table */
  c.step_qdb = 2;
  c.offset_min_qdb = 2 * kPowerStepsMin;
  c.offset_max_qdb = 0;
  return c;
}

devourer::TxPowerState Mt7921Radio::GetTxPowerState() {
  auto lock = lock_chip();
  devourer::TxPowerState s;
  s.valid = true;
  s.offset_steps = static_cast<int16_t>(_power_steps);
  s.offset_qdb = static_cast<int16_t>(2 * _power_steps);
  s.saturated_low = _power_low;
  s.saturated_high = _power_high;
  return s;
}

/* --- status ---------------------------------------------------------------- */

devourer::ThermalStatus Mt7921Radio::GetThermalStatus() {
  devourer::ThermalStatus s;
  auto lock = lock_chip();
  if (!_chip || _lost.load())
    return s;
  const int t = _chip->temperature();
  if (t < 0 || t > 200)
    return s;
  if (!_temp_known) {
    _temp_first = t;
    _temp_known = true;
  }
  s.raw = static_cast<uint8_t>(t);
  s.baseline = static_cast<uint8_t>(_temp_first);
  s.delta = (t - _temp_first) / 2;
  s.valid = true;
  return s;
}

devourer::TxStats Mt7921Radio::GetTxStats() {
  auto lock = lock_chip();
  devourer::TxStats s = _tx_stats;
  s.inflight = _bus ? static_cast<uint32_t>(_bus->frames_in_flight()) : 0;
  return s;
}

devourer::TxCaps Mt7921Radio::GetTxCaps() {
  return devourer::tx_caps_for_chains(2);
}

devourer::AdapterCaps Mt7921Radio::GetAdapterCaps() {
  devourer::AdapterCaps c;
  const bool k22 = _pci == PciChip::Mt7922;
  c.supported = true;
  c.chip_name = k22 ? "MT7922" : "MT7921";
  c.marketing_names = k22 ? "MT7922E/RZ616" : "MT7921E/RZ608";
  c.generation = devourer::ChipGeneration::Mt7921;
  c.variant = k22 ? "MT7922" : "MT7921";
  c.transport = "pcie";
  c.tx_chains = c.rx_chains = 2;
  c.tx = devourer::tx_caps_for_chains(2);
  c.txpwr = GetTxPowerCaps();
  c.bw_mask = devourer::bw_mask_for_generation(c.generation);
  c.tune_2g4 = {true, 2412, 2484};
  c.tune_5g = {true, 5180, 5885};
  /* Seen decoded: HT and VHT with LDPC, and reported as such. */
  c.ldpc_rx_ht = c.ldpc_rx_vht = c.ldpc_rx_flag = true;
  c.per_packet_txpower = true;
  c.per_pkt_txpwr_step_qdb = 2;
  c.per_pkt_txpwr_min_qdb = 2 * kPowerStepsMin;
  c.per_pkt_txpwr_max_qdb = 0;
  c.per_chain_rssi = true;
  c.hw_rx_timestamp = true;
  return c;
}

bool Mt7921Radio::GetPermanentMacAddress(uint8_t out[6]) {
  auto lock = lock_chip();
  if (!_chip)
    return false;
  const uint8_t *m = _chip->mac();
  uint8_t any = 0;
  for (int i = 0; i < 6; i++)
    any |= out[i] = m[i];
  return any != 0;
}

void Mt7921Radio::Stop() {
  StopRxLoop();
  _stopping.fetch_add(1);
  std::lock_guard<std::mutex> life(_life_mu);
  _stopping.fetch_sub(1);
  /* Frames handed over are still being sent: give the chip time for them. */
  for (int64_t end = now_us() + kDrainUs; now_us() < end; sleep_us(500)) {
    auto lock = lock_chip();
    if (!_bus || _lost.load() || !_bus->frames_in_flight())
      break;
  }
  _pump_stop = true;
  _waiting.fetch_add(1); /* for the pump: a busy sender has to let it in */
  if (_pump.joinable())
    _pump.join(); /* takes _mu: not under it */
  _waiting.fetch_sub(1);
  auto lock = lock_chip();
  StopRxLoop(); /* one that started since; a later one finds no chip */
  _chip.reset();
  _bus.reset(); /* DMA off, chip reset, vfio closed */
}
