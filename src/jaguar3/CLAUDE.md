# src/jaguar3/ — Jaguar3 (11ac gen3) working context

Deep per-generation facts for this subtree, loaded alongside the root
CLAUDE.md. Chips: rtl8822c (RTL8812CU/8822CU, chip-id `0x13`) and rtl8822e
(RTL8812EU/8822EU, chip-id `0x17`); the RTL8822CE (PCIe, `10ec:c822`) rides
the rtl8822c path through `PcieTransport` (see **PCIe** below).

## HAL layout

`RtlJaguar3Device`, `HalJaguar3` (power seq, table apply, 3-wire RF, bf_init,
efuse incl. 8822e OTP burst-mode), `HalmacJaguar3Fw`/`MacInit`,
`RadioManagementJaguar3` (channel/BW/per-path power, the `0x9b0`/`0x9b4`
narrowband dividers, RF18 encoding), strategy interfaces `Jaguar3Calibration`
→ `Halrf8822c`/`Halrf8822e` and `Jaguar3PhyTables` (its own
`PhyTableLoaderJaguar3`, separate from the Jaguar1/2 `PhyTableLoader`).

## Chip facts

- **Coex runtime thread** (`RtlJaguar3Device::coex_runtime_loop`, started in
  `InitWrite`): sustained 5 GHz TX needs it — without its ~2 s WiFi-only coex
  re-apply + FW heartbeats, the combo chip's coex firmware silences the
  antenna. It also drains C2H, so TX-only sessions still see `tx.report`.
  Opt-out: `tuning.j3_runtime_thread = false` (`DEVOURER_J3_RUNTIME=0`), for
  a host that owns bulk-IN itself. A TX-only session then gets no
  `tx.report`, no `pwr_track` and no coex/FW heartbeats. On PCIe the thread
  keeps only the heartbeat cadence: there is no single-shot bulk read, the
  BD ring is the one RX path and only `StartRxLoop` drains it — so a
  TX-only PCIe session sees no `tx.report` (run `DEVOURER_TX_WITH_RX=thread`
  for those, as on J1/J2).
- **PCIe TX queues**: DATA rides the BE ring there, as on USB with three
  bulk-OUT endpoints (`queue_eps`, `TxQueueMap.h`), so `tx.ac_lifetime_us` and
  `tx.be_fast_retry` reach it. `tests/pcie_8822ce_onair.sh` sends a probe
  request, which is management: for the BE ring set `DEVOURER_TX_QOS_DATA=1`.
- **PCIe (RTL8822CE)**: the 8822C's PCIe ring register map and BD geometry
  are the 8821C's, so `PcieDma88xx` carries it unchanged and the port is
  HAL gates keyed on `is_usb()` (rtw88 v6.12 `rtw8822c.c`/`pci.c` are the
  reference; the vendor drop ships no 8822CE PCIe HAL): `hci_setup()` right
  before `pre_init_system_cfg` (the power sequence resets the TRX DMA, the
  DLFW rsvd-page path needs the BCN ring); `kPwrOn/Off8822cPcie` tables
  (PCI rows: `0x75[0]` toggled around the `0x06[1]` poll, `0x74[5]`,
  `0x71[4]`, the `0x62/0x61` dance; off: `0x92=0x20`, `0x93=0x04`,
  `0x05[2]`) with the `PFM_WOWL` poll-retry; `0x74[8]` + `0x75[0]` pre-set
  instead of the USB-page `0xFE5B` write; no `init_usb_cfg`, no
  `BLK_DESC_NUM`; MGQ → EXQ with 64 extra-queue pages (64/64/64/64/1);
  `pcie_link_cfg` = DBI `CLKDLY_CTRL(0x725)=0` before the first power-on
  (rtw88's probe-time link cfg; the 8822C has no MDIO PHY table) and
  `pcie_intf_cfg` = cut≥D `HCI_MIX_CFG[26]` once the chip version is read; EFUSE MAC at logical `0x120`
  (`rtw8822ce_efuse`) vs `0x157` on USB. Management goes
  to the MGMT ring (QSEL 0x12), data to BE's (above). `Stop()` pauses the RX DMA
  before it clears CR (`pause_rx_dma`): without it, stops right after a heavy
  C2H stream gave malformed TLPs (65 of 280 on one Steam Deck, 0 of 300 with
  it; stopped while still streaming, 0 of 65, where one try without it hung the
  chip; an out-of-tree streamer, no-IOMMU mode, not tried through vfio).
  Ordinary monitor RX at about 5 Mbit/s gave none in 100 stops without it: the
  RX DMA is rarely busy then. Completion timeout stays enabled (rtw88
  disables it on the 8821C only). Measured on one z890p unit (cut D, RFE 1)
  vs a USB RTL8812AU witness, 6M, 10,000 frames/cell
  (`tests/pcie_8822ce_onair.sh`): ch36 usb→pcie 99.1%, pcie→usb 99.8%; ch6
  89.0% / 85.6%. FastRetune hop over 36/40/44 (and 1/6/11) with the witness
  parked on each channel in turn delivers 33.4 / 33.4 / 32.8% (31.9 / 29.0 /
  30.9%) — the one-third split a three-channel hop should give, so the hop
  lands and returns on every channel; `tests/pcie_rx_smoke.py` 858/949
  ambient beacons on ch6/ch36, 0 CRC fails; `tests/pcie_teardown_asan.sh`
  RX and TX sessions exit clean, 0 DMAR faults. One pair, one rate, one
  unit: no throughput bench, and the ch6 figures sit under the 90% the
  acceptance criterion names — both directions drop the same ~10 points
  from ch36, the witness-TX one included, so that is the busy 2.4 GHz
  channel, not the card. The USB Jaguar3 path after the `is_usb()` gates
  was checked on the main bench's RTL8812EU as devourer RX DUT (8934 hits
  vs an 8822BU TX, ch36); that module cannot serve as the USB TX side
  (first frame airs, then the bus drops — identical on master). The card logs AER correctable
  replay-timer timeouts in bursts of 10 every 5 s whenever powered — the
  same under rtw88 with the interface down, zero on the idle vfio-held link —
  so it is a board/link property, not a bring-up regression; the harness
  brackets it per cell (`aer_delta`).
- **5/10 MHz narrowband**: the re-clock lives in the `0x9b0`/`0x9b4`
  dividers (vs the `0x8ac` block the Jaguar1/2 chips share). 80 MHz works,
  incl. a 40-in-80 frame via TX-descriptor DATA_SC. See `docs/narrowband.md`.
- **5 MHz at 5 GHz is CFO-limited**: at the factory trims an RTL8812CU heard
  about half of an RTL8822CE's starts. `tuning.cfo_track` trims the receiver's
  crystal (`0x1040[23:17]` and `[16:10]`; EFUSE 0xB9) from a thread of its own;
  a register write from the RX callback never reaches a USB chip. The register
  outlives a bring-up, so the bring-up writes the EFUSE code (0x3F where 0xB9
  is blank; nothing then on an 8822C with Bluetooth) where `tuning.xtal_cap` is
  unset (`load_xtal_cap`), as the vendor's init does; after a power cycle it
  read that code on both cards looked at.
- halrf calibration: DACK/IQK/TXGAPK/thermal tracking.
- **RX DC calibration (8822C)**: RF 0x92[0], pulsed once more as the last
  calibration of a bring-up (`Halrf8822c::rx_dc_calibrate`), at the lowest gain.
  The pulse in the radio tables alone left about 1 bring-up in 20 with one RX
  path that triggers falsely (500 to 2000 a second) and misses frames until the
  next bring-up; why is not established. A pulse at high gain beside a strong
  sender causes the same. Channel changes do not run it again. The 8822E's own
  (`halrf_rx_dck_8822e`) is not ported.
- **40 MHz inject needs two things.** (1) 8822C only: DISDATAFB=1 on
  40/80 MHz inject descriptors (`fill_data_tx_desc_8822c`, so those frames
  have no fw retry ladder; 20 MHz frames keep it — the 8822E flies 40 MHz
  with 0). (2) Both dies: a DIG floor at 40/80 MHz
  (`DeviceConfig::Tuning::wide_tx_igi_floor`, default 0x35, armed only by the
  session's own wide TX). Missing either one, the first 40 MHz frame never
  airs and the TX FIFO fills — the floor half only on quiet channels, which
  is why a busy bench channel hides it. The floor's edge is **per unit**
  (0x24 on one 8812CU, above 0x2c on another; one 8812EU never stalls, a
  second needs it) and per channel on one unit (0x1f vs 0x1c), so a passing
  unit says nothing about the next; the default is the lowest value
  measured to clear all four, and on one 8812EU it costs at least ~12 dB of
  weak-frame RX sensitivity (a floor just above that unit's edge: 0-4 dB).
  `SetWideTxIgiFloor` moves it at run time.
  80 MHz and 2.4 GHz HT40 are open. Mechanism, per-unit table and the dead
  ends: `docs/experiments/8822c-ht40-tx-stall.md`.
- **Firmware channel switch** (H2C 0x1D via `fastretune_fw`, both dies): the
  fw-switch H2C must ride `HalJaguar3::send_h2c_raw`'s HMEBOX box counter —
  the coex runtime thread shares it (both callers hold `_reg_mu`); a second
  counter would corrupt the mailbox rotation. So does writing over a box the
  firmware has not read, or a counter that is not back at 0 after a firmware
  download: every later H2C is then lost. One RTL8812CU takes about 100 ms over
  the bring-up's `0x60`, so a hop right after `InitWrite` filled all four boxes;
  one RTL8822CE took it at once. A switch can also be late (up to 43 ms for the
  first few of a session on that RTL8812CU, now and then up to 107 ms on the
  RTL8822CE hopping every 10 ms): never retune over one before the firmware has
  read its boxes and had time to land it, or it lands on top. After a failed
  mailbox write that may have arrived (`_h2c_unsure`) no switch is sent until the
  next bring-up; hops take the full path. `H2cReinitCheck` checks the rest of
  this on an adapter. On the
  8822C the fw and sw
  fast paths tie on-air (~2.3 ms — RF settle dominates); the fw win is ~3×
  lower per-hop host/USB cost, plus ~2.6 ms cross-band. 8822E spur channels
  decline every fast path, fw included.
- `DEVOURER_TX_WITH_RX=thread` must be set **before** `InitWrite` — the
  bring-up keeps the RX filters open; retrofitting RX later is unreliable.
- The rtl8822e's hardware-bisected constraints (DPDT/pin-mux front end,
  single-path 1SS TX, spur channels, LCK, the 2.4 GHz TX kernel-parity
  limitation) live in `docs/8822e-quirks.md`.
- **PROTOCOL_EN must be set before the LLT init.** halmac writes
  `MAC_TRX_ENABLE = 0xFF` to `REG_CR` just before the auto-LLT init; this port
  wrote the DMA-only `0x0F`. Without PROTOCOL_EN (bit 4) at that moment the
  TX page allocator never terminates the data ring at `rsvd_boundary`: a
  sustained load runs into the reserved region and overwrites the beacon
  page, and the next TBTT latches `TXDMA_STATUS` `BIT_TXPKTBUF_REQ_ERR` - TX
  dead for the life of the process. Bisected on an 8812CU: `0x1F` (DMA +
  PROTOCOL) clean; `0x2F` (+SCHEDULE) and `0xCF` (+MACTX/MACRX) fault. The
  later full-CR write (`0x06FF`) is too late. The code uses the vendor's full
  `0xFF`; the 8822E was fixed with it (its `0x0F` control faulted at 172
  frames, `0xFF` ran 4000/4000) and not bisected. With it the hardware
  writes `LLT[rsvd_boundary - 1] = 0` itself by the end of a run past one
  traversal; the LLT reads `0x792` at init either way (8822C and 8822E, and
  the vendor driver's chip too), so an init-time LLT read proves nothing -
  inject past a wrap with a beacon armed (the `txdemo`
  `DEVOURER_TX_BEACON_TU` command in `docs/jaguar3-tx-ring.md` - it needs
  data-sized frames and the RX thread) and read it after
  (`IRtlRadio::ReadPacketBuffer`, sel 1). Found by diffing the vendor's
  usbmon register writes against ours from the TRX enable to the LLT init:
  `REG_CR` was the one difference. Plain injection never showed it - no
  beacon engine reads the page. `GENERAL_INFO`/`PHYDM_INFO` H2C packets were
  ruled out as the mechanism (sent byte-exact, consumed by the firmware, no
  effect on the LLT).
  Record: `docs/jaguar3-tx-ring.md`.
- **The TBTT hold time is zero unless a beacon is armed** (`init_edca_cfg`
  writes the vendor's setup time alone; `StartBeacon` puts the vendor's hold
  time for the bring-up bandwidth into `REG_TBTT_PROHIBIT` [19:8],
  `disable_beacon_locked` zeroes it). The beacon function is on from bring-up
  at the reset 100 TU, and with a hold time the MAC withholds every queue
  for that long after each TBTT, beacon or none. An 8812CU flooding 48M at
  zero gap, vendor word against zero, 78 pauses 102 ms apart each time with
  the vendor word and none without:

  | bring-up | vendor hold | pause | airtime lost | frames/s, before -> after |
  |---|---|---|---|---|
  | 20 MHz | 3.2 ms | 3.25-3.5 ms | 3.4% | 3000 -> 3080-3095 |
  | 10 MHz | 6.4 ms | 6.5-7 ms | 6.8% | 1498 -> 1596 |
  | 5 MHz | 12.8 ms | 13-13.75 ms | 13.2% | 713 -> 810 |

  SDR throughput at MCS7/20 moved 50.3 -> 51.6 (ch 36) and 50.9 -> 52.5 Mbps
  (ch 149) and not on a busy ch 6 (43.3 -> 42.7), one read each, with the
  adapter on a USB 2 hub. The README row is that read and a second with
  the change (45.1 / 51.4 / 51.9 on ch 6 / 36 / 149). An earlier
  65 / 60 / 60 for this adapter was not reproduced: carrier sense off
  (`DEVOURER_DIS_CCA=1`) reads 55.2 / 52.8 / 52.6, which moves the busy
  ch 6 and nothing on 5 GHz, and a USB 3 port was not tried. With a beacon armed the register is what it was:
  on the same 8812CU the payload-update cell at 20, 10 and 5 MHz bring-ups
  (`NB_BW` on `tests/beacon_update_check.sh`; 30/30 updates and no beacon
  lost each), five fine steers, and a hardware-beacon `timesync` master
  (slaves locked at 0.3 and 1.8 us RMS) ran with the change, and so did
  the station cell's downlink half (`tests/realtek_station_onair.sh`, 4 of 4
  verdicts). The 8822E and
  the PCIe 8822CE ride the same code and are unmeasured.
- **Data frames leave the HIGH queue.** The QSEL order, the queue ->
  endpoint map and its endpoint-count rule are `TxQueueMap.h`'s contract;
  the send-path split and the `DEVOURER_TX_EP` override are
  `RtlJaguar3Device.h`'s (`peek_tx_qsel`, `tx_ep_for_qsel`); which frames
  A-MPDU applies to is `src/AmpduMode.h`'s. Measured, on an 8812CU (bulk-OUT
  HIGH 0x05, NORMAL 0x06, LOW 0x08): QSEL and endpoint must agree - moving
  QSEL alone changed nothing (HIGH still drained 64 -> 0); the endpoint alone
  was not run (a reviewer predicted `TXDMA_STATUS`'s `EP_QSEL_DIFF` bit).
  2026-09-27: `DEVOURER_TX_EP=0x06` put every send on EP 6 with 0 failed; the
  aggregated path (`DEVOURER_TX_BATCH=4` + `DEVOURER_TX_USB_AGG=4`) and
  A-MPDU over QoS data ran with 0 failed. Unmeasured: 1-, 2- and 4-endpoint
  parts.
- **AC lifetime and BE fast retry** (`DeviceConfig::Tx::ac_lifetime_us`,
  `be_fast_retry`, `src/AcTxQueue.h`) are applied in `InitWrite` on both
  parts. DATA already rides BE here with three bulk-OUT endpoints
  (`TxQueueMap.h`), so `data_on_be` adds nothing. Measured 2026-11-22, one
  unit each sending to an MT7612U, ch 100, near field, against stock master.
  A peer that never ACKs (500 fps of 1400 B at MCS4, retry 16): delivered
  age max 7.4 s (8812EU) and 7.0 s (8812CU) stock and still growing, 68.7 /
  68.8 ms at `ac_lifetime_us=68000`, 20.9 / 20.8 ms at 20000. Saturated MCS2
  steady state: 8812EU 13.6 Mbit/s stock against 12.0-12.3 with the knobs,
  8812CU 11.6-12.2 against 10.6-10.9.

## Bring-up cost and the pipelined register writes

`InitWrite` is ~14k USB register transfers and nothing else. The stage
timing shows it: `init.timing` events under the `j3hal.*` (HAL bring-up)
and `j3init.*` (`InitWrite`) scopes, field schema in `src/InitTimer.h` /
`docs/logging.md`; `bench_init.py` parses them but reports only `ms`. The
batching contract itself — ordering, what waits, single-threadedness,
failure propagation — is documented once, at `ITransport::write_batch_begin`
(`src/Transport.h`) and in `UsbTransport`; this file carries only how
Jaguar3 uses it:

- `InitWrite` runs its whole bring-up inside one `WriteBatchScope`
  (`RtlJaguar3Device.cpp`), ended before the coex thread starts because that
  thread shares the transport. A queued write that completed failed or
  short fails the batch close, and `InitWrite` throws there rather than
  start the coex thread over an incompletely programmed chip. `Init`
  (RX-only) opens no batch yet — not measured on a ground-station card.
- Every settle delay drains the queue first, µs ones included, on both
  dies: the `write_bb` / `rf_writer` table delay markers, `delay_us` and
  `delay_ms` on `Halrf8822c` and `Halrf8822e`, the efuse power-cut. A settle
  that sleeps while its writes are still queued is no settle; the drain is
  free on an empty queue and bounded by its depth otherwise.
- Measured: 1.30 → 0.65 s warm, 2.04 → ~0.7 s cold on one drone-side
  8812EU (ssc338q host). The transfer-count reduction is deterministic; the
  wall-clock figure is one unit, one host.

The RF radio-table load is write-only: bits [31:20] of the direct window
(`0x3c00`/`0x4c00 + addr*4`) are not storage, so the vendor's `MASK20BITS`
read-modify-write preserved nothing at the price of a synchronous read per
entry. Scope of that claim (`tests/j3_rf_window_readback.sh`): every one of
the 512 window words (both paths) poked with the high 12 bits set read back
0, on one 8812CU and one 8812EU; the post-bring-up histogram (all 512 words
0) is only a control, since the write-only load itself clears those bits.

## TX power

Both dies drive the SAME TXAGC block (`set_tx_power_ref` is the port of
`rtw8822c_set_write_tx_power_ref`): per-path references at
`0x18e8`/`0x41e8[16:10]` (OFDM/HT/VHT) and `0x18a0`/`0x41a0[22:16]` (CCK),
plus a per-rate DIFF table at `0x3a00 + (hw_rate & 0xfc)` — 4 rates per dword,
7-bit two's-complement, so `[-64, 63]`. Every TXAGC write must be preceded by
clearing the `0x1c90[15]` gate. The diff table is offset-invariant (an offset
shifts the reference; the shape rides on top), so a runtime offset step is ~8
register writes instead of 8 + 32.

The one real divergence is the *default shape*: the **E** derives per-path
references from the efuse power-by-rate table and walks `phy_reg_pg` for the
diffs; the **C** takes per-path 5 GHz references from the efuse too (`TxPwrPg8822c.h`,
the vendor's MCS7 HT20 index before its regulatory limit), 6 dB under it, and one
level for every rate. The 6 dB rest on one RTL8822CE on ch165, where two receivers
got no MCS5 frame at the full index, 12 and 26 % 3 dB under it, and 99 and 51 % at
6 dB; one RTL8812CU lost nothing extra at the full index (ch36 and ch165, one
receiver close by) and gives the 6 dB up. That the missing DPK is the cause is an
inference, not measured. On 2.4 GHz, or without a programmed table, both paths get the flat
`JAGUAR3_TXPWR_REF_BASE_8822C`. A caller table (`SetTxPowerRateDiffs`) replaces
that shape on either die. Note the 2SS consequence on the 2T2R C: the caller
struct describes the 1SS ladder only, so MCS8..15 stay at the reference while
MCS0..7 carries the caller's shape.

**8822C TX trims and antenna map.** Applied at every bring-up; the 8822E has its
own (`config_pa_bias_8822e`, `config_channel_8822e`).

- `Trim8822c.h`: gain trim and PA bias of the chip, from the end of the physical
  EFUSE. The packed logical map does not hold them.
- `config_tx_path_8822c`: the BB table sends both streams of an STBC frame from
  path A. Two streams go to both antennas now, one stream stays on path A.
- `get_cfir` left `0x1b20[31:30]` at 3 after the IQK, where rtw88 has 0. No
  effect measured on its own.

Measured on one RTL8822CE, MCS7 with STBC, 20 MHz, each frame once, medians of
two receivers. Share received at the default index / 1.5 dB / 3 dB over it:

| | before | after |
|---|---|---|
| ch161 | 91, 97 / 89, 96 / 0, 3 % | 89, 96 / 87, 95 / 83, 92 % |
| ch36 | 98, 90 / 76, 70 / 0, 0 % | 98, 92 / 97, 91 / 57, 77 % |
| ch48 | 97, 91 / 1, 3 / 0, 0 % | 97, 86 / 94, 79 / 77, 53 % |

An STBC frame is stronger at the same index: 5 and 8 dB as received on ch36, 10
and 7 on ch48, 3 and 1 on ch161. An RTL8812CU (one receiver) kept 95 % or more
before and after on ch36, ch48 and ch161 up to 4.5 dB over the default; at 6 dB
over it, ch161 went from 62 to 80 %. Its frames got 5 to 12 dB stronger.

`GetTxPowerState` reads the references back from the chip (`hw_readback=true`),
but the diff half is the software copy — `0x3a00` is not read back.

## Per-packet TX power

The descriptor `TXPWR_OFSET_TYPE` is a bank *selector*: types 2/3 pick two
programmable 7-bit-signed power-index offsets in BB `0x1e70[31:16]`
(~1 dB/step, `DEVOURER_TXPKT_STEP_QDB` recalibrates), LRU-managed by
`SetTxPacketPowerOffsetQdb` (`TxPktPwrBanks.h`) — the banks reset *disabled*
at BB-table load, so the descriptor field alone is inert until programmed
(types 0/1 = per-STA BB-RAM by descriptor MACID, left as the 0 dB baseline).
On-air-validated on 8822CU + 8822EU, sticky across
`SetMonitorChannel`/`FastRetune`; the E compresses deep cuts (≈−6 dB floor,
same TSSI reshape as its offset slope).

## CCX energy sensing (`clm` / `nhm_env`)

**`Stop()` forgets any armed busy window** — the rule, and the residual it
does not close, are at `IRadio::ArmChannelBusy`, the one declaration site
where they can be kept true. What is specific to this die:

Measured on an RTL8812CU with the reset removed: arm, `Stop()`, retune, read
reports `spoil=retuned`; with it, `spoil=none` and no reading (`Stop()` runs
`rtw_hal_deinit()`). The reset sits OUTSIDE `_reg_mu`, unlike the RTL8733B's,
and deliberately: `Stop()` joins the coex thread, and that thread takes
`_reg_mu`, so holding it across the join would deadlock. The coex loop never
takes the CCX lock, which is what makes this ordering safe.

**An armed busy window (`ArmChannelBusy`) is DESTROYED by an NHM read on this
map.** Measured on an RTL8812CU: a clean 240 ms window read 60.4-61.6% under
load, while the same window with one `GetRxEnergy(with_nhm=true)` mid-way came
back as the 2 ms re-arm (311-326 of 62500 ticks). The 11AC families survive the
same intrusion and merely read 3-4 points high, so this is the generation where
the shared-engine rule is not optional. `GetRxQuality()` takes that NHM read,
which makes the trap easy to spring from a caller that never touches the busy
API.

`GetRxEnergy(with_nhm=true)` runs the shared CCX window (`src/NhmReader.h`) on
the JGR3 register map (CLM period is the low half of `0x1e40`, trigger
`0x1e60[0]`, ready+result `0x2d88`); on-air validated on an RTL8812CU, ch100.

This is the generation where `nhm_env` works as intended, because
`PhydmRuntimeJaguar3.cpp` clamps DIG to `DIG_MIN_COVERAGE 0x1e` …
`DIG_MAX_OF_MIN_COVERAGE 0x22` — four steps — so the gain reference barely
moves and the histogram mass is free to march up under an interferer (the
numbers below are 20 MHz; at 40/80 MHz on a device that has transmitted a
wide frame the clamp sits at `wide_tx_igi_floor`, default 0x35 — 19+ steps
higher — and no `nhm_env` figure has been taken there). Against a
5 MHz non-802.11 carrier on a traffic-free channel: 0 frames decoded, `clm` 6,
`nhm_env` 56, against a quiet 0/0/0; 802.11 traffic at MCS1 read 606 frames /
15 / 15. The discriminator is the ratio — `nhm_env`/`clm` ≈ 1 under 802.11, ≈ 9
under the carrier. Note `fa_ofdm` moved 0 → 1776 on that same arm and remains
the more sensitive counter, and that the magnitudes are session-specific (an
earlier run of the same arms read 34 / 98 with `fa_ofdm` 2926 — a stronger
carrier at the receiver for the same SDR gain). Compare arms within one
session.

In a **TX session** with a 300 ms quiet window the counters are alive (clean
0/0/0, carrier `clm` 5 / `fa` 1118 / `cca` 1122) — on the same 8812CU and code
path that previously read *inert* with 4–20 ms windows, so window length rather
than generation is the live variable in that older result.

## Busy-airtime NHM (`ArmNhmBusy` / `ReadNhmBusy`)

The contract is at `IRtlRadio::ArmNhmBusy` and `NhmBusy` (`src/RxSense.h`).
This die's recipe: cfg 0x3 (inc_cca ON so 802.11 frames count, inc_tx OFF),
levels fixed to `nf::kNhmAbsThDbm`, composed as full dwords in
`NhmBusyMath.h` from one read of `0x1e40`/`0x1e5c`/`0x1e60` and written as
plain 32-bit writes; result in `0x2d40..0x2d4c`. On-air numbers and the
comparison with CLM / `fa_ofdm` / `nhm_env`: `docs/rx-spectrum-sensing.md`
"Busy airtime above a fixed level".

- **Recipe cache.** Holds the composed `0x1e40`/`0x1e60` dwords, which the
  CLM busy window shares; cleared by `with_ccx` (a CLM arm), by
  `GetRxEnergy(with_nhm)` — including via `GetRxQuality()` —, by
  `SetMonitorChannel`, `FastSetBandwidth`, `Stop`, `Init` and `InitWrite`.
  It survives `FastRetune` (the hop does not touch `0x1e40`/`0x1e60`), but a
  window armed before the hop reads back invalid rather than as a blend of
  two channels. `Stop` does not clear `_brought_up`, so an arm issued after
  it still succeeds — the residual described at `IRadio::ArmChannelBusy`.
  The cache and the armed flag are guarded by `busy_window_mutex()`.
- **The tick follows the baseband clock**: 4 us at 20 MHz and wider, 8 us at
  10 MHz, 16 us at 5 MHz (`phydm_nhm_set` shifts its period the same way).
  The arm converts the caller's microseconds with the live width
  (`nhm_period_for_us`) and returns what it armed; a 4 us period at 10/5 MHz
  ran 2×/4× long and every window read not-ready. `FastSetBandwidth` drops
  the cache, since the period it holds is in the old tick.
- **The FA/CCA counter reset does not touch it.** phydm's "reset all
  counter" (`0x1eb4[25]`, pulsed by `GetRxEnergy` and the coex thread's ~2 s
  `fa_stats` tick) leaves an in-flight window intact. Measured on one
  8812EU, 5 GHz ch 144, against a 100/100 ms square-wave jam with 200 ms
  windows: windows pulsed 150 ms in read 48.3 % busy, sd 0.4 over 200 —
  identical to unpulsed ones (sd 0.5) — where 50 ms windows on the same jam
  spread 0–97 % (sd 39.5), so a window cleared to its last 50 ms could not
  have hidden. One unit, one channel; 2.4 GHz and the 8822C not checked.
- **It spoils an armed CLM window** through the same `busy_window_note_nhm_read`
  `GetRxEnergy(with_nhm)` uses (see "CCX energy sensing" above for why this
  map destroys rather than biases the window).
- **One full bucket is ambiguous.** An absolute-threshold NHM window on two
  8812EU units sometimes binned a stuck BB power estimate — 241-255 of 255
  samples in one bucket near -85 dBm, for seconds after bring-up and most of
  a 2.4 GHz session — and a constant-envelope emitter (analog FM video)
  produces the same shape, measured on 5 GHz. `ReadNhmBusy` rejects neither;
  a caller that filters on the peak bucket loses that emitter. A third
  8812EU did not reproduce the stuck estimate in one 24 s ch 6 run (0 of 46
  windows).
- **The estimator floor moves with IGI.** At IGI 0x35 (the 40/80 MHz
  `wide_tx_igi_floor`) a quiet channel reads in the -86…-83 dBm bucket instead
  of -98…-89, so edges below about -86 dBm carry no information there.
