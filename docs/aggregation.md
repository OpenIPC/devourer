# Packet aggregation, TX reports, and the hardware ACK/BlockAck responder

devourer's TX path supports three independent, separable capabilities:

1. **USB TX aggregation** — many `[txdesc][frame]` blocks per bulk-OUT URB
   (host↔chip transport only, no on-air change).
2. **Per-frame TX-status reports** — the firmware's CCX report per
   transmission (delivered / retry count / queue time / final rate).
3. **802.11 A-MPDU formation** — the MAC aggregating co-queued frames into one
   PPDU (the air-time amortization), via `SetAmpduMode`: +30% goodput at
   MCS7/20 on the HalMAC generations, more at higher rates, given a deep TX
   feed. (This is a *goodput* gain — delivered payload — not a channel-occupancy
   one; see the note under the A-MPDU section.)

A fourth capability — the hardware **ACK/BlockAck responder** — makes a monitor
radio auto-acknowledge frames addressed to it, which turns both single-frame
and A-MPDU unicast into reliable (hardware-ARQ) links.

## USB TX aggregation (`send_packets`)

`IRadio::send_packets(TxPacketView*, n)` + `DeviceConfig tx.usb_agg_max`
(env `DEVOURER_TX_USB_AGG`, default 0 = off → per-frame loop, byte-identical
descriptors). Packing rules live in `src/TxAggPlan.h` (pure math, ctest'd):
blocks 8-byte aligned, the FIRST descriptor carries the block count
(dword7[31:24]: `USB_TXAGG_NUM` Jaguar1 / `DMA_TXAGG_NUM` HalMAC — inside the
checksummed span, so agg-num is set before the checksum), and the URB total
never lands on an exact bulk-MPS multiple (the sync bulk path has no ZLP).
A single frame gets the same treatment on Jaguar2/3, whether the knob is off
or a plan holds only one frame: when descriptor + frame is an exact bulk-MPS
multiple, `single_block_pkt_offset` sets PKT_OFFSET = 1 (8 bytes of pad), as
the vendor drivers do. Without it the chip neither airs nor reports that
frame. Its descriptor then differs from the default in PKT_OFFSET and in the
descriptor checksum, which covers that field. The RTL8733B applies the same
rule; a Jaguar3 block built for a shared URB and then sent alone is re-padded
off the multiple (`repad_tx_block_8822c`). Kestrel has no pad field to use and
ends such a transfer with a zero-length packet instead
(`ITransport::set_tx_sync_zlp`), as its vendor drivers do on every TX URB.
`tests/tx_bulk_boundary_onair.sh` sends every frame at one length and compares
boundary lengths against a control.

Per-family hardware rules:

- **HalMAC 88xx (8822B/8821C/8822C/8822E)**: at most **3 descriptors per bulk
  transfer** (mainline rtw88 `usb_tx_agg_desc_num` / halmac `BLK_DESC_NUM`) —
  the library clamps. Layout is rtw88-parity: no first-block reserve; the
  8-byte PKT_OFFSET shim is inserted only to escape a bulk-boundary total.
- **RTL8733B (HALMAC 87xx)**: the same 3-descriptor HalMAC rule and the same
  no-reserve layout, with a 40-byte descriptor. Two things differ from the
  88xx siblings. `DMA_TXAGG_NUM` sits at the same `dword7[31:24]`, but this
  family's checksum is folded *inside* `fill_tx_desc_8733b`, so the count is
  built in rather than patched on and re-checksummed — byte `0x1f` is inside
  the checksummed span (the fold skips only `0x1c-0x1d`), so writing it after
  the checksum yields a descriptor the chip rejects. And `BLK_DESC_NUM = 3`
  was already programmed by MAC init before this knob existed, so no
  bring-up change was needed to enable it.
  **This is the family where batching actually pays.** On the CV610 craft one
  bulk-OUT submission costs ~248 µs of CPU against ~22 µs on x86, and ~87% of
  that is the kernel USB submit/completion path — so packing 3:1 measured
  **248 → 148 µs per frame, 43.0% → 26.7% of one core at ~1750 fps**, with
  the frame rate unchanged. On x86 the same A/B moves 21.5 → 10.6 µs. Where
  the host is small, this knob is worth roughly ten points of a core.
- **Jaguar1 (8812A/8811A/8821A/8814A)**: vendor-parity — the first block
  carries the 8-byte PKT_OFFSET reserve (dropped at a boundary total), and the
  OQT guard caps descriptor STARTS per bulk window (8812A = 1, 8814A = 3,
  8821A = 6). With the knob on, bring-up programs the kernel's TDECTRL
  block-desc count to match.

A multi-frame sync URB is flow-controlled by the chip (~ms scale between URB
acceptances under a sustained flood), so batching removes per-frame host/USB
overhead rather than raising the flood ceiling — at MCS7 the air is the
bottleneck either way. `tests/txagg_bench.sh` is the single-vs-batch A/B
(8822BU → 8812CU, MCS7, 1026-byte MPDUs): batched URBs deliver every frame
distinctly.

Benchmarking note: to measure aggregation by TXing "identical" frames, stamp
EVERY frame uniquely (txdemo batch mode writes a per-frame counter at MPDU
bytes 26-29). A single shared buffer per batch makes every reception look like
the same frame, which is byte-for-byte indistinguishable from the chip
re-airing one frame N times.

## TX-status reports (`tx.report`)

`DeviceConfig tx.report` (env `DEVOURER_TX_REPORT`, value = sampling divisor
N) sets `SPE_RPT` in every Nth data descriptor — 1 = every frame; above
~1.25 k fps sample with N ≥ fps/1300 or the fw's ~1.3 k reports/s CCX
emission ceiling collapses coverage (docs/scheduled-mac.md). The firmware
answers each requested transmission with a CCX report,
decoded at the C2H RX sites into `tx.report` events (`src/TxReport.h`): `state`
(0 = delivered/completed, 1 = retry-drop), `retries` (hardware
retransmissions), `queue_time_raw`, `final_rate`, `bmc`. HalMAC reports echo
the descriptor SW_DEFINE low byte — the devices stamp a rotating 8-bit `tag`
for per-frame correlation. Jaguar1 uses the 6-byte 8812 format (queue time in
256 µs units; the 8814A firmware layout differs and is left to the examples/rx
best-effort decode). Jaguar3 TX-only sessions get reports via the coex thread's
C2H drain; TX+RX sessions via the RX loop.

This is the TX-side link sensor: retry counts feed adaptive rate/power the way
RSSI/EVM feed the RX side. The measured per-generation contract — which
generations close the hardware-ACK loop as soliciting TX, and the report
coverage a reliability layer can count on — is in
[scheduled-mac.md](scheduled-mac.md).

## A-MPDU (`SetAmpduMode`)

`IRadio::SetAmpduMode(AmpduMode)` / `ClearAmpduMode()` / `GetAmpduMode()`
(env `DEVOURER_TX_AMPDU_MODE="tid/maxnum[/density[/noack[/maxtime_hex]]]"`,
`src/AmpduMode.h`, all generations) configure A-MPDU TX in one call: it marks
every data frame aggregatable (data QSEL + AGG_EN + MAX_AGG_NUM +
AMPDU_DENSITY + retry-limit) AND programs the MAC pacing registers live. The
struct defaults are the tuned values, so the minimal spec `0/16` (TID 0,
16 MPDUs) means density 7, no-ack, max_time 0x20, burst-mode cleared. Off keeps
every TX byte-identical.

The caller supplies the frame shape (QoS-Data on the mode's TID — txdemo
`DEVOURER_TX_QOS_DATA`) and, critically, a **deep TX feed**: `send_packets`
with enough frames in flight, or txdemo `DEVOURER_TX_THREADS=N` (N parallel
senders; ~4 saturates). A shallow feed leaves the MAC SIFS-bursting
single-MPDU aggregates — the descriptor says "aggregatable" but there is
nothing co-queued to aggregate with.

Two lower-level per-field knobs compose on top for register experimentation,
applied AFTER the mode in the descriptor: `DEVOURER_TX_QSEL=<0..7|0x12>` (raw
QSEL) and `DEVOURER_TX_AMPDU="max[/density[/rty]]"` (raw AGG fields). The RX
side surfaces `paggr` (rx-desc "inside an aggregate") and `ppdu_cnt` in
`rx_pkt_attrib` + the rxdemo `rx.frame`/`rx.txhit` events.
`tests/ampdu_spike.sh` sweeps the aggregation-condition matrix,
`tests/ampdu_pacing_sweep.sh` the pacing registers, `tests/ampdu_onair_ab.sh`
the SDR A/B.

Hardware behaviour (8822BU TX, monitor-inject USE_RATE frames; SDR duty is the
airtime ground truth):

- The MAC aggregates host-pushed frames on a **data queue** (QoS-Data TID0 +
  AGG_EN), broadcast RA included; the aggregation engine renumbers subframe
  seqs consecutively. The **MGMT queue (0x12, the monitor-inject default)
  never aggregates** — AGG_EN there wedges the queue.
- QoS No-Ack ack-policy does **not** stop aggregate retransmission: without a
  per-frame retry limit the MAC re-airs each aggregate to the retry limit
  waiting for a BlockAck (92% wasted re-airings when no responder exists).
  `no_ack` = retry-limit 0 airs each aggregate once (FEC covers loss, not ARQ)
  — the broadcast flavor.
- **Pacing registers** (programmed by `SetAmpduMode`): the aggregate-fill
  timer `REG_AMPDU_MAX_TIME` (0x0455 HalMAC, **0x0456 Jaguar1**) — the
  bring-up value 0x70 paces launches at ~3 ms, `0x20` paces at ~0.8 ms, and
  values ≤ 0x08 disable aggregation (a cliff, not a dial). The burst-mode gate
  `REG_SW_AMPDU_BURST_MODE_CTRL` (0x04BC BIT6, set by halmac/8814A bring-up)
  cleared is worth ~+40%. `AMPDU_DENSITY` wants 7 (a permissive inter-MPDU
  spacing forms better aggregates; density 0 measures ~10% slower).
- **Feed depth is half the win**: a shallow sync-URB feed SIFS-bursts
  single-MPDU aggregates; `DEVOURER_TX_THREADS=N` (N URBs in flight) restores
  multi-MPDU amortization, saturating at ~4. This works on the HalMAC
  generations (J2/J3), whose TX path is synchronous bulk (each sender thread
  blocks on its own transfer). **Jaguar1 uses the fire-and-forget async TX
  path, which does not parallelize** — a multi-thread feed collapses its
  throughput (8812AU 55 → 14 Mbps at threads=4 with no aggregation at all), so
  the deep feed A-MPDU needs is currently HalMAC-only. Jaguar1's descriptor
  path still marks frames aggregatable, but the multiplier is not reachable
  without a feed rework.
- **Jaguar1 against a real BlockAck peer (`no_ack = false`) reaches it** from
  that same async path. Measured on an RTL8811AU (8821A die) as a station on a
  WPA2 AP at 5 GHz / 80 MHz, retry limit 12, retry rate fallback off, HTTP
  upload over the internet in 8 s runs: 34.7 Mb/s with single frames; 84, 208
  and 187 Mb/s aggregated, the first of those while the caller's rate control
  was still climbing. In this mode only unicast QoS data of the mode's TID is
  marked (`ampdu_covers_frame`); each frame is written to the bulk-OUT pipe of
  its own queue, because a queue drains only from its own pipe, and a USB
  batch never mixes queues (`tx_run_class`); marked frames carry the caller's
  sequence number in the descriptor SEQ field with HWSEQ off, because the
  peer's reorder window starts at the number in the ADDBA request. The ADDBA
  exchange is the caller's. An aggregate yields one CCX report for many
  frames. The 8812A and 8814A share this code and are unmeasured in this mode.
- **The RTL8733B aggregates too, on two conditions the Jaguar recipe does not
  have.** Its MAC forms A-MPDUs only from frames it numbers itself (the mode
  sets EN_HWSEQ, so the caller's sequence numbers are replaced), and its data
  queues are paced by the EDCA TXOP limit (~3 ms per launch on BE) rather
  than by 0x0455/0x04BC, which `SetAmpduMode` zeroes for the TID's AC.
  Measured delivered payload at an RTL8812EU witness, **no-ack broadcast
  shape only**: MCS7/20 2050 → 3829 frames/s (+87%), MCS3/20 1360 → 1758
  (+29%), and it aggregates from a depth-1 `send_packet` feed as well
  (3671/s). The adversarial shape — unicast ARQ against a BlockAck
  responder, which cost the 8822BU **−8%** at MCS3 above — is **unmeasured**
  on this die, as is aggregate size, so the no-ack gains are not a claim
  about an ARQ link (`src/rtl8733b/CLAUDE.md`).
- **The gain is goodput, not channel occupancy.** On-air (8822BU, ch149,
  MCS7/20, B210 duty), aggregation raised delivered goodput **~+30%** (73.3% →
  79.2% duty plus a per-airtime payload increase; RX-capture cross-check +33%
  delivered unique frames). But `tests/bench_onair.py`'s metric — SDR duty ×
  PHY rate — is channel *occupancy*, and these chips already run at ~80% duty
  near the 65 Mbps PHY ceiling, so that number moves only ~+2% (8822BU 51 → 52,
  8812CU 51 → 52). The occupancy metric structurally cannot show A-MPDU's
  payload gain on a near-saturated chip; measure goodput (delivered payload)
  to see it. The multiplier grows with PHY rate, since preamble overhead is a
  bigger fraction at high MCS.
- **The gain does not generalize to the unicast-ARQ shape.** The same
  aggregation at MCS3/512 B unicast with hardware ACK + retry 8 (the FPV
  ARQ configuration, `tests/arq_e2e_delivery.sh`, batch-8 feed at 4 k fps
  demand) delivered **−8%** vs the identical un-aggregated feed (208.8 k vs
  226.7 k frames over the same span) — at low MCS the preamble amortization
  is small and the BA machinery costs more than it saves. The +30% above is
  a high-MCS, broadcast/no-ack, near-PHY-ceiling number; measure the
  intended shape before enabling A-MPDU on an ARQ link. The delivery
  *contract* itself is unaffected: the instrumented three-ledger arm shows
  `acked_undelivered = 0` under BA exactly as per-frame — with the same
  ACK-loss duplicate asymmetry (the un-aggregated control redelivered +97
  duplicates, ≈0.04%, at saturation). The BA arm's 1.1% saturation
  shortfall cannot be decomposed into write-offs vs declines precisely
  because of the next bullet — inside a BA link, only the receipts tier can
  say where frames died.
- **Per-frame CCX accounting does not survive aggregation** (measured,
  8812CU): with AGG_EN, ~60% of requested SPE_RPT reports are never emitted
  (suppressed in a per-aggregate pattern — tag deltas bunch at whole
  multiples of the sampling divisor), every emitted report says retries=0
  (BlockAck retransmission cycles are invisible to CCX), and no frame ever
  carries multiple reports. The SW_DEFINE tag-gap drop signal is therefore
  accounting-grade only for un-aggregated frames; under A-MPDU, use the
  windowed RX receipts (`src/cell/RxReceipt.h`) as the delivery truth — the
  receiver-side ledger is unaffected by TX aggregation.
- **An aggregate airs at its first MPDU's rate, so a mixed-rate stream loses
  its per-frame rates.** Consecutive co-queued data frames are folded into one
  PPDU at the rate and bandwidth of the frame that opened it; a frame's own
  MCS/BW/LDPC/STBC are dropped whenever it lands behind a frame of another
  rate. `TxMode::no_agg` (`/NOAGG` in the rate grammar, a devourer-private
  radiotap TX_FLAGS bit, `src/RadiotapTxFlags.h`) keeps one frame out: on
  Jaguar3 it writes the descriptor `AGG_EN=0` + `BK=1`, the vendor
  rtl8822eu recipe for data frames it does not aggregate. Honoured only where
  `AdapterCaps::tx_no_agg_ok` is set (Jaguar3); elsewhere the bit is ignored.
  Measured with `tests/tx_no_agg_onair.sh` (one 8812EU transmitting, an
  8812EU witness, ch36, `0/6`, 4 senders, 1000 B, MCS5 and MCS0 alternating
  by frame): without the flag 40.3 % / 40.4 % of the MCS0 frames aired at
  MCS0 (two arms; the rest at MCS5), with it 100.0 % / 100.0 %; the MCS5
  frames kept their rate in every arm. With the flag parsed but the
  descriptor write disabled the flagged frames folded again (39.8 %). The
  counterpart: a flagged frame breaks the aggregate around it, and flagging
  every other frame — this harness's worst case — cut the witness's heard
  rate from 2372 to 1250 frames/s (−47 %). The flag also reaches a
  rate-less frame through the `SetTxMode` default
  (`DEVOURER_TX_RATE=.../NOAGG`), the harness's `basenoagg` arm: 100.0 % of
  both parities at their own rate (×2, 8812EU → 8812EU), while with the
  default's `no_agg` not propagated the same arm folds like the control
  (38.5 % / 40.1 % vs 39.1 %). The cost of occasional flagged frames
  (control traffic inside a video stream) is not measured. The 8822C die,
  measured on one 8812CU (an independent rig, same script unchanged,
  an 8822BU external-antenna witness, same ch/`0/6`/4 senders/1000 B/MCS5 +
  MCS0): the fold is deeper there — 23.8 % / 24.6 % of the MCS0 frames kept
  their rate without the flag, 100.0 % / 100.0 % with it — and the
  every-other-frame cost correspondingly larger, 2749–2913 frames/s heard
  unflagged vs 1156–1159 flagged (about −60 %). One unit per die; the 8812EU
  arm was not repeated on that rig.
- `ppdu_cnt` reads 0 on the 8812CU RX used for the bench; `paggr` + `tsfl`
  clustering are the working RX markers.

`tests/bench_onair.py --ampdu` measures the singles / feed-depth / A-MPDU
comparison per chip per band (SDR duty), and is the harness the occupancy
numbers above came from.

## Hardware ACK/BlockAck responder — reliable unicast

`IRadio::SetAckResponder(mac)` / `ClearAckResponder()` (env
`DEVOURER_ACK_RESPONDER=<unicast mac>`, all generations; `src/AckResponder.h`)
arms the MAC's autonomous ACK engine while monitor RX/injection continue
unchanged: port identity (MACID/BSSID 0x610/0x618 = `mac`) + net_type (0x102
[1:0] = AP). No beacon machinery, no ADDBA session state, no CAM entry.
Which half of that pair ends live response behavior is per-die. net_type
participates on the Jaguar generations covered by the AP-mode work, but a
reference RTL8812AU still answered on the old MACID after NoLink read back and
needed its pre-arm MACID restored (BSSID is restored too as defensive port
state, not as a claimed response gate). On RTL8733B net_type is wholly inert
and the engine matches MACID alone. See the per-die evidence in
`src/AdapterCaps.h` and the shared mechanics in `src/AckResponder.h`.

With a responder armed, a peer TXing unicast QoS-Data (normal ack-policy) to
`mac` runs a full hardware ARQ loop — SIFS-timed ACKs from the responder,
autonomous retransmission on the TX, both ends host-free.
`tests/ack_responder_check.sh` is the closed-loop A/B judged by the TX side's
CCX reports: responder ON = 100% delivered at mean 0.4 retries (67%
first-try); OFF = 0% delivered, every frame pinned at the 12-retry limit. The
retry distribution is the per-frame TX-side link-quality sensor.

On the adapter combinations measured by `tests/ampdu_ba_check.sh`, the same
responder is a hardware **BlockAck** responder: the MAC's
immediate-response engine generates a SIFS-timed BlockAck for a received
A-MPDU addressed to its MACID, on the same MACID + net_type gate. So
reliable-unicast **ACKed A-MPDU** works end to end — the TX runs `SetAmpduMode`
with `no_ack = false` (normal ack-policy, retry limit kept) and the peer runs
`SetAckResponder`. `tests/ampdu_ba_check.sh`: with the responder armed,
aggregates deliver at 100% / mean 0.1 retries and ~27× the throughput of the
responder-off case (where every aggregate re-airs to the retry limit). The
`no_ack = true` default is the broadcast/FEC flavor (OpenIPC wfb — no
responder, no re-air storm); `false` is the reliable-unicast flavor against a
BA responder. RTL8733B is also established as the **responder** by the
CCX-independent `tests/rtl8733b_blockack_onair.sh`: Jaguar2 `0bda:b812` TX,
RTL8733B `0bda:f72b` responder, and Jaguar1 `0bda:8812` passive witness at
ch36/MCS3. Armed, 128,702 unique aggregated payloads measured 1.001 witnessed
copies/frame and the witness decoded 14,402 addressed `0x94` BlockAck frames,
all with nonzero bitmaps. Active but unarmed, 1,605 payloads measured 12.720
copies/frame at retry limit 12 and zero matching BlockAcks. Both arms had
`paggr >= 0.665` and aggregate bursts of 9. RTL8733B's own A-MPDU **TX** path
remains unported.

On the RTL8852CU (Kestrel) the kind of BlockAck the responder sends depends
on a bit nothing initialised, so it varied from one bring-up to the next: with
it clear the responder answered a Jaguar2 sender's A-MPDUs correctly, with it
set it did not. `SetAckResponder` clears it on the 8852C over USB, and the
responder then answers aggregates by itself, with no per-peer session state.
`AdapterCaps::blockack_rx_ok` tells a caller whether its chip's responder
answers A-MPDUs. The 8852B shares the AX MAC but was not measured, so it
reports false. Mechanism and measurements, the bad cases included:
`docs/kestrel-ack-responder.md`, "BlockAck for a peer's A-MPDUs".

Every MAC address in the loop must be **unicast** (I/G bit clear): the
responder `mac` (an ACK/BlockAck cannot target a group address) and the TX
frame's TA/addr2 (the response's RA is the soliciting frame's addr2). The
canonical TX SA `57:42:75:05:d6:00` is a group address, so txdemo's QoS shape
takes `DEVOURER_TX_SA` to override it — a group TA yields retry-limit-pinned
reports even with the responder perfectly armed.

Arming retargets hardware responses to a caller-supplied address, so it is
opt-in. That does not prove the never-armed state is passive: notably,
RTL8733B already answers for its initialization MAC. The hardware ARQ (ACK,
BlockAck, autonomous retransmission) is complete; devourer layers no software
ARQ policy above the reports.
