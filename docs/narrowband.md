# Narrowband (5 and 10 MHz) channels

This document describes how devourer runs a Realtek Jaguar adapter in 5 MHz and
10 MHz channel bandwidths — half and quarter of a standard 20 MHz channel — and
the machinery that makes it work across three chip generations. Narrowband
trades throughput for link budget: halving the bandwidth roughly halves the
noise power the receiver integrates, which is worth ~3 dB per octave of range
on a clean link. It doubles as a porting guide, because the underlying trick is
the same everywhere and the walls are chip-specific.

## The one idea: underclock the baseband, leave the RF alone

A narrowband channel is **not** a different RF tune. The RF synthesizer stays in
its ordinary 20 MHz mode — same LO, same channel, same 20 MHz analog filter
front end. What changes is the **baseband sample-clock rate**: the ADC and DAC
run at a divided-down clock, so the same OFDM machine emits and captures a
proportionally narrower signal. 10 MHz halves the ADC/DAC clocks; 5 MHz quarters
them.

Two consequences fall out of this and are worth internalizing before touching a
register:

- **Radiotap stays 20 MHz.** The modulation the frame carries is unchanged — it
  is a 20 MHz-shaped waveform played out of a slower DAC. A monitor sniffer
  reports 20 MHz; the *only* witness that anything narrowed is a wideband SDR
  measuring occupied bandwidth, or another narrowband receiver decoding it. Any
  validation that relies on a second Wi-Fi card's reported bandwidth is blind
  here.
- **The MAC still thinks it is 20 MHz.** `REG_WMAC_TRXPTCL_CTL` (0x668) BW bits
  stay cleared, exactly as for 20 MHz. Narrowband is a pure PHY re-clock for
  monitor/injection use; the vendor drivers' AP/STA-mode narrowband additionally
  scales SIFS and strips CCK, which devourer does not need for injection.

Because the RF is untouched, narrowband is applied as an **end-of-bring-up
retune** on an already-tuned channel: bring the chip up at 20 MHz, then re-clock.

## Per-generation register machinery

All three generations do the same thing — divide the ADC and DAC clocks and tell
the baseband it is "small BW" — but the register block differs.

### Jaguar1 (RTL8812AU / RTL8811AU / RTL8814AU) — the shared `0x8ac` block

The 8812A drives its bandwidth through BB register `0x8ac` (`rRFMOD_Jaguar`)
under mask `0x003003C3`, whose fields are:

| Field | Bits | Role |
|-------|------|------|
| rf mode | [1:0] | 0 = 20 MHz (kept for narrowband) |
| small BW | [7:6] | 0 normally; 1 = 5 MHz, 2 = 10 MHz |
| ADC clock | [9:8] | receive sample clock divider |
| DAC clock | [21:20] | transmit sample clock divider |

The `[9:8]` field is unambiguously the ADC clock: the vendor's own
`phy_FixSpur_8812A` pokes it and comments it "ADC clock 160M / 80M". Normal
20 MHz sits at ADC `[9:8]=2`, DAC `[21:20]=3`. Narrowband steps both down one
notch per octave:

| Bandwidth | DAC `[21:20]` | ADC `[9:8]` | small BW `[7:6]` | SDR lobe |
|-----------|---------------|-------------|------------------|----------|
| 20 MHz | 3 | 2 | 0 | 16.8 MHz |
| 10 MHz | 2 | 1 | 2 | 8.2 MHz |
| 5 MHz | 1 | 0 | 1 | 4.1 MHz |

`0x8c4[30]` (ADC buffer clock) is held at 0, and `phy_FixSpur_8812A` is skipped
for narrowband (it would overwrite `[9:8]`). Bench-characterized fact worth
knowing for porting: **the DAC code sets the transmitted lobe width, the ADC
code sets receive sensitivity** — sweeping ADC while transmitting does nothing
to the emission, while at 10 MHz an ADC of 1 receives roughly 2.5× better than 0.
The codes are overridable via `DEVOURER_NB_ADC` / `DEVOURER_NB_DAC` for
uncharacterized cuts.

The **RTL8814AU (4T4R)** reaches the same block but with a different field
encoding, and it is instructive. Its `phy_SetBwRegAdc_8814A` only pokes
`0x8ac[1:0]` (a 20/40/80 mode selector with no sub-20 value), so the divider
looks absent — but the vendor's own comment documents the full field set as
`[28, 21:20, 16, 9:6, 1:0]`, which is the **Jaguar2 (8822B) layout**: the ADC
clock is `[9:8]+[16]` and the DAC clock is `[21:20]+[28]`, with the `[16]`/`[28]`
high bits dominating (a divide touching only `[9:8]`/`[21:20]` does nothing on
the 8814). Clear those high bits and write the 8821C/8822B divide codes verbatim
(10 MHz → 3/3, 5 MHz → 2/2, small-BW 2/1) and the 8814 narrows exactly as an
8822B does — TX and RX. The lesson: the same register block can carry the same
fields with a *different* value encoding per die; a divide that reads dead may
just be landing in the wrong sub-field.

### Jaguar2 (RTL8822BU / RTL8821CU) — `0x8ac` packed, plus an RF re-latch edge

Jaguar2 uses the same `0x8ac` register with the small-BW field at `[7:6]` and
the ADC/DAC clock fields; it also sets `0x8c4[30]=0` and `0x8c8[31]=1`, and the
RF18 bandwidth bits stay in their 20 MHz encoding. The bit values differ from
the 8812A's — the block is shared, the divide encoding is not.

The Jaguar2 wall: **the 8822B RF synthesizer only re-latches its internal
channel state on an RF18 *value edge*.** Narrowband is applied as an
end-of-bring-up retune, and the RF18 value it wants is the same 20 MHz-mode
value the chip already holds — so a plain rewrite is a no-op and the RF stays
latched to its pre-re-clock internals, leaving the receiver deaf and the
transmitter emitting nothing decodable (band-independent). The kernel driver
never trips this because its flow always tunes *through* a channel change (an
RF18 edge) around any bandwidth switch. The fix is to force the edge: write RF18
once with a substitute channel byte, then the real value. (The 8821C variant
does not share this dependence.) The same wall hits a plain width change on an
unchanged centre channel (40 MHz at primary 34 -> 20 MHz on 36, and the
reverse): the BW bits change but the channel byte does not, and RX
intermittently goes partly or fully deaf — so `set_channel_bw` forces the edge
for any write that keeps the channel byte (`tests/width_relatch_rxcheck.cpp`).

**The 8822B narrowband entry performs no baseband reset**, and must not have
one after the RF18 edge. The vendor routine has none; one carried over from
Jaguar3 (which needs it) used to follow the edge here and undid the synth's
re-latch in most switches. The signature is a receiver that sees no in-band
power at all — the NHM histogram at its floor and zero CCA under a strong
co-channel transmitter — while every register, RF18 included, reads back
correct; in the other direction the chip airs nothing a witness can decode. It
is a per-switch lottery, not a per-unit fault, and neither the crystal trim nor
the ADC/DAC clock codes move it. Two 8822B units, one transmitter session per
column, 10 MHz unless noted (`tests/nb_toggle_rxcheck.cpp`):

| windows that decode | reset after the edge | no reset |
|---|---|---|
| fast switch, ch36 | 10 of 32 | 20 of 20 |
| full `SetMonitorChannel`, ch36 | 9 of 24 | 16 of 16 |
| fast switch, ch6 | 11 of 20 | 16 of 16 |
| full path, ch6 | 2 of 16 | 16 of 16 |
| fast switch, 5 MHz, ch36 | 16 of 24 | 20 of 20 |
| direct bring-up, 8812BU (external antennas) | 1 of 6 | 6 of 6 warm, 5 of 5 VBUS-cold |
| direct bring-up, T3U (internal antennas) | 0 of 6 | 6 of 6 warm, 5 of 5 VBUS-cold |
| direct 5 MHz bring-up, VBUS-cold, ch36 | not run | 8812BU 5 of 5, T3U 17 of 17 |

The cold 5 MHz row has a third arm the table has no column for: with the reset
placed *before* the edge, the same cell read 8812BU 5 of 5 and T3U 15 of 17.
Two failures in 17 against none in 17 is not a difference to claim, and they
were not diagnosed — they are as likely the CFO limit below as anything the
reset did.

The reset buys nothing on the TX side either. SDR, channel 44, median PSD
against a silent baseline, the reset placed before the edge versus absent,
bring-ups alternating: occupied bandwidth 8.26 MHz at 10 MHz and 4.18 MHz at
5 MHz in every clean capture of both arms, adjacent-channel power −29.1 to
−29.4 dBc (10 MHz) and −28.7 to −29.4 dBc (5 MHz) in both, in-band power
within 0.8 dB, and an 8852C witness decoding the same rate (2522–2532
frames/s at 10 MHz, 1355–1358 at 5 MHz). One of the six 10 MHz captures in
each arm caught a strong narrow ambient emitter and is not in those ranges.

The 8821C showed no such fault where it was measured. Its path keeps a reset
after its single RF18 write, and on an RTL8821CE (PCIe, channel 6) the position
made no difference — reset last, reset first and no reset interleaved, direct
bring-ups: 10 of 10 each at 10 MHz (3712–3936 frames per run across all
three) and 8 of 8 each at 5 MHz (3796–3938); 10 MHz TX decoded by an
8852C witness in 6 of 6 bring-ups with the reset and 6 of 6 without. That is
one unit, at 2.4 GHz only (that rig's RF path does not reach on 5 GHz), by
direct bring-up only: a 20 MHz -> narrowband switch on a running 8821C, 5 GHz,
and the USB RTL8811CU / RTL8821CU were not exercised and are not covered by it.

What this does not show: the SDR comparison is 5 GHz only, and the cold-start
rows are two receivers against one transmitter, which is not the far-offset
crystal pair the CFO limit below was measured on.

### Jaguar3 (RTL8822CU / RTL8822EU) — the `0x9b0`/`0x9b4` dividers

Jaguar3 moved the block: small-BW lives in `0x9b0[7:6]`, the ADC/DAC dividers in
`0x9b4`, with the RF18 bandwidth bits again at the 20 MHz encoding. The 8822E
additionally needs a MAC-clock reconfiguration (`REG_AFE_CTRL1 0x24[21:20]` plus
the TSF/EDCA microsecond-tick dividers `0x55c`/`0x638`) and CFR/TX-shaping
tweaks, and a DAC-FIFO soft reset to suppress a 5 MHz image; the 8822C narrowband
works without them. The 8822E's vendor 5 MHz DAC divide code is dead on real
silicon — only the 8822C code emits the lobe, a fact the OpenHD 8812EU ecosystem
converged on independently.

### Common to all generations

- **A baseband reset relatches the divided clock tree.** Toggling MAC `0x0`
  BIT16 (the `_iqk_bb_reset` mechanism) after the re-clock makes the DAC/DFE
  pick up the new sample rate. Jaguar3 needs it and the 8821C path performs
  it; the 8822B must not (above) and the 8812A happens not to require it.
- **TX power folds to the 20 MHz column.** The per-rate regulatory `txpwr_lmt`
  tables carry no narrowband rows. A raw 5/10 bandwidth index reads as HT40 and
  misses the table entirely — leaving TX power unclamped at the rail. Narrowband
  must fold to the 20 MHz power column (the RF is a 20 MHz tune anyway).

## The walls (in case you hit the same one)

Narrowband looks like a two-register change and is mostly a collection of
chip-specific traps. The ones this port paid for, current-state:

1. **8822B RF18 re-latch edge** (above). Symptom: SDR shows a perfectly narrow
   lobe, but nothing decodes and no valid frame airs — the classic "the TX side
   works, the whole thing is dead" signature of a stale RF latch.

2. **8821A cannot divide its DAC clock.** The RTL8821AU is healthy at 20 MHz but
   its 1T1R clock tree couples the DAC clock to the TX DMA/USB path. Dividing it
   starves TX: bulk-out submissions fail (libusb `rc -2`) at a rate that scales
   with divide depth — ~35 % failures at the 10 MHz DAC code, ~72 % at 5 MHz,
   0 % at full clock. This is a per-die difference *within* Jaguar1: the 8812AU's
   2T2R baseband is unaffected. devourer gates narrowband to the 8812 die and
   falls the 8821A back to a 20 MHz baseband. The lesson generalizes: a shared
   register block does not guarantee shared behavior; validate each die on
   hardware.

3. **5 MHz at 5 GHz is CFO-limited.** Quartering the clock quarters the OFDM
   subcarrier spacing (78.125 → ~19.5 kHz), so the carrier-frequency-offset
   budget shrinks 4×, while the absolute crystal offset between a TX/RX pair is
   ~2.2× larger at 5.2 GHz than at 2.4 GHz for the same ppm. A far-offset crystal
   pair is therefore **bimodal per bring-up** at 5 MHz/5 GHz — it syncs on one
   power-up and is deaf on the next — while a closer-crystal peer decodes the
   same transmitter and the same pair is stable at 2.4 GHz. This is physics, not
   a driver bug — and it drifts, so a fixed trim is not enough (below). The
   manual lever is `IRtlRadio::SetXtalCap` (env `DEVOURER_XTAL_CAP`):
   the AFE crystal load-capacitance trim pulls the chip's reference oscillator a
   few ppm, so trimming one end of a marginal pair moves the offset off the sync
   boundary. The trim range is per generation (`GetAdapterCaps().xtal_cap_max`:
   0x3f on Jaguar1/2, 0x7f on Jaguar3); the efuse default is `xtal_cap_default`
   (where it is known: `xtal_cap_default_known`).
   Bench-measured authority (SDR, CW tone, live-stepped on one warmed chip —
   `tests/xtal_cfo_sweep.sh sdr`): ~51 Hz/code at 5.2 GHz, a smooth monotonic
   pull, ~0.6 ppm over the mid-range and ~1.25 ppm across the full range —
   enough to move a marginal pair (typically 1–2 ppm) off the boundary, and it
   does not detune 20 MHz. Note the open-loop caveat: a crystal drifts ~3 ppm
   during cold-start warm-up (this is *why* 5 MHz/5 GHz is bimodal per
   power-up), which is larger and faster than the trim step, so a fixed trim is
   a per-link qualification lever, not fire-and-forget. The production answer is
   the **closed loop** (`DEVOURER_CFO_TRACK`, all three generations,
   `src/CfoTracker.h`): the receiver averages the CFO tail of the OFDM
   phy-status and trims its own crystal until it is gone. It runs on a thread
   of its own, because libusb refuses a synchronous transfer from the thread
   that drives its events: ticked from the RX callback, its register writes
   never reach a USB chip.

   - **Steps.** At 5 and 10 MHz it judges every 100 ms, over 5 frames or more,
     and Jaguar3, the 8822B and the 8812A step in proportion to the offset; the
     8821C, 8821A and 8814A, where a code's reach is not measured, go one at a
     time. The 8812A's is measured at 10 MHz only; at 5 it is calculated, and
     nothing was received there (below). From 20 MHz up it is one code every 2 s on all of them,
     as the vendor does, since the frames there come from every network around.
     A step that makes things worse turns the direction round. A code's reach
     differs from card to card of one kind: 3.7 of the tail on one RTL8812BU,
     about 7.5 on another. The loop assumes 6 there, which comes to rest up
     to 9 in a model of it.
   - **Search** (Jaguar2, Jaguar3 and the 8812A, 5 and 10 MHz; the 8812A's seen
     at 10 only). A pair can be
     too far apart to hear one frame, and then there is nothing to measure. After 0.4 s of silence it
     looks 12, 24 and 36 codes to either side of where it was, half a second
     each and at a rail only once, then goes back and rests: 5 s, doubling to
     a minute. A single frame
     makes it wait 3 s, a lock 10 s. A sender below about 2.5 frames a second
     can cost it a round before it is heard.
     A tune in the middle of a round puts the crystal back first.
   - **Where it starts.** At the code in the chip. On Jaguar2 the crystal does
     not follow that field until 0x10[6] is set, which nothing in devourer's
     bring-up does, so there the tracker first loads the factory code and sets
     the bit, as the vendor's bring-up does. That moves the crystal.
   - **What a bring-up resets.** The code outlives the session and a bring-up,
     until the card loses power. A Jaguar3 and a Jaguar1 bring-up load the
     module's own code from the EFUSE over it, as the vendor's does, unless
     `tuning.xtal_cap` names another. A Jaguar3 whose EFUSE is blank there gets
     the vendor's 0x3f, an 8822C with Bluetooth nothing.
     So a tracked code is gone with the next bring-up: an application that
     wants to keep it reads `GetXtalCap()` once the RX loop has returned, while
     the device is still there, and passes it as `tuning.xtal_cap`. Earlier it
     may read a look of the search; the end of the loop writes back the code
     the search began from. **A Jaguar2 bring-up resets nothing:** once 0x10[6]
     is set, the next session, tracked or not, starts from the last one's code,
     also one left by a process that was killed in the middle of a search, up
     to 36 codes off.
   - **Bluetooth.** The vendor stops tracking while Bluetooth is on, because a
     combo card has one crystal for both. This one does not know of Bluetooth:
     leave it off where the other half is in use.
   - **Use it on the receiving end only.** The trim moves this end's own
     carrier as well, so with both ends tracking each corrects the whole offset,
     and two that search at the same moment can miss each other.

   Measured on channel 100 at 5 MHz, near field, one card of each kind. A
   start counts if it decoded 98 % or more to its end; tracking on or off at
   random:

   | Receiver, sender | Start code | On | Off |
   |---|---|---|---|
   | RTL8812CU (USB), RTL8822CE | 39, factory | 5 of 6 | 6 of 10 |
   | same | 25, 32, 72, 85 | 6 of 6 | 2 of 6 |
   | RTL8822CE (PCIe), RTL8812CU | 77, factory | 10 of 10 | 22 of 22 |
   | same | 95 | 6 of 6 | 0 of 2 |
   | same | 60 | 2 of 2 | 6 of 6 |

   The one start short of it with tracking on had 96 % in its last half
   second. Those that worked needed 2.5 s at most. How many work without it
   changes with the hour: earlier the same afternoon this RTL8812CU had 0 of 6
   from its factory code, and 7 of 7 with an earlier draft of the tracker. Two
   starts of the RTL8822CE before its sender was on the air are left out.

   - A sender silent for 6 s or 25 s was decoded again within a second of its
     return.
   - At 10 and 20 MHz every start decoded, with tracking on (RTL8812CU 2 and 3,
     RTL8812BU 7 and 2) and off (5 and 4, 2 and 3): no harm seen in few starts,
     and no need for it on these pairs.
   - With both ends tracking and one of them hearing nothing, the deaf end's
     search moved its carrier, and the other lost most frames for up to 13 s
     at a time. Hence the rule above.

   The RTL8812BU (Jaguar2) hearing the RTL8822CE, 0x10[6] cleared before each
   start as a power cycle leaves it:

   | Start | On | Off |
   |---|---|---|
   | untouched; tracking loads the factory code 15 | 4 of 5 | 8 of 8 |
   | code 5 | 2 of 2 | 0 of 4 |
   | code 58 | 3 of 3 | 3 of 3 |

   - It settled at 46 to 48 within a second and a half in all ten. The one
     that does not count had 97 % in its last half second.
   - That was at 5 a code. At 6, another evening: seven of seven settled at 41
     to 44 within about a second of hearing the sender (untouched, 5, 15 and
     58), one of them after a real replug. The untouched crystal was then 31 to
     40 off.
   - **Its factory code is worse for this pair than the untouched crystal:** a
     tail of 115 to 119 against 57 to 60. So it takes the search: left at the
     factory code after a real replug, the card heard nothing for 19 s.
   - The 8821C, 8821A and 8814A were not run.

   The 8812A at 10 MHz: one RTL8812AU hearing one RTL8812BU, channel 100, near
   field. One code moved the tail by 1.8 (codes 0 to 16), 2.6 (32 to 40) and
   3.3 (48 to 56); with the tail past about 125 it heard nothing. The 8811AU
   takes the same setting and is not measured. Then nine-second starts with
   tracking, about 1500 beacons each, with the 8812BU's crystal moved in
   between, so that this card's best code was near 0 and no longer near 15:

   | Start code | One code a step, no search | In proportion, with search |
   |---|---|---|
   | 0 | 1500, settled at once | 1500, at once |
   | 13 (its factory code) | 1500, after 2.8 s | 1500, 0.6 s |
   | 40 | 1500, last step at 7.8 s | 1500, 1.2 s |
   | 56 | none | 1300, 2.2 s |
   | 63 | none | 1400, 1.7 s |

   At its factory code it heard the sender without a search in both states.

   **At 5 MHz the 8812A receives nothing** (issue #701). This card heard none
   of the same RTL8812BU's frames at nine crystal codes on channel 100 and at
   three on 64, nor with `DEVOURER_NB_ADC` 1 to 3; a second RTL8812AU on
   another bench heard none either, at six codes on channel 100 and five on 6.
   It is not only the crystal: that second card hears its sender at 10 MHz at
   every code. It has been so since narrowband was added to this chip. What an
   8812AU sends at 5 MHz is heard by an RTL8812BU and an RTL8812CU.

   The tail wraps: it is a signed byte, and a sender heard more than 127 off
   reads with the other sign. The loop cannot see that in the tail. It sees it
   in what follows: the step such a tail asks for ends in silence, and it then
   looks as far to the other side of where it heard the sender. It waits 3 s
   for that, or the pause of a sender in bursts would pass for it. One that
   bursts less often, from a tail of 96 to 127, is still taken for wrapped and
   may never be reached. At a rail, where there is no step to make, a wrapped
   tail is taken at its word and the code stays there. All of this is from a
   model: no card was seen to hear that far, nor whether the chip wraps there
   or stops at 127 (then the tail is right, and none of this acts).

   At 5 and 10 MHz the loop takes every frame for the same sender's. Two
   senders, one far off on either side, read like one across the edge, and the
   loop steps where their average would have it hold. In the model at 5 MHz it
   mostly comes to rest on one of them, but with a receiver that hears 160 or
   more off it can go on stepping for as long as both send.

   One crystal code moved the tail by 5.6 to
   6.4 at 5 MHz on an RTL8812CU. By the vendor's scale (2.5 kHz a code at
   20 MHz, so a quarter at 5 MHz) that is about 3.6 kHz per crystal code. This
   does not agree with the 51 Hz per code measured with the SDR above, and
   which of the two is wrong is open; the loop does not depend on it.
   Jaguar2/Jaguar3 share the jgr2/jgr3 type1 phy-status (CFO tail at DW5);
   Jaguar1's 11AC phy-status carries it as `cfotail[0]` of
   `_phy_status_rpt_8812` (DW2 byte 1).

   Not every deaf 5 MHz bring-up is this. On the 8822B the baseband-reset
   fault above produced the same symptom on any crystal pair; with it gone,
   two 8822B receivers against one 8812CU transmitter decoded 22 of 22
   direct 5 MHz bring-ups from VBUS-cold on channel 36 — and 20 of 22 in
   the arm of the same run that still had a reset before the RF18 edge, the
   two misses both on the internal-antenna unit and undiagnosed. That is one
   transmitter and not a far-offset pair, so it bounds the fault, not the
   CFO limit: check the NHM/CCA signature before blaming the crystal.

4. **The same die-family can encode the divider differently.** The 8814A's
   bandwidth register looked like a mode selector (`0x8ac[1:0]`) with no
   narrowband value, and the 8812A divide (which writes `[9:8]`/`[21:20]`)
   narrows nothing on it. The trap is assuming "no divide field" when the field
   is there under a different encoding — the 8814 uses the 8822B's `[16]`/`[28]`
   high bits (see the Jaguar1 section). Read the vendor's field comments, not
   just the code it executes.

## Validation methodology

Because radiotap lies about bandwidth, narrowband is validated two ways, and
both are needed — the first proves the emission narrowed, the second proves it
is still coherent.

### SDR occupied bandwidth

Transmit continuously and measure the occupied bandwidth of the emission with a
wideband SDR, isolating the DUT's footprint from ambient with a differential PSD
(TX PSD minus a silent-baseline PSD). A working narrowband TX halves (10 MHz) or
quarters (5 MHz) the −10 dB lobe width relative to 20 MHz. This is the only test
that catches a wrong divide code — but it *cannot* distinguish a clean narrow
lobe from a narrowed-but-garbage one (an aliased or image-corrupted spectrum can
read the right width and decode nothing).

### Cross-RX hit count

Run a narrowband transmitter on one adapter and a narrowband receiver on
another, counting delivered frames. This is the discriminator: it proves the
divided ADC path actually demodulates a real narrowband signal, not just that
the lobe is narrow. Pair a chip under test with a known-good narrowband peer of
another generation to isolate TX-side from RX-side faults. When a cross-RX cell
reads zero, an arbiter receiver (a third, closer-crystal adapter) separates a
real fault from CFO bimodality: if the arbiter decodes the same transmitter, the
zero is the crystal pair, not the code.

### The divide-code sweep

`DEVOURER_NB_ADC` / `DEVOURER_NB_DAC` expose the ADC/DAC clock fields for a grid
sweep against the SDR (TX lobe) and cross-RX (decode quality). This is how the
8812AU codes above were pinned rather than guessed, and how the 8821A DAC-starve
was characterized (the TX failure rate versus divide depth).

## Fast bandwidth switching

Switching bandwidth through the full `SetMonitorChannel` is expensive — a
complete channel set: the RF channel tune, the per-rate TX-power re-fold, and
(Jaguar1/2) an IQK and a thermal tick. Measured 20↔5 MHz cost: ~90 ms on the
8812AU, ~197 ms on the 8814AU, ~85 ms on the 8822B (~4–8 ms on Jaguar3, which
already uses register-window RF writes). That is a session-level cost, far too
slow to interleave with traffic.

But a *same-channel* 20↔5/10 MHz toggle changes almost nothing. Narrowband
keeps the RF in 20 MHz mode (RF18[11:10] unchanged) and the MAC at 20 MHz, so
the RF bandwidth register, the MAC BW bits, the sub-channel, the RX DFIR/CCA
tail, TX power (narrowband folds to the 20 MHz column), and IQK are all
invariant. The only thing that actually changes is the baseband ADC/DAC
re-clock register. `IRadio::FastSetBandwidth(bw)` — the bandwidth analogue
of `FastRetune` (`docs/frequency-hopping.md`) — writes just that delta from a
cached channel state, and falls back to the full `SetMonitorChannel` for a
40/80 MHz endpoint:

- **Jaguar1** (8812/8814): a single write to the `0x8ac` re-clock word,
  composed onto a cached 20 MHz-state value (which also preserves the channel's
  `phy_FixSpur` ADC-clock choice for a bit-exact 20 MHz restore). ~0.18 ms
  (8812AU), ~0.74 ms (8814AU) — a 265–490× speedup.
- **Jaguar2** (8822B): the re-clock is larger — `0x8ac`/`0x8c4`/`0x8c8`, the
  band-keyed CCK trio, the RF18 re-latch *edge* (the 8822B synth only re-latches
  on an RF18 channel-byte change) — all replayed from a cache with no RF
  read. The return to 20 MHz edges RF18 as well: without it
  20 MHz RX came back deaf in 3 of 6 toggles on one 8812BU, with it in 0 of 8
  (`tests/fast_bw_after_hop_rxcheck.cpp`). Measured on that unit at USB 2:
  ~1.1 ms (20→NB) / ~0.5 ms (NB→20), against ~7 ms for the full path either
  way. A `FastRetune` hop carries the cached RF18 with it, so a toggle after a
  hop stays on the hop's channel; a firmware hop drops the cache and the next
  toggle takes the full path.
- **Jaguar3** (8822C/8822E): the narrowband re-clock is already a self-contained
  delta (`set_bandwidth_dividers`, incl. a 20 MHz-restore default and the
  8822e MAC-clock/TX-shaping), so the fast path is that delta + a BB reset.
  ~0.8 ms (8822C).

Validation (`tests/fast_bw_parity.sh`): the fast path's re-clock registers come
out **bit-for-bit identical** to the full narrowband path (Jaguar1/2 `0x8ac`
verified at 5/10/20 MHz), and a **cross-RX** test proves it on-air — with a
narrowband TX partner, a fast-toggled receiver decodes the beacon ONLY in the
narrowband window and not in either 20 MHz window (narrowband and 20 MHz are
different ADC clock domains, so a receiver decodes exactly one at a time).

The lever this unlocks: a receiver (or a burst-level TX scheme) can move between
a robust narrowband link and a wide high-throughput one in well under a
millisecond to a few milliseconds — not the ~90 ms of a full retune.

## Burst-level bandwidth TDMA (the `tdma` example)

`examples/tdma/` is a worked demonstration of what the cheap switch buys: a
transmitter that alternates **bursts** between a robust narrowband width (for
critical frames — the ~6 dB link-budget win) and a wide width (for bulk frames),
flipping bandwidth with `FastSetBandwidth`. Two facts make it *burst*-level
rather than per-frame: narrowband is an ADC-clock-domain state, not a radiotap
field, and a receiver decodes exactly one width at a time — so frames of one
protection class are grouped into a burst, both ends switch, then the next
burst. Rate-UEP is layered on top (critical frames also ride a robust rate, bulk
a fast MCS — reusing the `svctx` per-frame-rate mechanism).

The interesting hard part is **schedule synchronization**, and the example ships
three receiver sync strategies — spanning no shared hardware to full
hardware-time — selectable so they can be compared:

- **`wallclock`** — both ends compute the phase from `system_clock` (a shared
  Unix-epoch anchor). Trivially aligned on one machine; across machines it needs
  GPS/PPS/NTP-disciplined clocks (the caller's to provide — devourer has no
  injection point).
- **`marker`** — self-clocking: the TX emits a marker frame at each
  narrowband-burst start; the receiver camps narrowband until it decodes one,
  anchors its local schedule to the marker's host-clock arrival time, coasts on
  `steady_clock`, and re-anchors on each subsequent marker. No external clock.
- **`tsf`** — the marker mode, but anchored on the **802.11 hardware TSF**
  instead of the host clock. Every RX frame carries a MAC-latched TSF
  (`rx_pkt_attrib::tsfl`, the 32-bit low word at RX-descriptor offset 0x14 on all
  three generations); a running host↔TSF least-squares fit de-jitters each
  marker's arrival time. Measured (8812AU): the marker anchor tightens from
  **~1.1 ms RMS** (raw host callback, dominated by USB batching + scheduling) to
  **~44 µs RMS** — a ~25× tighter schedule anchor, so the guard can approach the
  switch latency instead of the host-jitter floor. The delivery-level payoff:
  in a short-burst guard sweep (8822C RX), the *misalignment* count (frames
  decoded in the wrong band-window) runs **2–5× lower** than the host-clock
  `marker` mode; total delivered frames are similar (a 25 ms burst is still ≫
  the sub-ms jitter). The TX stamps each marker with its own `ReadTsf()` for a
  rough TX↔RX crystal-drift readout, but a register read is starved by heavy
  bulk traffic, so the stamp is intermittent (n/a on a busy transmitter, a
  noisy ppm figure otherwise).

The same per-frame TSF supports **multi-radio correlation**: two receivers that
decode a common frame each latch it with their own hardware TSF, so relating
their independent clocks needs no shared reference. `tests/tsf_tdoa_probe.cpp`
matches frames both receivers heard (by the TD tag) and fits Δ(tsfl) vs time:
on the bench (8822C + 8822B) it measures a stable **~16.5 ppm** inter-receiver
crystal drift and a **~0.35 µs RMS** timestamp-tracking residual — the two
clocks relate to sub-microsecond precision. That residual is the noise floor a
TDOA solver would face; real localization needs baselines where the propagation
difference exceeds it (hundreds of metres at 1 µs TSF resolution), so a bench
shows the clock relationship, not geometry.

A receiver switching in lockstep loses the ~switch-latency window at each phase
edge, so it switches `guard_ms` **early** (the guard must exceed the chip's
switch latency; bursts must be ≫ it). Roles:

- `DEVOURER_TDMA_ROLE=tx` — run the schedule, inject class-tagged frames.
- `=rx-sync` (`DEVOURER_TDMA_SYNC=wallclock|marker|tsf`) — switch in lockstep.
- `=rx-camp` (`DEVOURER_TDMA_CAMP=5|10|20`) — camp permanently on one width.

The second mode the user asked for — **1 TX + 2 RX** — is just a `tx` plus two
`rx-camp` receivers, one narrowband and one wide: the narrowband receiver is an
independent, always-listening robust link that catches every critical burst
regardless of the wide link's health. Schedule knobs: `DEVOURER_TDMA_NB` /
`_WIDE` (widths), `_NB_MS` / `_WIDE_MS` (burst lengths), `_EPOCH_MS` (shared
anchor), `_GUARD_MS`, `_CRIT_RATE` / `_BULK_RATE` (per-class `TxMode`), `_GAP_US`.

Bench-validated (`tests/tdma_demo.sh`, TX 8812AU, RX 8822CU/8822BU, ch 36, 10 MHz
narrowband). Each receiver reports a per-band × per-class decode table; a correct
run shows critical+marker frames under the narrowband band and bulk under the
wide band, with near-zero off-diagonal (only frames caught mid-switch). Both sync
modes lock and track; the dual-RX split is clean (each receiver hears only its
band's bursts).

## Using it

`DEVOURER_NB_BW=5` or `=10` on the demos selects narrowband; the library exposes
it as `CHANNEL_WIDTH_5` / `CHANNEL_WIDTH_10` on `SelectedChannel`, and
`IRadio::GetAdapterCaps().narrowband_ok` reports whether the running chip
supports it. Support today: **Jaguar2 (8822B/8821C) and Jaguar3 (8822C/8822E)**
fully, and **Jaguar1 on the 8812AU/8811AU and the 8814AU** — every generation
(the 8812AU hears nothing at 5 MHz, above).
The 8821A is the one exclusion (its DAC-clock divide starves TX; see the walls).

RTL8731BU/RTL8733BU: **10 MHz qualified, 5 MHz refused.** The path ports the
later `rtl8733bu-20230626` monitor-mode patch (configure the RF as 20 MHz,
then apply `0x9b0`/`0x9b4`/`0x9f0`/`0x81c` after the RF writes) even though
the vendor HAL capability table declares only 20/40 MHz. At 10 MHz the b733
unit measures OBW99 8.28 MHz on a quiet channel and cross-decodes two-way
with an RTL8812CU narrowband peer at 90–97% on both bands (legacy 6M and HT
MCS0/MCS7), while a 20 MHz receiver hears 0% of the same flood — the
re-clock is real. Its wall is 5 MHz: the `0x9b0[7:6]=1` BB mode airs **no
packets** across the entire DAC/ADC divider code space on both bands — silent
from a cold state, and observed airing a continuous full-power carrier from
some warm states — so `WIDTH_5` is refused at the channel plan and `kBw5` is
absent from the bandwidth mask. Two measurement lessons from its qualification: gate
narrowband OBW on a quiet channel (ambient 20 MHz frames are wider than the
signal and inflate a duty-gated PSD into an "inert" verdict), and prefer the
20-vs-10 MHz peer-decode discriminator, which ambient cannot fake. Evidence:
`docs/rtl8733b.md` "Narrowband status".

Test scripts: `tests/jaguar2_narrowband_sdr.sh` and
`tests/jaguar1_nb_divide_sweep.sh` (SDR occupied-bandwidth),
`tests/narrowband_cross_rx.sh` (cross-generation decode),
`tests/xtal_cfo_sweep.sh` (crystal-cap trim authority),
`tests/jaguar1_cfo_track_smoke.sh` (closed-loop tick fires against ambient
traffic), and `tests/jaguar1_cfo_convergence.sh` (two-adapter Jaguar1 link:
the receiver's loop engages and steps its cap to reduce a real inter-crystal
offset — the same convergence behaviour validated on Jaguar2/Jaguar3), and
`tests/fast_bw_parity.sh` (FastSetBandwidth timing + register parity +
cross-RX decode, all three generations), `tests/fast_bw_after_hop_rxcheck.cpp`
(8822B: a toggle after a `FastRetune` hop stays on the hop's channel and
20 MHz RX survives the return), `tests/nb_toggle_rxcheck.cpp` (every switch
into narrowband decodes, fast / full / direct bring-up), and `tests/tdma_demo.sh`
(the burst-level bandwidth-TDMA example — both lockstep sync modes + the
dual-RX per-band split).
