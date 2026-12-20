# RTL8852C (RTL8852CU / RTL8832CU) — definitive quirks

New to the vocabulary used here (DMAC/CMAC, IQK, DIG, physts, NHM, efuse…)? The
[visual driver primer](driver-primer.md) defines all of it with animations.

The Kestrel **C8852C** die (WiFi-6 / 802.11ax, `35bc:0101` on the reference
adapters, die-id `0x52`) as devourer drives it today. Each entry states what the
chip does, what devourer does about it, the residual cost if any, and the
reproducer that proves it. The 8852C shares one HAL with the C8852B; most of its
divergences are the `_V1` register-bank moves called out in
`src/kestrel/CLAUDE.md`. This file is for the behavioural quirks that aren't a
simple bank remap.

## The frame-free NHM absolute noise floor is 2.4 GHz-only (firmware DIG)

devourer's active/frame-free absolute noise floor (`DEVOURER_RX_NOISE_FLOOR` →
`RxEnergy.abs_noise_floor_dbm`) is the halbb env-monitor NHM: it triggers an
in-band idle-power measurement and reports `nhm_pwr − 110` dBm without needing
any received frames. On the C8852C it is **enabled on 2.4 GHz only**; on 5 GHz it
falls back to the passive rssi−snr floor (`GetRxQuality`).

### What the chip does

On 2.4 GHz the NHM reads correctly and stably — on-air it lands near −90 dBm and
cross-matches the passive floor within ~2 dB.

On 5 GHz the NHM reads **correctly for ~1.5 s after a channel tune, then locks
~24 dB high** for the rest of the session (e.g. ch36 `−93 → −70`, ch149 `−68`).
Each fresh channel tune resets it to correct for another ~1.5 s, then it
re-locks. The result is bimodal, not a fixed offset, so it cannot be corrected
by a constant per-band bias.

### Root cause — the firmware DIG biases the NHM's measurement reference

It is **not** an RX gain change. Instrumenting the baseband over time (dump the
candidate registers each measurement window alongside `abs_noise_floor_dbm`)
shows exactly one register move at the lock instant:

- **`0x4b74[30]`** (the CCK PD lower-bound): `0x58c5318c` (bit 30 **set**) while
  the NHM is correct, `0x18c5318c` (bit 30 **clear**) once it locks. Bit 30 = 0
  is the "max sensitivity" / PD-lower-bound-disabled state.
- The initial-gain registers **do not move** (path-0 LNA `0x472c[26:24]`, RXBB
  `0x46a8[14:10]` hold constant across the transition). So the LNA/TIA/RXBB gain
  index is unchanged — the ~24 dB is a **measurement-reference bias** on the
  shared dccl/CCA power path the NHM taps, driven by the PD-lower-bound state,
  not a gain-index change. The per-packet physts RSSI does not use this path and
  stays correct throughout (which is why the passive floor is accurate on both
  bands).

The register is owned by the **on-chip firmware DIG** (dynamic initial gain),
not by devourer:

- devourer runs no halbb DIG loop; its `set_channel` sets the PD lower-bound to
  the disabled/"max monitor sensitivity" state (OFDM `0x481C[29]=0`, CCK
  `0x4b74[30]=0`) once, at tune.
- The firmware then manages `0x4b74[30]` autonomously: after the tune it briefly
  sets a bound (bit 30 = 1, NHM correct), then on the quiet 5 GHz channel it
  settles to its no-link `IGI_NOLINK` max-sensitivity state (bit 30 = 0, NHM
  locks high) ~1.5–2 s later.
- Forcing bit 30 = 1 at `set_channel`, or re-writing it right before each NHM
  read, does **not** hold — the firmware re-clears it within the ~100 ms
  measurement window. RX keeps decoding normally with bit 30 in either state, so
  the PD state is a monitor-sensitivity knob, not an RX-liveness one.

2.4 GHz stays correct because its higher ambient noise keeps the firmware DIG in
a bounded state (bit 30 = 1) rather than the deepest no-link max-sensitivity
state. A truly silent 2.4 GHz channel is untested and could in principle lock
the same way; 2.4 GHz is rarely idle, and the plausibility guard below rejects a
gross error.

### What devourer does about it

`GetRxEnergy` band-gates the C8852C NHM to 2.4 GHz (`channel ≤ 14`) and keeps a
plausibility guard (−60…−105 dBm) as a backstop. On 5 GHz the absolute-floor
need is met by the passive rssi−snr floor, which is accurate on both bands
whenever there is traffic to sample.

### Residual cost

No frame-free absolute floor on a **silent** 5 GHz channel — the one case the
passive floor cannot cover (it needs decodable frames). A correct 5 GHz NHM
would require pinning/disabling the firmware DIG, which needs a BB-DM/DIG
control H2C that is not part of the ported mac_ax command surface, or a vendored
NHM path that reads the PD/CCA state; neither is currently worth the cost given
the passive floor.

### Reproducer

On a 5 GHz channel, poll `abs_noise_floor_dbm` per window with the NHM enabled
and watch `0x4b74[30]` (wide/`wIndex=1` window, `0x4b74 + 0x10000`) alongside
it: the value jumps ~24 dB the same window bit 30 clears, ~1.5 s after tune,
while the LNA/RXBB gain registers stay constant. The shipped
`tests/kestrel_nhm_2g_onair.sh` validates the current band gate (2.4 GHz emits a
plausible floor; 5 GHz is null → passive fallback).

## An undrained USB bulk-IN during bring-up halts the firmware

### What the chip does

`intf_init` arms the USB RX path partway through the bring-up. If the host
does not read the bulk-IN from then on, the 8852C flags its RX DMA stuck
during the H2C-heavy BB/RF table load: `HAXI_IDCT` bit 1
(`B_AX_RXMDA_STUCK_IDCT`) -> `DMAC_ERR_ISR` `B_AX_HAXIDMA_ERR_FLAG` (0x4000)
-> L1 pre-error `0x999` (`L1_PREERR_DMAC`) in `HALT_C2H`, and with no host L1
handshake the firmware asserts (`0x30000024`). Every bring-up step still
reports success. The radio then transmits for a while, until its TX queues
stop draining for good (bulk-OUT timeouts on every send). The 8852B tolerates
the same undrained window. Same failure family as the MT7612U's undrained
bulk-IN (`mt7612u.md`).

### What devourer does about it

`BringUpMonitorOnce` starts the WP/bulk-IN drain right after
`PowerOnFwAndTrx`; `StartRxLoop` takes the endpoint over from it as before.
`BringUpCheckingFwHalt` then reads `HALT_C2H_CTRL` after every monitor and TX
bring-up. On a halt it logs the DMAC error registers (plus the HAXI block, on
this die only, as the vendor's `dump_err_status_haxidma_ax` does) and, on
USB, redoes the whole bring-up from `power_on` (3 attempts). On PCIe the redo
is unverified, so a halt fails the bring-up there.

Measured on a TX50UH, back-to-back txdemo bring-ups (200 frames, ch149, log
level warn), with the same halt check in both arms and only the early
`start_wp_drain()` call removed in the "undrained" one:

| session | undrained: runs that halted | of which failed all 3 attempts | drained |
|---|---|---|---|
| 2026-10-18, 16:46-17:00 | 17 of 30 | 3 | 0 of 30 |
| 2026-10-20, 07:56-08:07 | 7 of 66 | 0 | 0 of 50 |

Every halt read `HAXI_IDCT=0x2` and `DMAC_ERR_ISR=0x4000`. The rate varies a
lot between sessions; it is timing-sensitive (debug logging hides it) and the
traffic the radio hears during the bring-up may matter (not isolated). The
8852B (TX20U Nano) halted 0 of 20 both ways on 2026-10-18, with the same
bring-up time.

### Residual cost

None measured: bring-up time is unchanged on both dies. Not covered: the
8852CE (PCIe, no drain thread: its release reports arrive on the RPQ ring)
and Linux hosts.

### Reproducer

`tests/kestrel_bringup_halt.sh` runs N bring-ups and counts halted attempts
(exit 1 on any). Run it against a build with the early `start_wp_drain()` in
`BringUpMonitorOnce` removed to see the halt, and against the stock build for
the drained arm.

## The TX50UH came up at USB 2 and stayed there until switched

### What the chip does

Unless it says otherwise, what follows was seen on one TX50UH
(`35bc:0101`) on one Windows 11 host. The switch was also tried on one Linux
host, where it lost the adapter ("A failed switch can lose the adapter"
below). Other 8852C boards, hosts, hubs and cables were not checked.

Plugged into a USB 3 port, that adapter came up at USB 2.0 high speed. The
link was 480 Mbit/s, and the SuperSpeed side of the port went unused. It
moved to USB 3 only when asked to. The vendor driver asks with two byte
writes to `R_AX_PAD_CTRL2` (0x00C4): the switch delay into byte 1 (0xC5),
then `U2SWITCHU3` (0x0B) into byte 2 (0xC6) (`u2u3_switch_8852c` in
`mac_8852c/_usb_8852c.c`). The vendor driver does this only when
`rtw_switch_usb_mode` is set, and that option is off by default.

After the write, the chip dropped off the bus within about 10 ms. It came
back about 3 s later as a SuperSpeed device on a **different port**: from
`Port_#0001` to `Port_#0003` of the same root hub. On Linux, the SuperSpeed
side of a port is a separate bus. Writing `U3SWITCHU2` (0x17) to the same
byte switched it back down. The mode-byte write can itself fail with a pipe
error, because the device starts leaving during the transfer.

The delay byte that was written (0x0F) was still there after the
re-enumeration. After a power-on the chip reads 0x00 there, also on the two
TX50UHs of the Linux host. After a replug, the adapter was back at USB 2.

At USB 2, each register access was a control transfer of about 375 µs,
against about 28 µs at USB 3. Bring-up and the FastRetune hop are made of
those accesses, so they pay the difference.

### What devourer does about it

Nothing, by default. `devourer::kestrel_usb3_switch_reopen`
(`src/kestrel/KestrelUsb3Switch.h`) is an opt-in helper. Call it on the
handle that `claim_interface_reset_reopen` just claimed, before
`CreateRadio`. In order:

1. **Checks.** It returns 0 and changes nothing unless all of these hold:
   - The device is an 8852C.
   - It is at high speed.
   - It has a USB port path.
   - The bus could be listed.
   - On Linux, the kernel pairs the port with a SuperSpeed one: the device's
     `port/peer` link exists in sysfs. If sysfs is not readable, the helper
     does not switch.
2. **Writes the two bytes** over EP0. No firmware is needed.
3. **Waits for the device to leave the bus.** If it never leaves, the helper
   keeps the handle and lock. It returns the write error if there was one,
   and 0 if not.
4. **Waits for a device that matches this adapter.** `src/UsbReenum.h`
   narrows the candidates. A candidate must have the same VID:PID, and must
   be either:
   - at a bus and port path no device held before the switch, or
   - at the old path, once that path was seen empty.

   The helper then checks the candidate's serial string and its PAD_CTRL2
   delay byte. A chip that was not switched fails the delay-byte check: it
   is ignored, and the helper keeps waiting. Two candidates at once fail
   closed. Two adapters of the same model switched at the same time cannot
   be told apart (the header says why), so switch one at a time.
5. **Claims the device** without a reset. A claim that fails while the
   device is still settling is retried until the timeout.

A device that comes back at high speed on its old path would be taken, with
a warning. That comeback has not been observed on any port, so it is not a
fallback to count on. In the one failed switch seen, the device did not come
back at all.

rxdemo and txdemo call the helper only when `DEVOURER_KESTREL_USB3=1`. Any
other value, empty included, leaves the adapter alone.

Measured on that TX50UH and host, rear USB 3 port, the same build in both
arms. Each switch was done with the helper or with the reverse write.

| | USB 2 | USB 3 |
|---|---|---|
| `reglat` `rtw_read32`, 3000 reads | mean 375 µs, p99 414 | mean 30 µs, p50 28, p99 69 |
| txdemo bring-up to first TX | 9.6 s | 1.2 s |
| 149↔161 hop at 80 MHz, `fast_set_primary_80`, 118 hops | p50 19.0 ms, max 48 ms | p50 1.7 ms, max 2.4 ms |

With `DEVOURER_KESTREL_USB3=1` starting from USB 2, the first TX came at
4.3 s: 3.1 s for the switch and the comeback, then the 1.2 s bring-up.
Across three runs, the device came back in 3.1 to 3.2 s. With the adapter
already at USB 3, the helper left it alone.

### A failed switch can lose the adapter

On one Linux host (kernel 6.18), a TX50UH behind a two-level hub chain took
the two writes, left the bus at once and never came back. The helper timed
out at 10 s and rxdemo exited 1. The adapter was still absent 35 s later.
Cycling port power with `uhubctl`, on its own hub and on the upstream one,
did not bring it back: it needs a physical replug.

The SuperSpeed side of that hub tree does not work on that host: the
upstream USB 3 hub fails `set config` with `-ENOSPC`. The likely reading,
not proven, is that the chip trained SuperSpeed with the hub and so had no
reason to fall back to USB 2, while the host could not enumerate it there.

In [one follow-up run at `772e0df`](https://github.com/OpenIPC/devourer/pull/619#pullrequestreview-6428855705),
josephnef replugged the same TX50UH into the same port on that Linux 6.18
host. The port had no `port/peer` link in sysfs. With
`DEVOURER_KESTREL_USB3=1`, rxdemo refused the switch before either write.
The `demo.usb3_switch` stage took 19 ms. The adapter stayed at USB 2
(480 Mbit/s) and rxdemo continued to receive frames.

No Linux port with a SuperSpeed peer has been tested. Whether the check
allows the switch there and whether the adapter then re-enumerates at
SuperSpeed both remain unverified on Linux. The check cannot detect a bad
cable or a later link failure, and it can refuse a good port the kernel
did not pair. Windows and macOS have no such check. Do not turn the switch
on for an adapter nobody can reach to replug, unless that same port has
already been seen to bring it back at USB 3.

### Residual cost

- **USB 3 noise in 2.4 GHz.** A USB 3 link radiates broadband noise into
  2.4 GHz. That is why the vendor driver switches back **down** to USB 2
  whenever it scans 2.4 GHz or runs Bluetooth or P2P there. Devourer
  measured none of this. Every number above is 5 GHz, so 2.4 GHz
  sensitivity at USB 3 is unmeasured. A 2.4 GHz link should measure
  delivery both ways before turning this on.
- **The re-enumeration is not free.** It took about 3 s. On the adapter
  tested, the chip stayed at USB 3 until it was unplugged, so only the first
  open after a replug paid it. Whether that holds on other boards and hosts
  is unchecked.
- **Limited coverage.** Every completed switch was one adapter on one
  Windows host. On Linux only the writes and the departure have run,
  before the `peer` check existed. The SuperSpeed comeback there (the
  re-open, the match on another bus and the timings) is unverified. Other
  boards, cables and hubs are not measured.
  The 8852CE is on PCIe, so it has nothing to switch.

### Reproducer

Only rxdemo and txdemo read `DEVOURER_KESTREL_USB3`. `kestrelprobe` and
`reglat` measure whatever link the adapter is on. In order:

1. Replug the adapter.
2. Run `kestrelprobe id --vid 0x35bc --pid 0x0101` and check that it prints
   `Running USB bus at 480MBit/s`.
3. Run `reglat` with `DEVOURER_VID=0x35bc DEVOURER_PID=0x0101`. This gives
   the USB 2 read numbers.
4. Run txdemo with:

   ```
   DEVOURER_CHANNEL=149 DEVOURER_HOP_CHANNELS=149,161 DEVOURER_HOP_BW=80
   DEVOURER_HOP_FAST=1 DEVOURER_HOP_DWELL_FRAMES=10 DEVOURER_HOP_ROUNDS=60
   ```

   Read `switch_us` from the `hop.dwell` events. This gives the USB 2 hop
   numbers.
5. Run the same txdemo again with `DEVOURER_KESTREL_USB3=1` added. This run
   switches the adapter and gives the USB 3 hop numbers. If the adapter does
   not come back, replug it.
6. Without replugging, run `kestrelprobe` again (it should print
   `5000MBit/s`), then `reglat` again.
