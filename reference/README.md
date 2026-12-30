# reference/ — reference kernel drivers (git submodules)

devourer is a userspace re-implementation of Realtek's out-of-tree Wi-Fi
drivers. The vendor kernel modules live here as **git submodules** so every
developer works against the same fork + commit devourer treats as ground-truth,
without committing driver source into devourer's own history.

One entry is not a Realtek vendor drop: `mt76` is the mainline Linux driver for
the MediaTek parts, pinned for the same reason — it is the ground-truth the
MT7612U backend is derived from and generated against.

## Fetching

```sh
git submodule update --init --recursive        # all
git submodule update --init reference/rtl8812au # just one
```

The submodules are marked `shallow` — inits fetch only the pinned tip, not full
upstream history.

## Layout

| path | upstream | branch | chip / role |
|---|---|---|---|
| `rtl8812au`      | `josephnef/rtl8812au` (fork of OpenHD) | `devourer-kbuild` | Jaguar1 — 8812/8814/8821AU |
| `rtl88x2bu`      | `josephnef/rtl88x2bu` (fork of OpenHD) | `devourer-kbuild` | Jaguar2 — 8822BU |
| `rtl88x2cu`      | `josephnef/rtl88x2cu` (fork of OpenHD) | `devourer-kbuild` | Jaguar3 — 8822CU |
| `rtl88x2eu`      | `josephnef/rtl88x2eu` (fork of OpenHD) | `devourer-kbuild` | Jaguar3 — 8822EU (maintained mainline) |
| `8821cu`         | `morrownr/8821cu-20210916` | `main` | Jaguar2 — 8811CU/8821CU |
| `rtl88x2eu-5mhz` | `libc0607/rtl88x2eu-20230815` | `5mhz_bw` | Jaguar3 — 8822EU 5 MHz narrowband reference |
| `rtl8852bu`      | `josephnef/rtl8852bu` (fork of morrownr/rtl8852bu-20250826) | default | Kestrel — 8852BU/8832BU (Wi-Fi 6) |
| `rtl8852cu`      | `josephnef/rtl8852cu` (fork of morrownr/rtl8852cu-20251113) | default | Kestrel — 8852CU/8832CU (Wi-Fi 6) |
| `rtl8733bu-20230626` | `libc0607/rtl8733bu-20230626` | `v5.13.0.1` | RTL8733B — 8731BU/8733BU (HALMAC 87xx) |
| `rtl8821cs` | `gtxaspec/rtl8821cs-wifi` | `v5.15.9.3` | RTL8821CS — the 8821C on SDIO; the only drop here with the 88xx HALMAC SDIO sources |
| `rtl8733bs` | `openipc/realtek-wlan` (branch `rtl8733bs`) | `v5.15.17-113` | RTL8733BS — the SDIO sibling; the only drop here with the HALMAC SDIO sources |
| `mt76`           | `openwrt/mt76` | `master` @ `be5ce79` | MediaTek — MT7612U (mainline, not a vendor drop) |

## Why these forks

- **OpenHD lineage for AU/BU/CU/EU.** OpenHD is the FPV/wifibroadcast fork with
  runtime TX-power-index control and raw injection tuning — the same behaviour
  devourer mirrors. (aircrack-ng targets pen-testing; morrownr targets
  managed/AP client mode without injection.)
- **`josephnef/*` forks on a `devourer-kbuild` branch.** The four OpenHD drivers
  need small kernel-6.x kbuild-compat patches to build their `.ko` on modern
  host/VM kernels (`EXTRA_CFLAGS` → `ccflags-y`, `from_timer` →
  `timer_container_of`, …). Those patches are committed on the branch so the
  reference `.ko` builds identically for everyone. The branch tip is the pinned
  upstream commit plus that one patch commit; no other divergence.
- **morrownr for 8821cu.** The canonical monitor-capable 8811CU/8821CU driver;
  builds clean, tracked directly at upstream.
- **morrownr drops (via `josephnef/*` forks) for the Kestrel pair.** The Wi-Fi 6
  generation's ground truth is Realtek's unified "G6 phl" vendor codebase
  (`core/` → `phl/` → `phl/hal_g6/` with `mac/mac_ax` fw/H2C plane, `phy/bb`
  halbb, `phy/rf` halrf); each public drop ships exactly one chip's HAL + FW
  payload, hence two submodules. morrownr's date-named repos carry the newest
  Realtek drops (v1.19.21 for 8852B, v1.19.22 for 8852C) with only
  kernel-compat/installer changes on top — and the v1.19 line is the one whose
  fwcmd surface includes the TWT-OFDMA + F2P trigger-frame H2C that issue #236
  needs (mainline `rtw89` does not carry it; the 2021 lwfinger v1.15 8852A drop
  has only basic TWT). Forked for pinning; unlike the rtw88-era forks these
  need **no kbuild patches** — both pinned tips build *and* run (insmod, bind,
  netdev up) on kernel 6.18.33 without one (`tests/kestrel_vendor_ko_smoke.sh`
  is the functional gate). A `devourer-kbuild` branch gets added only if a
  future kernel breaks them. The `rtl8852bu` pin is the upstream tip as-is;
  the `rtl8852cu` pin is the upstream tip plus **one fork-only commit** that
  makes cfg80211 monitor mode work on kernel 5.12+ (`CONFIG_WIFI_MONITOR=y`,
  the interface-add deadlock, the monitor-RX NULL dereference). That commit
  exists only in the fork, so the fork's `devourer-pin-20260713` tag points at
  it — the pin stays fetchable whatever `main` does. When moving either pin,
  push the commit **and** a tag before committing the gitlink: a pin that
  exists only in a local checkout breaks every fresh submodule fetch.
- **libc0607 `5mhz_bw` for `rtl88x2eu-5mhz`.** The only fork carrying the
  working 5 MHz DAC-clock divider write (`R_0x9b4`) that devourer ported for
  Jaguar3 narrowband. It is the on-air ground-truth for
  `tests/jaguar3_eu_kernel_5mhz_sdr.sh` and `tests/jaguar3_eu_5mhz_mirror_ab.sh`.
  Kept as a distinct submodule alongside the maintained `rtl88x2eu` because
  OpenHD's mainline does not carry the narrowband branch.
- **libc0607 `rtl8733bu-20230626` for the RTL8733B backend.** The only public
  vendor drop for the HALMAC 87xx RTL8731BU/RTL8733BU Wi-Fi function. It is the
  generator input for `hal/hal8733b_fw.c` and `hal/hal8733b_tables.c`, and the
  source of the `halmac_reg2.h` / power-sequence constants transcribed into
  `src/rtl8733b/` — pinned so both extractors' `--check` and every transcribed
  constant stay re-verifiable from a fresh checkout. A newer
  `libc0607/rtl8733bu-20240806` (commit `2ec19e1`) was read for comparison
  during the port (active-path TSSI, SRRC band-edge, GPIO/coex, power-saving,
  C2H/TX-tasklet); it is deliberately **not** a submodule because nothing in
  `hal/` is generated from it and the already hardware-validated artifacts were
  not replaced with untested ones. `docs/rtl8733b.md` records what was compared.
- **gtxaspec/rtl8821cs-wifi for the 8821C on SDIO.** `8821cu` ships no SDIO
  code (`halmac_sdio_88xx.c`, `halmac_sdio_8821c.c`, the SDIO rows of the
  power sequence), and the 88xx SDIO register access differs from the 87xx
  one in `rtl8733bs` (MAC registers go through the indirect window with the
  MAC on too). The source of the RTL8821CS path; not built or run as a
  kernel-driver control (the lab's SDIO board carries no module for it).
- **openipc/realtek-wlan `rtl8733bs` for the SDIO transport.** The USB drop
  above ships no SDIO code at all (no `halmac_sdio_87xx.c`), so the RTL8733BS
  path needs its own reference: this is the vendor SDIO driver OpenIPC builds
  as `8733bs.ko`, pinned at the commit the lab's SDIO board runs, which makes
  it both the source the SDIO register access, power-sequence rows, queue map
  and TX page accounting were ported from and the kernel-driver control for
  the same hardware. Nothing under `hal/` is generated from it: the firmware
  and PHY tables stay the USB drop's, which one HAL serves on both buses.

- **openwrt/mt76 for MT7612U.** The MediaTek parts have no out-of-tree vendor
  drop to mirror: mt76 *is* the reference, maintained in mainline Linux and
  BSD-3-Clause-Clear rather than GPL-2-only, which is why `src/mt7612u/` can
  carry ported sequences at all. Pinned at `be5ce79` so
  `tools/extract_mt7612u_tables.py --check` and every register sequence
  transcribed into `src/mt7612u/` stay re-verifiable from a fresh checkout.

## Consumers

- `tools/extract_*.py` read PHY / firmware / txpwr tables out of these trees to
  generate `hal/`.
- `tests/bench_init.py` and the `tests/*.sh` kernel-baseline scripts build and
  insmod the vendor `.ko` for devourer-vs-kernel regression cells.
- `tests/8821cu_hwtest.sh` binds `reference/8821cu/8821cu.ko` as a functional
  RX proof.
