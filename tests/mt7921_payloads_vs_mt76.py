#!/usr/bin/env python3
"""Hold the commands of src/mt7921/Chip.cpp to mt76's, byte for byte.

Chip writes each firmware command as plain bytes or as a struct of its own. Whether
they are what the kernel sends can't be seen from that, and the firmware reports no
error for a wrong one. So this takes mt76's functions out of the pinned submodule as
they are, compiles them against a few lines that stand in for the kernel, has them
"send" the commands of a monitor on several channels, and compares the command's
number and every byte with what `Mt7921CoreSelftest --payloads` prints for the same.

Compared: calibration (EFUSE_BUFFER_MODE), RTS threshold, MAC enable, channel list,
RX path, channel switch, sniffer on, sniffer channel, RX filter, temperature. mt76's
functions get the channel the test tunes to; the kernel itself sends its first RX path
command with the first channel of a band. Not compared: the 48 or 64 bytes in front of
each (TXD and command header), the device, interface and station records (UNI 0x01 to
0x03), the chip configuration text (CE 0xca), and the register writes in between.

The five files read are pinned by their SHA-256, or "as mt76 sends it" would only mean
"as whatever is checked out sends it".

Usage: mt7921_payloads_vs_mt76.py PATH/TO/Mt7921CoreSelftest [MT76_DIR]
Skips (77) without the submodule, as in CI, or without a C compiler.
"""

from __future__ import annotations

import hashlib
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

SKIP = 77
UPSTREAM = "be5ce7910521492d4a2e4ce7ee3843680a46c047"
PINNED = {
    "mt76_connac.h": "fc15c5f36a5a62d354bb2420044c3d7a02b87aaeb1a0a15696a5be062e027c4e",
    "mt76_connac_mcu.c": "52472fd20bc0a1d744f3eee7a28b7205609e160c479a9da1ec5afa4528e389ec",
    "mt76_connac_mcu.h": "c6f2888728d50e575bc658ba8da9c291d37ecb63f60d3a88d1032fce4dc656ca",
    "mt7921/mcu.c": "0273885c1440ef4aab3daf445f503437133fca2e5b42b058e88ee005467ce248",
    "mt7921/mt7921.h": "df169f15f23dc5c1f32c3b642dade0dd534973564f57ec7a8e7a6226d4634e96",
}
CHANNELS = 20  # in Mt7921CoreSelftest's list; each takes five commands
COMMANDS = 2 * 4 + 5 * CHANNELS + 1

FUNCTIONS = {
    "mt76_connac_mcu.c": [
        "mt76_connac_mcu_set_mac_enable",
        "mt76_connac_mcu_set_rts_thresh",
        "mt76_connac_mcu_set_channel_domain",
    ],
    "mt7921/mcu.c": [
        "mt7921_mcu_set_chan_info",
        "mt7921_mcu_set_eeprom",
        "mt7921_mcu_set_sniffer",
        "mt7921_mcu_config_sniffer",
        "mt7921_mcu_get_temperature",
        "mt7921_mcu_set_rxfilter",
    ],
    "mt76_connac.h": ["mt76_connac_chan_bw"],
}
# One name out of each enum that is needed; the whole enum is taken.
ENUMS = [
    "MCU_EXT_CMD_CHANNEL_SWITCH", "MCU_UNI_CMD_SNIFFER", "MCU_CMD_EXT_CID",
    "MCU_CE_CMD_SET_RX_FILTER", "CH_SWITCH_NORMAL", "THERMAL_SENSOR_TEMP_QUERY",
    "EE_MODE_EFUSE", "EE_FORMAT_WHOLE",
]

# What stands in for the kernel: types, and only the fields the functions touch.
KERNEL = r"""
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8; typedef uint16_t u16; typedef uint32_t u32;
typedef uint16_t __le16; typedef uint32_t __le32;
#define __packed __attribute__((packed))
#define cpu_to_le16(x) ((__le16)(x)) /* a little-endian host is checked for */
#define cpu_to_le32(x) ((__le32)(x))
#define BIT(n) (1u << (n))
#define GENMASK(h, l) ((~0u >> (31 - (h))) & (~0u << (l)))
#define FIELD_PREP(m, v) (((u32)(v) << __builtin_ctz(m)) & (m))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define BUILD_BUG_ON(x) _Static_assert(!(x), #x)
#define EXPORT_SYMBOL_GPL(x)
#define hweight8(x) __builtin_popcount((u8)(x))
enum { NL80211_BAND_2GHZ, NL80211_BAND_5GHZ, NL80211_BAND_60GHZ, NL80211_BAND_6GHZ };
enum { NL80211_CHAN_WIDTH_20_NOHT, NL80211_CHAN_WIDTH_20, NL80211_CHAN_WIDTH_40,
       NL80211_CHAN_WIDTH_80, NL80211_CHAN_WIDTH_80P80, NL80211_CHAN_WIDTH_160,
       NL80211_CHAN_WIDTH_5, NL80211_CHAN_WIDTH_10, NL80211_CHAN_WIDTH_320 = 13 };
enum { NL80211_IFTYPE_AP = 3 };
enum { IEEE80211_STA_RX_BW_20, IEEE80211_STA_RX_BW_40, IEEE80211_STA_RX_BW_80,
       IEEE80211_STA_RX_BW_160, IEEE80211_STA_RX_BW_320 };
#define IEEE80211_CONF_MONITOR BIT(0)
#define IEEE80211_CHAN_DISABLED BIT(0)
struct ieee80211_channel { int band; u16 hw_value; u32 flags; };
struct cfg80211_chan_def { struct ieee80211_channel *chan; int width, center_freq1, center_freq2; };
struct ieee80211_chanctx_conf { struct cfg80211_chan_def def; };
struct ieee80211_hw { void *wiphy; struct { u32 flags; } conf; };
struct sband { struct { int n_channels; struct ieee80211_channel *channels; } sband; };
struct mt76_dev { struct ieee80211_hw *hw; char alpha2[2]; };
struct mt76_phy { struct mt76_dev *dev; struct cfg80211_chan_def chandef; u8 antenna_mask, band_idx;
                  bool offchannel; struct sband sband_2g, sband_5g, sband_6g; };
struct mt792x_dev;
struct mt792x_phy { struct mt792x_dev *dev; struct mt76_phy *mt76; u32 rxfilter; };
struct mt792x_dev { struct mt76_dev mt76; struct mt792x_phy phy; };
struct mt76_vif_link { u8 band_idx; };
struct mt792x_vif { struct { struct mt76_vif_link mt76; } bss_conf; struct mt792x_phy *phy; };
struct ieee80211_vif { struct mt76_vif_link drv_priv[1]; };
static inline bool cfg80211_reg_can_beacon(void *w, void *c, int t) { return true; }
/* cfg80211's, for the bands here */
static inline int ieee80211_frequency_to_channel(int f) {
  return f == 2484 ? 14 : f < 2484 ? (f - 2407) / 5 : f < 5950 ? (f - 5000) / 5 : (f - 5950) / 5;
}
struct sk_buff { u8 room[4096]; u8 *data; int len; };
static inline struct sk_buff *mt76_mcu_msg_alloc(struct mt76_dev *d, const void *p, int len) {
  struct sk_buff *s = calloc(1, sizeof *s); s->data = s->room; return s;
}
static inline void skb_reserve(struct sk_buff *s, int n) { s->data += n; }
static inline void skb_put_data(struct sk_buff *s, const void *p, int n) { memcpy(s->data + s->len, p, n); s->len += n; }
static inline void *__skb_push(struct sk_buff *s, int n) { s->data -= n; s->len += n; return s->data; }
static const char *label;
static int show(int cmd, const u8 *p, int len);
#define mt76_mcu_send_msg(d, cmd, p, len, wait) show(cmd, (const u8 *)(p), (int)(len))
#define mt76_mcu_skb_send_msg(d, skb, cmd, wait) show(cmd, (skb)->data, (skb)->len)
"""

# The monitor that `Mt7921CoreSelftest --payloads` sets up, through mt76's functions.
MAIN = r"""
static int show(int cmd, const u8 *p, int len) {
  const char *kind = cmd & __MCU_CMD_FIELD_UNI ? "UNI" : cmd & __MCU_CMD_FIELD_CE ? "CE" :
                     (cmd & 0xff) == MCU_CMD_EXT_CID ? "EXT" : "CMD";
  printf("%s %s 0x%02x ", label, kind, !strcmp(kind, "EXT") ? cmd >> 8 & 0xff : cmd & 0xff);
  for (int i = 0; i < len; i++) printf("%02x", p[i]);
  printf("\n");
  return 0;
}
static int mhz_of(int ch, int band) {
  return band == NL80211_BAND_6GHZ ? 5950 + 5 * ch : band ? 5000 + 5 * ch : ch == 14 ? 2484 : 2407 + 5 * ch;
}
static struct ieee80211_channel c2[14], c5[64], c6[64];
int main(void) {
  static struct ieee80211_hw hw = {0, {IEEE80211_CONF_MONITOR}};
  static struct mt792x_dev dev; static struct mt76_phy mphy; static struct mt792x_vif vif;
  static struct ieee80211_vif iface;
  struct mt792x_phy *phy = &dev.phy;
  dev.mt76.hw = &hw; memcpy(dev.mt76.alpha2, "00", 2);
  phy->dev = &dev; phy->mt76 = &mphy; mphy.dev = &dev.mt76; mphy.antenna_mask = 3; vif.phy = phy;
  int n2 = 0, n5 = 0, n6 = 0;
  for (int c = 1; c <= 14; c++) c2[n2++].hw_value = c;
  for (int c = 36; c <= 177; c += c == 64 ? 36 : c == 144 ? 5 : 4) c5[n5++].hw_value = c;
  for (int c = 1; c <= 233; c += 4) c6[n6++].hw_value = c;
  mphy.sband_2g.sband.channels = c2; mphy.sband_5g.sband.channels = c5; mphy.sband_6g.sband.channels = c6;
  mphy.sband_2g.sband.n_channels = n2; mphy.sband_5g.sband.n_channels = n5;
  for (int g6 = 0; g6 < 2; g6++) {
    label = g6 ? "init-6g" : "init";
    mphy.sband_6g.sband.n_channels = g6 ? n6 : 0;
    mt7921_mcu_set_eeprom(&dev);
    mt76_connac_mcu_set_rts_thresh(&dev.mt76, 0x92b, 0);
    mt76_connac_mcu_set_mac_enable(&dev.mt76, 0, true, false);
    mt76_connac_mcu_set_channel_domain(&mphy);
  }
  /* channel, width, centre channel, band; @TUNINGS@ is the test's list */
  static const struct { int ch, mhz, center, band; } t[] = { @TUNINGS@ };
  for (unsigned i = 0; i < ARRAY_SIZE(t); i++) {
    static char l[64];
    struct ieee80211_channel chan = {t[i].band, t[i].ch, 0};
    struct ieee80211_chanctx_conf ctx = {{&chan,
        t[i].mhz == 40 ? NL80211_CHAN_WIDTH_40 : t[i].mhz == 80 ? NL80211_CHAN_WIDTH_80 :
        t[i].mhz == 160 ? NL80211_CHAN_WIDTH_160 : NL80211_CHAN_WIDTH_20, mhz_of(t[i].center, t[i].band), 0}};
    snprintf(l, sizeof l, "%s%d/%d@%d", t[i].band == NL80211_BAND_6GHZ ? "6g-" : "", t[i].ch, t[i].mhz, t[i].center);
    label = l;
    mphy.chandef = ctx.def;
    /* the receive path is set once, before the first channel, on 20 MHz */
    mphy.chandef.width = NL80211_CHAN_WIDTH_20;
    mphy.chandef.center_freq1 = mhz_of(t[i].ch, t[i].band);
    mt7921_mcu_set_chan_info(phy, MCU_EXT_CMD(SET_RX_PATH));
    mphy.chandef = ctx.def;
    mt7921_mcu_set_sniffer(&dev, &iface, true);
    phy->rxfilter = MT7921_FILTER_ENABLE | MT7921_FILTER_CONTROL | MT7921_FILTER_OTHER_BSS;
    mt7921_mcu_set_rxfilter(&dev, phy->rxfilter, 0, 0);
    mt7921_mcu_set_chan_info(phy, MCU_EXT_CMD(CHANNEL_SWITCH));
    mt7921_mcu_config_sniffer(&vif, &ctx);
  }
  label = "temperature";
  mt7921_mcu_get_temperature(phy);
  return 0;
}
"""
LABEL = re.compile(r"(6g-)?(\d+)/(\d+)@(\d+)")


def function(text: str, name: str, where: str) -> str:
    """The function as it stands: from the line its return type is on to its "}"."""
    m = re.search(rf"^(?:static |inline |int |u8 )[^\n;]*\b{name}\([^;{{]*\)\n\{{\n.*?^\}}\n",
                  text, re.S | re.M)
    if not m:
        raise SystemExit(f"{name}() not found in {where}")
    return m.group(0)


def enum_with(text: str, name: str) -> str:
    for m in re.finditer(r"^enum\s*\w*\s*\{.*?^\};\n", text, re.S | re.M):
        if re.search(rf"\b{name}\b", m.group(0)):
            return m.group(0)
    raise SystemExit(f"no enum with {name} in mt76's headers")


def defines(text: str, pattern: str) -> str:
    lines = re.findall(rf"^#define {pattern}(?:[^\n]*\\\n)*[^\n]*\n", text, re.M)
    if not lines:
        raise SystemExit(f"no #define {pattern}")
    return "".join(lines)


def source(mt76: Path, tunings: list[str]) -> str:
    connac = (mt76 / "mt76_connac_mcu.h").read_text()
    parts = [KERNEL, enum_with((mt76 / "mt76_connac.h").read_text(), "CMD_CBW_80MHZ")]
    for e in dict.fromkeys(enum_with(connac, n) for n in ENUMS):
        parts.append(e)
    parts.append(defines(connac, r"__MCU_CMD_FIELD_\w+"))
    parts.append(defines(connac, r"MCU_(?:CMD|EXT_CMD|UNI_CMD|CE_CMD)\(_t\)"))
    parts.append(defines((mt76 / "mt7921/mt7921.h").read_text(), r"MT7921_FILTER_\w+"))
    for rel in ("mt76_connac.h", "mt76_connac_mcu.c", "mt7921/mcu.c"):
        text = (mt76 / rel).read_text()
        parts += [function(text, n, rel) for n in FUNCTIONS[rel]]
    rows = []
    for t in tunings:
        g6, ch, mhz, center = LABEL.fullmatch(t).groups()
        band = "NL80211_BAND_6GHZ" if g6 else f"NL80211_BAND_{'5' if int(ch) > 14 else '2'}GHZ"
        rows.append(f"{{{ch}, {mhz}, {center}, {band}}}")
    parts.append(MAIN.replace("@TUNINGS@", ", ".join(rows)))
    return "\n".join(parts)


def run(*cmd: str) -> str:
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, check=False)
    except OSError as e:
        raise SystemExit(f"{cmd[0]}: {e.strerror}") from e
    if p.returncode:
        raise SystemExit(f"{' '.join(cmd)}: exit {p.returncode}\n{p.stdout[-2000:]}{p.stderr[-4000:]}")
    return p.stdout


def main() -> int:
    if len(sys.argv) not in (2, 3):
        print(__doc__)
        return 2
    root = Path(__file__).resolve().parent.parent
    mt76 = Path(sys.argv[2]) if len(sys.argv) == 3 else root / "reference/mt76"
    if not (mt76 / "mt7921/mcu.c").exists():
        print(f"SKIP: no mt76 in {mt76} (openwrt/mt76 {UPSTREAM[:7]});\n"
              "  git submodule update --init reference/mt76")
        return SKIP
    cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not cc or sys.byteorder != "little":
        print("SKIP: no C compiler, or not a little-endian host")
        return SKIP

    for rel, want in PINNED.items():
        if hashlib.sha256((mt76 / rel).read_bytes()).hexdigest() != want:
            raise SystemExit(f"{mt76 / rel} is not the one of openwrt/mt76 {UPSTREAM[:7]}. If the\n"
                             "submodule was moved on purpose, look at what changed and pin it anew.")

    ours = run(sys.argv[1], "--payloads").splitlines()
    tunings = list(dict.fromkeys(w for w in (x.split()[0] for x in ours) if LABEL.fullmatch(w)))
    with tempfile.TemporaryDirectory() as d:
        c = Path(d) / "mt76_payloads.c"
        c.write_text(source(mt76, tunings))
        run(*shlex.split(cc), "-std=gnu11", "-w", "-o", f"{d}/a", str(c))
        theirs = run(f"{d}/a").splitlines()

    kinds = {tuple(x.split()[1:3]) for x in theirs}
    extra = sorted({tuple(x.split()[1:3]) for x in ours} - kinds)
    mine = [x for x in ours if tuple(x.split()[1:3]) in kinds]
    bad = 0
    for a, b in zip(mine, theirs):
        if a != b:
            bad += 1
            print(f"DIFFERENT\n  ours {a}\n  mt76 {b}")
    if len(mine) != len(theirs):
        bad += 1
        print(f"{len(mine)} commands of ours, {len(theirs)} of mt76's")
    if len(tunings) != CHANNELS or len(theirs) != COMMANDS:
        raise SystemExit(f"{len(theirs)} commands on {len(tunings)} channels, not {COMMANDS} on {CHANNELS}")
    print(f"{len(theirs)} commands, {len(kinds)} kinds, {len(tunings)} channels: "
          + (f"{bad} DIFFERENT" if bad else "every byte as mt76 sends it"))
    print("sent too, not compared here: " + ", ".join(" ".join(e) for e in extra))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
