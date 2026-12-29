#!/usr/bin/env bash
# mt7921_channels_onair.sh — does an MT7921/MT7922 PCIe card send on these channels?
# A USB adapter on the same machine counts.
#
#   sudo DEVOURER_MT7921_FW_DIR=<fw-dir> PEER_PID=0xb812 \
#        tests/mt7921_channels_onair.sh <bdf> [channel...]
#
# On each channel the card sends FRAMES numbered broadcasts, MCS7 and 6M by turns, at
# CARD_QDB (quarter dB) under its full power. A broadcast has no second try, and on
# 2.4 GHz some are lost at the receiver (docs/mt7921.md, "Other channels"), so MIN_PCT,
# the least that has to arrive of each rate, is 95 above channel 14 and 50 up to it.
#
# You decide which channels you may send on. Exit 0 pass, 1 fail, 77 no receiver
# and nothing failed before that.
set -u
BDF="${1:?bdf}"; shift
[ $# -gt 0 ] || set -- 149 1 6 11 13 44 157 165
HERE="$(cd "$(dirname "$0")" && pwd)"
BUILD=${BUILD:-$HERE/../build}
PEER_VID=${PEER_VID:-0x0bda}; PEER_PID=${PEER_PID:?the USB adapter, e.g. 0xb812}
FRAMES=${FRAMES:-1000}; CARD_QDB=${CARD_QDB:--64}; TX_SA=${TX_SA:-02:79:21:00:00:01}
OUT=${OUT:-$(mktemp -d /tmp/mt7921_channels.XXXXXX)}
[ "$(id -u)" = 0 ] || { echo "run as root" >&2; exit 2; }
[ -n "${DEVOURER_MT7921_FW_DIR:-}" ] || { echo "set DEVOURER_MT7921_FW_DIR" >&2; exit 2; }
case $FRAMES in *[!0-9]*|''|0|1) echo "FRAMES: 2 or more" >&2; exit 2;; esac
mkdir -p "$OUT"
export DEVOURER_LOG_LEVEL=info
rx='' bad=0
stop_rx() { [ -z "$rx" ] || { kill -TERM "$rx" 2>/dev/null; wait "$rx" 2>/dev/null; rx=; }; }
trap stop_rx EXIT
trap 'exit 130' INT TERM HUP

for ch in "$@"; do
  DEVOURER_VID="$PEER_VID" DEVOURER_PID="$PEER_PID" DEVOURER_CHANNEL="$ch" \
    DEVOURER_RX_PCTR=1 DEVOURER_RX_AGG_SA="$TX_SA" \
    "$BUILD/rxdemo" >"$OUT/$ch.rx" 2>"$OUT/$ch.rx.err" &
  rx=$!
  for _ in $(seq 100); do
    grep -q "URBs submitted" "$OUT/$ch.rx.err" && break
    kill -0 "$rx" 2>/dev/null || break
    sleep 0.1
  done
  grep -q "URBs submitted" "$OUT/$ch.rx.err" || {
    echo "channel $ch: the receiver did not start" >&2
    tail -3 "$OUT/$ch.rx.err" >&2
    [ $bad = 0 ] && exit 77
    exit 1; }
  DEVOURER_CHANNEL="$ch" DEVOURER_TX_RATE=MCS7 DEVOURER_TX_ALT_RATE=6M \
    DEVOURER_TX_QOS_DATA=1 DEVOURER_TX_SA="$TX_SA" DEVOURER_TX_PAYLOAD_BYTES=200 \
    DEVOURER_TX_GAP_US=1500 DEVOURER_TX_FRAMES="$FRAMES" \
    DEVOURER_TX_PWR_OFFSET_QDB="$CARD_QDB" RUN_TIMEOUT=30 \
    bash "$HERE/mt7921_run.sh" "$BDF" "$BUILD/txdemo" >"$OUT/$ch.tx" 2>"$OUT/$ch.tx.err"
  rc=$?
  sleep 0.3
  stop_rx
  min=${MIN_PCT:-$([ "$ch" -gt 14 ] && echo 95 || echo 50)}
  python3 - "$OUT/$ch.rx" "$ch" "$FRAMES" "$min" "$rc" "$HERE" <<'PY' || bad=1
import sys
path, ch, frames, least, rc = sys.argv[1], *map(int, sys.argv[2:6])
sys.path.insert(0, sys.argv[6])
from devourer_events import iter_events

# rx.seq's index of MCS7 (up to AC, AX adapters) and 6M: the even and the odd ones
RATE = ((19, 135), (4,))
heard, other = {0: set(), 1: set()}, 0
with open(path, errors="replace") as f:
    for e in iter_events(f):
        if e.get("ev") == "rx.seq" and not e.get("crc") and int(e["pctr"]) < frames:
            i = int(e["pctr"]) & 1
            if e.get("rate") in RATE[i]:
                heard[i].add(int(e["pctr"]))
            else:
                other += 1
sent = [(frames + 1) // 2, frames // 2]
good = rc == 0 and not other and all(100 * len(heard[i]) >= least * sent[i] for i in (0, 1))
print(f"channel {ch:>3}: MCS7 {len(heard[0])} of {sent[0]}, 6M {len(heard[1])} of {sent[1]}"
      + ("" if good else f"   txdemo exit {rc}" if rc else f"   {other} at another rate" if other
         else f"   NOT {least} %"))
sys.exit(not good)
PY
done
echo "logs: $OUT"
[ $bad = 0 ] && echo PASS || echo FAIL
exit $bad
