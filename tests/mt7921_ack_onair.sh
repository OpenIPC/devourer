#!/usr/bin/env bash
# mt7921_ack_onair.sh — ACK, retransmission and TX reports of an MT7921/MT7922
# PCIe card, judged by a USB adapter on the same machine.
#
#   sudo DEVOURER_MT7921_FW_DIR=<fw-dir> PEER_PID=0xb812 \
#        tests/mt7921_ack_onair.sh <bdf>
#
# One end sends numbered unicast QoS-Data with a retry limit and TX reports on,
# the other receives and logs every copy it hears (`rx.seq`). Five cells:
#
#   answer-off  the USB adapter sends, the card's responder is not armed
#   answer-on   the same with the responder armed
#   answer-clear  the same, armed at bring-up and cleared before the first frame
#   send-off    the card sends, nobody answers
#   send-on     the card sends, the USB adapter's responder is armed
#
# Off: about 1 + RETRY_LIMIT copies of each frame, none reported delivered.
# On: about one copy, nearly all reported delivered. In the send cells the
# card's own count of attempts must also match the copies heard: a chip that
# reports an ACK it never waited for passes any test that asks only the sender.
#
# PEER_VID/PEER_PID: an adapter whose backend has TX reports and an ACK
# responder. Two of one model: DEVOURER_USB_BUS and DEVOURER_USB_PORT.
# Exit 0 pass, 1 fail (txdemo's own failure too), 77 no verdict: a receiver that did
# not come up, arm or clear, or fewer than 95 % of FRAMES heard or 99 % reported.
# shellcheck disable=SC2030,SC2031 # each end's settings stay in its subshell
set -u
BDF="${1:?bdf}"
HERE="$(cd "$(dirname "$0")" && pwd)"
BUILD=${BUILD:-$HERE/../build}
PEER_VID=${PEER_VID:-0x0bda}; PEER_PID=${PEER_PID:?the USB adapter, e.g. 0xb812}
CH=${CH:-149}; RATE=${RATE:-MCS3}; FRAMES=${FRAMES:-1000}; GAP_US=${GAP_US:-8000}
RETRY_LIMIT=${RETRY_LIMIT:-7}
[ "$RETRY_LIMIT" -ge 2 ] || { echo "RETRY_LIMIT: 2 or more; below, off and on can't be told apart" >&2; exit 2; }
CARD_QDB=${CARD_QDB:--64}; PEER_QDB=${PEER_QDB:--64} # power, quarter dB
TX_SA=${TX_SA:-02:79:21:00:00:01}; RX_MAC=${RX_MAC:-02:79:21:00:00:02}
OUT=${OUT:-$(mktemp -d /tmp/mt7921_ack.XXXXXX)}
[ "$(id -u)" = 0 ] || { echo "run as root" >&2; exit 2; }
[ -n "${DEVOURER_MT7921_FW_DIR:-}" ] || { echo "set DEVOURER_MT7921_FW_DIR" >&2; exit 2; }
mkdir -p "$OUT"
rx=
stop_rx() { [ -z "$rx" ] || { kill -TERM "$rx" 2>/dev/null; wait "$rx" 2>/dev/null; rx=; }; }
trap stop_rx EXIT
trap 'exit 130' INT TERM HUP

card_run() { # program: exec, so that a signal reaches mt7921_run.sh
  exec bash "$HERE/mt7921_run.sh" "$BDF" "$BUILD/$1"; }
peer_run() {
  export DEVOURER_VID="$PEER_VID" DEVOURER_PID="$PEER_PID"
  exec "$BUILD/$1"; }

cell() { # name, sender (card|peer), responder armed (0|1|2: armed, then cleared)
  local name=$1 from=$2 armed=$3 to=peer; [ "$from" = peer ] && to=card
  local want="URBs submitted|MT7921 up:"
  (
    export DEVOURER_CHANNEL="$CH" DEVOURER_LOG_LEVEL=info DEVOURER_RX_PCTR=1
    export DEVOURER_RX_AGG_SA="$TX_SA"
    [ "$armed" != 0 ] && export DEVOURER_ACK_RESPONDER="$RX_MAC"
    [ "$armed" = 2 ] && export DEVOURER_ACK_DISARM_AFTER_MS=500
    "${to}_run" rxdemo
  ) >"$OUT/$name.rx" 2>"$OUT/$name.rx.err" &
  rx=$!
  case $armed in 1) want="ACK responder armed" ;; 2) want="ACK responder cleared" ;; esac
  for _ in $(seq 100); do
    grep -qE "$want" "$OUT/$name.rx.err" && break
    kill -0 "$rx" 2>/dev/null || break
    sleep 0.25
  done
  grep -qE "$want" "$OUT/$name.rx.err" || {
    echo "ABORT: $name: the receiver never said '$want'" >&2
    tail -5 "$OUT/$name.rx.err" >&2; exit 77; }
  sleep 1
  (
    export DEVOURER_CHANNEL="$CH" DEVOURER_LOG_LEVEL=info DEVOURER_TX_RATE="$RATE"
    export DEVOURER_TX_QOS_DATA=1 DEVOURER_TX_SA="$TX_SA" DEVOURER_TX_RA="$RX_MAC"
    export DEVOURER_TX_PAYLOAD_BYTES=200 DEVOURER_TX_GAP_US="$GAP_US"
    export DEVOURER_TX_FRAMES="$FRAMES" DEVOURER_TX_WITH_RX=thread
    export DEVOURER_TX_REPORT=1 DEVOURER_TX_RETRY_LIMIT="$RETRY_LIMIT"
    export DEVOURER_TX_RETRY_FALLBACK=off
    if [ "$from" = card ]; then
      # The card counts an ACK only to its own address, which this sets.
      export DEVOURER_ACK_RESPONDER="$TX_SA" DEVOURER_TX_PWR_OFFSET_QDB="$CARD_QDB"
    else
      export DEVOURER_TX_PWR_OFFSET_QDB="$PEER_QDB"
    fi
    "${from}_run" txdemo
  ) >"$OUT/$name.tx" 2>"$OUT/$name.tx.err"
  echo $? >"$OUT/$name.tx.rc"
  sleep 0.5
  stop_rx
}

cell answer-off peer 0
cell answer-on  peer 1
cell answer-clear peer 2
cell send-off   card 0
cell send-on    card 1

python3 - "$OUT" "$FRAMES" "$RETRY_LIMIT" "$HERE" <<'PY'
import collections, os, sys
out, frames, limit = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
sys.path.insert(0, sys.argv[4])
from devourer_events import iter_events

def events(name, ev):
    with open(os.path.join(out, name), errors="replace") as f:
        return [e for e in iter_events(f) if e.get("ev") == ev]

bad = few = 0
print(f"{'cell':<13}{'heard':>7}{'copies':>8}{'per frame':>11}"
      f"{'reports':>9}{'delivered':>11}{'attempts':>10}")
for cell in ("answer-off", "answer-on", "answer-clear", "send-off", "send-on"):
    copies = collections.Counter(int(e["pctr"]) for e in events(cell + ".rx", "rx.seq")
                                 if not e.get("crc"))
    rep = events(cell + ".tx", "tx.report")
    heard, total = len(copies), sum(copies.values())
    ok = sum(1 for r in rep if r.get("ok"))
    attempts = sum(1 + r.get("retries", 0) for r in rep)
    per = total / heard if heard else 0
    print(f"{cell:<13}{heard:>7}{total:>8}{per:>11.2f}{len(rep):>9}{ok:>11}{attempts:>10}")
    with open(os.path.join(out, cell + ".tx.rc")) as f:
        rc = int(f.read())
    if rc:
        bad += 1
        print(f"  {cell}: txdemo ended with {rc}")
        continue
    if heard < 0.95 * frames or len(rep) < 0.99 * frames:
        few += 1
        continue
    if cell.endswith("on"):
        good = per <= 1.25 and ok >= 0.98 * len(rep)
    else:
        good = per >= 0.6 * (1 + limit) and ok == 0
    if cell.startswith("send"):
        good = good and abs(total - attempts) <= 0.1 * attempts
    if not good:
        bad += 1
        print(f"  {cell}: not as expected")
print("logs:", out)
print("FAIL" if bad else "INCONCLUSIVE: too few frames" if few else "PASS")
sys.exit(1 if bad else 77 if few else 0)
PY
