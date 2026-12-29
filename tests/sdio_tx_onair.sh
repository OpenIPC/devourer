#!/usr/bin/env bash
# sdio_tx_onair.sh — on-air TX delivery of an SDIO DUT (RTL8733BS), per rate,
# against one or two USB witnesses on the bench host.
#
# The DUT lives on another machine (the embedded board that owns the SDIO
# slot), so this script runs on the bench host and drives the board over ssh:
# the witnesses stay up for the whole run, and each probe is one bounded
# txdemo burst on the board (DEVOURER_TX_FRAMES, so it leaves through the
# ordinary Stop() path). Delivery is witness-decoded canonical-SA frames over
# frames the DUT reports submitted.
#
#   BOARD=root@board.example tests/sdio_tx_onair.sh
#
# Run it as yourself, not under sudo: the ssh to the board has to use your
# key. Only the witnesses are raised ($SUDO, default "sudo").
#
# The board must already hold the function on the shim (tests/sdio_shim_bind.sh)
# with txdemo in $BOARD_DIR. Two witnesses are the default because a single
# receiver measures itself as much as the transmitter: a rate that is clean on
# one and dead on the other is the receiver's cliff, not the DUT's.
#
# The run opens with a preflight burst at a robust rate and aborts with a
# diagnosis if no witness decodes it — before spending minutes on a matrix of
# zeros. REPS identical probes per rate give the spread; read a difference
# between two rates against it.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
RXDEMO="${RXDEMO:-$ROOT/build/rxdemo}"

BOARD="${BOARD:?set BOARD=user@host of the SDIO board}"
BOARD_DIR="${BOARD_DIR:-/tmp/dvr}"
SDIO_DEV="${SDIO_DEV:-/dev/devourer_sdio0}"
# "vid:pid" per witness, space separated.
WITNESSES="${WITNESSES:-35bc:0101 0bda:a81a}"
CH="${CH:-6}"
RATES="${RATES:-6M MCS0/20 MCS3/20 MCS7/20}"
REPS="${REPS:-3}"
FRAMES="${FRAMES:-2000}"
GAP_US="${GAP_US:-2000}"
BW="${BW:-}"       # 40 -> a 40 MHz channel on both ends
EXTRA_TX_ENV="${EXTRA_TX_ENV:-}"
EXTRA_RX_ENV="${EXTRA_RX_ENV:-}"   # for the witnesses, e.g. DEVOURER_NB_BW=10
OUT="${OUT:-/tmp/devourer-sdio-tx}"
SUDO="${SUDO-sudo}"
SSH="${SSH:-ssh -o BatchMode=yes -o ConnectTimeout=10 -o LogLevel=ERROR}"

mkdir -p "$OUT"
# shellcheck source=tests/sdio_harness_lib.sh
. "$HERE/sdio_harness_lib.sh"
: > "$OUT/results.tsv"

RXPIDS=""
cleanup() {
  for w in $WITNESSES; do local_signal "witness_${w/:/_}" TERM; done
  # The board-side burst is bounded, but an interrupted run may have left one.
  remote_signal tx INT
  wait 2>/dev/null
}
trap cleanup EXIT INT TERM

[ -x "$RXDEMO" ] || { echo "no rxdemo at $RXDEMO" >&2; exit 2; }
$SSH "$BOARD" "test -x $BOARD_DIR/txdemo && test -c $SDIO_DEV" ||
  { echo "board not ready: need $BOARD_DIR/txdemo and $SDIO_DEV (run sdio_shim_bind.sh bind)" >&2; exit 2; }

# The two demos spell the channel width differently.
rx_bw_env="" tx_bw_env=""
if [ -n "$BW" ]; then
  rx_bw_env="DEVOURER_BW=$BW"
  tx_bw_env="DEVOURER_HOP_BW=$BW"
fi

for w in $WITNESSES; do
  log="$OUT/witness_${w/:/_}.jsonl"
  local_run "witness_${w/:/_}" env DEVOURER_VID="0x${w%:*}" \
    DEVOURER_PID="0x${w#*:}" DEVOURER_CHANNEL="$CH" \
    $rx_bw_env DEVOURER_RX_AGG_SA=canon DEVOURER_RX_ENERGY_MS=500 \
    DEVOURER_LOG_LEVEL=warn $EXTRA_RX_ENV \
    "$RXDEMO" > "$log" 2> "$OUT/witness_${w/:/_}.err" &
  RXPIDS="$RXPIDS $!"
done
sleep 12
i=0
for p in $RXPIDS; do
  i=$((i + 1))
  kill -0 "$p" 2>/dev/null ||
    { echo "witness #$i died during bring-up — see $OUT/witness_*.err" >&2; exit 1; }
done

# One burst. Prints "<submitted> <hits witness1> <hits witness2> ..."
probe() { # $1=rate $2=frames $3=tag
  local rate="$1" frames="$2" tag="$3" w log sent line=""
  declare -A off0
  for w in $WITNESSES; do
    log="$OUT/witness_${w/:/_}.jsonl"
    off0[$w]=$(stat -c%s "$log")
  done
  $SSH "$BOARD" "$(remote_cmd tx DEVOURER_SDIO_DEV="$SDIO_DEV" \
      DEVOURER_CHANNEL="$CH" $tx_bw_env DEVOURER_TX_RATE="$rate" \
      DEVOURER_TX_GAP_US="$GAP_US" DEVOURER_TX_FRAMES="$frames" \
      DEVOURER_LOG_LEVEL=warn $EXTRA_TX_ENV timeout -s INT 120 ./txdemo)" \
    > "$OUT/tx_$tag.jsonl" 2> "$OUT/tx_$tag.err"
  sleep 1.5 # the witnesses' last 500 ms energy window
  # The transport's counter also counts the firmware-download writes of this
  # bring-up; the first tx.stats (emitted after frame 1) gives that baseline.
  local first last
  first=$(grep -o '"submitted":[0-9]*' "$OUT/tx_$tag.jsonl" | head -1 | cut -d: -f2)
  last=$(grep -o '"submitted":[0-9]*' "$OUT/tx_$tag.jsonl" | tail -1 | cut -d: -f2)
  sent=0
  # ...unless no frame was ever accepted, when that first line is the
  # download count alone.
  if [ -n "$first" ] && [ -n "$last" ] &&
     grep -q '"ev":"tx.frame".*"rc":1' "$OUT/tx_$tag.jsonl"; then
    sent=$((last - first + 1))
  fi
  line="$sent"
  for w in $WITNESSES; do
    log="$OUT/witness_${w/:/_}.jsonl"
    line="$line $(python3 - "$log" "${off0[$w]}" <<'EOF'
import sys
sys.path.insert(0, "tests")
from devourer_events import parse_event
f = open(sys.argv[1], "rb"); f.seek(int(sys.argv[2]))
n = 0
for raw in f.read().decode(errors="replace").splitlines():
    ev = parse_event(raw, "rx.energy")
    if ev:
        n += int(ev.get("frames") or 0)
print(n)
EOF
)"
  done
  echo "$line"
}

cd "$ROOT" || exit 2

echo "== preflight: 300 frames at 6M on ch $CH"
read -r -a pf <<<"$(probe 6M 300 preflight)"
echo "   submitted=${pf[0]} witness hits: ${pf[*]:1}"
best=0
for h in "${pf[@]:1}"; do [ "$h" -gt "$best" ] && best=$h; done
if [ "${pf[0]}" -eq 0 ]; then
  echo "ABORT: the DUT submitted nothing — see $OUT/tx_preflight.err" >&2
  tail -5 "$OUT/tx_preflight.err" >&2
  exit 1
fi
if [ "$best" -eq 0 ]; then
  echo "ABORT: no witness decoded a single frame of ${pf[0]} submitted." >&2
  echo "       The DUT accepted the frames, so this is the air or the witnesses," >&2
  echo "       not the bus: check the channel, antennas, and witness bring-up" >&2
  echo "       ($OUT/witness_*.err)." >&2
  exit 1
fi

printf '\n%-12s %-4s %-10s' "rate" "rep" "submitted"
for w in $WITNESSES; do printf ' %-16s' "$w"; done
printf '\n'
for RATE in $RATES; do
  for r in $(seq 1 "$REPS"); do
    read -r -a res <<<"$(probe "$RATE" "$FRAMES" "${RATE//\//-}_$r")"
    printf '%-12s %-4s %-10s' "$RATE" "$r" "${res[0]}"
    row="$RATE\t$r\t${res[0]}"
    for h in "${res[@]:1}"; do
      pct=$(python3 -c "print('%.1f' % (100.0*$h/${res[0]}) if ${res[0]} else 0)")
      printf ' %-16s' "$h ($pct%)"
      row="$row\t$pct"
    done
    printf '\n'
    printf '%b\n' "$row" >> "$OUT/results.tsv"
  done
done

python3 - "$OUT/results.tsv" <<'EOF'
import sys, statistics as st
rows = [l.rstrip("\n").split("\t") for l in open(sys.argv[1]) if l.strip()]
print("\nper-rate summary (mean / min-max over reps, one column per witness)")
for rate in dict.fromkeys(r[0] for r in rows):
    sel = [r for r in rows if r[0] == rate]
    cols = []
    for c in range(3, len(sel[0])):
        v = [float(r[c]) for r in sel]
        cols.append("%5.1f%% (%.1f-%.1f)" % (st.mean(v), min(v), max(v)))
    print("  %-12s %s" % (rate, "   ".join(cols)))
EOF
