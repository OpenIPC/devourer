#!/usr/bin/env bash
# sdio_rx_onair.sh — on-air RX delivery INTO an SDIO DUT (RTL8733BS): a USB
# adapter on the bench host transmits bounded canonical-SA bursts, the DUT on
# the board receives, and the DUT's canonical-SA hit count is read against the
# transmitter's submitted frames. The mirror of tests/sdio_tx_onair.sh — same
# rig, same environment knobs, opposite direction.
#
#   BOARD=root@board.example tests/sdio_rx_onair.sh
#
# Run as yourself (the ssh needs your key); only the bench transmitter is
# raised ($SUDO). The board must hold the function on the shim with rxdemo in
# $BOARD_DIR. Every figure here is a property of the pair, and of the
# transmitter's power and antennas as much as of the DUT's receiver.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
TXDEMO="${TXDEMO:-$ROOT/build/txdemo}"

BOARD="${BOARD:?set BOARD=user@host of the SDIO board}"
BOARD_DIR="${BOARD_DIR:-/tmp/dvr}"
SDIO_DEV="${SDIO_DEV:-/dev/devourer_sdio0}"
TX="${TX:-2357:012d}"   # bench transmitter vid:pid
CH="${CH:-6}"
RATES="${RATES:-6M MCS0/20 MCS7/20}"
REPS="${REPS:-3}"
FRAMES="${FRAMES:-2000}"
GAP_US="${GAP_US:-2000}"
BW="${BW:-}"
# EXTRA_TX_ENV reaches the bench transmitter and EXTRA_RX_ENV the board's
# rxdemo; a narrowband cell needs DEVOURER_NB_BW=10 in each.
EXTRA_TX_ENV="${EXTRA_TX_ENV:-}"
EXTRA_RX_ENV="${EXTRA_RX_ENV:-}"
OUT="${OUT:-/tmp/devourer-sdio-rx}"
SUDO="${SUDO-sudo}"
SSH="${SSH:-ssh -o BatchMode=yes -o ConnectTimeout=10 -o LogLevel=ERROR}"

mkdir -p "$OUT"
# shellcheck source=tests/sdio_harness_lib.sh
. "$HERE/sdio_harness_lib.sh"
: > "$OUT/results.tsv"

SSHPID=""
cleanup() {
  remote_signal rx INT
  [ -n "$SSHPID" ] && wait_bounded "$SSHPID" 15
  local_signal tx INT
}
trap cleanup EXIT INT TERM

[ -x "$TXDEMO" ] || { echo "no txdemo at $TXDEMO" >&2; exit 2; }
$SSH "$BOARD" "test -x $BOARD_DIR/rxdemo && test -c $SDIO_DEV" ||
  { echo "board not ready: need $BOARD_DIR/rxdemo and $SDIO_DEV" >&2; exit 2; }

rx_bw_env="" tx_bw_env=""
if [ -n "$BW" ]; then
  rx_bw_env="DEVOURER_BW=$BW"
  tx_bw_env="DEVOURER_HOP_BW=$BW"
fi

# One DUT RX session per probe: rxdemo samples its per-hit events, and only
# the summary it prints on a clean stop carries the exact count. That makes
# every probe a full SDIO bring-up and teardown as well.
probe() { # $1=rate $2=frames $3=tag -> "<submitted> <hits> <malformed>"
  local rate="$1" frames="$2" tag="$3" sent hit bad
  $SSH "$BOARD" "$(remote_cmd rx DEVOURER_SDIO_DEV="$SDIO_DEV" \
      DEVOURER_CHANNEL="$CH" $rx_bw_env $EXTRA_RX_ENV DEVOURER_LOG_LEVEL=info ./rxdemo)" \
    > "$OUT/rx_$tag.jsonl" 2> "$OUT/rx_$tag.err" &
  SSHPID=$!
  sleep 8
  if ! kill -0 "$SSHPID" 2>/dev/null; then
    echo "DUT rxdemo died during bring-up: $(tail -1 "$OUT/rx_$tag.err")" >&2
    echo "0 0 0"
    return
  fi
  local_run tx env DEVOURER_VID="0x${TX%:*}" DEVOURER_PID="0x${TX#*:}" \
    DEVOURER_CHANNEL="$CH" $tx_bw_env DEVOURER_TX_RATE="$rate" \
    DEVOURER_TX_GAP_US="$GAP_US" DEVOURER_TX_FRAMES="$frames" \
    DEVOURER_LOG_LEVEL=warn $EXTRA_TX_ENV timeout --signal=INT 120 "$TXDEMO" \
    > "$OUT/tx_$tag.jsonl" 2> "$OUT/tx_$tag.err"
  sleep 1
  remote_signal rx INT
  wait_bounded "$SSHPID" 15 ||
    echo "DUT rxdemo did not stop on SIGINT — $tag is not a clean session" >&2
  SSHPID=""
  # tx.frame is only printed for the first frames; the frame bound is the
  # count once any were accepted.
  sent=0
  grep -q '"ev":"tx.frame","n":[0-9]*,"rc":1' "$OUT/tx_$tag.jsonl" && sent=$frames
  hit=$(grep -F '"ev":"rx.txhit"' "$OUT/rx_$tag.jsonl" | grep -F '"final":1' |
        grep -o '"hits":[0-9]*' | cut -d: -f2)
  bad=$(grep -o 'malformed=[0-9]*' "$OUT/rx_$tag.err" | tail -1 | cut -d= -f2)
  echo "$sent ${hit:-0} ${bad:-?}"
}

cd "$ROOT" || exit 2

echo "== preflight: 300 frames at 6M on ch $CH from $TX"
read -r psent phit _ <<<"$(probe 6M 300 preflight)"
echo "   submitted=$psent DUT hits=$phit"
if [ "$psent" -eq 0 ]; then
  echo "ABORT: the bench transmitter sent nothing — see $OUT/tx_preflight.err" >&2
  exit 1
fi
if [ "$phit" -eq 0 ]; then
  echo "ABORT: the DUT decoded none of $psent frames." >&2
  echo "       $(grep -o 'RX: stopped.*' "$OUT/rx_preflight.err" | tail -1)" >&2
  echo "       frames=0 there too means its receive path, not this pairing." >&2
  exit 1
fi

printf '\n%-12s %-4s %-10s %-16s %s\n' "rate" "rep" "submitted" "DUT hits" "malformed aggregates"
for RATE in $RATES; do
  for r in $(seq 1 "$REPS"); do
    read -r sent hit bad <<<"$(probe "$RATE" "$FRAMES" "${RATE//\//-}_$r")"
    pct=$(python3 -c "print('%.1f' % (100.0*$hit/$sent) if $sent else 0)")
    printf '%-12s %-4s %-10s %-16s %s\n' "$RATE" "$r" "$sent" "$hit ($pct%)" "$bad"
    printf '%s\t%s\t%s\t%s\n' "$RATE" "$r" "$sent" "$pct" >> "$OUT/results.tsv"
  done
done

python3 - "$OUT/results.tsv" <<'EOF'
import sys, statistics as st
rows = [l.rstrip("\n").split("\t") for l in open(sys.argv[1]) if l.strip()]
print("\nper-rate summary (mean / min-max over reps)")
for rate in dict.fromkeys(r[0] for r in rows):
    v = [float(r[3]) for r in rows if r[0] == rate]
    print("  %-12s %5.1f%% (%.1f-%.1f)" % (rate, st.mean(v), min(v), max(v)))
EOF
