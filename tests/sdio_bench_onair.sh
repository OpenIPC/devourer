#!/usr/bin/env bash
# sdio_bench_onair.sh — on-air TX throughput of an SDIO DUT (RTL8733BS), the
# README table metric: the DUT floods at zero gap and an SDR on the bench host
# measures channel occupancy (tests/sdr_duty.py), Mbps = duty x PHY rate.
# tests/bench_onair.py does this for USB adapters on the SDR's own host; here
# the transmitter is on another machine, so the flood is started over ssh.
#
#   BOARD=root@board.example tests/sdio_bench_onair.sh
#
# Per band: the idle floor and the idle occupancy at that floor are measured
# first with the DUT silent, and printed beside the flood figure — whatever
# else is on the channel counts as occupancy, and the idle column is how much
# of the result that could be. The SDR sees the DUT from across the room, so a
# weak flood can also sit under the threshold and read low.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BOARD="${BOARD:?set BOARD=user@host of the SDIO board}"
BOARD_DIR="${BOARD_DIR:-/tmp/dvr}"
SDIO_DEV="${SDIO_DEV:-/dev/devourer_sdio0}"
BW="${BW:-20}"   # 20 or 40
# channel:centre-Hz. The SDR is tuned to the centre of what is transmitted,
# which at 40 MHz is the pair's centre and not the primary channel's.
if [ "$BW" = 40 ]; then
  BANDS="${BANDS:-36:5190e6 149:5755e6}"
else
  BANDS="${BANDS:-6:2437e6 36:5180e6 149:5745e6}"
fi
MCS="${MCS:-7}"
SIZE="${SIZE:-1500}"
SECS="${SECS:-4}"
REPS="${REPS:-3}"
OUT="${OUT:-/tmp/devourer-sdio-bench}"
SUDO="${SUDO-sudo}"
SSH="${SSH:-ssh -o BatchMode=yes -o ConnectTimeout=10 -o LogLevel=ERROR}"

mkdir -p "$OUT"
# shellcheck source=tests/sdio_harness_lib.sh
. "$HERE/sdio_harness_lib.sh"
SSHPID=""
stop_flood() {
  remote_signal tx INT
  [ -n "$SSHPID" ] && wait_bounded "$SSHPID" 15
  SSHPID=""
}
trap stop_flood EXIT INT TERM

$SSH "$BOARD" "test -x $BOARD_DIR/txdemo && test -c $SDIO_DEV" ||
  { echo "board not ready: need $BOARD_DIR/txdemo and $SDIO_DEV" >&2; exit 2; }

duty() { # $1=freq [$2=floor dB] -> "<duty%> <noise dB> <Mbps>", empty on failure
  local floor=()
  [ $# -ge 2 ] && floor=(--noise-db "$2")
  $SUDO python3 "$HERE/sdr_duty.py" --freq "$1" --rate 25e6 --secs "$SECS" \
      --mcs "$MCS" --bw "$BW" "${floor[@]}" 2>&1 |
    sed -n 's/.*duty=\([0-9.]*\)%  noise=\([-0-9.]*\)dB.*on_air~=\([0-9.]*\)Mbps.*/\1 \2 \3/p'
}

printf '%-5s %-11s %-10s %s\n' "ch" "floor dB" "idle duty" "flood duty / Mbps per rep"
for b in $BANDS; do
  ch="${b%%:*}" freq="${b#*:}"
  read -r _ floor _ <<<"$(duty "$freq")"
  [ -n "${floor:-}" ] || { echo "ch $ch: SDR returned nothing" >&2; exit 1; }
  read -r idle _ _ <<<"$(duty "$freq" "$floor")"
  line=""
  for r in $(seq 1 "$REPS"); do
    $SSH "$BOARD" "$(remote_cmd tx DEVOURER_SDIO_DEV="$SDIO_DEV" \
        DEVOURER_CHANNEL="$ch" DEVOURER_HOP_BW="$BW" DEVOURER_TX_RATE="MCS$MCS/$BW" \
        DEVOURER_TX_PAYLOAD_BYTES="$SIZE" DEVOURER_TX_GAP_US=0 \
        DEVOURER_LOG_LEVEL=warn DEVOURER_EVENTS=off ./txdemo)" \
      > /dev/null 2> "$OUT/tx_${ch}_$r.err" &
    SSHPID=$!
    sleep 8
    if ! kill -0 "$SSHPID" 2>/dev/null; then
      echo "ch $ch: DUT txdemo died: $(tail -1 "$OUT/tx_${ch}_$r.err")" >&2
      exit 1
    fi
    read -r d _ mbps <<<"$(duty "$freq" "$floor")"
    stop_flood
    line="$line  ${d:-?}% / ${mbps:-?}"
    sleep 2
  done
  printf '%-5s %-11s %-10s%s\n' "$ch" "$floor" "${idle:-?}%" "$line"
done
