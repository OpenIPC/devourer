#!/usr/bin/env bash
# sdio_usb_timing.sh — one die on two buses, timed on one host: an RTL8733BS in
# the board's SD slot and an RTL8733BU on its USB port, same firmware, same
# MAC, same PHY tables, same demo binaries. Three measurements per bus:
#
#   reg      register round-trip latency on the live chip (tests/reglat.cpp)
#   tsf      ReadTsf() from one thread while the RX loop runs on another, on
#            the channel as it is and then under a flood from a bench adapter
#            (tests/tsf_under_rx.cpp)
#   depart   submit-to-air jitter of host-pushed data frames: the DUT stamps
#            each frame with its TSF and host clock (tests/dl_departure_tx.cpp),
#            a bench witness latches them in hardware (tests/txegress_witness),
#            tests/txegress_analyze.py fits one against the other
#
#   BOARD=root@board.example tests/sdio_usb_timing.sh [reg] [tsf] [depart]
#
# Run as yourself; only the bench adapters are raised ($SUDO). The board needs
# reglat, tsf_under_rx and dl_departure_tx in $BOARD_DIR, the SDIO function on
# the shim, and the USB module enumerated. The two modules are separate parts
# with their own antennas: the register and TSF figures compare the buses, the
# departure figure compares the two links as well.
#
# Exits 1 if any cell produced no result.
#
# TEMP_CMD, if set, is run on the board and printed with every cell. On a
# small SoC board the register tail and the board's survival both follow its
# temperature and load more than they follow the bus under test.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
BOARD="${BOARD:?set BOARD=user@host of the board}"
BOARD_DIR="${BOARD_DIR:-/tmp/dvr}"
SDIO_DEV="${SDIO_DEV:-/dev/devourer_sdio0}"
USB_ID="${USB_ID:-0bda:b733}"       # the USB sibling on the board
FLOOD="${FLOOD:-2357:012d}"         # bench adapter that floods the channel
WITNESS="${WITNESS:-2357:012d}"     # bench adapter that witnesses departures
BUSES="${BUSES:-usb sdio}"
CH="${CH:-149}"
REPS="${REPS:-2}"
READS="${READS:-2000}"
FLOOD_RATE="${FLOOD_RATE:-MCS7/20}"     # what the flood is sent at
FLOOD_MIN_FPS="${FLOOD_MIN_FPS:-1000}"  # below this a flood cell is refused
DEPART_SECS="${DEPART_SECS:-30}"
DEPART_FRAMES="${DEPART_FRAMES:-2500}"
DEPART_GAP_US="${DEPART_GAP_US:-8000}"
RT="${RT:-0}"                       # 1: reglat under SCHED_FIFO
TEMP_CMD="${TEMP_CMD:-}"
OUT="${OUT:-/tmp/devourer-bus-timing}"
SUDO="${SUDO-sudo}"
SSH="${SSH:-ssh -o BatchMode=yes -o ConnectTimeout=10 -o LogLevel=ERROR}"
QUIET="DEVOURER_LOG_LEVEL=error DEVOURER_EVENTS=off"

mkdir -p "$OUT"
# shellcheck source=tests/sdio_harness_lib.sh
. "$HERE/sdio_harness_lib.sh"

cleanup() {
  local_signal flood INT
  local_signal witness TERM
  remote_signal dut INT
}
trap cleanup EXIT INT TERM
FAILED=0
missing() { # a cell with no result: say so, and fail the run at the end
  echo "   NO RESULT: $*"
  FAILED=1
}

bus_env() {
  case "$1" in
  sdio) echo "DEVOURER_SDIO_DEV=$SDIO_DEV" ;;
  usb) echo "DEVOURER_VID=0x${USB_ID%:*} DEVOURER_PID=0x${USB_ID#*:}" ;;
  *) echo "unknown bus $1" >&2; exit 2 ;;
  esac
}
temp() { [ -n "$TEMP_CMD" ] && printf ' [%s]' "$($SSH "$BOARD" "$TEMP_CMD" 2>/dev/null)"; }
on_board() { # $1=bus, rest = command; stdout only
  local bus="$1"
  shift
  $SSH "$BOARD" "$(remote_cmd dut $(bus_env "$bus") DEVOURER_CHANNEL="$CH" $QUIET "$@")" 2>/dev/null
}

phase_reg() {
  echo "== register latency, live chip, ch $CH (us)"
  for bus in $BUSES; do
    for r in $(seq 1 "$REPS"); do
      printf -- '-- %s rep %s%s\n' "$bus" "$r" "$(temp)"
      local rows
      rows=$(on_board "$bus" DEVOURER_REGLAT_UP="$CH" DEVOURER_REGLAT_RT="$RT" ./reglat |
        sed -n 's/ x[0-9]*: mean=\([0-9.]*\) p50=\([0-9.]*\) p90=[0-9.]* p99=\([0-9.]*\) min=[0-9.]* max=\([0-9.]*\) .*/ | mean \1 p50 \2 p99 \3 max \4/p')
      # The chain row is the last one a live chip prints; without it the
      # bring-up failed, whatever earlier rows made it out.
      case "$rows" in
      *"chain"*) echo "$rows" ;;
      *) missing "reglat $bus rep $r" ;;
      esac
    done
  done
}

phase_tsf() {
  echo "== ReadTsf during RX, ch $CH"
  [ -x "$ROOT/build/txdemo" ] || { echo "no build/txdemo for the flood" >&2; return 1; }
  for bus in $BUSES; do
    for load in quiet flood; do
      if [ "$load" = flood ]; then
        local_run flood env DEVOURER_VID="0x${FLOOD%:*}" DEVOURER_PID="0x${FLOOD#*:}" \
          DEVOURER_CHANNEL="$CH" DEVOURER_TX_RATE="$FLOOD_RATE" DEVOURER_TX_GAP_US=0 $QUIET \
          timeout --signal=INT $((REPS * 45 + 60)) "$ROOT/build/txdemo" > /dev/null 2>&1 &
        sleep 6
      fi
      for r in $(seq 1 "$REPS"); do
        printf -- '-- %s %s rep %s%s\n' "$bus" "$load" "$r" "$(temp)"
        local line
        line=$(on_board "$bus" ./tsf_under_rx "$READS" 2000 | grep -F '"ev":"tsf_under_rx"')
        # A flood cell the flood did not reach is not a flood cell.
        local fps
        fps=$(echo "$line" | sed -n 's/.*"rx_fps":\([0-9]*\).*/\1/p')
        if [ -n "$line" ] && [ "$load" = flood ] && [ "${fps:-0}" -lt "$FLOOD_MIN_FPS" ]; then
          missing "tsf_under_rx $bus flood rep $r: only ${fps:-0} frames/s arrived"
        elif [ -n "$line" ]; then
          echo "   $(echo "$line" | sed 's/.*"reads":/reads /; s/[{}"]//g; s/,/ /g')"
        else
          missing "tsf_under_rx $bus $load rep $r"
        fi
      done
      [ "$load" = flood ] && { local_signal flood INT; wait 2>/dev/null; sleep 2; }
    done
  done
}

phase_depart() {
  echo "== submit-to-air, ch $CH, witness $WITNESS"
  [ -x "$ROOT/build/txegress_witness" ] ||
    { echo "no build/txegress_witness" >&2; return 1; }
  for bus in $BUSES; do
    for r in $(seq 1 "$REPS"); do
      local log="$OUT/depart_${bus}_$r.jsonl"
      local_run witness env DEVOURER_VID="0x${WITNESS%:*}" DEVOURER_PID="0x${WITNESS#*:}" \
        DEVOURER_CHANNEL="$CH" $QUIET "$ROOT/build/txegress_witness" "$DEPART_FRAMES" \
        > "$log" 2> "$OUT/depart_${bus}_$r.err" &
      local wpid=$!
      sleep 8
      printf -- '-- %s rep %s%s\n' "$bus" "$r" "$(temp)"
      on_board "$bus" GAP_US="$DEPART_GAP_US" ./dl_departure_tx "$DEPART_SECS" > /dev/null
      wait_bounded "$wpid" 10 || { local_signal witness TERM; wait "$wpid" 2>/dev/null; }
      local verdict
      verdict=$(python3 "$HERE/txegress_analyze.py" "$log" --transport "$bus" 2>&1)
      echo "$verdict" | grep -v '^$' | sed 's/^/   /'
      echo "$verdict" | grep -qF 'txeg.verdict' || missing "departure fit $bus rep $r"
    done
  done
}

[ $# -gt 0 ] || set -- reg tsf depart
for phase in "$@"; do
  case "$phase" in
  reg) phase_reg ;;
  tsf) phase_tsf ;;
  depart) phase_depart ;;
  *) echo "unknown phase $phase (reg|tsf|depart)" >&2; exit 2 ;;
  esac
done
exit "$FAILED"
