#!/usr/bin/env bash
# sdio_unclean_exit.sh — does an SDIO DUT (RTL8733BS) come back after a session
# that never powered the chip down? A SIGKILLed rxdemo leaves the MAC on, the
# firmware running and the interrupt mask armed; the next bring-up has to
# notice (CR is not at its power-on value), run card-disable, and start over.
#
# Three RX delivery probes from one bench transmitter, same rate and channel:
#   clean    — an ordinary session, the control
#   unclean  — the first session after a SIGKILLed one
#   after    — the session after that, which started from a clean stop again
# The unclean probe must log the recovery path and must not deliver less than
# the control by more than the pair's probe-to-probe spread.
#
#   BOARD=root@board.example tests/sdio_unclean_exit.sh
#
# KILL picks what the killed session was doing when the SIGKILL landed:
#   idle   (default) an rxdemo that is up and receiving nothing in particular
#   tx     a txdemo flooding at zero gap, so the kill lands with frames in
#          the chip's TX FIFO and a write possibly on the bus
#   early  an rxdemo killed during bring-up, KILL_AFTER seconds after it
#          starts (one value per round, cycled). The timer runs on the board:
#          power-on, the firmware download and the PHY tables all fit in the
#          first ~1.5 s, finer than an ssh round trip can aim. The last line
#          the victim logged is printed, which is the stage the kill landed
#          in. The MAC may not be powered yet at that point, so this mode
#          does not demand the recovery marker, only that the next session
#          works.
#
# Run as yourself; only the bench transmitter is raised ($SUDO). The board
# must hold the function on the shim with rxdemo in $BOARD_DIR.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
TXDEMO="${TXDEMO:-$ROOT/build/txdemo}"

BOARD="${BOARD:?set BOARD=user@host of the SDIO board}"
BOARD_DIR="${BOARD_DIR:-/tmp/dvr}"
SDIO_DEV="${SDIO_DEV:-/dev/devourer_sdio0}"
TX="${TX:-2357:012d}"
CH="${CH:-36}"
RATE="${RATE:-MCS0/20}"
FRAMES="${FRAMES:-2000}"
ROUNDS="${ROUNDS:-3}"
KILL="${KILL:-idle}"
KILL_AFTER="${KILL_AFTER:-0.03 0.05 0.08 0.10 0.12 0.15 0.30 1.00}"
case "$KILL" in idle | tx | early) ;; *) echo "KILL=idle|tx|early" >&2; exit 2 ;; esac
OUT="${OUT:-/tmp/devourer-sdio-unclean}"
SUDO="${SUDO-sudo}"
SSH="${SSH:-ssh -o BatchMode=yes -o ConnectTimeout=10 -o LogLevel=ERROR}"
RECOVERY_MARK="MAC found powered"

mkdir -p "$OUT"
# shellcheck source=tests/sdio_harness_lib.sh
. "$HERE/sdio_harness_lib.sh"
SSHPID=""
cleanup() {
  remote_signal rx INT
  remote_signal victim KILL
  [ -n "$SSHPID" ] && wait_bounded "$SSHPID" 15
  local_signal tx INT
}
trap cleanup EXIT INT TERM

[ -x "$TXDEMO" ] || { echo "no txdemo at $TXDEMO" >&2; exit 2; }
$SSH "$BOARD" "test -x $BOARD_DIR/rxdemo && test -c $SDIO_DEV" ||
  { echo "board not ready: need $BOARD_DIR/rxdemo and $SDIO_DEV" >&2; exit 2; }

start_rx() { # $1=tag
  $SSH "$BOARD" "$(remote_cmd rx DEVOURER_SDIO_DEV="$SDIO_DEV" \
      DEVOURER_CHANNEL="$CH" DEVOURER_LOG_LEVEL=info ./rxdemo)" \
    > "$OUT/rx_$1.jsonl" 2> "$OUT/rx_$1.err" &
  SSHPID=$!
  sleep 8
  kill -0 "$SSHPID" 2>/dev/null
}

probe() { # $1=tag -> "<hits> <recovered 0|1>"
  local tag="$1" hit rec=0
  if ! start_rx "$tag"; then
    echo "DUT rxdemo died during bring-up: $(tail -1 "$OUT/rx_$tag.err")" >&2
    SSHPID=""
    echo "-1 0"
    return
  fi
  local_run tx env DEVOURER_VID="0x${TX%:*}" DEVOURER_PID="0x${TX#*:}" \
    DEVOURER_CHANNEL="$CH" DEVOURER_TX_RATE="$RATE" DEVOURER_TX_GAP_US=2000 \
    DEVOURER_TX_FRAMES="$FRAMES" DEVOURER_LOG_LEVEL=warn \
    timeout --signal=INT 120 "$TXDEMO" \
    > "$OUT/tx_$tag.jsonl" 2> "$OUT/tx_$tag.err"
  sleep 1
  remote_signal rx INT
  if ! wait_bounded "$SSHPID" 15; then
    echo "DUT rxdemo did not stop on SIGINT ($tag)" >&2
    SSHPID=""
    echo "-1 0"
    return
  fi
  SSHPID=""
  hit=$(grep -F '"ev":"rx.txhit"' "$OUT/rx_$tag.jsonl" | grep -F '"final":1' |
        grep -o '"hits":[0-9]*' | cut -d: -f2)
  grep -qF "$RECOVERY_MARK" "$OUT/rx_$tag.err" && rec=1
  echo "${hit:-0} $rec"
}

kill_mid_session() { # $1=tag $2=round
  local after=8 cmd
  case "$KILL" in
  tx)
    cmd="$(remote_cmd victim DEVOURER_SDIO_DEV="$SDIO_DEV" \
        DEVOURER_CHANNEL="$CH" DEVOURER_TX_RATE=MCS7/20 \
        DEVOURER_TX_PAYLOAD_BYTES=1500 DEVOURER_TX_GAP_US=0 \
        DEVOURER_LOG_LEVEL=info ./txdemo)"
    ;;
  *)
    cmd="$(remote_cmd victim DEVOURER_SDIO_DEV="$SDIO_DEV" \
        DEVOURER_CHANNEL="$CH" DEVOURER_LOG_LEVEL=info ./rxdemo)"
    ;;
  esac
  if [ "$KILL" = early ]; then
    # shellcheck disable=SC2086
    set -- "$1" "$2" $KILL_AFTER
    local i=$(((($2 - 1) % ($# - 2)) + 3))
    after="${!i}"
    # The demo is this remote shell's own child, so its PID is exact.
    $SSH "$BOARD" "cd $BOARD_DIR && env DEVOURER_SDIO_DEV=$SDIO_DEV \
        DEVOURER_CHANNEL=$CH DEVOURER_LOG_LEVEL=info ./rxdemo >/dev/null & \
        p=\$!; sleep $after; kill -KILL \$p || exit 3; wait \$p; exit 0" \
      > /dev/null 2> "$OUT/victim_$1.err" ||
      { echo "ABORT: could not SIGKILL the DUT session ($1)" >&2; exit 1; }
    echo "  (round $2: killed ${after}s in, at: $(grep -F devourer "$OUT/victim_$1.err" | tail -1 | cut -c14-80))"
    return 0
  fi
  $SSH "$BOARD" "$cmd" > "$OUT/victim_$1.jsonl" 2> "$OUT/victim_$1.err" &
  SSHPID=$!
  sleep "$after"
  if ! kill -0 "$SSHPID" 2>/dev/null; then
    echo "ABORT: the session to be killed never came up" >&2
    exit 1
  fi
  if [ "$KILL" = tx ] && ! grep -qF 'first TX accepted' "$OUT/victim_$1.err"; then
    echo "ABORT: the session to be killed was not transmitting" >&2
    exit 1
  fi
  # No unclean session, no test: a kill that did not land must not be read
  # as a recovery that was not needed.
  remote_signal victim KILL ||
    { echo "ABORT: could not SIGKILL the DUT session ($1)" >&2; exit 1; }
  wait_bounded "$SSHPID" 15 ||
    { echo "ABORT: the DUT session outlived its SIGKILL ($1)" >&2; exit 1; }
  SSHPID=""
  return 0
}

cd "$ROOT" || exit 2
fail=0
printf '%-6s %-22s %-22s %s\n' "round" "clean" "unclean" "after"
: > "$OUT/results.tsv"
# Whatever ran on the board before this script may itself have ended
# uncleanly; one unmeasured session puts the first control on a clean stop.
probe prime > /dev/null
for r in $(seq 1 "$ROUNDS"); do
  read -r c_hit c_rec <<<"$(probe "clean_$r")"
  if [ "$r" = 1 ] && [ "$c_hit" -le 0 ]; then
    echo "ABORT: the control session decoded nothing — see $OUT/rx_clean_1.err" >&2
    exit 1
  fi
  kill_mid_session "killed_$r" "$r"
  read -r u_hit u_rec <<<"$(probe "unclean_$r")"
  read -r a_hit a_rec <<<"$(probe "after_$r")"
  printf '%-6s %-22s %-22s %s\n' "$r" \
    "$c_hit/$FRAMES recovery=$c_rec" "$u_hit/$FRAMES recovery=$u_rec" \
    "$a_hit/$FRAMES recovery=$a_rec"
  printf '%s\t%s\t%s\t%s\n' "$r" "$c_hit" "$u_hit" "$a_hit" >> "$OUT/results.tsv"
  # The marker is the proof the unclean state was really there and really
  # handled; its absence on the other two is the proof a clean stop powers
  # the chip down.
  [ "$u_rec" = 1 ] || [ "$KILL" = early ] ||
    { echo "  FAIL: unclean session did not take the recovery path"; fail=1; }
  [ "$c_rec" = 0 ] && [ "$a_rec" = 0 ] ||
    { echo "  FAIL: a session after a clean stop found the MAC powered"; fail=1; }
  [ "$u_hit" -gt 0 ] || { echo "  FAIL: unclean session decoded nothing"; fail=1; }
done

python3 - "$OUT/results.tsv" "$FRAMES" <<'EOF' || fail=1
import sys, statistics as st
rows = [[int(x) for x in l.split("\t")] for l in open(sys.argv[1]) if l.strip()]
n = int(sys.argv[2])
pct = lambda i: [100.0 * r[i] / n for r in rows]
clean, unclean, after = pct(1), pct(2), pct(3)
control = clean + after
spread = max(control) - min(control)
print("\ncontrol (clean+after) %.1f%% (%.1f-%.1f), unclean %.1f%% (%.1f-%.1f)" % (
    st.mean(control), min(control), max(control),
    st.mean(unclean), min(unclean), max(unclean)))
# An unclean start may not sit below the worst control probe by more than the
# controls' own spread (floored at 4 points, the single-probe noise).
limit = min(control) - max(spread, 4.0)
if min(unclean) < limit:
    print("FAIL: worst unclean probe %.1f%% is below %.1f%%" % (min(unclean), limit))
    sys.exit(1)
print("unclean starts are inside the control band")
EOF
[ "$fail" = 0 ] && echo "PASS" || echo "FAIL"
exit "$fail"
