#!/usr/bin/env bash
# mt7921_program_check.sh — a program of our own on an MT7921 / MT7922, without the radio:
# loaded through the boot ROM, a broken image refused, its memory filled while it runs,
# 100,000 blocks streamed back through event rings of four sizes with every word checked,
# and the process that runs it killed at eight fixed points and at KILLS random moments.
# After each kill the other process has to put the card in order and run everything again.
#
#   sudo tests/mt7921_program_check.sh <bdf>
#   sudo KILLS=60 SEED=7 tests/mt7921_program_check.sh <bdf>
#
# If a kill leaves the card hanging, it may need the machine switched off and unplugged.
# KILLS=none leaves them all out. Exit 0: all as expected. It stops at the first that is
# not.
set -u
BDF="${1:?bdf}"
HERE="$(cd "$(dirname "$0")" && pwd)"
PROBE=${PROBE:-$HERE/../build/mt7921probe}
KILLS=${KILLS:-30}; SEED=${SEED:-1}
case $KILLS in none) ;; ''|*[!0-9]*) echo "KILLS: a number or none" >&2; exit 2 ;; esac
if [ -z "${INNER:-}" ]; then # once more, with the card on vfio-pci
  INNER=1 PROBE="$PROBE" KILLS="$KILLS" SEED="$SEED" \
    exec bash "$HERE/mt7921_run.sh" "$BDF" bash "$0" "$BDF"
fi
OUT=$(mktemp) || exit 1
pid=
trap 'rm -f "$OUT"' EXIT
# The probe ends first and leaves the card in order.
trap '[ -n "$pid" ] && kill -TERM $pid 2>/dev/null && wait $pid; exit 130' INT TERM HUP
run() { # name, arguments
  local name=$1 rc; shift
  "$PROBE" --bdf "$BDF" "$@" > "$OUT" 2>&1 &
  pid=$!; wait $pid; rc=$?; pid=
  echo "$name: $(grep -oE '"(taken|same|stage|missing|good|lost|wrong|mb_s)":[a-z0-9.-]+' "$OUT" |
    tr '\n' ' ')"
  [ $rc = 0 ] || { echo "FAIL: exit code $rc"; tail -15 "$OUT"; exit 1; }
}
run "boot ROM" rom
run "broken image, then the right one" program --corrupt
for n in 8 64 1024 2048; do run "event ring of $n" program --events $n; done
[ "$KILLS" = none ] && { echo "PASS, without kills"; exit 0; }
for k in rom unarmed loading loaded armed half stream stop; do
  run "killed at $k" program --count 5000 --kill $k
done
# Most of the time is the chip's start, so half of them fall there.
for ms in $(python3 -c "import random; random.seed($SEED)
for i in range($KILLS): print(round(random.uniform(0.3, 62 if i % 2 else 320), 1))"); do
  run "killed after $ms ms" program --count 5000 --kill "$ms"
done
echo PASS
