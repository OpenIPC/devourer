#!/usr/bin/env bash
# mt7921_run.sh — run a program on an MT7921/MT7922 PCIe card and give the card
# back to its kernel driver however the program ends.
#
#   sudo DEVOURER_MT7921_FW_DIR=<fw-dir> [DEVOURER_...] \
#        tests/mt7921_run.sh <bdf> build/rxdemo
#   sudo tests/mt7921_run.sh <bdf> build/mt7921probe --bdf <bdf> --fw <fw-dir> rx
#
# DEVOURER_PCIE_BDF is set for the program. RUN_TIMEOUT=<whole seconds> ends
# it (0 or unset: no limit). The exit code is the program's own.
# On Ctrl-C, SIGTERM or a closed terminal the program is stopped first, then the
# card goes back.
# Unbinds only this device; no module is unloaded (mt76 may serve others).
# Refuses a card another session has: one that is on no driver or on vfio-pci.
set -u
BDF="${1:?bdf}"; shift; [ $# -gt 0 ] || { echo "no program given" >&2; exit 2; }
case "${RUN_TIMEOUT:=0}" in *[!0-9]*) echo "RUN_TIMEOUT: whole seconds" >&2; exit 2;; esac
limit=$((10#$RUN_TIMEOUT)); [ $limit -gt 0 ] || limit=1000000000
HERE="$(cd "$(dirname "$0")" && pwd)"
DEV="/sys/bus/pci/devices/$BDF"
[ "$(id -u)" = 0 ] || { echo "run as root" >&2; exit 2; }
drv() { basename "$(readlink -f "$DEV/driver" 2>/dev/null)" 2>/dev/null; }
[ "$(drv)" = mt7921e ] || { echo "$BDF is on '$(drv)', not mt7921e" >&2; exit 2; }
restore() {
  trap - EXIT; trap '' INT TERM HUP
  bash "$HERE/pcie_vfio_bind.sh" "$BDF" --restore >&2
  for _ in $(seq 40); do
    n=$(ls "$DEV/net" 2>/dev/null) && [ -n "$n" ] && { echo "back: $n" >&2; return; }
    sleep 0.25
  done
  echo "WARNING: no network interface on $BDF after 10 s" >&2
}
trap restore EXIT
trap 'exit 130' INT TERM HUP
bash "$HERE/pcie_vfio_bind.sh" "$BDF" >&2 || exit 1
export DEVOURER_PCIE_BDF="$BDF"
# Not timeout(1): some versions don't pass a signal on to the program.
stop=0 end=$((SECONDS + limit))
trap 'stop=1' INT TERM HUP # before the start: from here on the program ends first
( trap - EXIT INT TERM HUP; exec "$@" ) <&0 &
pid=$!
while kill -0 $pid 2>/dev/null; do
  if [ $stop = 1 ] || { [ $stop = 0 ] && [ $SECONDS -ge $end ]; }; then
    stop=2 end=$((SECONDS + 10))
    kill -TERM $pid 2>/dev/null
  elif [ $stop = 2 ] && [ $SECONDS -ge $end ]; then
    kill -KILL $pid 2>/dev/null
  fi
  sleep 0.2
done
wait $pid; rc=$?
echo "program rc $rc" >&2
exit $rc
