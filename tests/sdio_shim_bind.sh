#!/bin/sh
# sdio_shim_bind.sh — move the RTL8733BS SDIO function between the vendor
# kernel driver and the devourer_sdio pass-through shim. Runs ON the SDIO host
# (the embedded board), so it is plain POSIX sh for busybox.
#
#   sdio_shim_bind.sh bind  /tmp/devourer_sdio.ko   # vendor driver -> shim
#   sdio_shim_bind.sh restore                       # shim -> vendor driver
#   sdio_shim_bind.sh status
#
# bind stops the station that owns wlan0, unloads the vendor module (two SDIO
# drivers cannot hold one function, and the vendor module claims the same
# 024c:b733 id) and loads the shim, which creates /dev/devourer_sdioN.
# restore reverses it and hands the vendor interface back to the board's own
# network scripts (ifup), which are what re-associate the station.
#
# The vendor module is found by its SDIO driver name, not by the .ko name:
# they differ (8733bs.ko registers the driver "rtl8733bs").
set -eu

VENDOR_DRV="${SDIO_VENDOR_DRV:-rtl8733bs}"
VENDOR_MOD="${SDIO_VENDOR_MOD:-8733bs}"
VENDOR_IF="${SDIO_VENDOR_IF:-wlan0}"
SHIM_MOD=devourer_sdio
SDIO_ID="024C:B733"

die() { echo "ERROR: $*" >&2; exit 1; }
[ "$(id -u)" = 0 ] || die "run as root"

find_func() {
  for d in /sys/bus/sdio/devices/*; do
    [ -r "$d/uevent" ] || continue
    if grep -q "SDIO_ID=$SDIO_ID" "$d/uevent"; then
      echo "$d"
      return 0
    fi
  done
  return 1
}

current_driver() {
  if [ -e "$1/driver" ]; then
    basename "$(readlink -f "$1/driver")"
  else
    echo none
  fi
}

loaded() { grep -q "^$1 " /proc/modules; }

status() {
  FUNC="$(find_func)" || die "no SDIO function $SDIO_ID on this host"
  echo "function: $FUNC"
  echo "driver:   $(current_driver "$FUNC")"
  ls /dev/devourer_sdio* 2>/dev/null || echo "shim dev: none"
}

case "${1:-status}" in
status)
  status
  ;;
bind)
  KO="${2:?usage: $0 bind <path/to/devourer_sdio.ko>}"
  [ -r "$KO" ] || die "no module at $KO"
  FUNC="$(find_func)" || die "no SDIO function $SDIO_ID on this host"
  if [ "$(current_driver "$FUNC")" = "$SHIM_MOD" ]; then
    echo "already bound to $SHIM_MOD"
    status
    exit 0
  fi
  # The interface first, through the board's own network scripts where it has
  # them (ifdown runs the station's post-down), so nothing respawns against a
  # vanishing interface.
  if [ -e "/sys/class/net/$VENDOR_IF" ]; then
    ifdown "$VENDOR_IF" 2>/dev/null || ifconfig "$VENDOR_IF" down 2>/dev/null ||
      true
  fi
  if loaded "$VENDOR_MOD"; then
    rmmod "$VENDOR_MOD" || die "cannot unload $VENDOR_MOD (interface busy?)"
  fi
  [ "$(current_driver "$FUNC")" = none ] ||
    die "function still held by $(current_driver "$FUNC")"
  loaded "$SHIM_MOD" || insmod "$KO" || die "insmod $KO failed (vermagic?)"
  i=0
  while [ "$(current_driver "$FUNC")" != "$SHIM_MOD" ]; do
    i=$((i + 1))
    [ "$i" -le 20 ] || die "shim did not bind the function (see dmesg)"
    sleep 0.1
  done
  status
  ;;
restore)
  FUNC="$(find_func)" || die "no SDIO function $SDIO_ID on this host"
  if loaded "$SHIM_MOD"; then
    rmmod "$SHIM_MOD" || die "cannot unload $SHIM_MOD (device still open?)"
  fi
  if ! loaded "$VENDOR_MOD"; then
    modprobe "$VENDOR_MOD" 2>/dev/null ||
      insmod "/lib/modules/$(uname -r)/extra/$VENDOR_MOD.ko" ||
      die "cannot load $VENDOR_MOD"
  fi
  i=0
  while [ "$(current_driver "$FUNC")" != "$VENDOR_DRV" ]; do
    i=$((i + 1))
    [ "$i" -le 50 ] || die "vendor driver did not bind (see dmesg)"
    sleep 0.1
  done
  ifup "$VENDOR_IF" 2>/dev/null || true
  status
  ;;
*)
  die "usage: $0 bind <devourer_sdio.ko> | restore | status"
  ;;
esac
