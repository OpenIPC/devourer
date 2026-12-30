#!/bin/sh
# sdio_shim_bind.sh — move an SDIO function the shim knows (RTL8733BS
# 024c:b733, RTL8821CS 024c:c821) between the vendor kernel driver and the devourer_sdio pass-through shim. Runs ON the SDIO host
# (the embedded board), so it is plain POSIX sh for busybox.
#
#   sdio_shim_bind.sh bind  /tmp/devourer_sdio.ko   # vendor driver -> shim
#   sdio_shim_bind.sh restore                       # shim -> vendor driver
#   sdio_shim_bind.sh status
#
# bind stops the station that owns wlan0, unloads the vendor module (two SDIO
# drivers cannot hold one function, and the vendor module claims the same
# id) and loads the shim, which creates /dev/devourer_sdioN.
# restore reverses it and hands the vendor interface back to the board's own
# network scripts (ifup), which are what re-associate the station.
#
# The vendor module is found by its SDIO driver name, not by the .ko name:
# they differ (8733bs.ko registers the driver "rtl8733bs"). Both follow the
# function found; SDIO_VENDOR_DRV / SDIO_VENDOR_MOD override them. A board
# whose firmware carries no vendor module for the part (bind then has nothing
# to unload) can only be given back with a module of its own.
set -eu

VENDOR_IF="${SDIO_VENDOR_IF:-wlan0}"
SHIM_MOD=devourer_sdio
SDIO_IDS="024C:B733 024C:C821"

die() { echo "ERROR: $*" >&2; exit 1; }
[ "$(id -u)" = 0 ] || die "run as root"

# The one supported function of this host. With two, loading and unloading
# a module would act on both while the script looks at one: refused.
find_func() {
  found=""
  for d in /sys/bus/sdio/devices/*; do
    [ -r "$d/uevent" ] || continue
    for id in $SDIO_IDS; do
      if grep -q "SDIO_ID=$id" "$d/uevent"; then
        [ -z "$found" ] ||
          die "more than one supported SDIO function ($found, $d)"
        found="$d"
      fi
    done
  done
  [ -n "$found" ] || return 1
  echo "$found"
}

# The vendor driver and module names of the function at $1.
set_vendor() {
  if grep -q "SDIO_ID=024C:C821" "$1/uevent"; then
    VENDOR_DRV="${SDIO_VENDOR_DRV:-rtl8821cs}"
    VENDOR_MOD="${SDIO_VENDOR_MOD:-8821cs}"
  else
    VENDOR_DRV="${SDIO_VENDOR_DRV:-rtl8733bs}"
    VENDOR_MOD="${SDIO_VENDOR_MOD:-8733bs}"
  fi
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
  FUNC="$(find_func)" || die "no SDIO function ($SDIO_IDS) on this host"
  echo "function: $FUNC"
  echo "driver:   $(current_driver "$FUNC")"
  ls /dev/devourer_sdio* 2>/dev/null || echo "shim dev: none"
}

load_vendor() {
  loaded "$VENDOR_MOD" && return 0
  modprobe "$VENDOR_MOD" 2>/dev/null ||
    insmod "/lib/modules/$(uname -r)/extra/$VENDOR_MOD.ko"
}

wait_driver() { # $1=func $2=driver $3=tenths of a second
  i=0
  while [ "$(current_driver "$1")" != "$2" ]; do
    i=$((i + 1))
    [ "$i" -le "$3" ] || return 1
    sleep 0.1
  done
}

# bind took the vendor driver away and then could not put the shim in its
# place: give the board its Wi-Fi back before reporting why.
rollback_to_vendor() {
  echo "ERROR: $1 — putting $VENDOR_DRV back" >&2
  loaded "$SHIM_MOD" && rmmod "$SHIM_MOD" 2>/dev/null
  if load_vendor && wait_driver "$FUNC" "$VENDOR_DRV" 50; then
    ifup "$VENDOR_IF" 2>/dev/null || true
    echo "rolled back: $VENDOR_DRV holds the function again" >&2
  else
    echo "ERROR: rollback failed too — the function has no driver (see dmesg)" >&2
  fi
  exit 1
}

case "${1:-status}" in
status)
  status
  ;;
bind)
  KO="${2:?usage: $0 bind <path/to/devourer_sdio.ko>}"
  [ -r "$KO" ] || die "no module at $KO"
  FUNC="$(find_func)" || die "no SDIO function ($SDIO_IDS) on this host"
  set_vendor "$FUNC"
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
  loaded "$SHIM_MOD" || insmod "$KO" ||
    rollback_to_vendor "insmod $KO failed (vermagic?)"
  wait_driver "$FUNC" "$SHIM_MOD" 20 ||
    rollback_to_vendor "shim did not bind the function (see dmesg)"
  status
  ;;
restore)
  FUNC="$(find_func)" || die "no SDIO function ($SDIO_IDS) on this host"
  set_vendor "$FUNC"
  if loaded "$SHIM_MOD"; then
    rmmod "$SHIM_MOD" || die "cannot unload $SHIM_MOD (device still open?)"
  fi
  # Nothing to fall back to here: the shim is not what the board wants to be
  # left on, so a vendor module that will not load is reported as it is.
  load_vendor ||
    die "cannot load $VENDOR_MOD — the function has no driver (see dmesg)"
  wait_driver "$FUNC" "$VENDOR_DRV" 50 ||
    die "vendor driver did not bind — the function has no driver (see dmesg)"
  ifup "$VENDOR_IF" 2>/dev/null || true
  status
  ;;
*)
  die "usage: $0 bind <devourer_sdio.ko> | restore | status"
  ;;
esac
