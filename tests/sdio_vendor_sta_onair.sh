#!/usr/bin/env bash
# sdio_vendor_sta_onair.sh — the vendor-driver control for an SDIO DUT
# (RTL8733BS): the same module, slot and antenna driven first by the vendor
# kernel driver and then by devourer, in the same on-air shape, counted by the
# same witness.
#
# The vendor driver's monitor injection is not usable for this (it writes to
# the card from the transmit entry and a flood panics a 5.10 kernel), so the
# vendor arm goes through its ordinary data path: the board associates as a
# station to an open AP that devourer runs on a bench adapter
# (tests/ap_responder.cpp) and floods UDP at it. Those are unicast data frames
# the AP's hardware acknowledges, at whatever rate the vendor's rate control
# settles on: a legacy one, or with AP_HT=1 an HT one (the AP then advertises
# one-stream 802.11n and declines block-ack sessions, so frames stay single).
#
# The devourer arms repeat that shape: unicast QoS data at $RATE to a hardware
# ACK responder on the same bench adapter, zero gap, the frame sized to the
# length the witness saw the vendor arm send. Once on the management queue,
# devourer's default for injected data, and once on best-effort, the vendor
# station's queue.
#
# Per arm, from the witness alone: frames decoded from the DUT's address, the
# rates and length they carried, frames per second from their MAC timestamps,
# and the median level on each witness chain. The level answers "is a weak
# module the driver or the hardware"; the frame rate answers "does devourer
# leave airtime unused that the vendor data path takes". Set RATE to the rate
# the vendor arm printed, or the two frame rates are not comparable.
#
# No SDR figure: the AP's acknowledgements are bursts on the same channel, so
# a burst level there is not the DUT's.
#
#   BOARD=root@board.example tests/sdio_vendor_sta_onair.sh
#
# Run as yourself; only the bench adapters are raised ($SUDO). The board must
# hold the function on the shim, with txdemo, sdio_shim_bind.sh, the shim
# module and a static vendor_mon_inject (tests/vendor_mon_inject.c) in
# $BOARD_DIR, and a wpa_supplicant on its path. The shim is put back at the
# end however the run goes.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
BOARD="${BOARD:?set BOARD=user@host of the SDIO board}"
BOARD_DIR="${BOARD_DIR:-/tmp/dvr}"
SDIO_DEV="${SDIO_DEV:-/dev/devourer_sdio0}"
SHIM_KO="${SHIM_KO:-$BOARD_DIR/devourer_sdio.ko}"
IFACE="${IFACE:-wlan0}"
AP="${AP:-2357:012d}"            # bench AP, then ACK responder (vid:pid)
WITNESS="${WITNESS:-35bc:0101}"
CH="${CH:-149}"
RATE="${RATE:-48M}"              # the devourer arm's rate
AP_HT="${AP_HT:-0}"              # 1: the AP advertises 802.11n (HT rates)
PAYLOAD="${PAYLOAD:-1400}"        # the vendor arm's UDP payload
SECS="${SECS:-12}"
OUT="${OUT:-/tmp/devourer-sdio-vendor-sta}"
SUDO="${SUDO-sudo}"
SSH="${SSH:-ssh -o BatchMode=yes -o ConnectTimeout=10 -o LogLevel=ERROR}"
AP_BSSID=02:42:75:05:d6:00       # ap_responder's own
AP_IP=192.168.99.1
STA_IP=192.168.99.2
RESP_MAC=02:12:34:56:78:9a
TX_SA=02:73:33:00:0a:0b

mkdir -p "$OUT"
# shellcheck source=tests/sdio_harness_lib.sh
. "$HERE/sdio_harness_lib.sh"
SHIM_BOUND=1
# The AP is stopped with TERM: it installs no handler, and a background job of
# a script ignores INT. A dense beacon (25 TU) because a supplicant's scan
# hops channels fast enough to miss a 100 TU one.
cleanup() {
  local_signal ap TERM
  local_signal responder INT
  local_signal witness INT
  remote_signal dut INT
  $SSH "$BOARD" "p=\$(cat /tmp/vendor_sta.pid 2>/dev/null) && kill \$p" \
    2>/dev/null
  if [ "$SHIM_BOUND" = 0 ]; then
    $SSH "$BOARD" "cd $BOARD_DIR && ./sdio_shim_bind.sh bind $SHIM_KO" \
      >/dev/null 2>&1 || echo "WARNING: the shim was not put back" >&2
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM

cd "$ROOT" || exit 2
[ -x "$ROOT/build/rxdemo" ] || { echo "need build/rxdemo" >&2; exit 2; }
$SSH "$BOARD" "test -x $BOARD_DIR/txdemo && test -x $BOARD_DIR/vendor_mon_inject \
    && test -c $SDIO_DEV && command -v wpa_supplicant >/dev/null" ||
  { echo "board not ready: see the header for what it needs" >&2; exit 2; }
# shellcheck disable=SC2046
g++ -std=c++20 -O2 -Isrc -Iexamples/common tests/ap_responder.cpp \
    examples/common/env_config.cpp build/libdevourer.a \
    $(pkg-config --cflags --libs libusb-1.0) -lpthread -o "$OUT/apr" ||
  { echo "could not build tests/ap_responder.cpp" >&2; exit 2; }

witness_up() { # $1=log $2=transmitter address
  local_run witness env DEVOURER_VID="0x${WITNESS%:*}" \
    DEVOURER_PID="0x${WITNESS#*:}" DEVOURER_CHANNEL="$CH" \
    DEVOURER_LOG_LEVEL=warn DEVOURER_STREAM_OUT=1 DEVOURER_RX_AGG_SA="$2" \
    "$ROOT/build/rxdemo" > "$1" 2> "$1.err" &
}
report() { # $1=arm $2=witness log $3=frames the DUT says it sent
  python3 - "$@" <<'EOF'
import collections, json, sys
arm, path, sent = sys.argv[1], sys.argv[2], int(sys.argv[3] or 0)
RATES = {0: "1M", 1: "2M", 2: "5.5M", 3: "11M", 4: "6M", 5: "9M", 6: "12M",
         7: "18M", 8: "24M", 9: "36M", 10: "48M", 11: "54M"}
RATES.update({0x80 + i: f"MCS{i}" for i in range(8)})
rates, lens, a, b, ts = collections.Counter(), collections.Counter(), [], [], []
for l in open(path, errors="replace"):
    if not l.startswith('{"ev":"rx.frame"'):
        continue
    try:
        e = json.loads(l)
    except json.JSONDecodeError:
        continue
    if e.get("crc") or e.get("len", 0) < 1000:
        continue
    rates[RATES.get(e["rate"], str(e["rate"]))] += 1
    lens[e["len"]] += 1
    a.append(e["rssi"][0])
    b.append(e["rssi"][1])
    ts.append(e["tsfl"])
n = len(a)
if n < 1000:
    print(f"   {arm:<9} NO RESULT: the witness decoded {n} frames")
    sys.exit(1)
a.sort()
b.sort()
# Rate over the middle 90% of the frames: a few stragglers before or after the
# flood would otherwise stretch the span.
lo, hi = n // 20, n - n // 20 - 1
span = ((ts[hi] - ts[lo]) & 0xFFFFFFFF) / 1e6
top = ", ".join(f"{r} {c}" for r, c in rates.most_common(3))
size = lens.most_common(1)[0][0]
print(f"   {arm:<9} sent {sent:>6}  decoded {n:>6}  {(hi - lo) / span:6.0f} fps  "
      f"{size} bytes  level A/B {a[n // 2]}/{b[n // 2]}  rates: {top}")
open(path + ".len", "w").write(str(size))
EOF
}

FAILED=0
echo "== vendor driver, associated to an open AP on $AP, ch $CH"
SHIM_BOUND=0
$SSH "$BOARD" "cd $BOARD_DIR && ./sdio_shim_bind.sh restore >/dev/null 2>&1; \
    i=0; while [ ! -e /sys/class/net/$IFACE/address ] && [ \$i -lt 15 ]; do \
    sleep 1; i=\$((i+1)); done; sleep 6; cat /sys/class/net/$IFACE/address" \
  > "$OUT/sta_mac" 2>/dev/null
STA_MAC=$(tail -1 "$OUT/sta_mac")
case "$STA_MAC" in
*:*:*:*:*:*) ;;
*) echo "ABORT: no $IFACE on the board after giving the card back" >&2; exit 1 ;;
esac
local_run ap env DEVOURER_VID="0x${AP%:*}" DEVOURER_PID="0x${AP#*:}" \
  DEVOURER_CHANNEL="$CH" DEVOURER_BCN_TU=25 DEVOURER_TX_WITH_RX=thread \
  DEVOURER_AP_HT="$AP_HT" \
  "$OUT/apr" $((SECS + 110)) > "$OUT/ap.log" 2>&1 &
witness_up "$OUT/wit_vendor.jsonl" "$STA_MAC"
i=0
until grep -qF 'ap_responder up' "$OUT/ap.log" 2>/dev/null; do
  i=$((i + 1))
  [ "$i" -le 30 ] || { echo "ABORT: the AP did not come up" >&2
    tail -3 "$OUT/ap.log" >&2; exit 1; }
  sleep 1
done
sleep 4
# A board that brings the interface up by itself starts its own wpa_supplicant
# on it, and two of them refuse each other's association requests. Only one
# that names this interface is stopped. A request the driver still refuses is
# asked again by wpa_supplicant 20 s later, which the window allows for.
# shellcheck disable=SC2029
$SSH "$BOARD" "for p in \$(pidof wpa_supplicant); do \
      tr '\\0' ' ' < /proc/\$p/cmdline | grep -q -- '-i *$IFACE ' && kill \$p; \
    done; sleep 1; \
    printf 'network={\n\tssid=\"devourerAP\"\n\tkey_mgmt=NONE\n\tscan_ssid=1\n}\n' \
    > /tmp/vendor_sta.conf; rm -f /tmp/vendor_sta.log; \
    wpa_supplicant -B -i $IFACE -D nl80211 -c /tmp/vendor_sta.conf \
      -f /tmp/vendor_sta.log -P /tmp/vendor_sta.pid; \
    i=0; while ! grep -q CTRL-EVENT-CONNECTED /tmp/vendor_sta.log && \
      [ \$i -lt 75 ]; do sleep 1; i=\$((i+1)); done; \
    grep -q 'CTRL-EVENT-CONNECTED - Connection to $AP_BSSID' /tmp/vendor_sta.log" ||
  { echo "ABORT: the station did not associate to $AP_BSSID" >&2
    $SSH "$BOARD" "tail -5 /tmp/vendor_sta.log" >&2; exit 1; }
# shellcheck disable=SC2029
$SSH "$BOARD" "ifconfig $IFACE $STA_IP netmask 255.255.255.0 up; \
    a=\$(cat /sys/class/net/$IFACE/statistics/tx_packets); \
    $BOARD_DIR/vendor_mon_inject udp $AP_IP $PAYLOAD $SECS >/dev/null; \
    b=\$(cat /sys/class/net/$IFACE/statistics/tx_packets); echo \$((b-a)); \
    kill \$(cat /tmp/vendor_sta.pid)" > "$OUT/vendor_sent" 2>/dev/null
sleep 2
local_signal witness INT
local_signal ap TERM
wait 2>/dev/null
report vendor "$OUT/wit_vendor.jsonl" "$(tail -1 "$OUT/vendor_sent")" || FAILED=1

# The same frame on the air: the vendor's UDP payload gains IP, UDP, LLC and
# 802.11 headers, so the devourer frame is sized from what the witness saw
# the vendor send (its length counts the 4-byte FCS, the demo's knob does not).
VLEN=$(cat "$OUT/wit_vendor.jsonl.len" 2>/dev/null)
case "$VLEN" in
'' | *[!0-9]*) echo "ABORT: no vendor frame length to match" >&2; exit 1 ;;
esac
DPAYLOAD=$((VLEN - 4))
echo "== devourer, unicast $RATE to a hardware ACK responder on $AP, ch $CH"
$SSH "$BOARD" "cd $BOARD_DIR && ./sdio_shim_bind.sh bind $SHIM_KO" \
    >/dev/null 2>&1 && SHIM_BOUND=1
$SSH "$BOARD" "test -c $SDIO_DEV" ||
  { echo "ABORT: the shim did not take the card back" >&2; exit 1; }
# Two arms, because devourer's default is not the vendor's queue: injected
# data rides the management queue unless DEVOURER_TX_DATA_BE puts it on
# best-effort, which is where an associated station's data goes and the only
# one of the two with a TXOP.
devourer_arm() { # $1=label, rest = extra DUT env
  local label="$1" i=0
  shift
  local_run responder env DEVOURER_VID="0x${AP%:*}" DEVOURER_PID="0x${AP#*:}" \
    DEVOURER_CHANNEL="$CH" DEVOURER_ACK_RESPONDER="$RESP_MAC" \
    DEVOURER_LOG_LEVEL=info DEVOURER_EVENTS=off "$ROOT/build/rxdemo" \
    > /dev/null 2> "$OUT/resp_$label.err" &
  witness_up "$OUT/wit_$label.jsonl" "$TX_SA"
  until grep -qF 'ACK responder armed' "$OUT/resp_$label.err" 2>/dev/null; do
    i=$((i + 1))
    [ "$i" -le 30 ] || { echo "ABORT: the responder never armed" >&2; exit 1; }
    sleep 1
  done
  sleep 4
  # shellcheck disable=SC2046
  $SSH "$BOARD" "$(remote_cmd dut DEVOURER_SDIO_DEV="$SDIO_DEV" \
      DEVOURER_CHANNEL="$CH" DEVOURER_TX_RATE="$RATE" \
      DEVOURER_TX_PAYLOAD_BYTES="$DPAYLOAD" DEVOURER_TX_GAP_US=0 \
      DEVOURER_TX_QOS_DATA=1 DEVOURER_TX_RA="$RESP_MAC" DEVOURER_TX_SA="$TX_SA" \
      DEVOURER_TX_RETRY_LIMIT=12 DEVOURER_LOG_LEVEL=warn "$@" \
      timeout -s INT "$SECS" ./txdemo)" 2>/dev/null |
    grep -F '"ev":"tx.stats"' | tail -1 |
    sed -n 's/.*"submitted":\([0-9]*\).*/\1/p' > "$OUT/sent_$label"
  sleep 2
  local_signal witness INT
  local_signal responder INT
  wait 2>/dev/null
  report "$label" "$OUT/wit_$label.jsonl" "$(cat "$OUT/sent_$label")" || FAILED=1
  sleep 3
}
devourer_arm dvr-mgmt
devourer_arm dvr-be DEVOURER_TX_DATA_BE=1
exit "$FAILED"
