#!/usr/bin/env bash
# sdio_features_onair.sh — the RTL8733B features that sit above the transport,
# run over SDIO with the USB sibling on the same board as the control. They
# are register and descriptor work the two buses share, so agreement is the
# expected result; this is the run that says so.
#
#   hop    FastRetune and full SetMonitorChannel time per hop (txdemo's own
#          hop.dwell events)
#   cca    zero-gap TX rate under each carrier-sense gate setting, on the
#          channel as found and under a co-channel flood from $FLOOD
#   ampdu  distinct payload counters per second at $WITNESS, singles against
#          A-MPDU, and the fraction of frames the witness marks aggregated
#   arq    copies of each frame at $WITNESS with nobody acknowledging, per
#          retry limit, then at retry 12 with $RESPONDER answering
#
#   ccx    per-frame tx.report at retry 12, to $RESPONDER answering and to
#          nobody: ACK rate, retries, and reports per frame sent (not in the
#          default set)
#
#   pwr    burst level at a bench SDR per TX-power offset ($PWR_OFFSETS, qdB;
#          $SDR_GAIN; not in the default set)
#
#   BOARD=root@board.example tests/sdio_features_onair.sh [hop] [cca] [ampdu] [arq] [ccx] [pwr]
#
# Run as yourself; only the bench adapters are raised ($SUDO). The board needs
# txdemo in $BOARD_DIR, the SDIO function on the shim, and for BUSES to
# include usb, the USB module enumerated. One run per cell: a few percent
# between the two buses is not a finding. A witness that does not report the
# aggregate marker (Kestrel) prints paggr 0.00 on real aggregates — use a
# Jaguar part for that column. Exits 1 if any cell produced no result.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
BOARD="${BOARD:?set BOARD=user@host of the board}"
BOARD_DIR="${BOARD_DIR:-/tmp/dvr}"
SDIO_DEV="${SDIO_DEV:-/dev/devourer_sdio0}"
USB_ID="${USB_ID:-0bda:b733}"
WITNESS="${WITNESS:-35bc:0101}"
RESPONDER="${RESPONDER:-2357:012d}"
FLOOD="${FLOOD:-2357:012d}"
BUSES="${BUSES:-sdio usb}"
CH="${CH:-149}"
PWR_OFFSETS="${PWR_OFFSETS:-0 -16 -32 -48 -64 -96}"
SDR_GAIN="${SDR_GAIN:-50}"
HOP_CHANNELS="${HOP_CHANNELS:-36,40,44,48}"
OUT="${OUT:-/tmp/devourer-sdio-features}"
SUDO="${SUDO-sudo}"
SSH="${SSH:-ssh -o BatchMode=yes -o ConnectTimeout=10 -o LogLevel=ERROR}"
RESP_MAC=02:12:34:56:78:9a
TX_SA=02:73:33:00:0a:0b

mkdir -p "$OUT"
# shellcheck source=tests/sdio_harness_lib.sh
. "$HERE/sdio_harness_lib.sh"
cleanup() {
  local_signal flood INT
  local_signal witness INT
  local_signal responder INT
  remote_signal dut INT
}
trap cleanup EXIT INT TERM
FAILED=0
missing() {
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
dut() { # $1=bus, rest = env and command; stdout only
  local bus="$1"
  shift
  # shellcheck disable=SC2046
  $SSH "$BOARD" "$(remote_cmd dut $(bus_env "$bus") "$@")" 2>/dev/null
}
bench_rx() { # $1=tag $2=vid:pid $3=channel $4=log, rest = env
  local tag="$1" id="$2" ch="$3" log="$4"
  shift 4
  local_run "$tag" env DEVOURER_VID="0x${id%:*}" DEVOURER_PID="0x${id#*:}" \
    DEVOURER_CHANNEL="$ch" DEVOURER_LOG_LEVEL=info "$@" "$ROOT/build/rxdemo" \
    > "$log" 2> "$log.err" &
}
stop_bench() { # tags...
  local t
  for t in "$@"; do local_signal "$t" INT; done
  wait 2>/dev/null
  sleep 2
}

phase_hop() {
  echo "== hop time, channels $HOP_CHANNELS (ms)"
  local bus fast log
  for bus in $BUSES; do
    for fast in 1 0; do
      log="$OUT/hop_${bus}_$fast.jsonl"
      dut "$bus" DEVOURER_CHANNEL="${HOP_CHANNELS%%,*}" \
        DEVOURER_HOP_CHANNELS="$HOP_CHANNELS" DEVOURER_HOP_DWELL_FRAMES=20 \
        DEVOURER_HOP_ROUNDS=15 DEVOURER_HOP_FAST="$fast" DEVOURER_TX_GAP_US=1000 \
        DEVOURER_LOG_LEVEL=error timeout -s INT 120 ./txdemo > "$log"
      python3 - "$log" "$bus" "$fast" <<'EOF' || missing "hop $bus fast=$fast"
import json, sys
v = []
for l in open(sys.argv[1], errors="replace"):
    if l.startswith('{"ev":"hop.dwell"'):
        e = json.loads(l)
        if e["dwell"] > 0:
            v.append(e["switch_us"] / 1000.0)
if len(v) < 10:
    sys.exit(1)
v.sort()
print("   %-4s %-4s hops %3d  p50 %6.1f  min %6.1f  p90 %6.1f  max %6.1f" % (
    sys.argv[2], "fast" if sys.argv[3] == "1" else "full", len(v),
    v[len(v) // 2], v[0], v[int(len(v) * 0.9)], v[-1]))
EOF
    done
  done
}

phase_cca() {
  echo "== zero-gap TX rate per gate setting, ch $CH (frames/s; gates = primary,edcca off)"
  printf '   %-5s %-6s %8s %8s %8s %8s\n' bus load default 1,0 0,1 1,1
  local bus load g line r
  for bus in $BUSES; do
    for load in idle flood; do
      if [ "$load" = flood ]; then
        local_run flood env DEVOURER_VID="0x${FLOOD%:*}" DEVOURER_PID="0x${FLOOD#*:}" \
          DEVOURER_CHANNEL="$CH" DEVOURER_TX_RATE=MCS0/20 \
          DEVOURER_TX_PAYLOAD_BYTES=1500 DEVOURER_TX_GAP_US=0 DEVOURER_DIS_CCA=1 \
          DEVOURER_LOG_LEVEL=error DEVOURER_EVENTS=off \
          timeout --signal=INT 180 "$ROOT/build/txdemo" > /dev/null 2>&1 &
        sleep 6
      fi
      line=""
      for g in default 1,0 0,1 1,1; do
        r=$(dut "$bus" $([ "$g" = default ] || echo "DEVOURER_CCA_GATES=$g") \
          DEVOURER_CHANNEL="$CH" DEVOURER_TX_RATE=MCS7/20 \
          DEVOURER_TX_PAYLOAD_BYTES=1500 DEVOURER_TX_GAP_US=0 \
          DEVOURER_LOG_LEVEL=error timeout -s INT 10 ./txdemo |
          grep --line-buffered -F '"ev":"tx.stats"' | python3 -c '
# Rate between the first and last periodic tx.stats, timed as the lines
# arrive: they carry no timestamp of their own, and the final tally (the one
# with "t") counts from process start, bring-up included.
import json, sys, time
pts = []
for l in iter(sys.stdin.readline, ""):
    now = time.monotonic()
    try:
        e = json.loads(l)
    except json.JSONDecodeError:
        continue
    if "t" not in e:
        pts.append((now, e["submitted"]))
if len(pts) >= 4 and pts[-1][0] - pts[0][0] > 2.0:
    print("%.0f" % ((pts[-1][1] - pts[0][1]) / (pts[-1][0] - pts[0][0])))')
        [ -n "$r" ] || { missing "cca $bus $load $g"; r="-"; }
        line="$line $(printf '%8s' "$r")"
      done
      printf '   %-5s %-6s%s\n' "$bus" "$load" "$line"
      [ "$load" = flood ] && stop_bench flood
    done
  done
}

phase_ampdu() {
  echo "== distinct payloads per second at $WITNESS, ch $CH"
  printf '   %-5s %-8s %-8s %10s %7s\n' bus rate mode distinct/s paggr
  local bus rate mode log m
  for bus in $BUSES; do
    for rate in MCS7/20 MCS3/20; do
      for mode in singles ampdu; do
        m=""
        [ "$mode" = ampdu ] && m="DEVOURER_TX_AMPDU_MODE=0/16/7/1/0x20"
        log="$OUT/ampdu_${bus}_${rate%/*}_$mode.jsonl"
        bench_rx witness "$WITNESS" "$CH" "$log" DEVOURER_RX_PCTR=1
        sleep 10
        # shellcheck disable=SC2086
        dut "$bus" $m DEVOURER_CHANNEL="$CH" DEVOURER_TX_RATE="$rate" \
          DEVOURER_TX_QOS_DATA=1 DEVOURER_TX_PAYLOAD_BYTES=1000 \
          DEVOURER_TX_GAP_US=0 DEVOURER_LOG_LEVEL=error DEVOURER_EVENTS=off \
          timeout -s INT 12 ./txdemo > /dev/null
        sleep 1
        stop_bench witness
        python3 - "$log" "$bus" "$rate" "$mode" <<'EOF' || missing "ampdu $bus $rate $mode"
import json, sys
seen, n, pag, ts = set(), 0, 0, []
for l in open(sys.argv[1], errors="replace"):
    if not l.startswith('{"ev":"rx.seq"'):
        continue
    try:
        e = json.loads(l)
    except json.JSONDecodeError:
        continue
    if e.get("crc"):
        continue
    n += 1
    seen.add(e.get("pctr"))
    pag += 1 if e.get("paggr") else 0
    if "t" in e:
        ts.append(e["t"])
if n < 100 or len(ts) < 2:
    sys.exit(1)
dur = (max(ts) - min(ts)) / 1000.0
print("   %-5s %-8s %-8s %10.0f %7.2f" % (
    sys.argv[2], sys.argv[3], sys.argv[4], len(seen) / dur, pag / n))
EOF
      done
    done
  done
}

phase_arq() {
  echo "== copies per frame at $WITNESS, ch $CH, 1000 frames at MCS3/20"
  printf '   %-5s %-9s %-6s %8s %10s\n' bus responder retry copies per-frame
  local bus arm resp rl log
  for bus in $BUSES; do
    for arm in off:0 off:4 off:12 on:12; do
      resp="${arm%:*}" rl="${arm#*:}" log="$OUT/arq_${bus}_${resp}_$rl.jsonl"
      if [ "$resp" = on ]; then
        bench_rx responder "$RESPONDER" "$CH" "$OUT/arq_${bus}_resp.jsonl" \
          DEVOURER_ACK_RESPONDER="$RESP_MAC"
      fi
      bench_rx witness "$WITNESS" "$CH" "$log" DEVOURER_RX_PCTR=1 \
        DEVOURER_RX_AGG_SA="$TX_SA"
      sleep 10
      if [ "$resp" = on ] &&
         ! grep -qF 'ACK responder armed' "$OUT/arq_${bus}_resp.jsonl.err"; then
        missing "arq $bus: the responder never armed"
        stop_bench witness responder
        continue
      fi
      dut "$bus" DEVOURER_CHANNEL="$CH" DEVOURER_TX_QOS_DATA=1 \
        DEVOURER_TX_RA="$RESP_MAC" DEVOURER_TX_SA="$TX_SA" \
        DEVOURER_TX_RATE=MCS3/20 DEVOURER_TX_PAYLOAD_BYTES=200 \
        DEVOURER_TX_GAP_US=5000 DEVOURER_TX_FRAMES=1000 \
        DEVOURER_TX_RETRY_LIMIT="$rl" DEVOURER_LOG_LEVEL=warn \
        timeout -s INT 90 ./txdemo > "$log.tx" 2> /dev/null
      sleep 2
      stop_bench witness responder
      python3 - "$log" "$bus" "$resp" "$rl" <<'EOF' || missing "arq $bus $resp $rl"
import json, sys
# A transmitter that stopped early must not print a per-frame figure over
# frames it never sent. Its tally also counts the few frames txdemo sends
# outside DEVOURER_TX_FRAMES, so it is a floor here and not the denominator.
sent = 0
for l in open(sys.argv[1] + ".tx", errors="replace"):
    if l.startswith('{"ev":"tx.stats"'):
        try:
            sent = json.loads(l).get("submitted", sent)
        except json.JSONDecodeError:
            pass
if sent < 1000:
    sys.exit(1)
hits = 0
for l in open(sys.argv[1], errors="replace"):
    if not l.startswith('{"ev":"rx.seq"'):
        continue
    try:
        e = json.loads(l)
    except json.JSONDecodeError:
        continue
    if not e.get("crc"):
        hits += 1
if hits == 0:
    sys.exit(1)
print("   %-5s %-9s %-6s %8d %10.2f" % (
    sys.argv[2], sys.argv[3], sys.argv[4], hits, hits / 1000.0))
EOF
    done
  done
}

# Per-frame TX reports (CCX over C2H, which arrives on the RX path): the DUT
# sends unicast at retry 12 with its RX loop up, first to an armed responder
# and then to nobody. The analyzer is the USB matrix's own.
phase_ccx() {
  echo "== tx.report per frame, ch $CH, 1000 frames at MCS3/20, retry 12"
  local bus resp log
  for bus in $BUSES; do
    for resp in on off; do
      log="$OUT/ccx_${bus}_$resp.jsonl"
      if [ "$resp" = on ]; then
        bench_rx responder "$RESPONDER" "$CH" "$OUT/ccx_${bus}_resp.jsonl" \
          DEVOURER_ACK_RESPONDER="$RESP_MAC"
        sleep 10
        if ! grep -qF 'ACK responder armed' "$OUT/ccx_${bus}_resp.jsonl.err"; then
          missing "ccx $bus: the responder never armed"
          stop_bench responder
          continue
        fi
      fi
      dut "$bus" DEVOURER_CHANNEL="$CH" DEVOURER_TX_QOS_DATA=1 \
        DEVOURER_TX_RA="$RESP_MAC" DEVOURER_TX_SA="$TX_SA" \
        DEVOURER_TX_RATE=MCS3/20 DEVOURER_TX_PAYLOAD_BYTES=200 \
        DEVOURER_TX_GAP_US=5000 DEVOURER_TX_FRAMES=1000 \
        DEVOURER_TX_REPORT=1 DEVOURER_TX_WITH_RX=thread \
        DEVOURER_TX_RETRY_LIMIT=12 DEVOURER_LOG_LEVEL=warn \
        timeout -s INT 90 ./txdemo > "$log" 2> /dev/null
      sleep 2
      [ "$resp" = on ] && stop_bench responder
      local sent
      sent=$(grep -F '"ev":"tx.stats"' "$log" | tail -1 |
             sed -n 's/.*"submitted":\([0-9]*\).*/\1/p')
      if [ "${sent:-0}" -lt 1000 ]; then
        missing "ccx $bus $resp: the transmitter submitted ${sent:-0} frames"
        continue
      fi
      printf '   %-5s ' "$bus"
      python3 "$HERE/ack_txreport_analyze.py" "$log" --sent "$sent" \
        --cell "${bus}_$resp" --expect "$resp" --expect-retries 12 \
        --min-coverage 0.9 --min-retry-pin-rate 0.9 ||
        missing "ccx $bus $resp: the analyzer refused it"
    done
  done
}

# The TX-power offset at the antenna: an SDR on the bench reads the mean level
# of the DUT's bursts (tests/sdr_obw.py) at each offset. Relative figures: the
# step between offsets is the result, not the level, and the two modules sit
# at different distances from the SDR.
phase_pwr() {
  local freq
  if [ "$CH" -gt 14 ]; then freq=$((5000 + 5 * CH)); else freq=$((2407 + 5 * CH)); fi
  echo "== burst level at the SDR per TX-power offset, ch $CH, MCS3/20 (dB, relative)"
  local bus off sig
  for bus in $BUSES; do
    sig=$($SUDO python3 "$HERE/sdr_obw.py" --freq "${freq}e6" --rate 25e6 \
            --secs 3 --gain "$SDR_GAIN" 2>/dev/null | grep -F sdr-obw | tail -1)
    printf '   %-5s %-6s %s\n' "$bus" idle "${sig:-no SDR line}"
    for off in $PWR_OFFSETS; do
      dut "$bus" DEVOURER_CHANNEL="$CH" DEVOURER_TX_RATE=MCS3/20 \
        DEVOURER_TX_PAYLOAD_BYTES=1500 DEVOURER_TX_GAP_US=2000 \
        DEVOURER_TX_PWR_OFFSET_QDB="$off" DEVOURER_LOG_LEVEL=warn \
        timeout -s INT 16 ./txdemo > /dev/null &
      sleep 9
      sig=$($SUDO python3 "$HERE/sdr_obw.py" --freq "${freq}e6" --rate 25e6 \
              --secs 3 --gain "$SDR_GAIN" 2>/dev/null | grep -F sdr-obw |
            grep -o 'sig=[-0-9.]*dB')
      wait 2>/dev/null
      if [ -n "$sig" ]; then
        printf '   %-5s %-6s %s\n' "$bus" "$off" "$sig"
      else
        missing "pwr $bus offset $off: no burst level from the SDR"
      fi
      sleep 2
    done
  done
}

cd "$ROOT" || exit 2
[ -x "$ROOT/build/rxdemo" ] && [ -x "$ROOT/build/txdemo" ] ||
  { echo "need build/rxdemo and build/txdemo on the bench host" >&2; exit 2; }
[ $# -gt 0 ] || set -- hop cca ampdu arq
for phase in "$@"; do
  case "$phase" in
  hop) phase_hop ;;
  cca) phase_cca ;;
  ampdu) phase_ampdu ;;
  arq) phase_arq ;;
  ccx) phase_ccx ;;
  pwr) phase_pwr ;;
  *) echo "unknown phase $phase (hop|cca|ampdu|arq|ccx|pwr)" >&2; exit 2 ;;
  esac
done
exit "$FAILED"
