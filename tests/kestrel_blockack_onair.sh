#!/usr/bin/env bash
# How does the RTL8852C (Kestrel) ACK responder answer a received A-MPDU, with
# and without a BlockAck session? Adapted from tests/rtl8733b_blockack_onair.sh:
# a Jaguar2 TX forms normal-ack-policy A-MPDUs and a third adapter witnesses
# aggregate structure, copies per payload counter, and the BlockAck frames.
#
# Phases, REPS measured runs each:
#   off        active receiver, never armed: copies approach 1 + RETRY_LIMIT,
#              no BlockAck.
#   responder  SetAckResponder only (DEVOURER_ACK_RESPONDER).
#   session    the same plus SetBlockAckSession (DEVOURER_BLOCKACK_SESSION).
# Both armed phases must collapse the copies and produce addressed compressed
# BlockAcks with nonzero bitmaps. What CCTL word 5 held before the arm differs
# between bring-ups (docs/kestrel-ack-responder.md), so each armed row carries
# it. Before the first responder-only TX, try up to MAX_BRINGUPS starts
# for bit 12 set. Exit 77 if the checks pass but no responder-only run
# exercised the fix.
#
# There is no ADDBA exchange: the sender aggregates without one.
#
# Three distinct adapters are required:
#   TX      0bda:b812  RTL8822B/88x2BU, Jaguar2
#   RESP    35bc:0101  RTL8832CU (TX50UH) under test
#   WITNESS 0bda:8812  RTL8812AU, Jaguar1
#
#   sudo bash tests/kestrel_blockack_onair.sh
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD=${BUILD:-$ROOT/build}
OUT=${OUT:-/tmp/kestrel-blockack}

TX_VID=${TX_VID:-0x0bda}; TX_PID=${TX_PID:-0xb812}
RESP_VID=${RESP_VID:-0x35bc}; RESP_PID=${RESP_PID:-0x0101}
WIT_VID=${WIT_VID:-0x0bda}; WIT_PID=${WIT_PID:-0x8812}
CH=${CH:-36}; RATE=${RATE:-MCS3}; SECS=${SECS:-14}
REPS=${REPS:-3}; TID=${TID:-0}
MAX_BRINGUPS=${MAX_BRINGUPS:-20}
if ! [[ "$MAX_BRINGUPS" =~ ^[1-9][0-9]{0,3}$ ]]; then
  echo "ABORT: MAX_BRINGUPS must be 1..9999" >&2
  exit 2
fi
RETRY_LIMIT=${RETRY_LIMIT:-12}; RESP_MAC=${RESP_MAC:-02:12:34:56:78:9a}
if [ -z "${TX_SA:-}" ]; then
  run_id=$$
  printf -v TX_SA '02:ba:33:%02x:%02x:%02x' \
    $(((run_id >> 16) & 255)) $(((run_id >> 8) & 255)) $((run_id & 255))
fi

if ! [[ "$SECS" =~ ^[0-9]+$ && "$RETRY_LIMIT" =~ ^[0-9]+$ &&
        "$REPS" =~ ^[1-9][0-9]*$ && "$TID" = 0 ]] ||
   [ "$SECS" -lt 10 ] || [ "$RETRY_LIMIT" -lt 5 ] ||
   [ "$RETRY_LIMIT" -gt 63 ]; then
  echo "ABORT: require SECS>=10, RETRY_LIMIT=5..63, REPS>=1 and TID=0 (txdemo QoS data)" >&2
  exit 2
fi
min_secs=$((RETRY_LIMIT + 1))
if [ "$min_secs" -lt 10 ]; then min_secs=10; fi
if [ "$SECS" -lt "$min_secs" ]; then
  echo "ABORT: SECS=$SECS is too short for the 1000-payload off-arm floor" >&2
  echo "       at RETRY_LIMIT=$RETRY_LIMIT; require at least $min_secs" >&2
  exit 2
fi
if [ "$TX_VID:$TX_PID" = "$RESP_VID:$RESP_PID" ] ||
   [ "$TX_VID:$TX_PID" = "$WIT_VID:$WIT_PID" ] ||
   [ "$RESP_VID:$RESP_PID" = "$WIT_VID:$WIT_PID" ]; then
  echo "ABORT: TX, responder, and witness must be distinct adapters" >&2
  exit 2
fi

# Run as documented so $! identifies each receiver directly.
if (( EUID != 0 )); then
  echo "Run with sudo bash tests/kestrel_blockack_onair.sh" >&2
  exit 2
fi
receivers=()
cleanup() {
  local pid
  for pid in "${receivers[@]}"; do
    kill -KILL "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
  receivers=()
}
trap cleanup EXIT
trap 'exit 130' INT TERM
mkdir -p "$OUT"
RESULTS="$OUT/results.jsonl"; : >"$RESULTS"

wait_rx() {
  local err="$1" waited=0
  until grep -qE 'async ring of .* URBs submitted' "$err"; do
    sleep 1; waited=$((waited + 1))
    if [ "$waited" -ge 25 ]; then
      echo "ABORT: RX process never became ready: $err" >&2
      tail -8 "$err" >&2
      exit 1
    fi
  done
}

stop_receivers() {
  local pid alive
  kill -INT "${receivers[@]}" 2>/dev/null || true
  for _ in 1 2 3 4 5; do
    alive=0
    for pid in "${receivers[@]}"; do
      if kill -0 "$pid" 2>/dev/null; then alive=1; fi
    done
    if (( !alive )); then
      for pid in "${receivers[@]}"; do wait "$pid" || true; done
      receivers=()
      return 0
    fi
    sleep 1
  done
  cleanup
  return 1
}

finish_receivers() {
  local phase="$1"
  if ! stop_receivers; then
    echo "ABORT: phase=$phase receivers did not stop gracefully" >&2
    cleanup
    exit 1
  fi
  if grep -qE 'the MAC may keep answering for|not fully cleared' \
       "$OUT/resp_$phase.err" 2>/dev/null; then
    echo "ABORT: phase=$phase responder disarm was not verified" >&2
    tail -8 "$OUT/resp_$phase.err" >&2
    cleanup
    exit 1
  fi
  cleanup
}

run_phase() {
  local mode="$1" phase="$1_$2" responder=1
  [ "$mode" = off ] && responder=0
  local resp_pid wit_pid
  local -a resp_env=()
  cleanup; sleep 2
  if [ "$responder" -eq 1 ]; then
    resp_env+=("DEVOURER_ACK_RESPONDER=$RESP_MAC")
  fi
  if [ "$mode" = session ]; then
    resp_env+=("DEVOURER_BLOCKACK_SESSION=$TX_SA,$TID,0")
  fi
  local w5 attempt=1
  while true; do
    # All phases keep the same kind of receiver process fully initialized and receiving;
    # only the arming knobs differ. A powered-down off arm would confound
    # the gate with the entire active MAC/RX state.
    env DEVOURER_VID="$RESP_VID" DEVOURER_PID="$RESP_PID" \
      DEVOURER_CHANNEL="$CH" "${resp_env[@]}" DEVOURER_LOG_LEVEL=info \
      "$BUILD/rxdemo" >"$OUT/resp_$phase.jsonl" 2>"$OUT/resp_$phase.err" &
    resp_pid=$!
    receivers+=("$resp_pid")
    if [ "$responder" -eq 1 ]; then
      waited=0
      until grep -q "hardware ACK responder armed for $RESP_MAC" \
                   "$OUT/resp_$phase.err"; do
        sleep 1; waited=$((waited + 1))
        if [ "$waited" -ge 25 ]; then
          echo "ABORT: responder never armed in phase=$phase" >&2
          tail -8 "$OUT/resp_$phase.err" >&2
          exit 1
        fi
      done
    fi
    wait_rx "$OUT/resp_$phase.err"
    if ! kill -0 "$resp_pid" 2>/dev/null; then
      echo "ABORT: responder process exited during phase=$phase init" >&2
      tail -8 "$OUT/resp_$phase.err" >&2
      exit 1
    fi
    # CCTL word 5 as this bring-up left it, before the arm (empty when off).
    w5=$(sed -n 's/.*ACK responder CCTL .* w5 \(0x[0-9a-f]\{8\}\) -> .*/\1/p' \
         "$OUT/resp_$phase.err" | head -1)
    if [ "$responder" -eq 1 ] && [ -z "$w5" ]; then
      echo "ABORT: no CCTL line in phase=$phase: not an RTL8852C responder?" >&2
      exit 1
    fi
    if [[ "$phase" != responder_1 ]] || (( (w5 & 0x1000) || attempt >= MAX_BRINGUPS )); then
      break
    fi
    echo "Responder $attempt/$MAX_BRINGUPS: w5=$w5, bit clear, retrying" >&2
    finish_receivers "$phase"
    attempt=$((attempt + 1))
    sleep 2
  done

  if [ "$mode" = session ]; then
    waited=0
    until grep -q '"ev":"ba.session"' "$OUT/resp_$phase.jsonl"; do
      sleep 1; waited=$((waited + 1))
      if [ "$waited" -ge 25 ]; then
        echo "ABORT: no ba.session event in phase=$phase" >&2
        exit 1
      fi
    done
    if ! grep -q '"ev":"ba.session","ok":1' "$OUT/resp_$phase.jsonl"; then
      echo "ABORT: the BlockAck session did not arm in phase=$phase" >&2
      tail -8 "$OUT/resp_$phase.err" >&2
      exit 1
    fi
  fi

  env DEVOURER_VID="$WIT_VID" DEVOURER_PID="$WIT_PID" \
    DEVOURER_CHANNEL="$CH" DEVOURER_RX_PCTR=1 \
    DEVOURER_RX_AGG_SA="$TX_SA" DEVOURER_RX_CONTROL=1 \
    DEVOURER_LOG_LEVEL=info \
    "$BUILD/rxdemo" >"$OUT/wit_$phase.jsonl" 2>"$OUT/wit_$phase.err" &
  wit_pid=$!
  receivers+=("$wit_pid")
  wait_rx "$OUT/wit_$phase.err"
  if ! kill -0 "$wit_pid" 2>/dev/null; then
    echo "ABORT: witness process exited during phase=$phase init" >&2
    tail -8 "$OUT/wit_$phase.err" >&2
    exit 1
  fi
  sleep 2

  # no_ack=0 keeps normal acknowledgement policy and the configured retry
  # limit. QSEL 0 and the gapless feed let the Jaguar2 MAC form A-MPDUs. Keep
  # one host feeder: on this bench a two-thread feed can fill the no-BA queue
  # without presenting a measurable negative arm to the independent witness.
  env DEVOURER_VID="$TX_VID" DEVOURER_PID="$TX_PID" \
    DEVOURER_CHANNEL="$CH" DEVOURER_TX_QOS_DATA=1 \
    DEVOURER_TX_RA="$RESP_MAC" DEVOURER_TX_SA="$TX_SA" \
    DEVOURER_TX_RATE="$RATE" DEVOURER_TX_PAYLOAD_BYTES=200 \
    DEVOURER_TX_GAP_US=0 DEVOURER_TX_RETRY_LIMIT="$RETRY_LIMIT" \
    DEVOURER_TX_AMPDU_MODE=0/16/7/0/20 \
    DEVOURER_LOG_LEVEL=warn timeout -s INT "$SECS" "$BUILD/txdemo" \
    >"$OUT/tx_$phase.jsonl" 2>"$OUT/tx_$phase.err" || true
  if ! kill -0 "$resp_pid" 2>/dev/null; then
    echo "ABORT: responder exited during phase=$phase TX" >&2
    tail -8 "$OUT/resp_$phase.err" >&2
    exit 1
  fi
  if ! kill -0 "$wit_pid" 2>/dev/null; then
    echo "ABORT: witness exited during phase=$phase TX" >&2
    tail -8 "$OUT/wit_$phase.err" >&2
    exit 1
  fi
  sleep 2
  finish_receivers "$phase"

  sent=$(grep '"ev":"tx.stats"' "$OUT/tx_$phase.jsonl" | tail -1 |
         sed -n 's/.*"submitted":\([0-9]*\).*/\1/p')
  sent=${sent:-0}
  if [ "$sent" -lt 500 ]; then
    echo "ABORT: phase=$phase submitted only $sent frames" >&2
    tail -8 "$OUT/tx_$phase.err" >&2
    exit 1
  fi


  if ! PYTHONPATH="$ROOT/tests" python3 -B - "$mode" "$sent" "$OUT/wit_$phase.jsonl" \
       "$TX_SA" "$RESP_MAC" "$w5" \
       >>"$RESULTS" <<'PY'
import collections, json, sys
from devourer_events import iter_events
phase, sent, path = sys.argv[1], int(sys.argv[2]), sys.argv[3]
tx_sa = sys.argv[4].replace(":", "").lower()
resp_mac = sys.argv[5].replace(":", "").lower()
w5 = sys.argv[6]
events = []
copies = collections.Counter()
blockacks = []
for ev in iter_events(open(path, errors="replace")):
    if ev.get("crc"):
        continue
    if ev["ev"] == "rx.blockack":
        if (ev.get("ra", "").lower() == tx_sa and
                ev.get("ta", "").lower() == resp_mac):
            blockacks.append(ev)
        continue
    if ev["ev"] != "rx.seq":
        continue
    events.append(ev)
    copies[int(ev["pctr"])] += 1
if len(copies) < 1000:
    raise SystemExit(f"ABORT: witness recorded only {len(copies)} unique "
                     "clean payload counters; require 1000")

bursts = []
run = 1
for prev, cur in zip(events, events[1:]):
    if cur.get("tsfl") == prev.get("tsfl"):
        run += 1
    else:
        bursts.append(run)
        run = 1
bursts.append(run)
aggregated = sum(bool(e.get("paggr")) for e in events)
total = len(events)
nonzero_bitmaps = sum(ba.get("bitmap", "0" * 16) != "0" * 16
                      for ba in blockacks)
def compressed_tid0(ba):
    # BA type bits 1..4 must be compressed, and TID bits 12..15 zero.
    # Multi-STA (0x0017) also has bit 2 set.
    return int(ba.get("ctrl", 0)) & 0xf01e == 0x4

compressed = sum(compressed_tid0(ba) for ba in blockacks)
compressed_nonzero = sum(compressed_tid0(ba) and
                         ba.get("bitmap", "0" * 16) != "0" * 16
                         for ba in blockacks)
print(json.dumps({"ev": "kestrel.blockack", "phase": phase,
                  "cctl_w5_before": w5 or None,
                  "all_ack_before": (bool(int(w5, 16) & (1 << 12))
                                     if w5 else None),
                  "sent": sent, "observed_frames": len(copies),
                  "copies": total,
                  "copies_per_observed_frame": round(total / len(copies), 3),
                  "paggr_ratio": round(aggregated / total, 3),
                  "mean_burst": round(sum(bursts) / len(bursts), 3),
                  "max_burst": max(bursts),
                  "blockacks": len(blockacks),
                  "compressed_blockacks": compressed,
                  "nonzero_bitmaps": nonzero_bitmaps,
                  "compressed_nonzero_bitmaps": compressed_nonzero}))
PY
  then
    exit 1
  fi
  tail -1 "$RESULTS"
}

for rep in $(seq 1 "$REPS"); do
  run_phase off "$rep"
  run_phase responder "$rep"
  run_phase session "$rep"
done

python3 - "$RESULTS" "$RETRY_LIMIT" "$RATE" <<'PY'
import json, sys
rows = [json.loads(l) for l in open(sys.argv[1])]
limit, rate = int(sys.argv[2]), sys.argv[3]
def of(phase):
    return [r for r in rows if r["phase"] == phase]
def copies(phase):
    return [r["copies_per_observed_frame"] for r in of(phase)]
def answered(r):
    return (r["copies_per_observed_frame"] <= 1.25 and
            r["compressed_nonzero_bitmaps"] >= 100)
# Some witnesses (8812EU) timestamp each MPDU separately. Only drop the
# shared-TSF check if the witness never shares a timestamp in any phase.
shared_tsf = any(r["max_burst"] > 1 for r in rows)
structure = all(r["paggr_ratio"] >= 0.50 and
                (not shared_tsf or r["max_burst"] >= 4) for r in rows)
control = all(0.60 * (limit + 1) <= r["copies_per_observed_frame"]
              <= 1.15 * (limit + 1) and r["blockacks"] == 0
              for r in of("off"))
armed = of("responder") + of("session")
resp_ok = all(answered(r) for r in of("responder"))
sess_ok = all(answered(r) for r in of("session"))
exercised = any(r["all_ack_before"] for r in of("responder"))
passed = structure and control and resp_ok and sess_ok
ok = passed and exercised
print(json.dumps({"ev": "kestrel.blockack.verdict", "ok": ok, "rate": rate,
                  "shared_tsf": shared_tsf, "fix_exercised": exercised,
                  "aggregation_proven": structure, "off_control": control,
                  "responder_ok": resp_ok, "session_ok": sess_ok,
                  "off_copies": copies("off"),
                  "responder_copies": copies("responder"),
                  "session_copies": copies("session"),
                  "armed_bringups": len(armed),
                  "bringups_with_all_ack_set":
                      sum(bool(r["all_ack_before"]) for r in armed)}))
if not passed:
    raise SystemExit(1)
if not exercised:
    print("INCONCLUSIVE: no responder-only run started with ALL_ACK_SUPPORT "
          "set. Raise MAX_BRINGUPS.", file=sys.stderr)
    raise SystemExit(77)
PY
